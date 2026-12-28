"""Try a merge before it is real: the branches go into the newest main in a scratch copy, and main's checks run on the result.

    python scripts/check_merge.py origin/some-branch                  # one pull request
    python scripts/check_merge.py origin/first origin/second          # several, in the order they would land
    python scripts/check_merge.py --full origin/some-branch           # the workflows' own quick commands too, about 50 minutes

A branch can pass its own CI and still fail on main, because main has gained a check or another
branch since. This fails on:
  - a conflict, unless it is only in the generated inventory, which is written again after a merge;
  - a check that fails on the merged files;
  - a commit whose author or committer is not a GitHub no-reply address: merging would put that
    address into main's public history. The address itself is not printed;
  - a pull request that is a draft, whose review still runs, or that has a review comment nobody answered.
It says which commit the last review read, and what has changed since.

It changes nothing in this clone, pushes nothing, and does not decide a merge: that is the owner's
word, and scripts/land.py then lands it. It runs the quick checks; scripts/run_checks.py has the rest.
"""
from pathlib import Path
import json, os, re, subprocess, sys, tempfile

INVENTORY = {"docs/SHA256SUMS.txt", "docs/STUDY_INVENTORY.json"}
CHECKS = (("verify_study.py",), ("verify_repository.py",), ("check_owner_tasks.py",), ("run_checks.py", "--read"))
NOREPLY = re.compile(r"^(?:[\w.+\[\]-]+@users\.noreply\.github\.com|noreply@github\.com)$", re.I)
ME = ["-c", "user.name=check_merge", "-c", "user.email=check_merge@users.noreply.github.com", "-c", "core.autocrlf=false",
      "-c", "rerere.enabled=false"]          # a git that remembers an earlier answer to a conflict leaves none to see, and still stops the merge


def git(*args, cwd=None, ok=True):
    run = subprocess.run(["git", *ME, *args], cwd=cwd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if ok and run.returncode:
        raise SystemExit(f"git {' '.join(args)}: {run.stderr.strip()}")
    return run


def script(name, cwd, *args):
    return subprocess.run([sys.executable, "scripts/" + name, *args], cwd=cwd, capture_output=True, text=True, encoding="utf-8",
                          errors="replace", env={**os.environ, "PYTHONIOENCODING": "utf-8"})


def personal_addresses(refs):
    """Commits these refs would add to main that carry an address other than a no-reply one."""
    log = git("log", "--format=%h%x09%ae%x09%ce", *refs, "--not", "origin/main").stdout.splitlines()
    return [h for h, author, committer in (line.split("\t") for line in log)
            if not (NOREPLY.match(author) and NOREPLY.match(committer))]


def github(path, *change):
    """An answer of GitHub's REST API, or None. The GraphQL behind `gh pr` is refused in cloud sessions, so it is not used.
    change: what is to be changed there, as gh's own arguments; without any it only asks."""
    try:
        run = subprocess.run(["gh", "api", *change, path], capture_output=True, text=True, encoding="utf-8", errors="replace")
        return json.loads(run.stdout) if run.returncode == 0 else None
    except (OSError, ValueError):
        return None


def pull_request(ref, needed=False):
    """(what is wrong, what to know) about the open pull request of a branch. needed: silence of GitHub is wrong too, for land.py."""
    def silent(what):
        return ([what], []) if needed else ([], [what])
    url = re.search(r"([^/:]+)/([^/]+?)(?:\.git)?/?$", git("config", "--get", "remote.origin.url").stdout.strip())
    base = f"repos/{url[1]}/{url[2]}"
    found = github(f"{base}/pulls?state=open&head={url[1]}:{ref.removeprefix('origin/')}")
    if not found:
        return silent(f"{ref}: " + ("GitHub did not answer, so its reviews are not looked at" if found is None else "no open pull request"))
    number, head = found[0]["number"], git("rev-parse", ref).stdout.strip()
    parts = [github(f"{base}/{kind}/{number}/{what}?per_page=100") for kind, what in
             (("pulls", "comments"), ("pulls", "reviews"), ("issues", "comments"))]
    if None in parts:
        return silent(f"#{number}: GitHub did not answer, so its reviews are not looked at")
    inline, reviews, talk = parts
    wrong = [f"#{number} is a draft: someone is still at work on it, or reviewing it"] if found[0].get("draft") else []
    answered = {c.get("in_reply_to_id") for c in inline}
    if unanswered := [c for c in inline if not c.get("in_reply_to_id") and c["id"] not in answered]:
        wrong.append(f"#{number} has {len(unanswered)} review comment(s) without an answer: " + ", ".join(sorted({c["path"] for c in unanswered})))
    verdicts = {r["user"]["login"]: r["state"] for r in reviews if r.get("state") in ("APPROVED", "CHANGES_REQUESTED", "DISMISSED")}
    if asking := [who for who, state in verdicts.items() if state == "CHANGES_REQUESTED"]:
        wrong.append(f"#{number}: changes are requested by {', '.join(asking)}")
    read = [(r["submitted_at"], r["commit_id"]) for r in reviews if r.get("submitted_at") and r.get("body")]
    for c in talk:
        if m := re.search(r'"code_review":\{"commit_sha":"([0-9a-f]{40})"[^}]*', c["body"] or ""):
            if '"status":"running"' in m[0]:
                wrong.append(f"#{number}: a review of {m[1][:7]} is still running")
            else:
                read.append((c["updated_at"], m[1]))
    if not read:
        return wrong, [f"#{number}: no review is recorded on it"]
    last = max(read)[1]
    if last == head:
        return wrong, [f"#{number}: the last review read this commit, {head[:7]}"]
    since = git("diff", "--name-only", last, head, ok=False)
    files = since.stdout.split() if since.returncode == 0 else ["which files is not known here"]
    return wrong, [f"#{number}: the last review read {last[:7]}, not {head[:7]}. Changed since: {', '.join(files[:12])}{' ...' if len(files) > 12 else ''}"]


def merge_and_check(refs, copy, messages=None, full=False):
    """A list of what is wrong, empty if nothing is. messages: one for each merge commit, for land.py."""
    regenerate = False
    for n, ref in enumerate(refs):
        said = ["-m", messages[n]] if messages else ["--no-edit"]
        if git("merge", "--no-ff", *said, "-q", ref, cwd=copy, ok=False).returncode == 0:
            continue
        files = set(git("diff", "--name-only", "--diff-filter=U", cwd=copy).stdout.split("\n")) - {""}
        if not files or files - INVENTORY:
            return [f"CONFLICT merging {ref}: " + (", ".join(sorted(files - INVENTORY)) or "git could not merge it")]
        git("checkout", "--ours", "--", *files, cwd=copy)
        git("add", "--", *files, cwd=copy)
        git("commit", "-q", "--no-edit", cwd=copy)
        regenerate = True
    if regenerate:
        print("the generated inventory conflicts: it is written again from the merged files, as part of the merge")
    for name in ("restore_assets.py",) + (("study_inventory.py",) if regenerate else ()):
        run = script(name, copy)
        if run.returncode:
            return [f"{name} FAILED\n" + (run.stdout + run.stderr).strip()[-1500:]]
    if regenerate:
        git("add", "--", *sorted(INVENTORY & set(git("ls-files", cwd=copy).stdout.split("\n"))), cwd=copy)
        git("commit", "-q", "--amend", "--no-edit", cwd=copy)
    wrong = []
    if full:
        run = subprocess.run([sys.executable, "scripts/run_checks.py"], cwd=copy, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                             encoding="utf-8", errors="replace", env={**os.environ, "PYTHONIOENCODING": "utf-8"})
        print(run.stdout[run.stdout.rfind("\nAt "):].strip())                 # it says itself where it is no full pass
        if run.returncode:
            wrong.append("run_checks.py FAILED on the merged files\n" + run.stdout.strip()[-6000:])
    for name, *args in CHECKS:
        run = script(name, copy, *args)
        name = " ".join((name, *args))
        print(("ok      " if run.returncode == 0 else "FAILED  ") + name + (f" ({run.stdout.strip()})" if run.returncode == 0 and "not run: " in run.stdout else ""))
        if run.returncode:
            wrong.append(f"{name} FAILED on the merged files\n" + (run.stdout + run.stderr).strip()[-3000:])
    return wrong


def main(args):
    refs = [a for a in args if a != "--full"]
    if not refs or any(ref.startswith("-") for ref in refs):
        raise SystemExit(__doc__)
    os.chdir(git("rev-parse", "--show-toplevel").stdout.strip())
    git("fetch", "-q", "origin")
    for ref in refs:
        git("rev-parse", "-q", "--verify", ref + "^{commit}")
    print("into main " + git("rev-parse", "--short", "origin/main").stdout.strip() + ": "
          + ", ".join(f"{r} {git('rev-parse', '--short', r).stdout.strip()}" for r in refs))
    with tempfile.TemporaryDirectory(prefix="check_merge_", ignore_cleanup_errors=True) as tmp:
        os.chmod(tmp, 0o755)                            # --full runs one test as another user
        copy = Path(tmp) / "copy"
        git("worktree", "add", "-q", "--detach", str(copy), "origin/main")
        try:
            wrong = merge_and_check(refs, copy, full="--full" in args)
        finally:
            git("worktree", "remove", "--force", str(copy), ok=False)
            git("worktree", "prune", ok=False)
    for ref in refs:
        faults, notes = pull_request(ref)
        wrong += faults
        print("\n".join(notes))
    old = personal_addresses(refs)
    if old:
        wrong.append(f"{len(old)} commit(s) without a GitHub no-reply address: {', '.join(old)}. "
                     "Land the change as one new commit, or ask the owner.")
    print("\n" + ("\n\n".join(wrong) + "\n\nNOT READY" if wrong else "READY: merges and passes. Merging is still the owner's word."))
    return 1 if wrong else 0


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    raise SystemExit(main(sys.argv[1:]))
