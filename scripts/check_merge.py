"""Try a merge before it is real: the branches go into the newest main in a scratch copy, and main's checks run on the result.

    python scripts/check_merge.py origin/some-branch                  # one pull request
    python scripts/check_merge.py origin/first origin/second          # several, in the order they would land

A branch can pass its own CI and still fail on main, because main has gained a check or another
branch since. This fails on:
  - a conflict, unless it is only in the generated inventory, which is written again after a merge;
  - a check that fails on the merged files;
  - a commit whose author or committer is not a GitHub no-reply address: merging would put that
    address into main's public history. The address itself is not printed.

It changes nothing in this clone, pushes nothing, and does not decide a merge: that is the owner's
word. It runs the quick checks; CI runs the long ones.
"""
from pathlib import Path
import os, re, subprocess, sys, tempfile

INVENTORY = {"docs/SHA256SUMS.txt", "docs/STUDY_INVENTORY.json"}
CHECKS = ("verify_study.py", "verify_repository.py", "check_owner_tasks.py")
NOREPLY = re.compile(r"^(?:[\w.+\[\]-]+@users\.noreply\.github\.com|noreply@github\.com)$", re.I)
ME = ["-c", "user.name=check_merge", "-c", "user.email=check_merge@users.noreply.github.com", "-c", "core.autocrlf=false"]


def git(*args, cwd=None, ok=True):
    run = subprocess.run(["git", *ME, *args], cwd=cwd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if ok and run.returncode:
        raise SystemExit(f"git {' '.join(args)}: {run.stderr.strip()}")
    return run


def script(name, cwd):
    return subprocess.run([sys.executable, "scripts/" + name], cwd=cwd, capture_output=True, text=True, encoding="utf-8",
                          errors="replace", env={**os.environ, "PYTHONIOENCODING": "utf-8"})


def personal_addresses(refs):
    """Commits these refs would add to main that carry an address other than a no-reply one."""
    log = git("log", "--format=%h%x09%ae%x09%ce", *refs, "--not", "origin/main").stdout.splitlines()
    return [h for h, author, committer in (line.split("\t") for line in log)
            if not (NOREPLY.match(author) and NOREPLY.match(committer))]


def merge_and_check(refs, copy):
    """A list of what is wrong, empty if nothing is."""
    regenerate = False
    for ref in refs:
        if git("merge", "--no-ff", "--no-edit", "-q", ref, cwd=copy, ok=False).returncode == 0:
            continue
        files = set(git("diff", "--name-only", "--diff-filter=U", cwd=copy).stdout.split("\n")) - {""}
        if not files or files - INVENTORY:
            return [f"CONFLICT merging {ref}: " + (", ".join(sorted(files - INVENTORY)) or "git could not merge it")]
        git("checkout", "--ours", "--", *files, cwd=copy)
        git("add", "--", *files, cwd=copy)
        git("commit", "-q", "--no-edit", cwd=copy)
        regenerate = True
    if regenerate:
        print("the generated inventory conflicts: after the merge, run scripts/study_inventory.py and commit it")
    for name in ("restore_assets.py",) + (("study_inventory.py",) if regenerate else ()):
        run = script(name, copy)
        if run.returncode:
            return [f"{name} FAILED\n" + (run.stdout + run.stderr).strip()[-1500:]]
    wrong = []
    for name in CHECKS:
        run = script(name, copy)
        print(("ok      " if run.returncode == 0 else "FAILED  ") + name)
        if run.returncode:
            wrong.append(f"{name} FAILED on the merged files\n" + (run.stdout + run.stderr).strip()[-3000:])
    return wrong


def main(refs):
    if not refs or refs[0].startswith("-"):
        raise SystemExit(__doc__)
    os.chdir(git("rev-parse", "--show-toplevel").stdout.strip())
    git("fetch", "-q", "origin")
    for ref in refs:
        git("rev-parse", "-q", "--verify", ref + "^{commit}")
    print("into main " + git("rev-parse", "--short", "origin/main").stdout.strip() + ": "
          + ", ".join(f"{r} {git('rev-parse', '--short', r).stdout.strip()}" for r in refs))
    with tempfile.TemporaryDirectory(prefix="check_merge_", ignore_cleanup_errors=True) as tmp:
        copy = Path(tmp) / "copy"
        git("worktree", "add", "-q", "--detach", str(copy), "origin/main")
        try:
            wrong = merge_and_check(refs, copy)
        finally:
            git("worktree", "remove", "--force", str(copy), ok=False)
            git("worktree", "prune", ok=False)
    old = personal_addresses(refs)
    if old:
        wrong.append(f"{len(old)} commit(s) without a GitHub no-reply address: {', '.join(old)}. "
                     "Land the change as one new commit, or ask the owner.")
    print("\n" + ("\n\n".join(wrong) + "\n\nNOT READY" if wrong else "READY: merges and passes. Merging is still the owner's word."))
    return 1 if wrong else 0


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    raise SystemExit(main(sys.argv[1:]))
