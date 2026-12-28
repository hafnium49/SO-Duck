"""Land pull requests on main after the owner has said so, in the order given.

    python scripts/land.py 107 --word "Test and merge PR 107"                 # --word is what the owner wrote
    python scripts/land.py 107 --word "Yes" --asked "Should I merge 107?"     # and the question it answers, if it names nothing itself
    python scripts/land.py 107 108 --word "..." --full                        # the workflows' quick commands on the result too

GitHub's own merge, by the button or its API, writes the account's personal address into this public history. So the merge
commit is made here, by the owner's no-reply identity, in a scratch copy of the newest main. check_merge.py's checks run on
exactly that commit, and that commit is what is pushed. It stops, and pushes nothing, if:
  - the word is a question or holds something back, or it and the question together do not speak of merging each of these
    pull requests by its number. That is a guard against a slip. Whether the owner meant it is for the caller to know;
  - a pull request is not open, is a draft, is based on something that is neither main nor the branch of one named before it, or has an
    open demand or question of a review. One that builds on another is set onto main just before the push, or GitHub would not call it merged;
  - GitHub does not answer, anything check_merge.py looks for is wrong, or a commit would carry an address that is not a no-reply one;
  - push_branch.py's private-details checks find anything in what would land, the merge's own message with the pull request's title included;
  - main or one of the branches moved meanwhile.
It never forces. Afterwards it asks GitHub whether the pull requests show as merged.
"""
from pathlib import Path
import argparse, os, re, sys, tempfile, time

import check_merge
from check_merge import git, github
from push_branch import git as send, owners_login, private_details


def named(text):
    """The numbers in a text, and all of a range such as "117 to 125"."""
    out = {int(n) for n in re.findall(r"\d+", text)}
    for a, b in re.findall(r"(?<![\d-])#?(\d+)\s*(?:to|through|-|–|~|〜|から)\s*#?(\d+)(?![\d-])", text, re.I):
        if 0 < int(b) - int(a) < 50:
            out |= set(range(int(a), int(b)))
    return out


def told(numbers, word, asked):
    """What keeps these words from being the owner's yes to merging these pull requests, or None."""
    if not word.strip() or re.search(r"[?？]", word):
        return "a question, or nothing, is not the owner's word"
    if re.search(r"\b(?:not|don'?t|never|yet|wait|hold|before|unless)\b|ない|まだ|待", word, re.I):
        return "the owner's word holds something back: read it again, and give the part that says to merge"
    both = f"{asked} {word}"
    if not re.search(r"\b(?:merg|land)|マージ", both, re.I):
        return "neither the word nor the question speaks of merging"
    if kept := [f"#{n}" for n in numbers if n in named(" ".join(re.findall(r"\b(?:but|except|without|apart from|leave)\b(.*?)(?:[.;]|$)", word, re.I | re.S)))]:
        return f"the owner's word leaves out {', '.join(kept)}"
    if missing := [f"#{n}" for n in numbers if n not in named(both)]:
        return f"neither the word nor the question names {', '.join(missing)}"
    return None


def main(args):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter, allow_abbrev=False)
    parser.add_argument("numbers", nargs="+", type=lambda text: int(text.lstrip("#")))
    parser.add_argument("--word", required=True)
    parser.add_argument("--asked", default="")
    parser.add_argument("--full", action="store_true")
    given = parser.parse_args(args)
    numbers = given.numbers
    if why := told(numbers, given.word, given.asked):
        raise SystemExit(f"STOP: {why}. Nothing was pushed.")
    os.chdir(git("rev-parse", "--show-toplevel").stdout.strip())
    git("fetch", "-q", "origin")
    url = re.search(r"([^/:]+)/([^/]+?)(?:\.git)?/?$", git("config", "--get", "remote.origin.url").stdout.strip())
    owner, base = url[1], f"repos/{url[1]}/{url[2]}"
    built_on, refs, messages, heads = {}, [], [], {"origin/main": git("rev-parse", "origin/main").stdout.strip()}
    for number in numbers:
        pr = github(f"{base}/pulls/{number}")
        if pr is None:
            raise SystemExit(f"STOP: GitHub does not say what #{number} is")
        ref = "origin/" + pr["head"]["ref"]
        if pr["state"] != "open" or pr["base"]["ref"] != "main" and "origin/" + pr["base"]["ref"] not in refs:
            raise SystemExit(f"STOP: #{number} is {pr['state']}, into {pr['base']['ref']}: only an open one lands, into main or into the branch of one that is named before it")
        if pr["base"]["ref"] != "main":
            built_on[number] = pr["base"]["ref"]
        if git("rev-parse", "-q", "--verify", ref, ok=False).stdout.strip() != pr["head"]["sha"]:
            raise SystemExit(f"STOP: {ref} here is not the head that GitHub gives #{number}")
        refs.append(ref)
        heads[ref] = pr["head"]["sha"]
        messages.append(f"Merge pull request #{number} from {owner}/{pr['head']['ref']}\n\n{pr['title']}")
    wrong = []
    if old := check_merge.personal_addresses(refs):
        wrong.append(f"{len(old)} commit(s) without a GitHub no-reply address: {', '.join(old)}")
    for ref in refs:
        faults, notes = check_merge.pull_request(ref, needed=True)
        wrong += faults
        print("\n".join(notes))
    if wrong:
        raise SystemExit("\n".join(wrong) + "\nSTOP: nothing was pushed.")
    for who in ("AUTHOR", "COMMITTER"):                 # these win over every setting of this computer
        os.environ[f"GIT_{who}_NAME"], os.environ[f"GIT_{who}_EMAIL"] = owner, f"{owner}@users.noreply.github.com"
    with tempfile.TemporaryDirectory(prefix="land_", ignore_cleanup_errors=True) as tmp:
        os.chmod(tmp, 0o755)                            # --full runs one test as another user
        copy = Path(tmp) / "copy"
        git("worktree", "add", "-q", "--detach", str(copy), heads["origin/main"])
        try:
            wrong = check_merge.merge_and_check(refs, copy, messages, given.full)
            if changed := git("status", "--porcelain", cwd=copy).stdout.strip():
                wrong.append("the checks changed files of the merge:\n" + changed[:800])
            if wrong:
                raise SystemExit("\n\n".join(wrong) + "\n\nSTOP: nothing was pushed.")
            landed = git("rev-parse", "HEAD", cwd=copy).stdout.strip()
            if old := check_merge.personal_addresses([landed]):
                raise SystemExit(f"STOP: {', '.join(old)} would carry an address that is not a no-reply one. Nothing was pushed.")
            sys.stdout.flush()
            if why := private_details(f"{heads['origin/main']}..{landed}"):     # the merge's message has a title that only GitHub had
                raise SystemExit(f"STOP: {why}. A title or a commit would put a private detail into main for good. Nothing was pushed.")
            git("fetch", "-q", "origin")
            if moved := [r for r, sha in heads.items() if git("rev-parse", r).stdout.strip() != sha]:
                raise SystemExit(f"STOP: {', '.join(moved)} moved while the checks ran. Nothing was pushed. Run it again")
            for number, below in built_on.items():      # after the push GitHub marks as merged only what goes into main
                if ((github(f"{base}/pulls/{number}", "-X", "PATCH", "-f", "base=main") or {}).get("base") or {}).get("ref") != "main":
                    raise SystemExit(f"STOP: GitHub does not set #{number}, which builds on {below}, onto main. Nothing was pushed. Set its base to main on its page, and run it again")
            options, env = owners_login()
            send(*options, "push", "-q", "origin", f"{landed}:refs/heads/main", env=env)
        finally:
            git("worktree", "remove", "--force", str(copy), ok=False)
            git("worktree", "prune", ok=False)
    print(f"main is {landed[:7]}, on the owner's word: {given.word}")
    left = numbers
    for _ in range(5):                                  # GitHub notices a moment later
        left = [n for n in left if not (github(f"{base}/pulls/{n}") or {}).get("merged")]
        if not left:
            break
        time.sleep(float(os.environ.get("SODUCK_LAND_WAIT", 3)))
    print("GitHub shows " + (f"{', '.join(f'#{n}' for n in left)} not merged yet: look again" if left else "every one as merged"))
    return 0


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    raise SystemExit(main(sys.argv[1:]))
