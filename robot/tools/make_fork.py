"""Make the fork of upstream's runtime on a branch of a local clone (BUILD_PLAN decision 7 and section 5).

    python robot/tools/make_fork.py --clone <a clone of apirrone/Open_Duck_Mini_Runtime> [--branch soduck]

The fork is upstream's commit c1876c5 with one file added, scripts/soduck_walk.py (robot/fork),
and no file of upstream's changed: the SO-Duck's changes live in this repository's robot/
package, which soduck_walk.py runs upstream's walking script through (soduck.walk). Without the
seller's changes (decision 7).

The tool only works in the clone it is given: it checks that the base commit is there and that
the clone has no changes of its own, makes the branch at the base, adds the file and commits.
It does not push and does not touch GitHub. Whether the branch is published as a GitHub fork, and
whether upstream is first asked for a licence, is the owner's decision 7. The commit uses the
clone's own git identity.
"""

import argparse
import shutil
import subprocess
import sys
from pathlib import Path

ROBOT = Path(__file__).resolve().parents[1]
LAUNCHER = ROBOT / "fork" / "soduck_walk.py"
BASE = "c1876c5"
MESSAGE = """Add the SO-Duck's walking script

scripts/soduck_walk.py runs this folder's v2_rl_walk_mujoco.py, unchanged, with the SO-Duck's
hardware layer and controller, from the SO-Duck repository's robot/ package. No file of this
runtime is changed.
"""


def git(clone, *args, check=True):
    done = subprocess.run(["git", "-C", str(clone), *args], capture_output=True, text=True)
    if check and done.returncode != 0:
        raise SystemExit(f"git {' '.join(args)}: {done.stderr.strip()}")
    return done


def make_fork(clone, branch="soduck", base=BASE):
    clone = Path(clone).resolve()
    if git(clone, "rev-parse", "--git-dir", check=False).returncode != 0:
        raise SystemExit(f"{clone} is not a git clone")
    if git(clone, "cat-file", "-e", f"{base}^{{commit}}", check=False).returncode != 0:
        raise SystemExit(f"{clone} does not have commit {base}: fetch upstream first")
    if git(clone, "status", "--porcelain").stdout.strip():
        raise SystemExit(f"{clone} has changes of its own; the fork is made only in a clean clone")
    if git(clone, "rev-parse", "--verify", "--quiet", f"refs/heads/{branch}", check=False).returncode == 0:
        raise SystemExit(f"branch {branch} exists already in {clone}; nothing changed")
    if git(clone, "var", "GIT_COMMITTER_IDENT", check=False).returncode != 0:
        raise SystemExit("git does not know who commits here: git config --global user.name and user.email first; nothing changed")
    git(clone, "switch", "--quiet", "-c", branch, base)
    target = clone / "scripts" / LAUNCHER.name
    if target.exists():
        raise SystemExit(f"{target} exists at {base}; nothing added")
    shutil.copyfile(LAUNCHER, target)
    git(clone, "add", "--", f"scripts/{LAUNCHER.name}")
    git(clone, "commit", "--quiet", "-m", MESSAGE)
    changed = git(clone, "diff", "--name-status", base, branch).stdout.split("\n")
    changed = [line for line in changed if line.strip()]
    if changed != [f"A\tscripts/{LAUNCHER.name}"]:
        raise SystemExit(f"unexpected difference from {base}: {changed}")
    return git(clone, "rev-parse", "--short", "HEAD").stdout.strip()


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--clone", required=True, help="a local clone of apirrone/Open_Duck_Mini_Runtime")
    p.add_argument("--branch", default="soduck")
    p.add_argument("--base", default=BASE, help=argparse.SUPPRESS)
    args = p.parse_args(argv)
    commit = make_fork(args.clone, args.branch, args.base)
    print(f"branch {args.branch} at {commit}: {args.base} with scripts/{LAUNCHER.name} added, nothing else changed")
    print("not pushed: publishing it is the owner's decision 7")
    return 0


if __name__ == "__main__":
    sys.exit(main())
