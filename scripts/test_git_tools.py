"""Tests of check_merge.py and push_branch.py on small throwaway repositories. Needs only git and Python.

    python scripts/test_git_tools.py

Each case is one that went wrong, or nearly did, on 2026-12-10; see HANDOFF.md, "Lessons from the work so far".
"""
from pathlib import Path
import os, shutil, subprocess, sys, tempfile

HERE = Path(__file__).resolve().parent
GOOD = "someone@users.noreply.github.com"
BAD = "someone@localhost"
CHECKS = ("restore_assets.py", "study_inventory.py", "verify_study.py", "verify_repository.py", "check_owner_tasks.py")
# Stand-ins: the inventory lists the files; verify_study holds it to them; check_owner_tasks fails on the word TASK.
INVENTORY = """from pathlib import Path
R = Path(__file__).resolve().parents[1]
text = "\\n".join(sorted(p.name + " " + str(p.stat().st_size) for p in R.glob("*.txt"))) + "\\n"
"""
STANDIN = {
    "restore_assets.py": "print('restored')\n",
    "study_inventory.py": INVENTORY + "(R / 'docs/SHA256SUMS.txt').write_text(text, newline='\\n')\n",
    "verify_study.py": INVENTORY + "raise SystemExit((R / 'docs/SHA256SUMS.txt').read_text() != text)\n",
    "verify_repository.py": "print('ok')\n",
    "check_owner_tasks.py": "print('no such check yet')\n",
}


def git(repo, *args, email=GOOD):
    run = subprocess.run(["git", "-C", str(repo), "-c", "user.name=someone", "-c", "user.email=" + email,
                          "-c", "core.autocrlf=false", *args], capture_output=True, text=True, encoding="utf-8")
    assert run.returncode == 0, (args, run.stdout, run.stderr)
    return run.stdout.strip()


def tool(name, repo, *args):
    run = subprocess.run([sys.executable, str(HERE / name), *args], cwd=repo, capture_output=True, text=True,
                         encoding="utf-8", env={**os.environ, "PYTHONIOENCODING": "utf-8"})
    return run.returncode, run.stdout + run.stderr


def commit(repo, files, message, email=GOOD):
    for name, text in files.items():
        (repo / name).parent.mkdir(parents=True, exist_ok=True)
        (repo / name).write_text(text, encoding="utf-8", newline="\n")
    subprocess.run([sys.executable, "scripts/study_inventory.py"], cwd=repo, check=True)
    git(repo, "add", "-A")
    git(repo, "commit", "-q", "-m", message, email=email)


class Case:
    """A bare 'GitHub' and a clone of it, with main pushed."""
    def __enter__(self):
        self.dir = Path(tempfile.mkdtemp(prefix="git_tools_"))
        self.hub, self.repo = self.dir / "hub.git", self.dir / "clone"
        subprocess.run(["git", "init", "-q", "--bare", "-b", "main", str(self.hub)], check=True)
        subprocess.run(["git", "init", "-q", "-b", "main", str(self.repo)], check=True)
        git(self.repo, "remote", "add", "origin", str(self.hub))
        files = {"scripts/" + n: t for n, t in STANDIN.items()}
        commit(self.repo, {**files, "docs/x": "", "a.txt": "one\n", "b.txt": "one\n"}, "start")
        git(self.repo, "push", "-q", "origin", "main")
        return self

    def branch(self, name, files, email=GOOD, start="origin/main"):
        git(self.repo, "fetch", "-q", "origin")
        git(self.repo, "checkout", "-q", "-b", name, start)
        commit(self.repo, files, name, email)
        git(self.repo, "push", "-q", "origin", name)

    def main(self, files):
        git(self.repo, "checkout", "-q", "main")
        commit(self.repo, files, "main moves on")
        git(self.repo, "push", "-q", "origin", "main")

    def hook(self, code):
        text = f"import sys\nprint('checked ' + sys.argv[2])\nsys.exit({code})\n"
        (self.repo / ".git/hooks/privacy_check.py").write_text(text, encoding="utf-8")

    def __exit__(self, *_):
        def again(function, path, _info):            # git's object files are read-only on Windows
            os.chmod(path, 0o700)
            function(path)
        shutil.rmtree(self.dir, onerror=again)


# ------------------------------------------------------------------ check_merge.py
def test_a_good_branch_passes_and_the_clone_is_untouched():
    with Case() as c:
        c.branch("good", {"c.txt": "new\n"})
        before = git(c.repo, "status", "--porcelain"), git(c.repo, "rev-parse", "HEAD"), git(c.repo, "for-each-ref")
        code, out = tool("check_merge.py", c.repo, "origin/good")
        assert code == 0 and "READY" in out, out
        assert before == (git(c.repo, "status", "--porcelain"), git(c.repo, "rev-parse", "HEAD"), git(c.repo, "for-each-ref"))
        assert len(git(c.repo, "worktree", "list").splitlines()) == 1


def test_a_green_branch_that_fails_a_check_main_has_gained():
    with Case() as c:
        c.branch("green", {"a.txt": "one\nTASK\n"})
        strict = "from pathlib import Path\nbad = 'TASK' in Path('a.txt').read_text()\nprint('a task' if bad else 'fine')\nraise SystemExit(bad)\n"
        c.main({"scripts/check_owner_tasks.py": strict})
        code, out = tool("check_merge.py", c.repo, "origin/green")
        assert code == 1 and "check_owner_tasks.py FAILED" in out and "a task" in out, out


def test_a_conflict_is_named():
    with Case() as c:
        c.branch("clash", {"a.txt": "two\n"})
        c.main({"a.txt": "three\n"})
        code, out = tool("check_merge.py", c.repo, "origin/clash")
        assert code == 1 and "a.txt" in out and "CONFLICT" in out, out
        assert len(git(c.repo, "worktree", "list").splitlines()) == 1


def test_a_conflict_in_the_generated_inventory_alone_is_regenerated():
    with Case() as c:
        c.branch("left", {"a.txt": "longer text\n"})
        c.main({"a2.txt": "more\n", "a1.txt": "more\n"})
        code, out = tool("check_merge.py", c.repo, "origin/left")
        assert code == 0 and "inventory conflicts" in out, out


def test_two_branches_that_each_pass_but_clash_together():
    with Case() as c:
        c.branch("first", {"a.txt": "two\n"})
        c.branch("second", {"a.txt": "three\n"})
        assert tool("check_merge.py", c.repo, "origin/first")[0] == 0
        assert tool("check_merge.py", c.repo, "origin/second")[0] == 0
        code, out = tool("check_merge.py", c.repo, "origin/first", "origin/second")
        assert code == 1 and "origin/second" in out and "a.txt" in out, out


def test_a_commit_with_a_personal_address_is_named_without_the_address():
    with Case() as c:
        c.branch("mine", {"c.txt": "new\n"}, email=BAD)
        code, out = tool("check_merge.py", c.repo, "origin/mine")
        assert code == 1 and "no-reply" in out and git(c.repo, "rev-parse", "--short", "origin/mine") in out, out
        assert BAD not in out


# ------------------------------------------------------------------ push_branch.py
def pushed(c, name):
    run = subprocess.run(["git", "-C", str(c.hub), "rev-parse", "-q", "--verify", "refs/heads/" + name], capture_output=True, text=True)
    return run.stdout.strip() == git(c.repo, "rev-parse", "HEAD")


def new_work(c, name="work"):
    git(c.repo, "checkout", "-q", "-b", name, "origin/main")
    commit(c.repo, {"w.txt": "w\n"}, "work")


def test_a_checked_branch_is_pushed():
    with Case() as c:
        new_work(c)
        c.hook(0)
        code, out = tool("push_branch.py", c.repo)
        assert code == 0 and pushed(c, "work"), out


def test_a_blocked_check_stops_the_push():
    with Case() as c:
        new_work(c)
        c.hook(1)
        code, out = tool("push_branch.py", c.repo)
        assert code == 1 and not pushed(c, "work"), out


def test_a_clone_without_the_check_does_not_push():
    with Case() as c:
        new_work(c)
        code, out = tool("push_branch.py", c.repo)
        assert code == 1 and "this clone has no privacy_check.py" in out and not pushed(c, "work"), out


def test_another_sessions_commits_are_not_passed_over():
    with Case() as c:
        c.branch("shared", {"c.txt": "mine\n"})
        git(c.repo, "commit", "-q", "--allow-empty", "-m", "theirs")
        git(c.repo, "push", "-q", "origin", "shared")
        git(c.repo, "update-ref", "refs/remotes/origin/shared", "HEAD~1")       # this clone has not fetched it
        git(c.repo, "reset", "-q", "--hard", "HEAD~1")
        commit(c.repo, {"c.txt": "mine again\n"}, "mine")
        c.hook(0)
        code, out = tool("push_branch.py", c.repo)
        assert code == 1 and "another session" in out and not pushed(c, "shared"), out


def test_a_commit_made_while_the_check_runs_is_not_pushed():
    with Case() as c:
        new_work(c)
        checked = git(c.repo, "rev-parse", "HEAD")
        (c.repo / ".git/hooks/privacy_check.py").write_text(       # another session commits while the check runs
            "import subprocess\nsubprocess.run(['git', '-c', 'user.name=x', '-c', 'user.email=x@users.noreply.github.com',"
            " 'commit', '-q', '--allow-empty', '-m', 'unchecked'], check=True)\n", encoding="utf-8")
        code, out = tool("push_branch.py", c.repo)
        hub = subprocess.run(["git", "-C", str(c.hub), "rev-parse", "refs/heads/work"], capture_output=True, text=True)
        assert code == 0 and hub.stdout.strip() == checked != git(c.repo, "rev-parse", "HEAD"), out


def test_main_is_never_pushed():
    with Case() as c:
        commit(c.repo, {"w.txt": "w\n"}, "straight to main")
        c.hook(0)
        code, out = tool("push_branch.py", c.repo)
        assert code == 1 and "main" in out and not pushed(c, "main"), out


if __name__ == "__main__":
    tests = [(n, f) for n, f in list(globals().items()) if n.startswith("test_")]
    failed = 0
    for name, f in tests:
        try:
            f()
            print("ok    ", name)
        except Exception as e:                        # the tool missing, an assertion, git itself: all are failures
            failed += 1
            print("FAILED", name, "\n   ", str(e)[:1500].replace("\n", "\n    "))
    print(f"{len(tests) - failed} of {len(tests)} passed")
    raise SystemExit(failed > 0)
