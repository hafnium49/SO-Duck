"""Tests of check_merge.py, push_branch.py, land.py and the hook on small throwaway repositories. Needs only git and Python.

    python scripts/test_git_tools.py

Each case is one that went wrong, or nearly did, on 2026-12-10 or from 2026-12-22 to 24; see HANDOFF.md, "Lessons from the work so far".
"""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import json, os, shutil, subprocess, sys, tempfile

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
    "run_checks.py": (HERE / "run_checks.py").read_text(encoding="utf-8"),
}


GH = """import json, pathlib, sys
file = pathlib.Path("HERE/answers.json")
answers = json.loads(file.read_text()) if file.exists() else {}
if sys.argv[1] != "api" or sys.argv[-1] not in answers:
    sys.exit(1)
if "base=main" in sys.argv:
    if answers.get("no change"):
        sys.exit(1)
    answers[sys.argv[-1]]["base"]["ref"] = "main"
    file.write_text(json.dumps(answers))
print(json.dumps(answers[sys.argv[-1]]))
"""


def git(repo, *args, email=GOOD):
    run = subprocess.run(["git", "-C", str(repo), "-c", "user.name=someone", "-c", "user.email=" + email,
                          "-c", "core.autocrlf=false", *args], capture_output=True, text=True, encoding="utf-8")
    assert run.returncode == 0, (args, run.stdout, run.stderr)
    return run.stdout.strip()


def tool(name, repo, *args, **env):
    run = subprocess.run([sys.executable, str(HERE / name), *args], cwd=repo, capture_output=True, text=True, encoding="utf-8",
                         env={**os.environ, "PYTHONIOENCODING": "utf-8", "SODUCK_LAND_WAIT": "0", **env,
                              "PATH": f"{repo.parent / 'bin'}{os.pathsep}{os.environ['PATH']}"})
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
        # The name is GitHub's, the place is the folder; the stand-in `gh` answers from answers.json, or not at all.
        git(self.repo, "config", "url." + str(self.hub) + ".insteadOf", "https://github.com/someone/duck")
        git(self.repo, "remote", "set-url", "origin", "https://github.com/someone/duck")
        (self.dir / "bin").mkdir()
        (self.dir / "bin/gh").write_text(f"#!{sys.executable}\n" + GH.replace("HERE", str(self.dir)), encoding="utf-8")
        (self.dir / "bin/gh").chmod(0o755)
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

    def github(self, name, comments=(), reviews=(), read="head", title="A title", status="completed", **more):
        """GitHub's answers about pull request 7, of this branch: its inline comments, and the commit the last review read."""
        head = git(self.repo, "rev-parse", "origin/" + name)
        read = {"head": head}.get(read, read)
        pr = {"number": 7, "state": "open", "draft": False, "title": title, "head": {"ref": name, "sha": head}, "base": {"ref": "main"}, **more}
        base, summary = "repos/someone/duck", f'<!-- x {{"code_review":{{"commit_sha":"{read}","has_any_findings":false,"status":"{status}"}}}} -->'
        (self.dir / "answers.json").write_text(json.dumps({
            f"{base}/pulls?state=open&head=someone:{name}": [pr], f"{base}/pulls/7": pr,
            f"{base}/pulls/7/comments?per_page=100": list(comments), f"{base}/pulls/7/reviews?per_page=100": list(reviews),
            f"{base}/issues/7/comments?per_page=100": [{"updated_at": "2026-12-24T00:00:00Z", "body": summary}] if read else []}), encoding="utf-8")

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


def test_a_line_that_the_workflows_python_cannot_read_does_not_land():
    """Two such lines did, on 2026-12-28: the checks of a merge ran with this computer's newer Python alone."""
    flow = "jobs:\n  one:\n    steps:\n      - uses: actions/setup-python@v5\n        with:\n          python-version: '%s'\n      - run: true\n"
    with Case() as c:
        c.main({".github/workflows/one.yml": flow % "%d.%d" % sys.version_info[:2]})
        c.branch("old", {"tool.py": "x = = 1\n"})
        code, out = tool("check_merge.py", c.repo, "origin/old")
        assert code == 1 and "run_checks.py --read FAILED" in out and "tool.py:1" in out, out
        c.main({".github/workflows/one.yml": flow % "3.99"})
        c.branch("unknown", {"b.txt": "two\n"})
        code, out = tool("check_merge.py", c.repo, "origin/unknown")
        assert code == 0 and "not run: no python3.99 here" in out, out          # it cannot be told here, and that is said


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


def test_a_git_that_remembers_how_a_conflict_was_solved_does_not_stop_the_second_try():
    with Case() as c:
        git(c.repo, "config", "rerere.enabled", "true")
        git(c.repo, "config", "rerere.autoupdate", "true")
        c.branch("left", {"a.txt": "longer text\n"})
        c.main({"a2.txt": "more\n", "a1.txt": "more\n"})
        for _ in range(2):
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


def test_a_review_of_an_older_commit_is_told_with_what_changed_since():
    with Case() as c:
        c.branch("late", {"c.txt": "new\n"})
        first = git(c.repo, "rev-parse", "HEAD")
        commit(c.repo, {"d.txt": "after the review\n"}, "more")
        git(c.repo, "push", "-q", "origin", "late")
        c.github("late", read=first)
        code, out = tool("check_merge.py", c.repo, "origin/late")
        assert code == 0 and f"read {first[:7]}, not" in out and "d.txt" in out and "c.txt" not in out.split("Changed since")[1], out
        c.github("late")
        assert "read this commit" in tool("check_merge.py", c.repo, "origin/late")[1]
        c.github("late", read=None)
        assert "no review is recorded" in tool("check_merge.py", c.repo, "origin/late")[1]


def test_a_draft_a_running_review_and_a_comment_without_an_answer_are_not_ready():
    with Case() as c:
        c.branch("open", {"c.txt": "new\n"})
        c.github("open", draft=True)
        code, out = tool("check_merge.py", c.repo, "origin/open")
        assert code == 1 and "#7 is a draft" in out, out
        c.github("open", status="running")                                          # it was taken for a review that had read the commit
        code, out = tool("check_merge.py", c.repo, "origin/open")
        assert code == 1 and "is still running" in out and "read this commit" not in out, out
        asked = {"id": 1, "path": "c.txt"}
        c.github("open", [asked])
        code, out = tool("check_merge.py", c.repo, "origin/open")
        assert code == 1 and "1 review comment(s) without an answer: c.txt" in out, out
        c.github("open", [asked, {"id": 2, "path": "c.txt", "in_reply_to_id": 1}])
        assert tool("check_merge.py", c.repo, "origin/open")[0] == 0


def test_without_github_the_reviews_are_said_not_to_be_looked_at():
    with Case() as c:
        c.branch("good", {"c.txt": "new\n"})
        code, out = tool("check_merge.py", c.repo, "origin/good")
        assert code == 0 and "did not answer" in out, out


# ------------------------------------------------------------------ land.py
def on_main(c):
    return subprocess.run(["git", "-C", str(c.hub), "log", "-1", "--format=%an|%ae|%ce|%P|%s", "main"], capture_output=True, text=True).stdout.strip()


def test_a_pull_request_lands_as_a_merge_by_the_no_reply_identity():
    with Case() as c:
        c.branch("good", {"c.txt": "new\n"})
        c.github("good")
        main, head = git(c.repo, "rev-parse", "origin/main"), git(c.repo, "rev-parse", "origin/good")
        code, out = tool("land.py", c.repo, "7", "--word", "Merge 7")
        good = "someone@users.noreply.github.com"
        assert code == 0 and on_main(c) == f"someone|{good}|{good}|{main} {head}|Merge pull request #7 from someone/good", (out, on_main(c))
        assert "not merged yet" in out                    # the stand-in still says open
        assert len(git(c.repo, "worktree", "list").splitlines()) == 1


def stacked(c, **more):
    """#7 into main, and #8 built on it."""
    c.branch("lower", {"c.txt": "new\n"})
    c.branch("upper", {"d.txt": "new\n"}, start="origin/lower")
    c.github("lower")
    answers = json.loads((c.dir / "answers.json").read_text(encoding="utf-8"))
    c.github("upper", number=8, base={"ref": "lower"})
    upper = json.loads((c.dir / "answers.json").read_text(encoding="utf-8").replace("/pulls/7", "/pulls/8").replace("/issues/7", "/issues/8"))
    (c.dir / "answers.json").write_text(json.dumps(answers | upper | more), encoding="utf-8")


def test_pull_requests_that_build_on_each_other_land_in_one_go():
    """Nine of twelve were refused, for their base was the one before and not main."""
    with Case() as c:
        stacked(c)
        code, out = tool("land.py", c.repo, "7", "8", "--word", "Merge 7 and 8")
        assert code == 0 and on_main(c).endswith("|Merge pull request #8 from someone/upper"), out
        assert json.loads((c.dir / "answers.json").read_text(encoding="utf-8"))["repos/someone/duck/pulls/8"]["base"]["ref"] == "main"


def test_one_that_builds_on_another_does_not_land_before_it_or_where_github_keeps_its_base():
    with Case() as c:
        stacked(c, **{"no change": True})
        before = on_main(c)
        for numbers, words in ((["8"], "named before it"), (["8", "7"], "named before it"), (["7", "8"], "does not set #8")):
            code, out = tool("land.py", c.repo, *numbers, "--word", "Merge 7 and 8")
            assert code == 1 and words in out and on_main(c) == before, out


def test_a_regenerated_inventory_is_part_of_the_merge_that_lands():
    with Case() as c:
        c.branch("left", {"a.txt": "longer text\n"})
        c.main({"a2.txt": "more\n", "a1.txt": "more\n"})
        c.github("left")
        code, out = tool("land.py", c.repo, "7", "--word", "Merge 7")
        sums = subprocess.run(["git", "-C", str(c.hub), "show", "main:docs/SHA256SUMS.txt"], capture_output=True, text=True).stdout
        assert code == 0 and "a.txt 12" in sums and "a1.txt 5" in sums and "<<<" not in sums, (out, sums)


def test_the_numbers_that_a_question_and_its_answer_name():
    """A question that said "117 to 125" named seven of them to no program, and "all but 103" would have landed 103."""
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from land import told
    asked = 'May I merge 113, 114, 115, 117 to 125, and your progress report, 103? Reply "merge all", or "merge all but 103".'
    assert told([113, 117, 118, 124, 125, 103], "Merge all", asked) is None and told([113, 125], "Merge all but 103", asked) is None
    assert "leaves out #103" in told([113, 103], "Merge all but 103", asked) and "leaves out #118" in told([118], "Merge all except 117-119", asked)
    assert "names #116" in told([113, 116], "Merge all", asked) and "names #126" in told([126], "Merge all", asked) and "names #17" in told([17], "Merge all", asked)
    assert "names #17" in told([17], "Merge 7", "Should I merge the work of 2026-12-28?")


def test_nothing_lands_without_the_owners_word_or_with_a_fault():
    with Case() as c:
        c.branch("good", {"c.txt": "new\n"})
        before = on_main(c)
        asks = {"user": {"login": "r"}, "state": "CHANGES_REQUESTED", "body": "x", "submitted_at": "2026-12-24T00:00:00Z", "commit_id": "0" * 40}
        for word, said in (("", "is not the owner's word"), ("Should we merge 7?", "is not the owner's word"), ("7をマージする？", "is not the owner's word"),
                           ("Do NOT merge 7 yet", "holds something back"), ("save", "speaks of merging"), ("finish 7", "speaks of merging"), ("pr", "speaks of merging"),
                           ("Test and merge PR 17", "names #7"), ("Yes", "speaks of merging"), ("Merge it", "names #7")):
            c.github("good")
            code, out = tool("land.py", c.repo, "7", "--word", word)
            assert code != 0 and said in out and on_main(c) == before, (word, out)
        for more, args, said in (({}, ["7"], "--word"), ({}, ["7", "--word", "Merge 7", "--dry-run"], "unrecognized"), ({}, ["7", "--word", "Merge 7", "--ful"], "unrecognized"),
                                 ({"reviews": [asks]}, ["7", "--word", "Merge 7"], "changes are requested by r"),
                                 ({"state": "closed"}, ["7", "--word", "Merge 7"], "only an open one"), ({"draft": True}, ["7", "--word", "Merge 7"], "draft"),
                                 ({"base": {"ref": "other"}}, ["7", "--word", "Merge 7"], "only an open one"),
                                 ({"head": {"ref": "good", "sha": "0" * 40}}, ["7", "--word", "Merge 7"], "is not the head"),
                                 ({"comments": [{"id": 1, "path": "c.txt"}]}, ["7", "--word", "Merge 7"], "without an answer")):
            c.github("good", **more)
            code, out = tool("land.py", c.repo, *args)
            assert code != 0 and said in out and on_main(c) == before, (more, args, out)


def test_a_short_yes_lands_with_the_question_it_answers():
    with Case() as c:
        c.branch("good", {"c.txt": "new\n"})
        c.github("good")
        code, out = tool("land.py", c.repo, "7", "--word", "Yes", "--asked", "Should I merge PR 7?")
        assert code == 0 and "Merge pull request #7" in on_main(c), out


def test_nothing_lands_while_github_does_not_say_what_the_reviews_ask():
    with Case() as c:
        c.branch("good", {"c.txt": "new\n"})
        before = on_main(c)
        for gone in ("pulls/7/comments?per_page=100", "pulls/7/reviews?per_page=100", "pulls?state=open&head=someone:good"):
            c.github("good")
            answers = json.loads((c.dir / "answers.json").read_text())
            del answers["repos/someone/duck/" + gone]
            (c.dir / "answers.json").write_text(json.dumps(answers), encoding="utf-8")
            code, out = tool("land.py", c.repo, "7", "--word", "Merge 7")
            assert code != 0 and "did not answer" in out and on_main(c) == before, (gone, out)


def test_this_computers_own_address_does_not_reach_the_merge():
    with Case() as c:
        c.branch("good", {"c.txt": "new\n"})
        c.github("good")
        git(c.repo, "config", "committer.email", BAD)
        code, out = tool("land.py", c.repo, "7", "--word", "Merge 7", GIT_AUTHOR_EMAIL=BAD, GIT_COMMITTER_EMAIL=BAD)
        assert code == 0 and on_main(c).startswith(f"someone|{GOOD}|{GOOD}|"), (out, on_main(c))


def test_a_private_detail_in_a_title_does_not_reach_main():
    with Case() as c:
        c.branch("good", {"c.txt": "new\n"})
        before = on_main(c)
        c.github("good", title="Fix for me@" + "posteo.de")      # the title is on GitHub only, so no push has looked at it
        code, out = tool("land.py", c.repo, "7", "--word", "Merge 7")
        assert code != 0 and "privacy_scan.py did not pass" in out and "posteo" not in out and on_main(c) == before, out
        c.github("good")
        c.hook(1)                                                   # the owner's own terms
        code, out = tool("land.py", c.repo, "7", "--word", "Merge 7")
        assert code != 0 and "privacy_check.py did not pass" in out and on_main(c) == before, out


def test_a_failed_check_lands_nothing():
    with Case() as c:
        c.branch("green", {"a.txt": "one\nTASK\n"})
        c.main({"scripts/check_owner_tasks.py": "raise SystemExit('a task')\n"})
        c.github("green")
        before = on_main(c)
        code, out = tool("land.py", c.repo, "7", "--word", "Merge 7")
        assert code != 0 and "check_owner_tasks.py FAILED" in out and on_main(c) == before, out


def test_main_that_moves_while_the_checks_run_is_not_passed_over():
    with Case() as c:
        c.branch("good", {"c.txt": "new\n"})
        move = ("import subprocess\nG = ['git', '-C', " + repr(str(c.hub)) + "]\nold = subprocess.check_output([*G, 'rev-parse', 'main'], text=True).strip()\n"
                "new = subprocess.check_output([*G, '-c', 'user.name=x', '-c', 'user.email=x@users.noreply.github.com', 'commit-tree', old + '^{tree}',"
                " '-p', old, '-m', 'theirs'], text=True).strip()\nsubprocess.check_call([*G, 'update-ref', 'refs/heads/main', new])\n")
        c.main({"scripts/check_owner_tasks.py": move})
        c.github("good")
        code, out = tool("land.py", c.repo, "7", "--word", "Merge 7")
        assert code != 0 and "origin/main moved" in out and on_main(c).endswith("theirs"), out


# ------------------------------------------------------------------ push_branch.py
def pushed(c, name):
    run = subprocess.run(["git", "-C", str(c.hub), "rev-parse", "-q", "--verify", "refs/heads/" + name], capture_output=True, text=True)
    return run.stdout.strip() == git(c.repo, "rev-parse", "HEAD")


def new_work(c, name="work"):
    git(c.repo, "checkout", "-q", "-b", name, "origin/main")
    commit(c.repo, {"w.txt": "w\n"}, "work")


def test_a_push_that_is_asked_for_help_pushes_nothing():
    with Case() as c:
        new_work(c)
        code, out = tool("push_branch.py", c.repo, "--help")
        assert code and "takes no arguments" in out and not pushed(c, "work"), out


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


def test_a_clone_without_the_private_list_pushes_on_the_general_patterns_and_says_so():
    with Case() as c:
        new_work(c)
        code, out = tool("push_branch.py", c.repo)
        assert code == 0 and "lacks the owner's private term list" in out and pushed(c, "work"), out


def test_a_private_detail_is_not_pushed_even_when_a_later_commit_takes_it_out():
    for private, kind in (("mail " + "me@" + "somewhere.jp", "e-mail"), ("ssh 192.168." + "1.20", "network address"), ("ping duck" + ".local", "computer's name"),
                          ("cd /home" + "/taro/duck", "home folder"), ("b8:27:eb:" + "01:02:03", "hardware"), ("gh" + "p_" + "a1B2" * 9, "token"),
                          ("password=" + "'hunter22'", "password"), ("call 090-" + "1234-5678", "phone"), ("It is at 192.168." + "1.20.", "network address"),
                          ('{"pass' + 'word": "hunter2222"}', "password"), ("WIFI_PASS" + 'WORD="hunter22"', "password"), ("psk" + "=hunter2222", "password"),
                          ("mail me@" + "posteo.de", "e-mail"), ("ok\rmail me@" + "posteo.de", "e-mail"), ("ok\x0cat 10.0." + "0.7", "network address")):
        for hook in (None, 0):
            with Case() as c:
                new_work(c)
                commit(c.repo, {"w.txt": f"w\n{private}\n"}, "a detail")
                commit(c.repo, {"w.txt": "w\n"}, "taken out again")
                if hook is not None:
                    c.hook(hook)
                code, out = tool("push_branch.py", c.repo)
                assert code == 1 and kind in out and "w.txt:2" in out and not pushed(c, "work"), (private, out)
                assert private not in out, "the scan must not print what it found"


def test_a_personal_address_of_a_commit_is_not_pushed():
    with Case() as c:
        git(c.repo, "checkout", "-q", "-b", "work", "origin/main")
        commit(c.repo, {"w.txt": "w\n"}, "work", email="me@" + "somewhere.jp")
        code, out = tool("push_branch.py", c.repo)
        assert code == 1 and "its author" in out and not pushed(c, "work"), out


def test_a_private_detail_in_a_file_name_or_a_message_is_not_pushed():
    for files, message in (({"me@" + "somewhere.jp.txt": ""}, "an empty file"), ({"w.txt": "w\n"}, "for me@" + "posteo.de")):
        with Case() as c:
            git(c.repo, "checkout", "-q", "-b", "work", "origin/main")
            commit(c.repo, files, message)
            code, out = tool("push_branch.py", c.repo)
            assert code == 1 and "e-mail" in out and "@" not in out and not pushed(c, "work"), out


def test_the_owners_walking_policy_is_not_pushed_under_any_name():
    """A browser's "(1)" was in no list of what git leaves out, and a renamed policy was only "not read". A reader found it."""
    import hashlib
    policy, contract = b"\0the policy\n", b'{"joints": []}\n'
    named = json.dumps({"policy_sha256": hashlib.sha256(policy).hexdigest(), "contract_sha256": hashlib.sha256(contract).hexdigest()})
    for name, data in (("walk.contract (1).json", b"{}"), ("a/policy.contract.json.part", b"{}"), ("policy.cleared.json", b"{}"), ("w.ONNX", b"x"), ("w.onnx (2)", b"x"),
                       ("walk.bin", policy), ("notes.json", contract)):
        with Case() as c:
            new_work(c)
            commit(c.repo, {"robot/soduck/data/cleared/x.json": named}, "what the program knows of it")
            (c.repo / name).parent.mkdir(exist_ok=True)
            (c.repo / name).write_bytes(data)
            git(c.repo, "add", name)
            git(c.repo, "-c", "user.name=x", "-c", "user.email=x@users.noreply.github.com", "commit", "-q", "-m", "a slip")
            code, out = tool("push_branch.py", c.repo)
            assert code == 1 and "walking policy or its contract" in out and not pushed(c, "work"), (name, out)


def test_a_private_name_is_not_shown_beside_what_else_is_wrong_with_its_file():
    """A contract named after a computer was refused, and the refusal showed that name. The review on GitHub found it."""
    import hashlib
    contract, name = b'{"joints": []}\n', "backup.duck-owner" + ".local"
    named = json.dumps({"contract_sha256": hashlib.sha256(contract).hexdigest()})
    for path, data in ((name + ".txt", contract), (name + ".bin", b"\0\1\2")):
        with Case() as c:
            new_work(c)
            commit(c.repo, {"robot/soduck/data/cleared/x.json": named}, "what the program knows of it")
            (c.repo / path).write_bytes(data)
            git(c.repo, "add", path)
            git(c.repo, "-c", "user.name=x", "-c", "user.email=x@users.noreply.github.com", "commit", "-q", "-m", "a slip")
            code, out = tool("push_branch.py", c.repo)
            assert code == 1 and "duck-owner" not in out and ("by its checksum" if path.endswith("txt") else "not read") in out, (path, out)


def test_a_file_that_cannot_be_read_is_named():
    with Case() as c:
        new_work(c)
        (c.repo / "x.bin").write_bytes(b"\0\1\2")
        git(c.repo, "add", "x.bin")
        git(c.repo, "commit", "-q", "-m", "binary")
        code, out = tool("push_branch.py", c.repo)
        assert code == 0 and "not read" in out and "x.bin" in out, out


def test_what_is_not_private_is_pushed():
    with Case() as c:
        new_work(c)
        commit(c.repo, {"w.txt": "x@users.noreply.github.com a@example.invalid /etc/rc.local /home/pi/x R@b.zj(a) 0.02-0.05 127.0.0.1\npassword = \"$pass\"\n"}, "fine")
        code, out = tool("push_branch.py", c.repo)
        assert code == 0 and pushed(c, "work"), out


def test_a_fix_is_not_pushed_to_a_branch_that_has_landed():
    with Case() as c:
        c.branch("done", {"c.txt": "new\n"})
        git(c.repo, "checkout", "-q", "main")
        git(c.repo, "merge", "-q", "--no-ff", "-m", "land", "done")
        git(c.repo, "push", "-q", "origin", "main")
        git(c.repo, "checkout", "-q", "done")
        commit(c.repo, {"c.txt": "the fix\n"}, "fix")
        code, out = tool("push_branch.py", c.repo)
        assert code == 1 and "has landed" in out and not pushed(c, "done"), out
        git(c.repo, "merge", "-q", "--no-edit", "origin/main")
        assert tool("push_branch.py", c.repo)[0] == 0                # brought up to main, it is a new piece of work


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


# ------------------------------------------------------------------ the hook of a Claude Code session, and state.py
def asked(c, command, cwd=None):
    """What .claude/hooks/guard.py says to a command: its reason for a refusal, or ""."""
    call = json.dumps({"tool_input": {"command": command}, "cwd": str(cwd or c.repo)})
    run = subprocess.run([sys.executable, str(HERE.parent / ".claude/hooks/guard.py")], input=call, capture_output=True, text=True,
                         env={**os.environ, "CLAUDE_PROJECT_DIR": str(c.repo)})
    assert run.returncode == 0 and not run.stderr, run.stderr
    answer = json.loads(run.stdout)["hookSpecificOutput"] if run.stdout else {}
    assert answer.get("permissionDecision", "deny") == "deny"
    return answer.get("permissionDecisionReason", "")


def test_the_hook_refuses_the_four_and_names_the_way():
    with Case() as c:
        other = c.dir / "other"
        subprocess.run(["git", "init", "-q", str(other)], check=True)
        git(c.repo, "config", "user.email", GOOD)
        for command, way in (("git push", "push_branch.py"), ("git add a && git -c core.x=1 push -u origin work", "push_branch.py"),
                             (f"cd {c.repo} && git push origin main 2>&1 | tail", "land.py"), ("git push --force-with-lease", "push_branch.py"),
                             (f"git -C {other} fetch && git push origin work", "push_branch.py"), (f"git push; cd {other}", "push_branch.py"),
                             ("# don't\ngit push\n# isn't", "push_branch.py"), ("bash -c 'git push'", "push_branch.py"), ('echo "テスト" && git push', "push_branch.py"),
                             ("cat > n <<'EOF'\nhi\nEOF\ngit push", "push_branch.py"), ("X=$(git push 2>&1)", "push_branch.py"),
                             ("gh pr merge 7 --merge", "land.py"), ("gh pr -R o/r merge 7", "land.py"), ("gh api -X PUT \\\n repos/o/r/pulls/$N/merge", "land.py"),
                             ("gh api repos/o/r/merges -f base=main -f head=x", "land.py"), ("git commit --no-verify -m x", "no-verify"), ("git commit -anm x", "no-verify"),
                             ("git -c user.email=" + BAD + " commit -m x", "git config user.email"), (f"git commit --author='T <{BAD}>' -m x", "git config user.email"),
                             (f"git config user.email {BAD} && git commit -m x", "git config user.email")):
            assert way in asked(c, command), command
        git(c.repo, "config", "user.email", BAD)
        for command in ("git commit -m 'work'", "git merge origin/main", "git pull", "git rebase main"):
            said = asked(c, command)
            assert "git config user.email someone@users.noreply.github.com" in said and BAD not in said, command


def test_the_hook_leaves_everything_else_alone():
    with Case() as c:
        git(c.repo, "config", "user.email", GOOD)
        for command in ("git status", "git commit -m 'explain git push and gh pr merge'", "python scripts/push_branch.py", "git push --dry-run", "git push --help",
                        "git push origin --delete old", "grep -rn 'git push' .", "git merge origin/main", "git log --grep push", "git log --no-merges | head",
                        "git commit -m 'a -n b'", "cat > note.md <<'EOF'\ngit push\nEOF", "gh api repos/o/r/pulls/7/merge",
                        "gh api repos/o/r/pulls -f title='merge it' -f body='x/merges y'", 'python scripts/land.py 7 --word "Merge 7"'):
            assert asked(c, command) == "", command
        git(c.repo, "config", "user.email", BAD)
        for command in (f"git -c user.email={GOOD} commit -m x", f"git config user.email {GOOD} && git commit -m x", "git merge --abort", "git merge-base a b",
                        "git merge-tree a b", "git commit-graph write"):
            assert asked(c, command) == "", command
        other = c.dir / "other"
        subprocess.run(["git", "init", "-q", str(other)], check=True)
        assert asked(c, "git push", cwd=other) == "" and asked(c, f"cd {other} && git push") == "" and asked(c, f"git -C {other} commit -m x") == ""


def test_a_checkout_without_the_hook_is_not_locked():
    hooks = json.loads((HERE.parent / ".claude/settings.json").read_text(encoding="utf-8"))["hooks"]
    with Case() as c:
        for event in ("SessionStart", "PreToolUse"):
            command = hooks[event][0]["hooks"][0]["command"]
            run = subprocess.run(["bash", "-c", command], input="{}", capture_output=True, text=True, env={**os.environ, "CLAUDE_PROJECT_DIR": str(c.repo)})
            assert run.returncode == 0 and not run.stdout, (event, command, run.stderr)


def test_the_session_starts_with_what_landed_since_the_handoff():
    with Case() as c:
        old = git(c.repo, "rev-parse", "--short", "HEAD")
        for name in ("state.py", "check_merge.py"):
            shutil.copy(HERE / name, c.repo / "scripts" / name)
        c.main({"HANDOFF.md": f"Snapshot of `main` at `{old}` on a day. #3–5 are merged."})
        for number in (4, 7):
            c.branch(f"b{number}", {f"{number}.txt": "x\n"})
            git(c.repo, "checkout", "-q", "main")
            git(c.repo, "merge", "-q", "--no-ff", "-m", f"Merge pull request #{number} from someone/b{number}", f"b{number}")
            git(c.repo, "push", "-q", "origin", "main")
        c.github("b7", draft=True)
        file = c.dir / "answers.json"
        answers = json.loads(file.read_text())
        answers["repos/someone/duck/pulls?state=open&per_page=50"] = [answers["repos/someone/duck/pulls/7"]]
        file.write_text(json.dumps(answers), encoding="utf-8")
        git(c.repo, "config", "user.email", BAD)

        def state(*args):
            run = subprocess.run([sys.executable, "scripts/state.py", *args], cwd=c.repo, capture_output=True, text=True,
                                 env={**os.environ, "PATH": f"{c.dir / 'bin'}{os.pathsep}{os.environ['PATH']}"})
            return run.returncode, run.stdout + run.stderr
        code, out = state()
        assert code == 0 and "not in the handoff: #7." in out and "(draft)" in out and BAD not in out, out
        assert "git config user.email someone@users.noreply.github.com" in out, out
        assert state("--check")[0] == 1
        c.main({"docs/PULL_REQUESTS.md": "| #7 | It |"})
        code, out = state("--check")
        assert code == 0 and "not in the handoff" not in out, out


if __name__ == "__main__":
    tests = [(n, f) for n, f in list(globals().items()) if n.startswith("test_")]
    failed = 0
    with ThreadPoolExecutor(4) as pool:               # each case has its own folder, and nearly all of it is waiting for git
        for name, run in [(name, pool.submit(f)) for name, f in tests]:
            try:
                run.result()
                print("ok    ", name)
            except Exception as e:                    # the tool missing, an assertion, git itself: all are failures
                failed += 1
                print("FAILED", name, "\n   ", str(e)[:1500].replace("\n", "\n    "))
    print(f"{len(tests) - failed} of {len(tests)} passed")
    raise SystemExit(failed > 0)
