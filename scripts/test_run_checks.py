"""Tests of run_checks.py: that it reads every command the workflows run, and that a failure cannot look like a pass."""
from pathlib import Path
import contextlib
import io
import os
import shutil
import subprocess
import tempfile
import unittest

import run_checks

FLOW = """name: A flow
jobs:
  one:
    runs-on: ubuntu-latest
    env:
      THREADS: '1'
    steps:
      - uses: actions/checkout@v4
      - run: python -m pip install numpy
      - name: Two lines
        run: |
          echo "threads $THREADS"
          python -c "import os; print('own', os.environ.get('OWN'))"
        env:
          OWN: ${{ runner.temp }}/up
      # a comment
      - run: MIDDLE
      - run: echo the last
"""


class RunChecksTests(unittest.TestCase):
    def flow(self, middle):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.addCleanup(setattr, run_checks, "FLOWS", run_checks.FLOWS)
        run_checks.FLOWS = Path(folder.name)
        (run_checks.FLOWS / "one.yml").write_text(FLOW.replace("MIDDLE", middle), encoding="utf-8")

    def test_every_command_of_the_real_workflows_is_read(self):
        for path in run_checks.FLOWS.glob("*.yml"):
            text = path.read_text(encoding="utf-8")
            with self.subTest(path.name):
                self.assertEqual(len(run_checks.read(path)), text.count("run: "))
                self.assertTrue(all(command and "${{" not in command + str(env) for command, env in run_checks.read(path)))
        self.assertLessEqual(run_checks.LONG, set(run_checks.flows()))

    def test_blocks_and_variables(self):
        self.flow("true")
        steps = run_checks.flows()["one"]
        self.assertEqual(len(steps), 4)
        self.assertEqual(steps[1][0].count("\n"), 1)
        self.assertEqual(steps[1][1], {"THREADS": "1", "OWN": "$RUNNER_TEMP/up"})
        self.assertEqual(steps[2], ("true", {"THREADS": "1"}))

    def test_a_workflow_left_out_names_what_it_may_read(self):
        """On #109 the top README changed, `hollow` was left out as untouched, and one of its tests reads that page."""
        self.assertEqual(run_checks.reads("hollow", ["README.md"]), ["README.md"])
        self.assertEqual(run_checks.reads("hollow", ["hollow/params.py", "search/arm_model.py"]), ["hollow/params.py", "search/arm_model.py"])
        for name in ("hollow", "stock", "coverage"):
            self.assertEqual(run_checks.reads(name, ["scripts/land.py", "robot/soduck/stage.py", "docs/PULL_REQUESTS.md"]), [])

    def test_what_changed_is_told_or_said_to_be_unknown(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.addCleanup(setattr, run_checks, "ROOT", run_checks.ROOT)
        run_checks.ROOT = root = Path(folder.name)

        def git(*args):
            subprocess.run(["git", "-c", "user.name=x", "-c", "user.email=x@users.noreply.github.com", *args], cwd=root, check=True, capture_output=True)

        def write(name, text):
            (root / name).write_text(text, encoding="utf-8")
        git("init", "-q")
        for name in ("same", "committed", "open"):
            write(name, "1")
        git("add", "-A")
        git("commit", "-q", "-m", "start")
        self.assertIsNone(run_checks.changed())         # no origin/main: a checkout of one commit, as on GitHub
        git("update-ref", "refs/remotes/origin/main", "HEAD")
        self.assertEqual(run_checks.changed(), [])
        write("committed", "2")
        git("commit", "-q", "-a", "-m", "more")
        write("open", "2")
        write("new", "1")
        self.assertEqual(run_checks.changed(), ["committed", "new", "open"])

    def test_a_pass(self):
        self.flow('test "$THREADS" = 1 && test -d "$RUNNER_TEMP" && test -z "$OWN"')
        self.assertEqual([r[2] for r in run_checks.run(["one"], lambda _: None)], ["not run: an install", "passed", "passed", "passed"])

    def test_a_failure_is_told_and_what_comes_after_is_not_called_passed(self):
        for middle in ("false", "false | cat", "no_such_command"):
            with self.subTest(middle):
                self.flow(middle)
                self.assertEqual([r[2] for r in run_checks.run(["one"], lambda _: None)][2:], ["FAILED", "not run: a step before it failed"])
                self.assertEqual(run_checks.main(["one"]), 1)

    def test_a_workflow_for_windows_is_not_called_passed_elsewhere(self):
        self.flow("true")
        one = run_checks.FLOWS / "one.yml"
        one.write_text(one.read_text(encoding="utf-8").replace("ubuntu-latest", "windows-latest"), encoding="utf-8")
        self.assertEqual({r[2] for r in run_checks.run(["one"], lambda _: None)}, {"passed", "not run: an install"} if os.name == "nt" else {"not run: needs Windows"})

    def as_asked(self, wanted):
        one = run_checks.FLOWS / "one.yml"
        one.write_text(one.read_text(encoding="utf-8").replace("      - run: python -m pip", f"        with:\n          python-version: '{wanted}'\n      - run: python -m pip"), encoding="utf-8")

    def test_a_workflow_runs_with_the_python_it_asks_for_or_says_so(self):
        """Lines that only 3.12 can read landed while everything ran here with 3.13."""
        self.assertEqual({run_checks.version(n) for n in ("checks", "robot", "smoke", "study-integrity")}, {"3.11"})
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.addCleanup(setattr, run_checks, "KEPT", run_checks.KEPT)
        run_checks.KEPT = Path(folder.name)
        self.flow("true")
        self.as_asked("3.99")
        self.assertEqual(run_checks.version("one"), "3.99")
        said = [r[2] for r in run_checks.run(["one"], lambda _: None)]
        self.assertEqual(said[0], "not run: no python3.99 here")
        self.assertTrue(all(s == f"passed with Python {run_checks.HERE}, not 3.99" for s in said[2:]), said)
        self.flow("true")
        self.as_asked(run_checks.HERE)                  # the right version, but nobody knows what is installed in it
        said = [r[2] for r in run_checks.run(["one"], lambda _: None)]
        self.assertTrue(all(s == "passed with this Python's own packages" for s in said[2:]), said)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.assertEqual(run_checks.main(["one"]), 0)
        self.assertIn("no full pass. `python scripts/run_checks.py --pythons one`", out.getvalue())
        self.flow("false")
        self.as_asked("3.99")
        self.assertEqual(run_checks.main(["one"]), 1)
        if os.name == "nt":
            return
        run_checks.KEPT.joinpath("3.99-other", "bin").mkdir(parents=True)               # a stand-in that says it is 3.99 and marks what it runs
        other = run_checks.KEPT / "3.99-other/bin/python"
        other.write_text(f'''#!/bin/sh
case "$1 $2" in
    "-m something") exit 7;;
    "-m venv") mkdir -p "$4/bin"; [ -e "{folder.name}/broken" ] || cp "$0" "$4/bin/python"; [ ! -e "{folder.name}/broken" ];;
    "-m pip") echo "$@" >> "{folder.name}/pip";;
    *version_info*) echo 3.99;;
    *) exec "{run_checks.sys.executable}" "$@";;
esac
''', encoding="utf-8")
        other.chmod(0o755)
        for name in ("python", "python3"):
            self.flow(f"! {name} -m something")
            self.as_asked("3.99")
            self.assertTrue(run_checks.python_for("one")[1])                            # another workflow's packages are not this one's
            (run_checks.KEPT / "broken").touch()                                        # interrupted, and then made again
            with self.assertRaises(subprocess.CalledProcessError):
                run_checks.main(["--pythons", "one"])
            self.assertTrue(run_checks.python_for("one")[1])
            (run_checks.KEPT / "broken").unlink()
            self.assertEqual(run_checks.main(["--pythons", "one"]), 0)
            self.assertEqual((run_checks.KEPT / "pip").read_text(encoding="utf-8"), "-m pip install numpy\n")
            self.assertEqual([r[2] for r in run_checks.run(["one"], lambda _: None)], ["passed", "not run: an install", "passed", "passed", "passed"])
            one = run_checks.FLOWS / "one.yml"
            one.write_text(one.read_text(encoding="utf-8").replace("install numpy", "install numpy scipy"), encoding="utf-8")
            self.assertTrue(run_checks.python_for("one")[1])                            # what it installs has changed since
            for path in (run_checks.KEPT / "pip", *run_checks.KEPT.glob("3.99-*/" + run_checks.READY)):
                path.unlink()

    def test_two_lists_of_packages_do_not_share_a_python(self):
        kept = {n: run_checks.kept(n) for n in ("hollow", "coverage", "stock", "robot", "smoke", "study-integrity")}
        self.assertEqual(kept["hollow"], kept["coverage"])
        self.assertEqual(kept["smoke"], kept["study-integrity"])
        self.assertEqual(len(set(kept.values())), 4)

    def test_a_program_that_the_workflows_python_cannot_read_fails(self):
        self.assertEqual(run_checks.reads_as(run_checks.HERE), [])
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.addCleanup(setattr, run_checks, "ROOT", run_checks.ROOT)
        run_checks.ROOT = Path(folder.name)
        (run_checks.ROOT / "good.py").write_text("x = 1\n", encoding="utf-8")
        (run_checks.ROOT / "bad.py").write_text("x = 1\nx = = 2\n", encoding="utf-8")
        self.assertEqual([line.split(": ")[0] for line in run_checks.reads_as(run_checks.HERE)], ["bad.py:2"])
        self.flow("true")
        self.as_asked(run_checks.HERE)
        self.assertEqual([r[2] for r in run_checks.run(["one"], lambda _: None)][0], "FAILED")
        self.assertEqual(run_checks.main(["one"]), 1)

    @unittest.skipUnless(hasattr(os, "geteuid") and os.geteuid() == 0 and shutil.which("setpriv"), "needs root")
    def test_the_ordinary_user_gets_the_same_python_whatever_the_umask(self):
        self.flow('case $(command -v python) in "$RUNNER_TEMP"/*) ;; *) exit 1;; esac # test_sitting.sh')
        before = os.umask(0o077)
        try:
            self.assertEqual([r[2] for r in run_checks.run(["one"], lambda _: None)][2], "passed")
        finally:
            os.umask(before)

    def test_the_reading_alone(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.addCleanup(setattr, run_checks, "ROOT", run_checks.ROOT)
        run_checks.ROOT = Path(folder.name)
        (run_checks.ROOT / "a.py").write_text("x = 1\n", encoding="utf-8")
        self.flow("false")                              # none of the workflow's commands is run
        self.as_asked(run_checks.HERE)
        self.assertEqual(run_checks.main(["--read"]), 0)
        (run_checks.ROOT / "a.py").write_text("x = = 1\n", encoding="utf-8")
        self.assertEqual(run_checks.main(["--read"]), 1)

    def test_an_unknown_name_is_refused(self):
        with self.assertRaises(SystemExit):
            run_checks.main(["no-such-flow"])


if __name__ == "__main__":
    unittest.main()
