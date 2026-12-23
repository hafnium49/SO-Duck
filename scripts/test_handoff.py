"""Offline regressions for handoff coverage. All stage records here are synthetic."""
from pathlib import Path
import tempfile
import unittest

import check_handoff


class HandoffTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.write("AGENTS.md", "Rules")
        self.write(".claude/skills/so-duck-review/SKILL.md", "[Rules](../../../AGENTS.md)")
        self.write("CLAUDE.md", "@AGENTS.md\n[Start](HANDOFF.md#resume)")
        self.write("BRINGUP.md", "## Stage 1: Pi\n## Stage 2: Arm")
        self.write(check_handoff.ORDER, "## 1. Fit")
        self.write("model.md", "## Result")
        self.write("record.md", "## Stage 1 measurements")
        self.write("HANDOFF.md", """## Resume
Offline reviews 1/1. Physical stages passed 0/2.
| 1. Fit | [CAD](model.md#result) | Measure on assembly |
""")
        self.write(check_handoff.STAGES, """| 1. [Pi](../BRINGUP.md#stage-1-pi) | [CAD](../model.md) | Timing | Open |
| 2. [Arm](../BRINGUP.md#stage-2-arm) | [CAD](../model.md) | Fit | Open |
""")

    def write(self, name, text):
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")

    def change(self, file, before, after):
        text = (self.root / file).read_text(encoding="utf-8")
        self.assertIn(before, text)
        self.write(file, text.replace(before, after, 1))

    def test_open_and_recorded(self):
        self.assertIn("0/2", check_handoff.check(self.root))
        self.change(check_handoff.STAGES, "Open", "[Passed](../record.md#stage-1-measurements)")
        with self.assertRaisesRegex(ValueError, "should report"):
            check_handoff.check(self.root)
        self.change("HANDOFF.md", "0/2", "1/2")
        self.assertIn("1/2", check_handoff.check(self.root))

    def test_new_package_missing(self):
        self.write(check_handoff.ORDER, "## 1. Fit\n## 2. Support")
        with self.assertRaisesRegex(ValueError, "do not cover"):
            check_handoff.check(self.root)

    def test_bad_anchor(self):
        self.change("HANDOFF.md", "#result", "#wrong")
        with self.assertRaisesRegex(ValueError, "missing heading"):
            check_handoff.check(self.root)

    def test_unfinished_review(self):
        for result in ("Open", "**Not started.** See the [CAD](model.md#result)", "In progress"):
            with self.subTest(result):
                self.setUp()
                self.change("HANDOFF.md", "[CAD](model.md#result)", result)
                with self.assertRaisesRegex(ValueError, "should report Offline reviews 0/1"):
                    check_handoff.check(self.root)
                self.change("HANDOFF.md", "1/1", "0/1")
                self.assertIn("0/1", check_handoff.check(self.root))

    def test_review_without_evidence(self):
        self.change("HANDOFF.md", "[CAD](model.md#result)", "Reviewed")
        with self.assertRaisesRegex(ValueError, "needs a source"):
            check_handoff.check(self.root)

    def test_broken_link_in_any_document(self):
        for name, text in (("AGENTS.md", "[Start](MISSING.md)"), ("docs/study.md", "[Fit](docs/model.md)"),
                           ("docs/study.md", "[Fit](../model.md#wrong)"),
                           ("HANDOFF.md", (self.root / "HANDOFF.md").read_text(encoding="utf-8") + "[Old](gone.md)")):
            with self.subTest(name=name, text=text[-30:]):
                self.setUp()
                self.write(name, text)
                with self.assertRaisesRegex(ValueError, name + " missing"):
                    check_handoff.check(self.root)

    def test_links_that_are_not_local_files(self):
        self.write("docs/study.md", """[Web](https://example.com/a#b), [folder](../docs), [title](../model.md "Result"),
`[code](nowhere.md)` and [`model.md`](../model.md#result)
```
[example](nowhere.md)
```
""")
        self.write(".venv/lib/package.md", "[Broken](nowhere.md)")
        check_handoff.check(self.root)

    def test_swapped_stage(self):
        self.change(check_handoff.STAGES, "#stage-1-pi", "#stage-2-arm")
        with self.assertRaisesRegex(ValueError, "checklist"):
            check_handoff.check(self.root)

    def test_skipped_stage(self):
        self.change(check_handoff.STAGES, "Fit | Open", "Fit | [Passed](../record.md)")
        with self.assertRaisesRegex(ValueError, "prior stages"):
            check_handoff.check(self.root)

    def test_offline_evidence_reused(self):
        self.change(check_handoff.STAGES, "Open", "[Passed](../model.md)")
        self.change("HANDOFF.md", "0/2", "1/2")
        with self.assertRaisesRegex(ValueError, "physical"):
            check_handoff.check(self.root)

    def test_missing_rules(self):
        self.write("CLAUDE.md", "No imports")
        with self.assertRaisesRegex(ValueError, "AGENTS.md"):
            check_handoff.check(self.root)


if __name__ == "__main__":
    unittest.main()
