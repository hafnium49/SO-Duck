"""Source, documentation, and CAD smoke checks; NOT hardware validation."""
import ast
import subprocess
from pathlib import Path

from check_handoff import check as check_handoff

root = Path(__file__).resolve().parents[1]
required = ["README.md", "SO_Duck_pose_explorer.html",
            "cad/Case_mounted_forearm.step", "search/arm_model.py",
            "search/scan_arm.py", "search/check_jacobian.py",
            "docs/ARCHITECTURE.md", "docs/VALIDATION.md", "docs/PROVENANCE.md",
            "docs/WHOLE_BODY_STUDY.md"]
missing = [p for p in required if not (root / p).is_file()]
assert not missing, f"Missing required files: {missing}"
for p in root.rglob("*.py"):
    if {".venv", "venv"} & set(p.relative_to(root).parts):   # a local virtual environment is not the repository's
        continue
    ast.parse(p.read_text(encoding="utf-8"), filename=str(p))
step = (root / "cad/Case_mounted_forearm.step").read_text(encoding="utf-8")
assert step.startswith("ISO-10303-21;") and "END-ISO-10303-21;" in step
# A file stored with CRLF under an eol=lf rule always shows as changed, and that hides a real change.
stored = subprocess.run(["git", "ls-files", "--eol"], cwd=root, capture_output=True, text=True, encoding="utf-8", check=True).stdout
clash = [line.split("\t")[1] for line in stored.splitlines() if line.startswith(("i/crlf", "i/mixed")) and "eol=lf" in line]
assert not clash, f"{len(clash)} files are stored with other line endings than .gitattributes gives them: {clash[:3]}"
# hollow/tests/test_docs.py holds these pages to the same, but needs the CAD packages: on #109 only GitHub noticed.
for page in ("README.md", "hollow/README.md", "hollow/BUILD.md"):
    text = (root / page).read_text(encoding="utf-8").lower()
    claims = [claim for claim in ("ready to print", "ready to build") if claim in text]
    assert not claims, f"{page} says {claims}: a reader takes that for a tested robot. Say what is finished, and in what"
print(check_handoff(root))
print(f"PASS: {len(required)} required files and Python syntax")
