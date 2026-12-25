"""Deterministically write a SHA-256 inventory for the research inputs/assets.

The generated inventory excludes its own two output files, transient caches and a
local virtual environment (.venv). Run from any current working directory, on any
system: the order and the line endings of the output are the same on Windows as on
Linux, where CI checks it. Requires only Python standard library.

    python scripts/study_inventory.py            # the clone this script is in
    python /some/copy/study_inventory.py CLONE   # another clone or branch, e.g. one whose own copy is older
"""
from pathlib import Path, PurePosixPath
from hashlib import sha256
import json, sys

ROOT = Path(sys.argv[1]).resolve() if __name__ == '__main__' and len(sys.argv) > 1 else Path(__file__).resolve().parents[1]
EXCLUDE = {'docs/SHA256SUMS.txt', 'docs/STUDY_INVENTORY.json', 'collision/bvh.so',
           'spikes/stored_motions/stored_quick.json'}      # written by search.py --quick; git ignores it

# Made by other scripts here and ignored by git, so a fresh checkout has none of them.
MADE = ('archives/study-assets.zip.part', 'hollow/parts/stock/', 'spikes/accuracy/model/', 'spikes/ik_guard/assets/', 'spikes/mount_access/build/')

def tracked_files():
    # Sorted as Linux sorts paths: part by part, case-sensitive. Windows would ignore case.
    for p in sorted(ROOT.rglob('*'), key=lambda q: PurePosixPath(q.relative_to(ROOT).as_posix()).parts):
        if not p.is_file() or {'.git', '__pycache__', '.pytest_cache', '.superpowers', '.venv'} & set(p.relative_to(ROOT).parts):
            continue
        rel = p.relative_to(ROOT).as_posix()
        if rel in EXCLUDE or rel.startswith(MADE) or p.suffix in {'.log', '.pyc', '.zip', '.tmp'}:
            continue
        yield p, rel

def main():
    entries = []
    for p, rel in tracked_files():
        raw = p.read_bytes()
        entries.append({'path': rel, 'bytes': len(raw), 'sha256': sha256(raw).hexdigest()})
    (ROOT/'docs/SHA256SUMS.txt').write_text(''.join(f"{e['sha256']}  {e['path']}\n" for e in entries), encoding='utf-8', newline='\n')
    (ROOT/'docs/STUDY_INVENTORY.json').write_text(json.dumps({'files': entries, 'total_bytes': sum(e['bytes'] for e in entries)}, indent=2)+'\n',encoding='utf-8', newline='\n')
    print(f"Wrote inventory of {len(entries)} files ({sum(e['bytes'] for e in entries):,} bytes)")

if __name__ == '__main__': main()
