"""Write spikes/ik_guard/assets/: the stock meshes and a copy of hollow/robot.xml that uses them.

    python spikes/ik_guard/make_assets.py

hollow/parts/stock/ is derived and not committed (hollow/README.md). This writes the same
meshes with the repository's own build_parts.write_stock, but into the spike's folder,
so nothing outside spikes/ik_guard/ changes. Needs CadQuery.
"""

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent / "assets"
sys.path[:0] = [str(ROOT / "hollow" / "cad")]

import build_parts  # noqa: E402


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    build_parts.write_stock(OUT)
    text = (ROOT / "hollow" / "robot.xml").read_text()
    text = re.sub(r'file="\.\./(collision|crosswise)/', r'file="../../../\1/', text)
    text = text.replace('file="parts/stock/', 'file="stock/').replace('file="parts/', 'file="../../../hollow/parts/')
    (OUT / "robot.xml").write_text(text)
    print("Wrote", OUT / "stock", "and", OUT / "robot.xml")


if __name__ == "__main__":
    main()
