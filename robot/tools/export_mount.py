"""Write robot/soduck/data/mount.json: the neck mount's mass and centre, from hollow/robot.xml.

    python robot/tools/export_mount.py            # write
    python robot/tools/export_mount.py --check    # exit 1 if the file is not the model's

A policy may count the mount into the arm's centre of mass (soduck/com.py). guard_data.json holds the
mount only together with the trunk. Run this again when the mount changes.
"""

import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
OUT = REPO / "robot/soduck/data/mount.json"


def mount():
    body = ET.parse(REPO / "hollow/robot.xml").getroot().find(".//body[@name='upper_mount']")
    if any(body.get(k) for k in ("pos", "quat", "euler")):
        raise SystemExit("the mount's frame is no longer the trunk's; soduck/com.py assumes it is")
    inertial = body.find("inertial")
    return {"source": "hollow/robot.xml, upper_mount: the printed mount with the yaw servo in it",
            "mass_kg": float(inertial.get("mass")), "centre_m": [float(v) for v in inertial.get("pos").split()]}


def main():
    text = json.dumps(mount(), indent=1) + "\n"
    if "--check" in sys.argv[1:]:
        if not OUT.exists() or json.loads(OUT.read_text(encoding="utf-8")) != json.loads(text):
            print("mount.json is not hollow/robot.xml's: run python robot/tools/export_mount.py")
            return 1
        return 0
    OUT.write_text(text, encoding="utf-8")
    print(text, end="")
    return 0


if __name__ == "__main__":
    sys.exit(main())
