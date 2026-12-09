"""Each arm servo's torque limit, from the largest static torque the stored postures ask of it (BRINGUP.md,
the arm's preparation: "the torque limit from the study's largest static torque for that joint with margin").

For every stored posture of the study (hollow/targets.csv, the 85 covered ones, and the pickup clip, with
their own legs; the park, overhead and fold clips, which store the arm only, with the targets' median
legs), the gravity torque about each arm joint's axis from the links beyond it, empty and with the
study's payload at the tool point, from the guard's mass table (the masses and centres of
hollow/robot.xml). The limit written into the servo is that torque times MARGIN, with a FLOOR, in
the register's unit: 0.1 % of the stall torque.

MARGIN and FLOOR are ASSUMED: the static torque leaves out friction, the dead band and motion. Stage 2
(BRINGUP.md) checks each limit against the servo's own load reading in the sweeps and the held
postures, and changes it there if needed. The gripper keeps LeRobot's limits (config.GRIPPER_LIMITS).

    python robot/tools/torque_limits.py            # writes robot/soduck/data/torque_limits.json
"""

import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

ROBOT = Path(__file__).resolve().parents[1]
REPO = ROBOT.parent
sys.path.insert(0, str(ROBOT))
from soduck import arm as armlib  # noqa: E402
from soduck import config, guard  # noqa: E402

STALL_NM = 19.5 * 0.0980665          # 19.5 kg cm at 7.4 V (Feetech STS3215 specification, A/0)
MARGIN = 2.0                         # ASSUMED
FLOOR = 300                          # ASSUMED: 30 % of stall, so a joint with little gravity load still overcomes friction
OUT = ROBOT / "soduck" / "data" / "torque_limits.json"


def read(path):
    with open(path, encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def postures(arm):
    """(name, sixteen joints) of every stored posture. Of the targets, the covered ones: passing, and within
    the shoulder load limit (the study's 85; the six over it are not stored motions)."""
    rows = [r for r in read(REPO / "hollow" / "targets.csv") if r["pass"] == "1"]
    legs_cols = [c + "_rad" for c in config.STUDY_LEGS]
    arm_cols = [c + "_rad" for c in config.ARM]
    out = []
    for r in rows:
        q = np.array([float(r[c]) for c in legs_cols + arm_cols])
        arm.set_stance(q[:10])
        _, torque, loaded = arm.balance(*arm.fk(q[10:], 0.0))
        if torque <= arm.limit_empty and loaded <= arm.limit_loaded:
            out.append((f"target {r['target']}", q))
    legs = np.median([q[:10] for _, q in out], axis=0)
    for clip in ("pickup", "park", "overhead", "fold_waypoint"):
        for k, r in enumerate(read(REPO / "hollow" / f"{clip}.csv")):
            own = all(c in r for c in legs_cols)
            q = np.r_[[float(r[c]) for c in legs_cols] if own else legs, [float(r[c]) for c in arm_cols]]
            out.append((f"{clip} frame {k}", q))
    return out


def static_torques(arm, q, payload):
    """Gravity torque about each of the six arm joints' axes (N m, signed), with `payload` kg at the tool point."""
    arm.set_stance(q[:10])
    Rs, ps = arm.fk(q[10:], 0.0)
    centres = np.einsum("nij,nj->ni", Rs[:7], arm.c) + ps[:7]
    g = -guard.G * arm.up
    out = np.empty(6)
    for k in range(6):
        moment = (np.cross(centres[k:] - ps[k], g) * arm.m[k:, None]).sum(axis=0)
        moment += payload * np.cross(ps[7] - ps[k], g)
        out[k] = Rs[k][:, 2] @ moment
    return out


def main():
    arm = armlib.load_arm()
    names, empty, loaded = [], [], []
    for name, q in postures(arm):
        names.append(name)
        empty.append(np.abs(static_torques(arm, q, 0.0)))
        loaded.append(np.abs(static_torques(arm, q, arm.payload)))
    empty, loaded = np.array(empty), np.array(loaded)
    joints = {}
    for k, joint in enumerate(config.ARM):
        worst = int(loaded[:, k].argmax())
        limit = max(FLOOR, min(1000, math.ceil(1000 * MARGIN * loaded[worst, k] / STALL_NM)))
        joints[joint] = {"static_max_Nm_empty": round(float(empty[:, k].max()), 4),
                         "static_max_Nm_loaded": round(float(loaded[worst, k]), 4),
                         "worst_posture": names[worst], "torque_limit": limit}
        print(f"{joint:15s} empty {empty[:, k].max():.3f} N m, with {1000 * arm.payload:.0f} g {loaded[worst, k]:.3f} N m "
              f"({names[worst]}) -> Torque_Limit {limit} ({limit / 10:.1f} % of stall)")
    data = {"source": "robot/tools/torque_limits.py over the study's stored postures; ASSUMED margin and floor, "
                      "checked in stage 2 (BRINGUP.md)",
            "unit": f"0.1 % of the stall torque, {STALL_NM:.3f} N m (19.5 kg cm at 7.4 V)",
            "payload_kg": arm.payload, "margin": MARGIN, "floor": FLOOR, "postures": len(names), "joints": joints,
            "gripper": {"torque_limit": config.GRIPPER_LIMITS["Torque_Limit"], "source": "LeRobot's SO follower"}}
    OUT.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8", newline="\n")
    print(f"written: {OUT.relative_to(REPO).as_posix()}")


if __name__ == "__main__":
    main()
