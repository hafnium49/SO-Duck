"""What the arm should do when the robot falls (BRINGUP.md's rule, decided before stage 4).

    python spikes/falls/falls.py > spikes/falls/falls.txt     # also writes spikes/falls/falls.json

The converted robot (hollow/robot.xml, 2.15 kg) stands on the floor, its legs held by their servos, and is
pushed over: forward, backward, left and right. It stands in two ways:

- walking: upstream's initial posture of the legs (rustypot_position_hwi.py at c1876c5) with the arm parked
  (hollow/park.csv), the historical comparison, distinct from the current walking hub;
- reaching: the study's stance and arm for target 66, its heaviest covered posture (hollow/targets.csv).

Every servo is modelled as the STS3215 the program drives: the firmware's P controller gives a duty
cycle, capped by the servo's Torque_Limit, and the motor turns the duty into torque through Rhoban's BAM
m6 figures (robot/tools/saturation.py, the same as spikes/accuracy): torque = kt/R (duty V - kt speed).
The legs hold at P 32 with no limit lowered. The arm holds at P 16 with the program's torque limits
(TORQUE_LIMITS below) until the trunk has tilted FALL_DEG, the program's fall watch,
and then does one of:

- hold:       keeps holding as it was (no rule: the baseline);
- hold_low:   keeps holding with every arm servo's Torque_Limit lowered to LOW_LIMIT (option 1);
- limp:       torque off: the motor coasts, the gears carry only the rotor's inertia (option 2);
- damping:    Torque_Enable 2, which Waveshare's ST memory table lists: the motor's windings shorted, a
              torque of -kt^2/R times the speed. Whether the STS3215's firmware in hand has it is checked in
              stage 2; it is listed as a third option, not assumed.

What breaks a servo in a fall is the torque through its gear train. The rotor's inertia (the joint's
armature) is geared to the link, so the gears carry the motor's torque less the torque that
accelerates the rotor: gear = motor - armature * acceleration. That is what is reported, per arm joint,
against the stall torque (1.91 N m). Also reported: the fastest an arm joint turns (a back-driven
servo's motor makes a voltage of kt * speed, 1.28 V per rad/s, which above the battery's flows back
into the bus), and the largest contact force on the arm's links.

Limits of the model: contacts are MuJoCo's soft contacts on the meshes' convex hulls, and only between
the robot and the floor (the arm against the body is not modelled, so a fall that swings the arm into
the body does not show). The peak torques therefore depend on the contact's softness; the comparison
between the options, made with the same contacts, is the result, not the absolute figures.
"""

import csv
import json
import math
import os
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
MODEL = REPO / "hollow" / "robot.xml"

KT, R = 1.2753202369175398, 2.753421214375944          # BAM m6
ERROR_GAIN = 0.166 * 1.1616979929275297
MAX_PWM = 0.97
VOLTS = 7.4
STALL_NM = 19.5 * 0.0980665
LEG_P, ARM_P = 32, 16
LOW_LIMIT = 0.15                                       # option 1's lowered limit, a share of full duty (ASSUMED)
FALL_DEG = 35.0                                        # the trunk's tilt at which the fall watch acts (ASSUMED)
PUSH_N, PUSH_S = 25.0, 0.15                            # a push at the trunk, enough to topple every stance
SETTLE_S, FALL_S = 1.0, 1.5
LEGS = ("left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
        "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle")
ARM = ("shoulder_yaw", "shoulder_pitch", "forearm_pitch", "forearm_roll", "wrist_flex", "wrist_roll")
UPSTREAM_INIT = {"left_hip_yaw": 0.002, "left_hip_roll": 0.053, "left_hip_pitch": -0.63, "left_knee": 1.368,
                 "left_ankle": -0.784, "right_hip_yaw": -0.003, "right_hip_roll": -0.065, "right_hip_pitch": 0.635,
                 "right_knee": 1.379, "right_ankle": -0.796}
ARM_BODIES = ("shoulder_yaw_linkage", "shoulder_pitch_linkage", "forearm_pitch_linkage", "forearm_roll_linkage",
              "wrist_flex_linkage", "gripper", "moving_jaw_so101_v1")
OPTIONS = ("hold", "hold_low", "limp", "damping")
DIRECTIONS = {"forward": (1, 0), "backward": (-1, 0), "left": (0, 1), "right": (0, -1)}


def rows(path):
    with open(path, encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def carry_stance():
    """Stationary exported walking hub, empty open jaw, no policy."""
    data = json.loads((REPO / "robot/soduck/data/motions.json").read_text())
    if tuple(data["joints"]) != LEGS + ARM:
        raise ValueError("unexpected walking joint order")
    hub = dict(zip(data["joints"], data["sets"]["walking"]["hub"], strict=True))
    return ({n: hub[n] for n in LEGS}, {n: hub[n] for n in ARM} | {"gripper": data["jaw"]["open"]})


def stances():
    park = rows(REPO / "hollow" / "park.csv")[-1]
    target = next(r for r in rows(REPO / "hollow" / "targets.csv") if r["target"] == "66")
    return {
        "walking": (dict(UPSTREAM_INIT), {j: float(park[j + "_rad"]) for j in ARM}),
        "reaching": ({j: float(target[j + "_rad"]) for j in LEGS}, {j: float(target[j + "_rad"]) for j in ARM}),
    }


# The arm's Torque_Limit as the program writes it, in 0.1 % (robot/soduck/data/torque_limits.json, on the
# robot program's branch, PR #19; the gripper's is LeRobot's).
TORQUE_LIMITS = {"shoulder_yaw": 474, "shoulder_pitch": 1000, "forearm_pitch": 748, "forearm_roll": 399,
                 "wrist_flex": 300, "wrist_roll": 300, "gripper": 500}


def torque_limits():
    return {j: v / 1000 for j, v in TORQUE_LIMITS.items()}


def load():
    here = os.getcwd()
    os.chdir(MODEL.parent)            # relative: MuJoCo cannot open a path outside ASCII on Windows
    try:
        m = mujoco.MjModel.from_xml_path(MODEL.name)
    finally:
        os.chdir(here)
    floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    for g in range(m.ngeom):
        if g != floor:
            m.geom_contype[g] = 2          # the robot meets the floor, not itself (see Limits)
    return m


class Servos:
    """Each joint's servo: the duty of a P controller capped by its limit, through the motor model."""

    def __init__(self, m, limits):
        self.m = m
        self.names = LEGS + ARM + ("gripper",)
        self.dof = {n: m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in self.names}
        self.qadr = {n: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in self.names}
        self.act = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in self.names}
        self.p = {n: LEG_P if n in LEGS else ARM_P for n in self.names}
        self.limit = {n: 1.0 for n in LEGS} | dict(limits)
        self.mode = {n: "hold" for n in self.names}
        self.target = {}

    def apply(self, d):
        for n in self.names:
            q, v = d.qpos[self.qadr[n]], d.qvel[self.dof[n]]
            mode = self.mode[n]
            if mode == "limp":
                torque = 0.0
            elif mode == "damping":
                torque = -KT * KT / R * v
            else:
                cap = MAX_PWM * self.limit[n]
                duty = max(-cap, min(cap, self.p[n] * ERROR_GAIN * (self.target[n] - q)))
                torque = KT / R * (duty * VOLTS - KT * v)
            d.ctrl[self.act[n]] = torque


def sole_points(m, d):
    """World points of each sole (the foot_bottom_tpu meshes), left then right."""
    mesh = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_MESH, "foot_bottom_tpu")
    out = []
    for g in np.flatnonzero((m.geom_type == mujoco.mjtGeom.mjGEOM_MESH) & (m.geom_dataid == mesh)):
        v = m.mesh_vert[m.mesh_vertadr[mesh]:m.mesh_vertadr[mesh] + m.mesh_vertnum[mesh]]
        out.append(v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g])
    return out


def place_flat(m, d):
    """Turn and lower the base so both soles lie flat on the floor, as the study places its stances."""
    d.qpos[3:7] = (1, 0, 0, 0)
    mujoco.mj_forward(m, d)
    normals = []
    for pts in sole_points(m, d):
        centred = pts - pts.mean(axis=0)
        n = np.linalg.svd(centred)[2][2]               # the sole plate's thin direction
        n = n if n @ (d.xpos[1] - pts.mean(axis=0)) > 0 else -n
        normals.append(n)
    n = np.mean(normals, axis=0)
    n /= np.linalg.norm(n)
    axis = np.cross(n, (0, 0, 1))
    angle = math.atan2(np.linalg.norm(axis), n[2])
    quat = np.zeros(4)
    mujoco.mju_axisAngle2Quat(quat, axis / (np.linalg.norm(axis) or 1), angle)
    d.qpos[3:7] = quat
    mujoco.mj_forward(m, d)
    d.qpos[2] -= min(pts[:, 2].min() for pts in sole_points(m, d)) - 0.0005
    mujoco.mj_forward(m, d)
    return math.degrees(math.acos(max(-1, min(1, normals[0] @ normals[1]))))


def tilt_deg(m, d, trunk, start=None):
    """The trunk's turn away from its standing orientation (or from upright), degrees."""
    z = d.xmat[trunk].reshape(3, 3) @ (start.T[:, 2] if start is not None else np.array([0.0, 0.0, 1.0]))
    return math.degrees(math.acos(max(-1.0, min(1.0, z[2]))))


def run(m, stance, option, direction, limits, *, observe=None):
    legs, arm = stance
    d = mujoco.MjData(m)
    servos = Servos(m, limits)
    servos.target = dict(legs) | {"gripper": 0.0} | dict(arm)
    for n, q in servos.target.items():
        d.qpos[servos.qadr[n]] = q
    soles_apart = place_flat(m, d)
    trunk = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "trunk_assembly")
    start = d.xmat[trunk].reshape(3, 3).copy()
    arm_bodies = {mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, b) for b in ARM_BODIES}
    dt = m.opt.timestep
    for _ in range(int(SETTLE_S / dt)):
        servos.apply(d)
        mujoco.mj_step(m, d)
        if observe is not None:
            observe(m, d)
    if tilt_deg(m, d, trunk, start) > 5:
        return {"error": f"did not stand (soles {soles_apart:.1f} deg apart)"}
    fx, fy = DIRECTIONS[direction]
    t0, acted_at, first_arm_contact = d.time, None, None
    peak_gear = {j: 0.0 for j in ARM}
    peak_speed = {j: 0.0 for j in ARM}
    peak_contact = 0.0
    force = np.zeros(6)
    while d.time - t0 < FALL_S:
        d.xfrc_applied[trunk, :3] = (PUSH_N * fx, PUSH_N * fy, 0.0) if d.time - t0 < PUSH_S else (0.0, 0.0, 0.0)
        if acted_at is None and tilt_deg(m, d, trunk, start) >= FALL_DEG:
            acted_at = d.time - t0
            if option == "hold_low":
                for j in TORQUE_LIMITS:
                    servos.limit[j] = min(servos.limit[j], LOW_LIMIT)
            elif option in ("limp", "damping"):
                for j in ARM:
                    servos.mode[j] = option
        servos.apply(d)
        mujoco.mj_step(m, d)
        if observe is not None:
            observe(m, d)
        for j in ARM:
            k = servos.dof[j]
            gear = d.ctrl[servos.act[j]] - m.dof_armature[k] * d.qacc[k]
            peak_gear[j] = max(peak_gear[j], abs(gear))
            peak_speed[j] = max(peak_speed[j], abs(d.qvel[k]))
        for c in range(d.ncon):
            con = d.contact[c]
            bodies = {m.geom_bodyid[con.geom1], m.geom_bodyid[con.geom2]}
            if bodies & arm_bodies:
                mujoco.mj_contactForce(m, d, c, force)
                peak_contact = max(peak_contact, abs(force[0]))
                if first_arm_contact is None:
                    first_arm_contact = round(d.time - t0, 3)
    return {"fell": tilt_deg(m, d, trunk, start) > 60, "final_tilt_deg": round(tilt_deg(m, d, trunk, start), 1),
            "watch_acted_s": None if acted_at is None else round(acted_at, 3),
            "arm_meets_floor_s": first_arm_contact,
            "gear_Nm": {j: round(v, 3) for j, v in peak_gear.items()},
            "largest_gear_share_of_stall": round(max(peak_gear.values()) / STALL_NM, 2),
            "fastest_rad_s": {j: round(v, 2) for j, v in peak_speed.items()},
            "back_emf_V": round(KT * max(peak_speed.values()), 1),
            "arm_contact_N": round(peak_contact, 1)}


CONTACTS = {"default": 0.02, "stiffer": 0.01}           # MuJoCo's contact time constant, s (its default, and half)


def main():
    m = load()
    limits = torque_limits()
    results, summary = {}, {}
    for contact, timeconst in CONTACTS.items():
        m.geom_solref[:, 0] = timeconst
        print(f"contacts: {contact} (time constant {timeconst} s)")
        for sname, stance in stances().items():
            for direction in DIRECTIONS:
                for option in OPTIONS:
                    r = run(m, stance, option, direction, limits)
                    results[f"{contact}/{sname}/{direction}/{option}"] = r
                    print(f"  {sname:8s} {direction:8s} {option:8s} " + (
                        r["error"] if "error" in r else
                        f"fell {str(r['fell']):5s} watch {r['watch_acted_s']} s, arm on floor {r['arm_meets_floor_s']} s, "
                        f"largest gear torque {r['largest_gear_share_of_stall']:.2f} x stall "
                        f"({max(r['gear_Nm'], key=r['gear_Nm'].get)}), fastest {max(r['fastest_rad_s'].values()):.1f} rad/s "
                        f"({r['back_emf_V']} V), arm contact {r['arm_contact_N']} N"), flush=True)
        summary[contact] = {}
        for option in OPTIONS:
            runs = [r for k, r in results.items() if k.startswith(contact + "/") and k.endswith("/" + option) and "error" not in r]
            summary[contact][option] = {
                "runs": len(runs),
                "largest_gear_Nm": {j: max(r["gear_Nm"][j] for r in runs) for j in ARM},
                "largest_gear_share_of_stall": max(r["largest_gear_share_of_stall"] for r in runs),
                "median_gear_share_of_stall": round(float(np.median([r["largest_gear_share_of_stall"] for r in runs])), 2),
                "fastest_rad_s": max(max(r["fastest_rad_s"].values()) for r in runs),
                "largest_arm_contact_N": max(r["arm_contact_N"] for r in runs),
            }
    print()
    print("Per option, over both stances and four directions: the largest torque through an arm servo's gears")
    print(f"{'contacts':9s} {'option':9s} {'worst /stall':>12s} {'median /stall':>13s} {'fastest rad/s':>13s} {'arm contact N':>13s}")
    for contact, by_option in summary.items():
        for option, s in by_option.items():
            print(f"{contact:9s} {option:9s} {s['largest_gear_share_of_stall']:12.2f} {s['median_gear_share_of_stall']:13.2f} "
                  f"{s['fastest_rad_s']:13.1f} {s['largest_arm_contact_N']:13.1f}")
    out = {"model": "hollow/robot.xml", "push_N": PUSH_N, "push_s": PUSH_S, "fall_deg": FALL_DEG, "low_limit": LOW_LIMIT,
           "stall_Nm": round(STALL_NM, 3), "torque_limits": TORQUE_LIMITS, "contacts_time_constant_s": CONTACTS,
           "summary": summary, "results": results}
    (HERE / "falls.json").write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8", newline="\n")


if __name__ == "__main__":
    sys.exit(main())
