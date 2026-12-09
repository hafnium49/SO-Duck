"""Accuracy budget for the tool point: the pickup and the worst covered target.

    python spikes/accuracy/budget.py                    # the table at the nominal settings
    python spikes/accuracy/budget.py --servo datasheet  # softer servos; also: --servo stiff, bam-m1
    python spikes/accuracy/budget.py --arm-p 32 --offset-steps 4 --backlash-deg 1.0 ...
    python spikes/accuracy/budget.py --sweep            # the sensitivity table of REPORT.md

Needs spikes/accuracy/compliance.json (compliance.py). Writes budget.json, targets_budget.csv
and, with --sweep, sweep.json, all in spikes/accuracy/.

Every term is mapped to the tool point through the model hollow/robot.xml (a copy in
spikes/accuracy/model/) at the posture, with the left sole on its anchor as the base and the
right sole held on its anchor as a constraint, as the study's placements and FK do:

- Joint terms. A joint whose actual angle differs from its command by e_i moves the tool by
  J_tool P e, where P keeps both soles on their anchors. The legs form a closed chain through
  the floor; P is the least-energy correction with each servo a spring of stiffness K_i, so
  P = I - K^-1 Jc^T (Jc K^-1 Jc^T)^-1 Jc. Arm joints are not in the chain and pass unchanged.
- Sag: e = K^-1 tau, with tau the gravity torque from the model's masses (and the payload
  at the tool point) by finite differences of the potential energy.
- Bounded terms (offset, backlash, dead band, friction band): each joint anywhere in +-b_i;
  the worst case is the largest |sum s_i b_i J_tool P e_i| over all sign choices.
- Mount and link flex: the seat compliance of compliance.json under the weight that the part
  carries in this posture, in the part's frame.
- Foot placement: the robot set down as one body with each sole within foot_mm of its anchor
  and turned by up to foot_deg about the vertical (the budget row). Each sole moved on its
  own by the same tolerance is reported apart, because the legs must then bend to close the
  chain (linearised, least energy; the worst case is re-solved without linearising by moving
  pose_test.ANCHOR, as the study's code places the legs).
"""

import argparse
import csv
import json
from dataclasses import asdict, dataclass, replace

import numpy as np
from scipy.spatial.transform import Rotation

import common

import pose_test
import postures
import params
import screen

G = 9.81
STEP_RAD = 2 * np.pi / 4096
LEGS = slice(0, 10)
ARM = slice(10, 16)
OUT = common.SPIKE

# --- Values from sources (see REPORT.md, Sources) -------------------------------------
# Rhoban BAM, bam/feetech/actuator.py: duty = error_rad * kp * error_gain * error_gain_ratio;
# volts = vin * duty; vin 7.4 V. Identified 7.4 V STS3215 parameters: bam/params/feetech_sts3215_7_4V.
BAM_ERROR_GAIN = 0.166
BAM_VIN = 7.4
BAM = {
    "bam-m6": dict(kt=1.2753202369175398, R=2.753421214375944, ratio=1.1616979929275297),
    "bam-m1": dict(kt=1.1776311631627974, R=2.478681934101461, ratio=1.0049367060648848),
}
# BAM m6 friction parameters (same file), N m and N m per N m of load.
M6_FRICTION = dict(base=0.0533134815909817, stribeck=4.257322248151969e-05,
                   motor=0.044912012282132555, external=0.24355483356616028,
                   motor_stribeck=0.00012448975632695385, external_stribeck=0.1422905635963302,
                   motor_quad=0.007594943296670792, external_quad=0.00340408727365082)
# Waveshare ST3215 wiki: 19.5 kg.cm stall at 7.4 V, gear backlash <= 0.5 deg, 360/4096 per step.
STALL_NM = 19.5 * 9.80665 / 100
# Waveshare ST servo memory table: dead zones (addresses 26, 27) default 1 step each.
DEADBAND_STEPS_DEFAULT = 1


@dataclass(frozen=True)
class Settings:
    arm_p: float = 16          # LeRobot's SO-101 follower setting, DESIGN 7.4
    leg_p: float = 30          # upstream runtime's legs, DESIGN section 5
    servo: str = "bam-m6"      # bam-m6 (nominal), bam-m1, datasheet (soft), stiff (dead band and stall)
    payload_g: float = 50.0    # the walking work's first look
    offset_steps: float = 2.0  # calibration left within this many steps per joint (assumed)
    backlash_deg: float = 0.5  # Waveshare: gear backlash <= 0.5 deg
    deadband_steps: float = DEADBAND_STEPS_DEFAULT
    friction: bool = True      # BAM m6 static friction band
    legs_in_joint_terms: bool = True
    foot_mm: float = 5.0
    foot_deg: float = 3.0
    flex_residual: float = 0.5  # corrected budget: share of the flex left after feed-forward from the FEM (assumed)


def k_per_p(servo):
    """Joint stiffness per unit of the firmware's P, N m per rad."""
    if servo in BAM:
        b = BAM[servo]
        return BAM_VIN * b["kt"] / b["R"] * BAM_ERROR_GAIN * b["ratio"]
    if servo == "datasheet":
        return STALL_NM * BAM_ERROR_GAIN  # full duty gives the datasheet stall torque
    raise ValueError(servo)


def stiffness_vector(s):
    """K_i in N m/rad for the 10 leg and 6 arm joints."""
    if s.servo == "stiff":  # stall torque reached one step beyond the dead band: the stiffest the loop can be
        k = STALL_NM / ((s.deadband_steps + 1) * STEP_RAD)
        return np.full(16, k)
    per = k_per_p(s.servo)
    return np.r_[np.full(10, per * s.leg_p), np.full(6, per * s.arm_p)]


def static_friction(torque):
    """BAM m6 friction at rest (Stribeck coefficient 1) for a joint holding `torque`, motor opposing load."""
    f, t = M6_FRICTION, np.abs(torque)
    linear = f["external"] + f["external_stribeck"] + f["motor"] + f["motor_stribeck"]
    return f["base"] + f["stribeck"] + linear * t + (f["external_quad"] + f["motor_quad"]) * t**2


# --- Kinematics -----------------------------------------------------------------------

def rows_frames(robot, rows, jaw_deg):
    arm = np.c_[np.rad2deg(rows[:, ARM]), np.full(len(rows), jaw_deg)]
    return robot.placements(arm, rows[:, LEGS])


def right_sole(robot, frames):
    body = robot.model.body(robot.model.jnt_bodyid[robot.model.joint("right_ankle").id]).name
    return frames[body] @ screen.legs.specs("right")[4]


def twist_jacobian(frames, h):
    """6 x 16 from frames at q+-h e_i (rows 1+2i and 2+2i): translation per rad, then rotation per rad."""
    out = np.zeros((6, 16))
    for i in range(16):
        plus, minus = frames[1 + 2 * i], frames[2 + 2 * i]
        out[:3, i] = (plus[:3, 3] - minus[:3, 3]) / (2 * h)
        out[3:, i] = Rotation.from_matrix(plus[:3, :3] @ minus[:3, :3].T).as_rotvec() / (2 * h)
    return out


def linearise(robot, q, jaw_deg, h=1e-6):
    rows = np.repeat(q[None, :16], 33, axis=0)
    for i in range(16):
        rows[1 + 2 * i, i] += h
        rows[2 + 2 * i, i] -= h
    frames, com = rows_frames(robot, rows, jaw_deg)
    tool = postures.tool(frames)
    sole = right_sole(robot, frames)
    mass = robot.model.body_subtreemass[robot.model.body("base").id]
    dcom = np.array([(com[1 + 2 * i, 2] - com[2 + 2 * i, 2]) / (2 * h) for i in range(16)])
    dtool = np.array([(tool[1 + 2 * i, 2, 3] - tool[2 + 2 * i, 2, 3]) / (2 * h) for i in range(16)])
    return dict(
        tool=tool[0], sole=sole[0], Jt=twist_jacobian(tool, h), Jc=twist_jacobian(sole, h),
        tau_robot=-mass * G * dcom, tau_per_kg=-G * dtool, mass=mass,
        left_anchor=pose_test.ANCHOR[0].copy(), right_anchor=pose_test.ANCHOR[1].copy(),
    )


def projector(Jc, K):
    kinv = 1.0 / K
    A = Jc
    middle = np.linalg.inv((A * kinv) @ A.T)
    return np.eye(16) - (kinv[:, None] * A.T) @ middle @ A


def as_mm_deg(v6):
    return 1000 * np.linalg.norm(v6[:3]), np.rad2deg(np.linalg.norm(v6[3:]))


def worst_box(cols, bounds):
    """Largest |sum s_i b_i c_i| over sign choices: (translation mm, rotation deg) and per-axis worst (mm, deg)."""
    keep = bounds > 0
    cols, bounds = cols[:, keep], bounds[keep]
    if not len(bounds):
        return 0.0, 0.0, np.zeros(3), np.zeros(3)
    n = len(bounds)
    signs = 1 - 2 * ((np.arange(2**n)[:, None] >> np.arange(n)) & 1)
    v = (signs * bounds) @ cols.T
    axis = np.abs(cols) @ bounds
    return (1000 * np.linalg.norm(v[:, :3], axis=1).max(), np.rad2deg(np.linalg.norm(v[:, 3:], axis=1).max()),
            1000 * axis[:3], np.rad2deg(axis[3:]))


# --- Flex of the printed parts ----------------------------------------------------------

def _ancestors(model, body):
    out = {body}
    while body > 0:
        body = model.body_parentid[body]
        out.add(body)
    return out


def flex(robot, q, jaw_deg, payload_kg, compliance):
    """Tool movement (6-vector, m and rad, world) from each printed part's seat compliance in this posture."""
    model, data = robot.model, robot.data
    frames, _ = rows_frames(robot, q[None, :16], jaw_deg)  # leaves data at this posture
    tool = postures.tool(frames)[0][:3, 3]
    out = {}
    for name, part in compliance.items():
        fb = model.body(part["frame_body"]).id
        R, p = data.xmat[fb].reshape(3, 3), data.xpos[fb]
        root = model.body(part["carried_from"]).id
        carried = [b for b in range(model.nbody) if root in _ancestors(model, b)]
        masses = list(model.body_mass[carried]) + [params.SERVO_KG, payload_kg]
        points = list(data.xipos[carried]) + [p + R @ (np.array(part["servo_centre_mm"]) / 1000), tool]
        masses, points = np.array(masses), np.array(points)
        com_world = masses @ points / masses.sum()
        force_local = R.T @ np.array([0, 0, -G * masses.sum()])
        com_local = 1000 * R.T @ (com_world - p)
        centroid = np.array(part["seat_centroid_mm"])
        moment = np.cross(com_local - centroid, force_local)
        motion = np.array(part["matrix"]) @ np.r_[force_local, moment]
        shift, turn = motion[:3], motion[3:]
        tool_local = 1000 * R.T @ (tool - p)
        moved = shift + np.cross(turn, tool_local - centroid)  # mm, local
        out[name] = np.r_[R @ moved / 1000, R @ turn]
    return out


# --- Foot placement ---------------------------------------------------------------------

def foot_map(lin, K):
    """6 x 6 map from (d0x, d0y, th0, d1x, d1y, th1) in m and rad to the tool twist (m, rad), linearised."""
    Jt, Jc = lin["Jt"], lin["Jc"]
    tool = lin["tool"][:3, 3]
    a0, a1 = lin["left_anchor"][:3, 3], lin["right_anchor"][:3, 3]
    z = np.array([0, 0, 1.0])
    kinv = 1.0 / K
    solve = (kinv[:, None] * Jc.T) @ np.linalg.inv((Jc * kinv) @ Jc.T)
    out = np.zeros((6, 6))
    for k in range(6):
        p = np.zeros(6)
        p[k] = 1.0
        d0, th0, d1, th1 = np.r_[p[:2], 0], p[2], np.r_[p[3:5], 0], p[5]
        rigid = np.r_[d0 + th0 * np.cross(z, tool - a0), th0 * z]
        residual = np.r_[d1 - d0 - th0 * np.cross(z, a1 - a0), (th1 - th0) * z]
        out[:, k] = rigid + Jt @ (solve @ residual)
    return out


def foot_extremes(mm, deg, n=72):
    """Every combination of the two soles at the edge of their tolerance: (n*2)^2 rows of 6."""
    phi = np.linspace(0, 2 * np.pi, n, endpoint=False)
    one = np.array([[mm / 1000 * np.cos(a), mm / 1000 * np.sin(a), s * np.deg2rad(deg)] for a in phi for s in (-1, 1)])
    i, j = np.meshgrid(np.arange(len(one)), np.arange(len(one)), indexing="ij")
    return np.c_[one[i.ravel()], one[j.ravel()]]


def foot_rigid_extremes(mm, deg, lin):
    """Rigid placements of the whole robot (both soles together) with each sole within the tolerance."""
    a0, a1 = lin["left_anchor"][:3, 3], lin["right_anchor"][:3, 3]
    mid = (a0 + a1) / 2
    th, r, a = np.meshgrid(np.deg2rad(np.linspace(-deg, deg, 25)), np.linspace(0, mm / 1000, 11),
                           np.linspace(0, 2 * np.pi, 72, endpoint=False), indexing="ij")
    th, r, a = th.ravel(), r.ravel(), a.ravel()
    d = np.c_[r * np.cos(a), r * np.sin(a), np.zeros_like(r)]
    z = np.array([0, 0, 1.0])
    s0 = d + th[:, None] * np.cross(z, a0 - mid)
    s1 = d + th[:, None] * np.cross(z, a1 - mid)
    ok = np.maximum(np.linalg.norm(s0, axis=1), np.linalg.norm(s1, axis=1)) <= mm / 1000 + 1e-12
    return np.c_[s0[:, :2], th, s1[:, :2], th][ok]


def planar(anchor, dx, dy, th):
    """An anchor moved on the floor by (dx, dy) and turned by th about the vertical through its origin."""
    turn = np.eye(4)
    turn[:3, :3] = Rotation.from_rotvec([0, 0, th]).as_matrix()
    about = np.eye(4)
    about[:3, 3] = anchor[:3, 3]
    move = np.eye(4)
    move[:3, 3] = [dx, dy, 0]
    return move @ about @ turn @ np.linalg.inv(about) @ anchor


def foot_resolve(robot, q, jaw_deg, p, K, iterations=8):
    """Move both anchors by p, re-solve the legs for least energy with the arm held; tool twist (m, rad)."""
    nominal = pose_test.ANCHOR.copy()
    frames0, _ = rows_frames(robot, q[None, :16], jaw_deg)
    tool0 = postures.tool(frames0)[0]
    try:
        pose_test.ANCHOR = np.stack([planar(nominal[0], *p[:3]), planar(nominal[1], *p[3:])])
        x = q[:16].copy()
        kinv = 1.0 / K
        for _ in range(iterations):
            lin = linearise(robot, x, jaw_deg)
            sole, want = lin["sole"], pose_test.ANCHOR[1]
            err = np.r_[want[:3, 3] - sole[:3, 3], Rotation.from_matrix(want[:3, :3] @ sole[:3, :3].T).as_rotvec()]
            Jc = lin["Jc"]
            x = x + (kinv[:, None] * Jc.T) @ np.linalg.solve((Jc * kinv) @ Jc.T, err)
        frames, _ = rows_frames(robot, x[None], jaw_deg)
        tool = postures.tool(frames)[0]
        sole = right_sole(robot, frames)[0]
        closure = 1000 * np.linalg.norm(sole[:3, 3] - pose_test.ANCHOR[1][:3, 3])
    finally:
        pose_test.ANCHOR = nominal
    move = np.r_[tool[:3, 3] - tool0[:3, 3], Rotation.from_matrix(tool[:3, :3] @ tool0[:3, :3].T).as_rotvec()]
    return move, closure, np.rad2deg(np.abs(x - q[:16]).max())


# --- The budget for one posture ---------------------------------------------------------

def analyse(robot, q, jaw_deg, residual, s, compliance, exact_feet=False):
    """Every term for one posture, as {term: {...}} with mm and deg, empty and loaded where it applies."""
    K = stiffness_vector(s)
    lin = linearise(robot, q, jaw_deg)
    P = projector(lin["Jc"], K)
    cols = lin["Jt"] @ P
    terms = {}
    payload = s.payload_g / 1000
    sets = {"arm": np.r_[np.zeros(10), np.ones(6)], "legs": np.r_[np.ones(10), np.zeros(6)] * s.legs_in_joint_terms}

    # deterministic: flex and sag
    for label, kg in (("empty", 0.0), ("loaded", payload)):
        parts = flex(robot, q, jaw_deg, kg, compliance)
        tau = lin["tau_robot"] + kg * lin["tau_per_kg"]
        dq = P @ (tau / K)
        torque = K * dq  # what each servo holds
        for name, mask in sets.items():
            v = lin["Jt"] @ (dq * mask)
            terms.setdefault(f"sag_{name}", {})[label] = v
            bounds = mask * static_friction(torque) / K
            terms.setdefault(f"friction_{name}", {})[label] = bounds if s.friction else bounds * 0
        terms.setdefault("mount_flex", {})[label] = parts["neck_socket_mount"]
        terms.setdefault("links_flex", {})[label] = parts["elbow_to_forearm_roll"] + parts["forearm_roll_to_wrist"]
        terms.setdefault("torques", {})[label] = torque

    rows = {}
    for name in ("mount_flex", "links_flex", "sag_arm", "sag_legs"):
        r = {}
        for label in ("empty", "loaded"):
            v = terms[name][label]
            mm, deg = as_mm_deg(v)
            r[label] = dict(mm=mm, deg=deg, axis_mm=(1000 * np.abs(v[:3])).tolist(), axis_deg=np.rad2deg(np.abs(v[3:])).tolist(),
                            vector_mm=(1000 * v[:3]).tolist())
        rows[name] = r
    for name in ("friction_arm", "friction_legs"):
        r = {}
        for label in ("empty", "loaded"):
            mm, deg, amm, adeg = worst_box(cols, terms[name][label])
            r[label] = dict(mm=mm, deg=deg, axis_mm=amm.tolist(), axis_deg=adeg.tolist())
        rows[name] = r
    for name, size in (("deadband", s.deadband_steps * STEP_RAD), ("backlash", np.deg2rad(s.backlash_deg)),
                       ("offset", s.offset_steps * STEP_RAD)):
        for part, mask in sets.items():
            mm, deg, amm, adeg = worst_box(cols, mask * size)
            row = dict(mm=mm, deg=deg, axis_mm=amm.tolist(), axis_deg=adeg.tolist())
            rows[f"{name}_{part}"] = {"empty": row, "loaded": row}

    # feet. The budget row is a rigid placement of the whole robot (its legs set where one sole is
    # from the other); the soles moved independently are reported apart (see REPORT.md).
    A = foot_map(lin, K)
    rigid_rows = foot_rigid_extremes(s.foot_mm, s.foot_deg, lin)
    rigid = rigid_rows @ A.T
    rmm = 1000 * np.linalg.norm(rigid[:, :3], axis=1)
    k = int(rmm.argmax())
    foot = dict(mm=float(rmm.max()), deg=float(np.rad2deg(np.linalg.norm(rigid[:, 3:], axis=1).max())),
                axis_mm=(1000 * np.abs(rigid[:, :3]).max(0)).tolist(), axis_deg=np.rad2deg(np.abs(rigid[:, 3:]).max(0)).tolist(),
                worst_rigid=rigid_rows[k].tolist())
    combos = foot_extremes(s.foot_mm, s.foot_deg)
    moves = combos @ A.T
    mm = 1000 * np.linalg.norm(moves[:, :3], axis=1)
    j = int(mm.argmax())
    small = foot_extremes(1.0, 0.5) @ A.T
    foot.update(independent_mm=float(mm.max()), independent_deg=float(np.rad2deg(np.linalg.norm(moves[:, 3:], axis=1).max())),
                independent_axis_mm=(1000 * np.abs(moves[:, :3]).max(0)).tolist(), worst_independent=combos[j].tolist(),
                independent_1mm_halfdeg_mm=float(1000 * np.linalg.norm(small[:, :3], axis=1).max()))
    if exact_feet:
        move, closure, legs = foot_resolve(robot, q, jaw_deg, rigid_rows[k], K)
        foot.update(rigid_resolved_mm=float(1000 * np.linalg.norm(move[:3])), rigid_leg_change_deg=float(legs))
        move, closure, legs = foot_resolve(robot, q, jaw_deg, combos[j], K)
        foot.update(independent_resolved_mm=float(1000 * np.linalg.norm(move[:3])),
                    independent_resolved_deg=float(np.rad2deg(np.linalg.norm(move[3:]))),
                    independent_closure_mm=float(closure), independent_leg_change_deg=float(legs))
    rows["feet"] = {"empty": foot, "loaded": foot}
    rows["ik_residual"] = {lab: dict(mm=residual[0], deg=residual[1], axis_mm=list(residual[2]), axis_deg=[0, 0, 0])
                           for lab in ("empty", "loaded")}
    for key, weights in (("sum", RAW), ("corrected", corrected_weights(s))):
        for label in ("empty", "loaded"):
            names = [n for n in weights if weights[n] > 0]
            w = np.array([weights[n] for n in names])
            mm = w * np.array([rows[n][label]["mm"] for n in names])
            deg = w * np.array([rows[n][label]["deg"] for n in names])
            axis = w[:, None] * np.array([rows[n][label]["axis_mm"] for n in names])
            turn = w[:, None] * np.array([rows[n][label]["axis_deg"] for n in names])
            rows.setdefault(key, {})[label] = dict(worst_mm=float(mm.sum()), rss_mm=float(np.sqrt((mm**2).sum())),
                                                   worst_deg=float(deg.sum()), rss_deg=float(np.sqrt((deg**2).sum())),
                                                   worst_axis_mm=axis.sum(0).tolist(), rss_axis_mm=np.sqrt((axis**2).sum(0)).tolist(),
                                                   worst_axis_deg=turn.sum(0).tolist(), rss_axis_deg=np.sqrt((turn**2).sum(0)).tolist())
    rows["_servo_torques_empty"] = terms["torques"]["empty"].tolist()
    rows["_servo_torques_loaded"] = terms["torques"]["loaded"].tolist()
    rows["_stiffness"] = K.tolist()
    return rows


def pickup_posture(frame=30):
    q = postures.read_pickup()[frame]
    want = postures.pickup_path()[frame]
    return q[:16], np.rad2deg(q[16]), want


def residual_of(robot, q, jaw_deg, want):
    frames, _ = rows_frames(robot, q[None, :16], jaw_deg)
    got = postures.tool(frames)[0]
    mm, deg = postures.offsets(got[None], want[None])
    return float(mm[0]), float(deg[0]), (1000 * np.abs(got[:3, 3] - want[:3, 3])).tolist()


def covered_targets(robot):
    q, _ = postures.read_targets()
    reached = np.ones(96, bool)
    reached[list(postures.UNREACHED)] = False
    inside = postures.within_limit(robot, q)
    assert np.flatnonzero(reached & ~inside).tolist() == list(postures.OVER_LIMIT)
    return q, np.flatnonzero(reached & inside)


def run(robot, s, compliance, all_targets=True, exact_feet=True):
    q, jaw, want = pickup_posture()
    pickup = analyse(robot, q, jaw, residual_of(robot, q, jaw, want), s, compliance, exact_feet)
    tq, covered = covered_targets(robot)
    _, _, wanted = postures.target_frames()
    per = {}
    for t in covered:
        per[int(t)] = analyse(robot, tq[t], 0.0, residual_of(robot, tq[t], 0.0, wanted[t]), s, compliance)
    worst = max(per, key=lambda t: per[t]["sum"]["loaded"]["worst_mm"])
    per[worst] = analyse(robot, tq[worst], 0.0, residual_of(robot, tq[worst], 0.0, wanted[worst]), s, compliance, exact_feet)
    return pickup, per, worst


TERMS = [
    ("ik_residual", "Solver residual of the stored posture"),
    ("mount_flex", "Mount flex"),
    ("links_flex", "Printed links' flex"),
    ("sag_arm", "Arm joint sag"),
    ("sag_legs", "Leg joint sag"),
    ("friction_arm", "Arm gear friction band"),
    ("friction_legs", "Leg gear friction band"),
    ("deadband_arm", "Arm dead band"),
    ("deadband_legs", "Leg dead band"),
    ("backlash_arm", "Arm backlash"),
    ("backlash_legs", "Leg backlash"),
    ("offset_arm", "Arm offset error"),
    ("offset_legs", "Leg offset error"),
    ("feet", "Foot placement"),
]


RAW = {key: 1.0 for key, _ in TERMS}


def corrected_weights(s):
    """The corrected budget: the program reads every joint back once the posture has settled and
    re-solves the arm for the measured posture (DESIGN 7.6 already reads the legs to locate the feet).
    Sag, friction band and dead band are then replaced by the read-back's resolution, carried by the
    dead-band rows (one step per joint). Flex is not seen by the encoders; it is fed forward from the
    FEM, leaving flex_residual of it. Offsets, backlash and feet are not corrected."""
    w = dict(RAW)
    for key in ("sag_arm", "sag_legs", "friction_arm", "friction_legs"):
        w[key] = 0.0
    w["mount_flex"] = w["links_flex"] = s.flex_residual
    return w


def cell(row, both=True):
    e, l = row["empty"], row["loaded"]
    if both and (abs(e["mm"] - l["mm"]) > 0.005 or abs(e["deg"] - l["deg"]) > 0.005):
        return f"{e['mm']:.2f} / {l['mm']:.2f} mm, {e['deg']:.2f} / {l['deg']:.2f} deg"
    return f"{e['mm']:.2f} mm, {e['deg']:.2f} deg"


def table(pickup, target_rows, worst, s):
    lines = [f"Settings: {json.dumps(asdict(s))}",
             f"| Term | Pickup (frame 30) | Target {worst} |", "| --- | --- | --- |"]
    for key, label in TERMS:
        lines.append(f"| {label} | {cell(pickup[key])} | {cell(target_rows[key])} |")
    for key, name in (("sum", "Sum"), ("corrected", "Corrected sum")):
        for label in ("empty", "loaded"):
            a, b = pickup[key][label], target_rows[key][label]
            lines.append(f"| {name}, worst case, {label} | {a['worst_mm']:.1f} mm, {a['worst_deg']:.2f} deg | {b['worst_mm']:.1f} mm, {b['worst_deg']:.2f} deg |")
            lines.append(f"| {name}, root-sum-square, {label} | {a['rss_mm']:.1f} mm, {a['rss_deg']:.2f} deg | {b['rss_mm']:.1f} mm, {b['rss_deg']:.2f} deg |")
    for key in ("sum", "corrected"):
        a = pickup[key]["empty"]
        lines.append(f"Pickup, {key}, empty, per world axis x y z (mm): worst " + " ".join(f"{v:.2f}" for v in a["worst_axis_mm"])
                     + ", root-sum-square " + " ".join(f"{v:.2f}" for v in a["rss_axis_mm"]))
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    for field, value in asdict(Settings()).items():
        kind = (lambda x: x.lower() in ("1", "true", "yes")) if isinstance(value, bool) else type(value)
        parser.add_argument("--" + field.replace("_", "-"), type=kind, default=value)
    parser.add_argument("--sweep", action="store_true", help="also run the sensitivity cases")
    args = vars(parser.parse_args())
    sweep = args.pop("sweep")
    s = Settings(**args)
    compliance = json.loads((OUT / "compliance.json").read_text())
    robot = common.robot()
    pickup, per, worst = run(robot, s, compliance)
    print(table(pickup, per[worst], worst, s))
    by_rss = max(per, key=lambda t: per[t]["sum"]["loaded"]["rss_mm"])
    print(f"Worst covered target by the loaded worst-case sum: {worst}; by the loaded root-sum-square: {by_rss}")
    for name, rows in (("pickup", pickup), (f"target {worst}", per[worst])):
        f = rows["feet"]["empty"]
        print(f"Feet, {name}: rigid placement {f['mm']:.2f} mm, {f['deg']:.2f} deg (re-solved {f['rigid_resolved_mm']:.2f} mm, legs change "
              f"{f['rigid_leg_change_deg']:.3f} deg); soles moved independently: linear {f['independent_mm']:.1f} mm, re-solved "
              f"{f['independent_resolved_mm']:.1f} mm, {f['independent_resolved_deg']:.1f} deg, legs change {f['independent_leg_change_deg']:.1f} deg; "
              f"independent within 1 mm and 0.5 deg: {f['independent_1mm_halfdeg_mm']:.1f} mm")
    with (OUT / "targets_budget.csv").open("w", newline="") as handle:
        out = csv.writer(handle, lineterminator="\n")
        out.writerow(["target", "worst_mm_empty", "rss_mm_empty", "worst_mm_loaded", "rss_mm_loaded", "worst_deg_loaded", "rss_deg_loaded"]
                     + [f"{k}_mm_loaded" for k, _ in TERMS])
        for t, rows in sorted(per.items()):
            e, l = rows["sum"]["empty"], rows["sum"]["loaded"]
            out.writerow([t, f"{e['worst_mm']:.3f}", f"{e['rss_mm']:.3f}", f"{l['worst_mm']:.3f}", f"{l['rss_mm']:.3f}",
                          f"{l['worst_deg']:.3f}", f"{l['rss_deg']:.3f}"] + [f"{rows[k]['loaded']['mm']:.3f}" for k, _ in TERMS])
    clearance = {"raw_axes_mm": pickup["sum"]["empty"]["worst_axis_mm"], "corrected_axes_mm": pickup["corrected"]["empty"]["worst_axis_mm"],
                 "raw_rss_axes_mm": pickup["sum"]["empty"]["rss_axis_mm"], "corrected_rss_axes_mm": pickup["corrected"]["empty"]["rss_axis_mm"]}
    (OUT / "budget.json").write_text(json.dumps({"settings": asdict(s), "pickup": pickup, "worst_target": worst,
                                                 "worst_target_rows": per[worst], "worst_by_rss": by_rss,
                                                 "pickup_clearance": clearance}, indent=1, default=float))
    if sweep:
        cases = {
            "nominal": s,
            "servo datasheet (soft)": replace(s, servo="datasheet"),
            "servo bam-m1": replace(s, servo="bam-m1"),
            "servo stiff (dead band and stall bound)": replace(s, servo="stiff"),
            "arm P 32": replace(s, arm_p=32),
            "no friction band": replace(s, friction=False),
            "no backlash (encoder at the output)": replace(s, backlash_deg=0.0),
            "backlash 1.0 deg": replace(s, backlash_deg=1.0),
            "offset 1 step": replace(s, offset_steps=1),
            "offset 4 steps": replace(s, offset_steps=4),
            "offset 8 steps": replace(s, offset_steps=8),
            "feet 2 mm, 1 deg": replace(s, foot_mm=2, foot_deg=1),
            "feet 1 mm, 0.5 deg": replace(s, foot_mm=1, foot_deg=0.5),
            "feet exact": replace(s, foot_mm=0, foot_deg=0),
            "feet 1 mm, 0.5 deg, no backlash": replace(s, foot_mm=1, foot_deg=0.5, backlash_deg=0.0),
            "arm joints only (legs ideal)": replace(s, legs_in_joint_terms=False),
            "payload 100 g": replace(s, payload_g=100),
        }
        results = {}
        for name, case in cases.items():
            q, jaw, want = pickup_posture()
            p = analyse(robot, q, jaw, residual_of(robot, q, jaw, want), case, compliance)
            tq, _ = postures.read_targets()
            _, _, wanted = postures.target_frames()
            t = analyse(robot, tq[worst], 0.0, residual_of(robot, tq[worst], 0.0, wanted[worst]), case, compliance)
            results[name] = {"pickup": p["sum"], "target": t["sum"], "pickup_corrected": p["corrected"], "target_corrected": t["corrected"],
                             "pickup_sag_arm": p["sag_arm"], "target_sag_arm": t["sag_arm"], "settings": asdict(case)}
            for key in ("sum", "corrected"):
                a, b = p[key], t[key]
                print(f"{name} [{key}]: pickup worst {a['empty']['worst_mm']:.1f}/{a['loaded']['worst_mm']:.1f} mm, rss {a['empty']['rss_mm']:.1f}/{a['loaded']['rss_mm']:.1f} mm; "
                      f"target {worst} worst {b['empty']['worst_mm']:.1f}/{b['loaded']['worst_mm']:.1f} mm, rss {b['empty']['rss_mm']:.1f}/{b['loaded']['rss_mm']:.1f} mm; "
                      f"pickup per axis x y z, worst {np.round(a['empty']['worst_axis_mm'], 1).tolist()} mm, rss {np.round(a['empty']['rss_axis_mm'], 1).tolist()} mm", flush=True)
        (OUT / "sweep.json").write_text(json.dumps(results, indent=1, default=float))


if __name__ == "__main__":
    main()
