"""Arm kinematics, a damped least-squares jog solver and a conservative guard, in NumPy only.

This is the part that runs on the Raspberry Pi. It imports nothing but NumPy and the
standard library. Its numbers (frames, capsules, polytopes, masses) come from
data/guard_data.json, which spikes/ik_guard/fit_guard.py writes offline from
hollow/robot.xml and its meshes.

This file is spikes/ik_guard/armguard.py with one addition, in Jogger: max_change limits
how much each joint's step may change from one call to the next, so that free control keeps
the program's acceleration limit. With it, a joint slows before it reaches a limit, a step is
taken only if the arm could still brake to a stop on a path the guard accepts, and a refused
step brakes along the last one when that is clear instead of stopping dead. With
max_change=None, Jogger is the spike's.
Arm, the guard itself, gives the spike's answers to the last digits, and tests/test_arm.py
compares it with the spike's file. The products it needs most are written out, because a small
array's np.cross or np.clip costs the Pi more than the sum itself.

Units: metres, radians, kilograms, newton metres. Every vector is in the frame of the
Duck's trunk (body trunk_assembly of hollow/robot.xml) unless named otherwise.

Arm bodies, index 0..6: shoulder yaw link, shoulder pitch link (upper arm), elbow link
(forearm), forearm roll link, wrist flex link, gripper, moving jaw. Joints 0..5 turn
bodies 0..5; the jaw joint turns body 6.
"""

import base64
import json
import math
import zlib

import numpy as np

G = 9.81


def _rz(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array(((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0)))


def rotvec_to_matrix(w):
    """Rodrigues: rotation matrix of a rotation vector."""
    x, y, z = float(w[0]), float(w[1]), float(w[2])
    angle = math.sqrt(x * x + y * y + z * z)
    if angle < 1e-12:
        return np.array(((1.0, -z, y), (z, 1.0, -x), (-y, x, 1.0)))
    x, y, z = x / angle, y / angle, z / angle
    c, s = math.cos(angle), math.sin(angle)
    C = 1.0 - c
    return np.array((
        (c + x * x * C, x * y * C - z * s, x * z * C + y * s),
        (y * x * C + z * s, c + y * y * C, y * z * C - x * s),
        (z * x * C - y * s, z * y * C + x * s, c + z * z * C),
    ))


def matrix_to_rotvec(R):
    """Rotation vector of a rotation matrix (angle below pi)."""
    cos = max(-1.0, min(1.0, (R[0, 0] + R[1, 1] + R[2, 2] - 1.0) / 2.0))
    angle = math.acos(cos)
    v = np.array((R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]))
    if angle < 1e-9:
        return 0.5 * v
    if angle > math.pi - 1e-6:  # near a half turn R = 2uu' - I, so R + I has columns along u
        k = int(np.argmax(np.diag(R)))
        axis = R[:, k] + np.eye(3)[k]
        return angle * axis / np.linalg.norm(axis)
    return angle / (2.0 * math.sin(angle)) * v


def _and(x, last):
    return np.concatenate((x, (last,)))


def _unit(x):
    return np.minimum(np.maximum(x, 0.0), 1.0)


def segment_distances(p1, q1, p2, q2):
    """Distance between segments p1-q1 and p2-q2, row by row (Ericson, Real-Time Collision Detection, 5.1.9)."""
    d1 = q1 - p1
    d2 = q2 - p2
    r = p1 - p2
    a = np.einsum("ij,ij->i", d1, d1)
    e = np.einsum("ij,ij->i", d2, d2)
    f = np.einsum("ij,ij->i", d2, r)
    c = np.einsum("ij,ij->i", d1, r)
    b = np.einsum("ij,ij->i", d1, d2)
    denom = a * e - b * b
    apart = denom > 1e-18
    s = np.where(apart, _unit((b * f - c * e) / np.where(apart, denom, 1.0)), 0.0)
    t = (b * s + f) / e
    low, high = t < 0.0, t > 1.0
    s = np.where(low, _unit(-c / a), np.where(high, _unit((b - c) / a), s))
    t = _unit(t)
    gap = (p1 + d1 * s[:, None]) - (p2 + d2 * t[:, None])
    return np.sqrt(np.einsum("ij,ij->i", gap, gap))


def hull_2d(points):
    """Convex hull of 2D points, counter-clockwise (Andrew's monotone chain)."""
    pts = sorted(set(map(tuple, np.round(points, 12))))
    if len(pts) < 3:
        return np.array(pts)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1])


class Arm:
    """Forward kinematics and Jacobian of the arm, and the guard. Build with Arm(json.load(...))."""

    def __init__(self, data):
        arm = data["arm"]
        self.Rf = np.array(arm["R"])  # (6,3,3) joint body in its parent at angle zero
        self.pf = np.array(arm["p"])  # (6,3)
        self.tool_R, self.tool_p = np.array(arm["tool_R"]), np.array(arm["tool_p"])
        self.jaw_R, self.jaw_p = np.array(arm["jaw_R"]), np.array(arm["jaw_p"])
        self.low = np.radians(arm["low_deg"])
        self.high = np.radians(arm["high_deg"])
        self.jaw_low, self.jaw_high = math.radians(arm["jaw_low_deg"]), math.radians(arm["jaw_high_deg"])
        self.band = np.radians(arm["wrist_roll_band_deg"])  # wrist roll may not enter this interval
        mass = data["mass"]
        self.m = np.array(mass["arm_m"])  # (7,)
        self.c = np.array(mass["arm_c"])  # (7,3) centres of mass in each body's frame
        self.fixed_m, self.fixed_c = mass["fixed_m"], np.array(mass["fixed_c"])
        self.payload = mass["payload_kg"]
        self.limit_empty, self.limit_loaded = mass["baseline_Nm"]
        self.margin_min = mass["margin_min"]
        legs = data["legs"]
        self.leg_R, self.leg_p = np.array(legs["R"]), np.array(legs["p"])  # (10,3,3), (10,3)
        self.leg_m, self.leg_c = np.array(legs["m"]), np.array(legs["c"])
        self.site = [np.array(legs["site_left"]), np.array(legs["site_right"])]  # foot body -> sole frame
        self.sole = [np.array(legs["sole_left"]), np.array(legs["sole_right"])]  # sole points in the foot body
        self.anchor_left = np.array(legs["anchor_left"])  # world <- left sole frame, as the study plants it
        caps = data["caps"]
        self.cap_body = np.array(caps["body"], dtype=int)
        self.cap_ends = np.concatenate([np.array(caps["a"]), np.array(caps["b"])])  # (2N,3)
        self.cap_ends_body = np.concatenate([self.cap_body, self.cap_body])
        self.cap_r = np.array(caps["r"])
        self.ncap = len(self.cap_r)
        self.moves = np.arange(7)[None, :] <= np.where(self.cap_body == 6, 5, self.cap_body)[:, None]  # the joints that move each capsule
        self.moves[:, 6] = self.cap_body == 6
        polys = data["polys"]
        self.poly_names = [p["name"] for p in polys]
        self.poly_frame = [p["frame"] for p in polys]  # "trunk" or a leg body index
        self.poly_n = [np.array(p["n"]) for p in polys]
        self.poly_d = [np.array(p["d"]) for p in polys]
        self.nplanes = len(self.poly_d[0])
        allowed = np.ones((self.ncap, len(polys)), bool)
        for body, name in data["skip_poly"]:
            allowed[self.cap_body == body, self.poly_names.index(name)] = False
        self.allowed = allowed
        pairs = np.array(data["pairs_arm"], dtype=int)
        self.pair_i, self.pair_j = pairs[:, 0], pairs[:, 1]
        # Bodies two joints apart: exact distance tables over the two joints between them (near_pairs.py).
        near = data.get("near", [])
        self.n_near = len(near)
        tables = [np.frombuffer(zlib.decompress(base64.b64decode(t["data"])), dtype="<u2").astype(float) * 1e-5 for t in near]
        self.near_table = np.concatenate(tables) if tables else np.zeros(0)
        self.near_offset = np.cumsum([0] + [len(t) for t in tables])[:-1].astype(int)
        self.near_joints = np.array([t["joints"] for t in near], dtype=int).reshape(-1, 2)  # 6 is the jaw
        self.near_low = np.array([t["low"] for t in near], dtype=float).reshape(-1, 2)
        self.near_step = np.array([t["step"] for t in near], dtype=float)
        self.near_n = np.array([t["shape"] for t in near], dtype=int).reshape(-1, 2)
        self.near_lever = np.array([t["lever"] for t in near], dtype=float).reshape(-1, 2)
        near_bodies = np.array([t["bodies"] for t in near], dtype=int).reshape(-1, 2)
        # The two bodies behind each entry of the guard's arm-against-itself distances: capsule pairs, then tables.
        self.between_bodies = np.r_[np.c_[self.cap_body[self.pair_i], self.cap_body[self.pair_j]], near_bodies]
        self.set_stance(np.array(data["reference_legs"]))

    # ------------------------------------------------------------------ legs held
    def set_stance(self, legs):
        """Fix everything that depends only on the 10 held leg angles: called once when the legs are taken over."""
        frames = []
        for side in range(2):
            R, p = np.eye(3), np.zeros(3)
            for k in range(5):
                i = 5 * side + k
                p = p + R @ self.leg_p[i]
                R = R @ self.leg_R[i] @ _rz(legs[i])
                frames.append((R, p))
        self.leg_frames = frames
        # Where the robot stands: the left sole frame sits on its anchor, as in the study.
        sole_frames = []
        for side in range(2):
            R, p = frames[5 * side + 4]
            S = np.eye(4)
            S[:3, :3], S[:3, 3] = R @ self.site[side][:3, :3], R @ self.site[side][:3, 3] + p
            sole_frames.append(S)
        world = self.anchor_left @ np.linalg.inv(sole_frames[0])  # world <- trunk
        self.up = world[2, :3].copy()  # the world's up, in the trunk frame
        self.height = world[2, 3]  # height of the trunk origin above the floor
        # Support polygon: both soles, projected along up.
        basis = np.linalg.svd(self.up[None, :])[2][1:]  # two unit vectors normal to up
        self.basis = basis
        points = []
        for side in range(2):
            R, p = frames[5 * side + 4]
            points.append(self.sole[side] @ R.T + p)
        hull = hull_2d(np.concatenate(points) @ basis.T)
        edges = np.roll(hull, -1, axis=0) - hull
        normals = np.c_[edges[:, 1], -edges[:, 0]]
        normals /= np.linalg.norm(normals, axis=1)[:, None]
        self.support_n, self.support_d = normals, -np.einsum("ij,ij->i", normals, hull)  # n.x + d <= 0 inside
        # Mass that does not move with the arm.
        moment = self.fixed_m * self.fixed_c
        mass = self.fixed_m
        for i, (R, p) in enumerate(frames):
            moment = moment + self.leg_m[i] * (R @ self.leg_c[i] + p)
            mass += self.leg_m[i]
        self.static_m, self.static_moment = mass, moment
        self.total_m = mass + self.m.sum()
        # Obstacles: polytopes in the trunk frame.
        normals, offsets = [], []
        for n, d, frame in zip(self.poly_n, self.poly_d, self.poly_frame):
            if frame != "trunk":
                R, p = frames[frame]
                n = n @ R.T
                d = d + n @ p
            normals.append(n)
            offsets.append(d)
        self.obstacle_n = np.concatenate(normals).T.copy()  # (3, K*P)
        self.obstacle_d = np.concatenate(offsets)
        self.legs = np.array(legs, dtype=float)

    # ------------------------------------------------------------------ kinematics
    def fk(self, q, jaw=0.0):
        """Frames of the 7 arm bodies and the tool point: R (8,3,3), p (8,3); index 7 is the tool."""
        Rs = np.empty((8, 3, 3))
        ps = np.empty((8, 3))
        c, s = np.cos(q)[:, None], np.sin(q)[:, None]
        turned = np.empty((6, 3, 3))  # each body in its parent: self.Rf[i] @ _rz(q[i])
        x, y = self.Rf[:, :, 0], self.Rf[:, :, 1]
        turned[:, :, 0], turned[:, :, 1], turned[:, :, 2] = c * x + s * y, c * y - s * x, self.Rf[:, :, 2]
        R, p = turned[0], self.pf[0]
        Rs[0], ps[0] = R, p
        for i in range(1, 6):
            p = p + R @ self.pf[i]
            R = R @ turned[i]
            Rs[i], ps[i] = R, p
        Rs[6] = R @ self.jaw_R @ _rz(jaw)
        ps[6] = R @ self.jaw_p + p
        Rs[7] = R @ self.tool_R
        ps[7] = R @ self.tool_p + p
        return Rs, ps

    def jacobian(self, Rs, ps):
        """Geometric Jacobian of the tool point, 6 x 6: rows are linear velocity then angular velocity."""
        z = Rs[:6, :, 2]
        J = np.empty((6, 6))
        x, y, w = (ps[7] - ps[:6]).T
        J[0], J[1], J[2] = z[:, 1] * w - z[:, 2] * y, z[:, 2] * x - z[:, 0] * w, z[:, 0] * y - z[:, 1] * x
        J[3:] = z.T
        return J

    # ------------------------------------------------------------------ the guard
    def check(self, q, jaw, Rs, ps, clearance=0.005, dq=None, details=False):
        """Whether the posture passes: limits, collisions with a clearance, support margin, shoulder load.

        dq, if given, is the joint step (7 values with the jaw) that led here: each capsule is
        then grown by how far any of its points can have moved during that step, so the
        check also covers the motion between the two postures.
        """
        reasons = []
        if np.any(q < self.low - 1e-9) or np.any(q > self.high + 1e-9) or not (self.jaw_low - 1e-9 <= jaw <= self.jaw_high + 1e-9):
            reasons.append("joint limit")
        if self.band[0] < q[5] < self.band[1]:
            reasons.append("wrist roll band")
        ends = np.einsum("nij,nj->ni", Rs[self.cap_ends_body], self.cap_ends) + ps[self.cap_ends_body]
        n = self.ncap
        r = self.cap_r
        if dq is not None:  # bound on the motion of each capsule during the step
            # A point at distance L from joint j's origin moves at most L |dq_j| when joint j turns
            # by dq_j. Here L is measured at the new posture; along the way it can differ by at most
            # the path length D itself, so D <= S + D sum|dq|, i.e. D <= S / (1 - sum|dq|), with
            # S = sum_j L_j |dq_j|. This holds for any path on which each joint moves one way.
            away = ends[:, None, :] - ps[None, :7, :]
            lever = np.sqrt(np.einsum("ijk,ijk->ij", away, away))  # (2N, 7) to each joint origin
            lever = np.maximum(lever[:n], lever[n:]) + r[:, None]
            turn = np.abs(dq)[None, :] * self.moves
            room = 1.0 - turn.sum(axis=1)
            r = np.where(room > 0.1, r + (lever * turn).sum(axis=1) / np.maximum(room, 0.1), np.inf)  # a step this large is refused
        a, b = ends[:n], ends[n:]
        # Capsule against polytope: a lower bound on the distance (the largest separation along any face normal).
        proj = ends @ self.obstacle_n - self.obstacle_d
        lower = np.minimum(proj[:n], proj[n:]).reshape(n, -1, self.nplanes).max(axis=2) - r[:, None]
        lower = np.where(self.allowed, lower, np.inf)
        # Capsule against capsule, for links that are not neighbours.
        i, j = self.pair_i, self.pair_j
        between = segment_distances(a[i], b[i], a[j], b[j]) - r[i] - r[j]
        if self.n_near:  # table lookup at the nearest node, less how far the body can be from it
            angles = _and(q, jaw)[self.near_joints]
            idx = np.clip(np.rint((angles - self.near_low) / self.near_step[:, None]), 0, self.near_n - 1).astype(int)
            delta = np.abs(angles - (self.near_low + idx * self.near_step[:, None]))
            if dq is not None:
                delta = delta + np.abs(dq)[self.near_joints]
            table = self.near_table[self.near_offset + idx[:, 0] * self.near_n[:, 1] + idx[:, 1]]
            between = np.concatenate((between, table - (self.near_lever * delta).sum(axis=1)))
        # Floor.
        floor = np.minimum(ends[:n] @ self.up, ends[n:] @ self.up) + self.height - r
        if lower.min() < clearance:
            reasons.append("body or legs")
        if between.min() < clearance:
            reasons.append("arm against itself")
        if floor.min() < clearance:
            reasons.append("floor")
        margin, torque, loaded = self.balance(Rs, ps)
        if margin < self.margin_min:
            reasons.append("support margin")
        if torque > self.limit_empty or loaded > self.limit_loaded:
            reasons.append("shoulder load")
        if details:
            return not reasons, reasons, dict(obstacle=lower.min(), self=between.min(), floor=floor.min(), margin=margin, torque=torque, loaded=loaded, lower=lower, between=between)
        return not reasons, reasons

    def balance(self, Rs, ps):
        """Support margin (m, positive inside), and the gravity torque on the shoulder pitch servo empty and with the payload (N m)."""
        centres = np.einsum("nij,nj->ni", Rs[:7], self.c) + ps[:7]
        com = (self.static_moment + self.m @ centres) / self.total_m
        flat = self.basis @ com
        margin = -np.max(self.support_n @ flat + self.support_d)
        g = -G * self.up
        axis = Rs[1, :, 2]
        a, b = axis.tolist(), g.tolist()  # axis . (r x g) is r . (g x axis)
        pull = np.array((b[1] * a[2] - b[2] * a[1], b[2] * a[0] - b[0] * a[2], b[0] * a[1] - b[1] * a[0]))
        torque = self.m[1:] @ ((centres[1:] - ps[1]) @ pull)
        payload = self.payload * ((ps[7] - ps[1]) @ pull)
        return margin, abs(torque), abs(torque + payload)


def brake_cap(room, m):
    """The largest step d from which steps d, d - m, d - 2m, ... down to zero cover no more than room.
    With n = floor(d / m) they cover (n + 1) d - m n (n + 1) / 2, which grows with d; this inverts it."""
    room = np.asarray(room, dtype=float)
    n = np.floor((np.sqrt(2.0 * m * room + m * m / 4.0) - m / 2.0) / m)
    best = np.zeros_like(room)
    for k in (-1.0, 0.0, 1.0):
        nn = np.maximum(n + k, 0.0)
        d = room / (nn + 1.0) + m * nn / 2.0
        fits = (d >= nn * m - 1e-12) & (d <= (nn + 1.0) * m + 1e-12)
        best = np.where(fits, np.maximum(best, d), best)
    return best


class Jogger:
    """Free arm control: each call takes one small Cartesian step of the tool point and returns the joint targets.

    The step is a translation (m) and a rotation vector (rad) in the trunk frame, applied
    to a target pose. One damped least-squares iteration moves the joints toward the
    target. Joints that would leave their limits are held at the limit and the others
    re-solved (an active set). The joint step is capped. The guard then checks the new
    posture, including the motion of the step. A refused step is not taken.
    """

    def __init__(self, arm, q, jaw=0.0, length=0.1, damping=0.03, threshold=0.05, max_step=math.radians(1.2),
                 clearance=0.005, windup=(0.004, math.radians(3.0)), jaw_step=math.radians(3.0), max_change=None):
        self.arm = arm
        self.q = np.array(q, dtype=float)
        self.jaw = float(jaw)
        self.length, self.damping, self.threshold = length, damping, threshold
        self.max_step, self.clearance, self.windup, self.jaw_step = max_step, clearance, windup, jaw_step
        self.max_change = max_change  # largest change of a joint's step between calls (rad); None: no limit
        self.last_dq = np.zeros(6)
        Rs, ps = arm.fk(self.q, self.jaw)
        self.target_p, self.target_R = ps[7].copy(), Rs[7].copy()
        self.sigma_min = None

    @property
    def moving(self):
        """Whether the last step moved a joint: with max_change, the arm is still braking."""
        return bool(np.abs(self.last_dq).max() > 0)

    def settle(self):
        """Put the target where the tool is, so the next steps only brake (the stick was let go)."""
        Rs, ps = self.arm.fk(self.q, self.jaw)
        self.target_p, self.target_R = ps[7].copy(), Rs[7].copy()

    def solve(self, J, error, free):
        """Damped least squares on the free joints (Nakamura's damping, growing as the smallest singular value falls)."""
        Jw = J[:, free]
        Jw[:3] /= self.length
        w = error.copy()
        w[:3] /= self.length
        U, s, Vt = np.linalg.svd(Jw, full_matrices=False)
        smin = s[-1]
        lam2 = 0.0 if smin >= self.threshold else (1.0 - (smin / self.threshold) ** 2) * self.damping ** 2
        dq = np.zeros(6)
        dq[free] = Vt.T @ (s / (s * s + lam2) * (U.T @ w))
        return dq, smin

    def step(self, move, turn, jaw=None):
        arm = self.arm
        q = self.q
        jaw = self.jaw if jaw is None else self.jaw + min(max(float(jaw) - self.jaw, -self.jaw_step), self.jaw_step)  # jaw moves toward its command
        Rs, ps = arm.fk(q, self.jaw)
        self.target_p = self.target_p + move
        self.target_R = rotvec_to_matrix(turn) @ self.target_R
        error = np.empty(6)
        error[:3] = self.target_p - ps[7]
        error[3:] = matrix_to_rotvec(self.target_R @ Rs[7].T)
        J = arm.jacobian(Rs, ps)
        low, high = arm.low.copy(), arm.high.copy()
        if q[5] >= arm.band[1]:
            low[5] = max(low[5], arm.band[1])
        elif q[5] <= arm.band[0]:
            high[5] = min(high[5], arm.band[0])
        free = np.ones(6, bool)
        dq = np.zeros(6)
        held = np.zeros(6)
        rest = error
        for _ in range(3):  # active set: hold joints at the limit they would cross, re-solve with the others
            dq, smin = self.solve(J, rest, free)
            dq += held
            over = free & ((q + dq > high) | (q + dq < low))
            if not over.any():
                break
            held[over] = np.clip(q + dq, low, high)[over] - q[over]
            free &= ~over
            rest = error - J @ held
            if not free.any():
                dq = held
                break
        dq = np.clip(q + dq, low, high) - q
        biggest = np.abs(dq).max()
        if biggest > self.max_step:
            dq *= self.max_step / biggest
        if self.max_change is not None:  # acceleration: the step may change only so much from the last one
            # Brake before a limit (the wrist-roll band is one): the step and the steps after it,
            # each max_change smaller, must fit in the room to the limit.
            room = np.maximum(np.where(dq > 0, high - q, q - low), 0.0)
            cap = brake_cap(room, self.max_change)
            dq = np.clip(dq, -cap, cap)
            dq = np.clip(dq, self.last_dq - self.max_change, self.last_dq + self.max_change)
            dq = np.clip(q + dq, low, high) - q
        self.sigma_min = smin
        new = q + dq
        Rn, pn = arm.fk(new, jaw)
        ok, reasons = arm.check(new, jaw, Rn, pn, self.clearance, dq=_and(dq, jaw - self.jaw))
        if ok and self.max_change is not None:
            ok, reasons = self._stop_clear(new, dq, jaw, low, high)
        braking = False
        if not ok and self.max_change is not None and np.abs(self.last_dq).max() > 0:
            # Refused while moving: slow down along the last step instead of stopping dead, if that is clear.
            brake = np.sign(self.last_dq) * np.maximum(np.abs(self.last_dq) - self.max_change, 0.0)
            brake = np.clip(q + brake, low, high) - q
            Rb, pb = arm.fk(q + brake, self.jaw)
            clear, _ = arm.check(q + brake, self.jaw, Rb, pb, self.clearance, dq=_and(brake, 0.0))
            if clear:
                clear, _ = self._stop_clear(q + brake, brake, self.jaw, low, high)
            if clear:
                new, dq, jaw, Rn, pn, braking = q + brake, brake, self.jaw, Rb, pb, True
        if ok or braking:
            self.q, self.jaw = new, jaw
            Rs, ps = Rn, pn
        else:
            dq = np.zeros(6)
        self.last_dq = dq
        # Anti-windup: the target may not run further from the tool than a few steps.
        gap = self.target_p - ps[7]
        size = np.linalg.norm(gap)
        if size > self.windup[0] or not ok:
            self.target_p = ps[7] + (gap * min(1.0, self.windup[0] / size) if ok and size > 0 else 0.0)
        turn_left = matrix_to_rotvec(self.target_R @ Rs[7].T)
        angle = np.linalg.norm(turn_left)
        if angle > self.windup[1] or not ok:
            keep = min(1.0, self.windup[1] / angle) if ok and angle > 0 else 0.0
            self.target_R = rotvec_to_matrix(turn_left * keep) @ Rs[7]
        return ok, reasons, dq

    def _stop_clear(self, q, dq, jaw, low, high):
        """Whether the arm, after the step dq to q, could still brake to a stop on a clear path: the
        steps shrink by max_change each call, so it stops at q + dq (n - 1) / 2 with n = |dq| / max_change."""
        n = math.ceil(np.abs(dq).max() / self.max_change) if self.max_change > 0 else 0
        if n <= 1:
            return True, []
        stop = np.clip(q + dq * (n - 1) / 2.0, low, high)
        Rs, ps = self.arm.fk(stop, jaw)
        ok, reasons = self.arm.check(stop, jaw, Rs, ps, self.clearance, dq=_and(stop - q, 0.0))
        return ok, [] if ok else [r + " ahead" for r in reasons]


def load(path):
    with open(path) as stream:
        return Arm(json.load(stream))
