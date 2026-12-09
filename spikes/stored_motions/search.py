"""The stored motions of DESIGN 7.6 for both stances (BUILD_PLAN section 4, "Stored motions").

Two stances, as DESIGN 7.6 decides:
- study: the study's stance, feet 184 mm apart and turned out 10 degrees each, on the floor template;
- walking: where the walking policy stands. Until the walking simulation of 7.7 measures where the
  feet are after a stop, this is upstream's standing posture (init_pos at c1876c5), moved to the
  nearest posture with both soles flat on one floor and the trunk level.

For each stance, from its hub (the stance's legs, the arm in the carry posture fold_waypoint, which
spikes/handoff proposes):
1. the targets: the study's stored postures (hollow/targets.csv) at the study's stance; at the
   walking stance the targets are searched again as `hollow/postures.py --search` does. A target is
   covered when it passes every check of the study within the shoulder load limit;
2. for each covered target, the overhead reach and the park, a path from the hub, sampled at most
   0.5 degree a joint, on which every sample passes the checks of a stored posture with the jaw
   closed: joint limits inside the 2 degree reserve and the build limits of hollow/BUILD.md, support margin, both soles on their anchors,
   the floor, the leg links' gap to the trunk, the shoulder load (empty and with the payload) and
   every mesh pair, and 5 mm between arm bodies that are not neighbours (spikes/ik_guard, #21: the
   study checks the arm against itself for intersection only). The legs are bent at every sample
   so both soles stay on their anchors. The path is direct in joint angles if that passes,
   otherwise through one waypoint. A target whose stored posture lacks the 5 mm is searched again;
3. the pickup: the 21 mm far-face clip of spikes/accuracy (#20), at the study's stance only;
4. the jaw's range at the hub and at the end of each motion: the openings from closed, every 5
   degrees, at which the end posture passes;
5. the feet tolerance: how far the right sole may sit from where it should, seen from the left
   sole, before the hub, the park and its path or a stored target stop passing;
6. the move between the two hubs with the robot lifted.

Writes spikes/stored_motions/stored.json, which robot/tools/export_motions.py turns into the
program's file. Run from the repository root on Linux after scripts/restore_assets.py,
collision/build_bvh.py and hollow/cad/build_parts.py --stock:

    python spikes/stored_motions/search.py            # everything
    python spikes/stored_motions/search.py --quick    # four targets a stance, to try the script
    python spikes/stored_motions/search.py --walking-legs a,b,...   # ten leg angles (rad) for the walking stance

Simulation only.
"""

import argparse
import hashlib
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

SPIKE = Path(__file__).resolve().parent
ROOT = SPIKE.parents[1]
sys.path[:0] = [str(ROOT / d) for d in ("hollow", "hollow/cad", "coverage", "crosswise", "collision", "study", "legs", "search")]

import postures  # noqa: E402  (hollow/postures.py)
from postures import pose_test, resolve, screen, loads, params  # noqa: E402

UPSTREAM_INIT = np.array([0.002, 0.053, -0.63, 1.368, -0.784, -0.003, -0.065, 0.635, 1.379, -0.796])
STUDY_LEGS = pose_test.REF.ravel().copy()
JAW_GRID_DEG = np.r_[np.arange(0, 96, 5), 98]
STEP = np.deg2rad(0.5)
PICKUP = SPIKE / "inputs" / "pickup_flip21.csv"
OUT = SPIKE / "stored.json"
VIA_SAMPLES = 24
BUILD_LIMITS_DEG = {10: (-105.0, 104.5), 11: (None, 98.75)}  # shoulder yaw and pitch, hollow/BUILD.md: the stock meshes cross beyond
ARM_BODIES = ("shoulder_yaw_linkage", "shoulder_pitch_linkage", "forearm_pitch_linkage", "forearm_roll_linkage",
              "wrist_flex_linkage", "gripper", "moving_jaw_so101_v1")      # spikes/ik_guard's arm bodies, yaw link to jaw
SELF_CLEARANCE = 0.005   # m: the guard's clearance, between arm bodies two or more joints apart
TOLERANCE_LEVELS = ((1.0, 0.5), (2.0, 1.0), (3.0, 2.0), (5.0, 3.0), (8.0, 4.0), (10.0, 5.0))  # (mm, deg)


def say(*text):
    print(*text, flush=True)


# ---------------------------------------------------------------- stances
def use_stance(legs):
    """Make these ten leg angles the study's reference stance: pose_test's REF, GROUND, W0, ANCHOR and HULL."""
    pose_test.REF = np.asarray(legs, float).reshape(2, 5).copy()
    pose_test.GROUND = pose_test.legs.stance(q=pose_test.REF)
    w0 = np.eye(4)
    w0[2, 3] = -pose_test.GROUND.sole_points[:, 2].min()
    pose_test.W0 = w0
    pose_test.ANCHOR = w0 @ pose_test.GROUND.feet
    pose_test.HULL = ConvexHull(pose_test.GROUND.sole_points[:, :2]).equations


def right_from_left(legs):
    g = pose_test.legs.stance(q=np.asarray(legs, float).reshape(2, 5))
    return np.linalg.inv(g.feet[0]) @ g.feet[1], g


def flat_legs(start, right=None):
    """The legs nearest to `start` with both soles on one floor and the left sole level under the trunk.

    right: where the right sole must sit seen from the left sole (4x4); None keeps it where `start`
    puts it, only flattened.
    """
    start = np.asarray(start, float)

    def residual(q):
        rel, g = right_from_left(q)
        level = Rotation.from_matrix(g.feet[0][:3, :3]).as_rotvec()
        if right is None:
            tilt = Rotation.from_matrix(rel[:3, :3]).as_rotvec()
            sole = [1e6 * rel[2, 3], 1e4 * tilt[0], 1e4 * tilt[1]]
        else:
            turn = Rotation.from_matrix(right[:3, :3] @ rel[:3, :3].T).as_rotvec()
            sole = list(1e6 * (rel[:3, 3] - right[:3, 3])) + list(1e4 * turn)
        return np.r_[q - start, sole, 1e4 * level[0], 1e4 * level[1]]  # metres and radians: the soles exact, then the least change

    return least_squares(residual, start, xtol=1e-14, ftol=1e-14, gtol=1e-14).x


def walking_legs():
    return flat_legs(UPSTREAM_INIT)


def sole_offset(right, nominal):
    """Distance (mm) and turn (deg) of the right sole from its nominal place, both seen from the left sole."""
    mm = 1000 * np.linalg.norm(right[:3, 3] - nominal[:3, 3])
    deg = np.rad2deg(Rotation.from_matrix(right[:3, :3] @ nominal[:3, :3].T).magnitude())
    return mm, deg


# ---------------------------------------------------------------- checks
class Checker:
    def __init__(self):
        self.robot = postures.robot_model()
        self.pairs = postures.tested_pairs(self.robot)
        self.frames = resolve.chain_frames(self.robot)
        self.low, self.high = resolve.joint_limits(self.robot)
        for k, (low, high) in BUILD_LIMITS_DEG.items():
            if low is not None:
                self.low[k] = max(self.low[k], np.deg2rad(low))
            if high is not None:
                self.high[k] = min(self.high[k], np.deg2rad(high))
        self.rows_checked = 0
        self._arm_bodies()

    def _arm_bodies(self):
        """Exact meshes of the arm's seven bodies for python-fcl, and a bounding sphere of each."""
        import fcl

        self.fcl = fcl
        robot = self.robot
        copies = set(getattr(robot, "seat_of", {}))
        self.arm_groups = [[g for g in robot.mesh if g not in copies and robot.model.body(robot.body[g]).name == name]
                           for name in ARM_BODIES]
        assert all(self.arm_groups), "an arm body has no mesh"
        self.arm_objects, self.spheres = [], []
        for groups in self.arm_groups:
            tris = np.concatenate([robot.mesh[g] for g in groups])
            points = np.ascontiguousarray(tris.reshape(-1, 3))
            shape = fcl.BVHModel()
            shape.beginModel(len(points), len(points) // 3)
            shape.addSubModel(points, np.arange(len(points)).reshape(-1, 3))
            shape.endModel()
            self.arm_objects.append(fcl.CollisionObject(shape, fcl.Transform()))
            centre = (points.min(axis=0) + points.max(axis=0)) / 2
            self.spheres.append((centre, float(np.linalg.norm(points - centre, axis=1).max())))
        self.arm_pairs = [(i, j) for i in range(7) for j in range(i + 2, 7)]

    def self_clearance(self, frames, rows=None):
        """Smallest distance between arm bodies two or more joints apart, per posture (0: touching), up to 10 mm."""
        fcl = self.fcl
        n = len(next(iter(frames.values())))
        out = np.full(n, 0.010)
        for i in range(n) if rows is None else rows:
            poses = [frames[groups[0]][i] for groups in self.arm_groups]
            for a, b in self.arm_pairs:
                (ca, ra), (cb, rb) = self.spheres[a], self.spheres[b]
                gap = np.linalg.norm(poses[a][:3, :3] @ ca + poses[a][:3, 3] - poses[b][:3, :3] @ cb - poses[b][:3, 3]) - ra - rb
                if gap >= out[i]:
                    continue
                objects = []
                for k in (a, b):
                    obj = self.arm_objects[k]
                    obj.setTransform(fcl.Transform(np.ascontiguousarray(poses[k][:3, :3]), np.ascontiguousarray(poses[k][:3, 3])))
                    objects.append(obj)
                if fcl.collide(*objects, fcl.CollisionRequest(), fcl.CollisionResult()):
                    out[i] = 0.0
                    break
                out[i] = min(out[i], fcl.distance(*objects, fcl.DistanceRequest(), fcl.DistanceResult()))
        return out

    def self_clear(self, rows):
        """Whether each row keeps 5 mm between arm bodies that are not neighbours."""
        frames, _ = postures.place(self.robot, np.atleast_2d(rows))
        return self.self_clearance(frames) >= SELF_CLEARANCE

    def built(self, q):
        q = np.atleast_2d(q)[:, :16]
        return np.all(q >= self.low - 1e-7, axis=1) & np.all(q <= self.high + 1e-7, axis=1)

    def close_chain(self, q, steps=60):
        """Bend the legs of each row, the arm kept, until the right sole sits on its anchor (least change)."""
        q = np.array(np.atleast_2d(q), float)
        for _ in range(steps):
            tip, foot, jacobian = pose_test.FK(q[:, :16], self.frames)
            error = pose_test.errors((tip[1], tip[0]), tip, foot)[:, 6:]
            bad = np.abs(error).max(axis=1) > 1e-10
            if not bad.any():
                break
            a = jacobian[bad, 6:, :10]
            normal = a @ a.transpose(0, 2, 1) + 1e-12 * np.eye(6)
            q[bad, :10] += (a.transpose(0, 2, 1) @ np.linalg.solve(normal, error[bad][:, :, None]))[:, :, 0]
        return q

    def check(self, rows, pad=(), lifted=False):
        """Whether each row (16 angles, or 17 with the jaw in rad) passes the checks of a stored posture.

        pad: rows in which the gripper may rest on the pad. lifted: the robot is held off the floor,
        so the support margin, the soles and the floor do not count.
        """
        rows = np.array(np.atleast_2d(rows), float)
        self.rows_checked += len(rows)
        robot, q = self.robot, rows[:, :16]
        ok = np.all(q >= self.low - 1e-7, axis=1) & np.all(q <= self.high + 1e-7, axis=1)
        frames, com = postures.place(robot, rows)
        if not lifted:
            ok &= pose_test.GROUND.margin(com) >= postures.MARGIN
            for k, side in enumerate(screen.legs.SIDES):
                body = robot.model.body(robot.model.jnt_bodyid[robot.model.joint(side + "_ankle").id]).name
                sole = frames[body] @ screen.legs.specs(side)[4]
                mm, deg = postures.offsets(sole, np.tile(pose_test.ANCHOR[k], (len(sole), 1, 1)))
                ok &= (mm < 0.2) & (deg < 0.15)
            floor = np.min([robot.lowest(n, frames) for n in robot.mesh if not n.startswith("foot_assembly")], axis=0)
            ok &= floor >= -0.0001
        keep = np.flatnonzero(ok)
        if len(keep):
            part = {name: value[keep] for name, value in frames.items()}
            gap = (postures.leg_clearance(robot, part) >= postures.LEG_GAP).all(axis=(1, 2))
            ok[keep[~gap]] = False
        keep = np.flatnonzero(ok)
        if len(keep):
            ok[keep[~postures.within_limit(robot, q[keep])]] = False
        keep = np.flatnonzero(ok)
        if len(keep):
            part = {name: value[keep] for name, value in frames.items()}
            pad = np.isin(keep, list(pad))
            hit = np.zeros(len(keep), bool)
            for pair in self.pairs:
                h = postures.pair_hits(robot, pair, part)
                if set(pair[:2]) == {"gripper", "park_pad"}:
                    h[pad] = False
                hit |= h
            ok[keep[hit]] = False
        keep = np.flatnonzero(ok)
        if len(keep):
            ok[keep[self.self_clearance(frames, keep)[keep] < SELF_CLEARANCE]] = False
        return ok

    def margin(self, rows):
        return pose_test.GROUND.margin(postures.place(self.robot, np.atleast_2d(rows))[1])

    # ------------------------------------------------------------ paths
    def path_rows(self, a, b):
        """Rows from a to b, at most 0.5 degree a joint apart, the legs bent so both soles stay planted."""
        a, b = np.asarray(a, float), np.asarray(b, float)
        steps = max(1, int(np.ceil(np.abs(b - a).max() / STEP - 1e-9)))
        rows = np.linspace(a, b, steps + 1)
        rows[1:-1] = self.close_chain(rows[1:-1])
        return rows

    def path_ok(self, rows, pad_last=False, jaw=None):
        if jaw is not None:
            rows = np.c_[rows[:, :16], np.full(len(rows), jaw)]
        last = len(rows) - 1
        coarse = np.unique(np.r_[np.arange(0, len(rows), 8), last])
        if not self.check(rows[coarse], pad=[len(coarse) - 1] if pad_last else ()).all():
            return False
        return bool(self.check(rows, pad=[last] if pad_last else ()).all())

    def find_path(self, a, b, samples, pad_last=False, jaw=None):
        """A clear path from a to b, the jaw held at `jaw` (rad; None: closed): direct, else through one
        waypoint. (rows, how) or (None, why)."""
        direct = self.path_rows(a, b)
        if self.path_ok(direct, pad_last, jaw):
            return direct, "direct"
        middle = (a + b) / 2
        vias = [np.r_[a[:10], b[10:]], np.r_[b[:10], a[10:]]]   # the arm first, at the hub's legs; the legs first
        for blend in (0.25, 0.5, 0.75, 1.0):
            for sample in samples:
                via = middle.copy()
                via[10:] = middle[10:] + blend * (sample - middle[10:])
                vias.append(via)
        for via in vias:
            via = self.close_chain(via)[0]
            if not self.check(via if jaw is None else np.r_[via, jaw]).all():
                continue
            first = self.path_rows(a, via)
            if not self.path_ok(first, jaw=jaw):
                continue
            second = self.path_rows(via, b)
            if not self.path_ok(second, pad_last, jaw):
                continue
            return np.vstack([first[:-1], second]), "one waypoint"
        return None, f"no clear path from the hub (direct and {len(vias)} waypoints tried)"

    def jaw_range(self, row, pad=False):
        """The openings from closed, every 5 degrees, at which the posture passes: [0, top] in rad, or None."""
        rows = np.c_[np.tile(np.asarray(row, float)[:16], (len(JAW_GRID_DEG), 1)), np.deg2rad(JAW_GRID_DEG)]
        ok = self.check(rows, pad=range(len(rows)) if pad else ())
        if not ok[0]:
            return None
        top = len(ok) if ok.all() else int(np.argmin(ok))
        return [0.0, float(np.deg2rad(JAW_GRID_DEG[top - 1]))]


# ---------------------------------------------------------------- the sets
def covered_targets(c, stance, starts, limit):
    """Rows of 16 angles for the 96 targets, which are covered at the current stance, and why the rest are not.

    Covered: the study's checks (resolve.passes) within the shoulder load limit and the build
    limits, with 5 mm between the arm's own bodies. At the study's stance only targets whose stored
    posture passes the study but lacks the clearance are searched again; at the walking stance
    every target is.
    """
    q, _ = postures.read_targets()
    positions, rotations, _ = postures.target_frames()
    everything = np.arange(96)

    def parts(rows, targets):
        study, _ = resolve.passes(c.robot, c.pairs, rows, targets, positions, rotations)
        load = postures.within_limit(c.robot, rows)
        built = c.built(rows)
        clear = np.zeros(len(rows), bool)
        keep = np.flatnonzero(study & load & built)
        if len(keep):
            clear[keep] = c.self_clear(rows[keep])
        return study, load, built, clear

    study, load, built, clear = parts(q, everything)
    if stance == "study":
        missing = np.flatnonzero(study & load & built & ~clear)
    else:
        missing = np.flatnonzero(~(study & load & built & clear))
    if limit is not None:
        missing = missing[:limit]
    if len(missing):
        say(f"  searching {len(missing)} targets again, {starts} starts each: {missing.tolist()}")
        found = resolve.candidates(c.robot, c.frames, c.pairs, missing, positions, rotations, starts)
        for t, rows in found.items():
            if len(rows):
                rows = rows[np.unique(np.round(rows, 3), axis=0, return_index=True)[1]]
                rows = rows[postures.within_limit(c.robot, rows) & c.built(rows)]
                found[t] = rows[c.self_clear(rows)] if len(rows) else rows
        say(f"  candidates with load, build limits and clearance: {sum(len(r) for r in found.values())}")
        rank = lambda rows: postures.shoulder_torque(c.robot, rows, params.PAYLOAD_KG)  # noqa: E731
        for t, row in resolve.choose(c.robot, c.pairs, found, positions, rotations, rank=rank).items():
            q[t] = row
        study, load, built, clear = parts(q, everything)
    reasons = {}
    for t in everything:
        if not study[t]:
            reasons[t] = "no posture passes at this stance"
        elif not load[t]:
            reasons[t] = "over the shoulder load limit"
        elif not built[t]:
            reasons[t] = "beyond the build limits of shoulder yaw or pitch (hollow/BUILD.md)"
        elif not clear[t]:
            reasons[t] = "no posture keeps 5 mm between the arm's own bodies"
    return q, study & load & built & clear, reasons


def find_overhead(c, hub, samples):
    row = np.r_[hub[:10], postures.read_arm("overhead")[0]]
    if c.check(row).all():
        return row
    height = int(postures.overhead_height_mm(c.robot))
    for h in range(height, height - 120, -10):
        found = postures.overhead_postures(c.robot, c.pairs, h)
        for arm in found[:8]:
            row = np.r_[hub[:10], arm]
            if c.check(row).all():
                say(f"  overhead: the stored posture fails here; one passes at {h} mm")
                return row
    return None


def find_park(c, hub, samples):
    """The stored park where it passes with a clear path from the hub, else one searched again."""
    stored = np.r_[hub[:10], postures.read_arm("park")[0]]
    candidates = [stored]
    if not c.check(stored, pad=[0]).all():
        found = postures.find_park(c.robot, c.pairs)
        say(f"  park: the stored posture fails here; {len(found)} parked postures pass")
        order = np.argsort(np.abs(found - hub[10:]).max(axis=1))
        candidates = [np.r_[hub[:10], arm] for arm in found[order][:6]]
    for park in candidates:
        if not c.check(park, pad=[0]).all():
            continue
        rows, how = c.find_path(hub, park, samples, pad_last=True)
        if rows is not None:
            return park, rows, how
    return None, None, "no parked posture with a clear path from the hub"


def pickup_motion(c, hub, samples):
    """The hub to the end of the pickup clip: rows of 16 and the jaw at each, or None and why.

    The clip descends with the jaw open. The jaw opens either above the cube, after a path with
    it closed, or at the hub, before a path with it open.
    """
    clip = np.loadtxt(PICKUP, delimiter=",", skiprows=1)[:, 1:]
    q, jaw = clip[:, :16], clip[:, 16]
    if not c.check(np.c_[q, jaw]).all():
        return None, "the clip fails at this stance"
    opening = np.linspace(0, jaw[0], max(2, int(np.ceil(jaw[0] / STEP)) + 1))
    if c.check(np.c_[np.tile(q[0], (len(opening), 1)), opening]).all():
        rows, how = c.find_path(hub, q[0], samples)
        if rows is not None:
            rows = np.vstack([rows, np.tile(q[0], (len(opening) - 1, 1))])
            path_jaw = np.r_[np.zeros(len(rows) - len(opening) + 1), opening[1:]]
            return (np.vstack([rows, q[1:]]), np.r_[path_jaw, jaw[1:]], f"{how}, the jaw opened above the cube"), None
    if c.check(np.c_[np.tile(hub, (len(opening), 1)), opening]).all():
        rows, how = c.find_path(hub, q[0], samples, jaw=jaw[0])
        if rows is not None:
            rows = np.vstack([np.tile(hub, (len(opening) - 1, 1)), rows])
            path_jaw = np.r_[opening[:-1], np.full(len(rows) - len(opening) + 1, jaw[0])]
            return (np.vstack([rows, q[1:]]), np.r_[path_jaw, jaw[1:]], f"the jaw opened at the hub, {how}"), None
    return None, "no clear path from the hub to the clip's first frame"


def tolerance(c, legs, rows_by_name, park_path):
    """For each level (mm, deg): which stored postures still pass with the right sole that far off."""
    nominal, _ = right_from_left(legs)
    table = []
    for mm, deg in TOLERANCE_LEVELS:
        failing = set()
        for angle in np.arange(0, 360, 45):
            for turn in (-deg, deg):
                shift = np.eye(4)
                shift[:3, :3] = Rotation.from_euler("z", turn, degrees=True).as_matrix()
                shift[:2, 3] = 0.001 * mm * np.array([math.cos(math.radians(angle)), math.sin(math.radians(angle))])
                right = nominal.copy()
                right[:3, :3] = shift[:3, :3] @ nominal[:3, :3]
                right[:3, 3] = nominal[:3, 3] + shift[:3, 3]
                off_legs = flat_legs(legs, right)
                use_stance(off_legs)
                for name, rows in rows_by_name.items():
                    if name in failing:
                        continue
                    pad = [len(rows) - 1] if name in ("park", "hub to park") else ()
                    bent = c.close_chain(rows)
                    if not c.check(bent, pad=pad).all():
                        failing.add(name)
                if "hub to park" not in failing:
                    bent = c.close_chain(park_path[::4])
                    if not c.check(bent, pad=[len(bent) - 1]).all():
                        failing.add("hub to park")
        use_stance(legs)
        table.append({"mm": mm, "deg": deg, "failing": sorted(failing)})
        say(f"  feet {mm:.0f} mm, {deg:.1f} deg off: {len(failing)} of {len(rows_by_name) + 1} fail "
            f"{sorted(failing)[:6]}{' ...' if len(failing) > 6 else ''}")
    return table


def build_set(c, stance, legs, carry, args):
    t0 = time.time()
    use_stance(legs)
    rel, _ = right_from_left(legs)
    say(f"== {stance}: legs {np.round(legs, 4).tolist()}; right sole from the left "
        f"{np.round(1000 * rel[:3, 3], 1).tolist()} mm, turned {np.rad2deg(Rotation.from_matrix(rel[:3, :3]).as_rotvec()[2]):.1f} deg")
    hub = np.r_[legs, carry]
    if not c.check(hub).all():
        raise SystemExit(f"{stance}: the hub fails its checks")
    hub_jaw = c.jaw_range(hub)
    say(f"  hub passes; margin {1000 * c.margin(hub)[0]:.1f} mm; jaw 0 to {np.rad2deg(hub_jaw[1]):.0f} deg")
    samples = postures.arm_starts(c.robot, 400, VIA_SAMPLES)
    q, covered, reasons = covered_targets(c, stance, args.starts, 4 if args.quick else None)
    targets = np.flatnonzero(covered)
    say(f"  covered targets: {len(targets)} (front {int((targets < 64).sum())}/64, broad {int((targets >= 64).sum())}/32)")
    if args.quick:
        targets = targets[:4]
    motions, without = {}, {f"{t:02d}": r for t, r in reasons.items()}
    for t in targets:
        rows, how = c.find_path(hub, q[t], samples)
        name = f"{t:02d}"
        if rows is None:
            without[name] = how
            say(f"  target {name}: {how}")
            continue
        motions[name] = {"postures": rows, "via": how, "end_jaw": c.jaw_range(q[t]),
                         "margin_mm": float(1000 * c.margin(rows).min())}
    say(f"  paths: {len(motions)} of {len(targets)} covered targets "
        f"({sum(m['via'] == 'direct' for m in motions.values())} direct); {time.time() - t0:.0f} s")
    overhead = find_overhead(c, hub, samples)
    if overhead is None:
        without["overhead"] = "no overhead posture passes"
        say("  overhead: no posture passes")
    else:
        rows, how = c.find_path(hub, overhead, samples)
        if rows is None:
            without["overhead"] = how
            say(f"  overhead: {how}")
        else:
            say(f"  overhead: {how}, {len(rows)} samples")
            motions["overhead"] = {"postures": rows, "via": how, "end_jaw": c.jaw_range(overhead),
                                   "margin_mm": float(1000 * c.margin(rows).min())}
    park, park_rows, how = find_park(c, hub, samples)
    if park is None:
        raise SystemExit(f"{stance}: {how}")
    park_motion = {"postures": park_rows, "via": how, "end_jaw": c.jaw_range(park, pad=True),
                   "margin_mm": float(1000 * c.margin(park_rows).min())}
    say(f"  park: {how}, {len(park_rows)} samples; jaw at park 0 to {np.rad2deg(park_motion['end_jaw'][1]):.0f} deg")
    if stance == "study":
        found, why = pickup_motion(c, hub, samples)
        if found is None:
            without["pickup"] = why
            say(f"  pickup: {why}")
        else:
            rows, jaw, how = found
            motions["pickup"] = {"postures": rows, "jaw_path": jaw, "via": how,
                                 "margin_mm": float(1000 * c.margin(np.c_[rows, jaw]).min())}
            say(f"  pickup: {how}, {len(rows)} samples")
    else:
        without["pickup"] = "stored at the study's stance only: the cube's place is on the floor template"
    ends = {"hub": hub[None], "park": park[None]}
    ends.update({name: m["postures"][-1:] for name, m in motions.items() if name != "pickup"})
    table = tolerance(c, legs, ends, park_rows) if not args.no_tolerance else []
    say(f"  {stance} done in {time.time() - t0:.0f} s")
    return {"legs": legs, "hub": hub, "hub_jaw": hub_jaw, "park": park, "park_motion": park_motion,
            "motions": motions, "without_path": without, "covered": [int(t) for t in np.flatnonzero(covered)],
            "tolerance": table}


def restance(c, study, walking, carry):
    """The hub-to-hub move with the robot lifted: the legs only, the arm in the carry posture."""
    a, b = np.r_[study, carry], np.r_[walking, carry]
    steps = max(1, int(np.ceil(np.abs(b - a).max() / STEP)))
    rows = np.linspace(a, b, steps + 1)
    ok = c.check(rows, lifted=True)
    say(f"== restance: {len(rows)} samples, robot lifted: {'clear' if ok.all() else f'{int((~ok).sum())} fail'}")
    return rows if ok.all() else None


def as_list(value, digits=6):
    if isinstance(value, np.ndarray):
        return np.round(value, digits).tolist()
    if isinstance(value, dict):
        return {k: as_list(v, digits) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [as_list(v, digits) for v in value]
    if isinstance(value, (np.floating, float)):
        return round(float(value), digits)
    return value


def digest(path):
    return hashlib.sha256(Path(path).read_bytes().replace(b"\r\n", b"\n")).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--quick", action="store_true", help="four targets a stance, to try the script")
    parser.add_argument("--starts", type=int, default=128, help="starting postures per target search (walking)")
    parser.add_argument("--no-tolerance", action="store_true", help="skip the feet tolerance")
    parser.add_argument("--walking-legs", help="ten leg angles in rad, the study's order (left five, right five), "
                        "where the policy stands after a stop; flattened as upstream's init_pos is. Default: init_pos")
    args = parser.parse_args()
    t0 = time.time()
    c = Checker()
    carry = postures.read_arm("fold_waypoint")[0]
    given = None if args.walking_legs is None else np.array([float(v) for v in args.walking_legs.split(",")])
    if given is not None and given.shape != (10,):
        raise SystemExit("--walking-legs takes ten angles")
    walking = walking_legs() if given is None else flat_legs(given)
    sets = {}
    for stance, legs in (("study", STUDY_LEGS), ("walking", walking)):
        sets[stance] = build_set(c, stance, legs, carry, args)
    moves = restance(c, STUDY_LEGS, walking, carry)
    use_stance(STUDY_LEGS)
    out = {
        "format": 1,
        "simulation_only": True,
        "columns": postures.COLUMNS,
        "units": "rad; the jaw (gripper) 0 = closed",
        "carry": "fold_waypoint (hollow/fold_waypoint.csv), proposed in spikes/handoff",
        "walking_legs_from": ("upstream init_pos at c1876c5" if given is None else "--walking-legs")
        + ", flattened: both soles on one floor, the trunk level",
        "walking_legs_given": UPSTREAM_INIT if given is None else given,
        "sets": sets,
        "restance": {"study>walking": moves},
        "quick": args.quick,
        "sources": {name: digest(ROOT / name) for name in (
            "hollow/targets.csv", "hollow/fold_waypoint.csv", "hollow/park.csv", "hollow/overhead.csv",
            "hollow/robot.xml", "spikes/stored_motions/inputs/pickup_flip21.csv", "spikes/stored_motions/search.py")},
        "rows_checked": c.rows_checked,
        "seconds": round(time.time() - t0),
    }
    target = OUT.with_name("stored_quick.json") if args.quick else OUT
    target.write_text(json.dumps(as_list(out), separators=(",", ":")) + "\n", encoding="utf-8")
    say(f"Wrote {target.relative_to(ROOT)}: {c.rows_checked} postures checked in {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
