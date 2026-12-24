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
   otherwise through one waypoint, otherwise through several. A target whose stored posture
   lacks the 5 mm, or lies beyond the angle at which the two links at a joint meet (no path
   from the hub reaches it), is searched again;
3. the pickup: the 21 mm far-face clip of spikes/accuracy (#20), at the study's stance only,
   its frames joined at 0.5 degree, with the way back checked with the jaw held on the cube;
4. the jaw's range at the hub and at the end of each motion: the openings from closed, every 5
   degrees, at which the end posture passes;
5. the feet tolerance: how far from the hub's the feet may read, as the program reads them from
   the leg angles, before standing there, the legs' move to the hub or the park from there stop
   passing; and where upstream's standing posture reads against it;
6. the move between the two hubs with the robot lifted.

Writes spikes/stored_motions/stored.json, which robot/tools/export_motions.py turns into the
program's file. Run from the repository root on Linux after scripts/restore_assets.py,
collision/build_bvh.py and hollow/cad/build_parts.py --stock:

    python spikes/stored_motions/search.py            # everything
    python spikes/stored_motions/search.py --quick    # four targets a stance, to try the script
    python spikes/stored_motions/search.py --walking-legs=a,b,...   # ten leg angles (rad) for the walking stance
    python spikes/stored_motions/search.py --jobs 2 ...             # the two stances at the same time
    python spikes/stored_motions/search.py --restand=a,b,...        # only where the policy stands; --jobs 4: six minutes

Simulation only.
"""

import argparse
import hashlib
import json
import math
import sys
import time
from dataclasses import replace
from multiprocessing import Pool, get_context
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
STUDY_GATE = 85          # the study's own count at its stance: targets reached within the shoulder load limit (hollow/tests)
CHAIN_RCOND = 0.01       # close_chain: a direction the legs move the sole in this much less than their best is left alone
SOURCES = ("hollow/targets.csv", "hollow/fold_waypoint.csv", "hollow/park.csv", "hollow/overhead.csv",
           "hollow/robot.xml", "spikes/stored_motions/inputs/pickup_flip21.csv", "spikes/stored_motions/search.py")
STAND_ROOM = np.deg2rad(5)          # policy_stand: how far around the policy's legs the joint limits do not count
GRAPH_NODES, GRAPH_NEAREST, GRAPH_STRETCHES = 600, 10, 60   # graph_path: waypoints drawn, neighbours each, stretches checked in full


def say(*text):
    print(*text, flush=True)


# ---------------------------------------------------------------- stances
def use_stance(legs):
    """Make these ten leg angles the study's reference stance: pose_test's REF, GROUND, W0, ANCHOR and HULL.

    A hub has the trunk level over its soles. A walking policy may stand with the trunk leaning
    (spikes/walking: the first walk's does, by 15 degrees), so the floor is laid under the soles:
    up is the mean of the two soles' normals, and the robot is turned until it points up."""
    pose_test.REF = np.asarray(legs, float).reshape(2, 5).copy()
    ground = pose_test.legs.stance(q=pose_test.REF)
    up = ground.feet[0][:3, 2] + ground.feet[1][:3, 2]
    up /= np.linalg.norm(up)
    w0 = np.eye(4)
    axis = np.cross(up, [0.0, 0.0, 1.0])
    lean = math.atan2(np.linalg.norm(axis), up[2])
    if lean > 1e-4:                     # rad: a level hub keeps the study's own frame, bit for bit
        w0[:3, :3] = Rotation.from_rotvec(axis / np.linalg.norm(axis) * lean).as_matrix()
        ground = replace(ground, sole_points=ground.sole_points @ w0[:3, :3].T)      # margin() takes points and masses in the floor's axes
    w0[2, 3] = -ground.sole_points[:, 2].min()
    pose_test.GROUND, pose_test.W0 = ground, w0
    pose_test.ANCHOR = w0 @ ground.feet
    pose_test.HULL = ConvexHull(ground.sole_points[:, :2]).equations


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
        self.free = resolve.free_arm_ranges(self.robot, self.pairs)   # rad, whole degrees: see beyond_stop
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

    def light(self, rows):
        """The two checks that cost little, the joint limits and the shoulder load: what fails them fails `check`."""
        q = np.array(np.atleast_2d(rows), float)[:, :16]
        return self.built(q) & postures.within_limit(self.robot, q)

    def beyond_stop(self, q):
        """The arm joint at which this posture lies past the angle where the joint's two links meet, or None.

        The model's range of wrist roll reaches past that angle (resolve.free_arm_ranges). The two
        links meet whatever the rest of the arm does, so no path from a posture on the near side,
        as the hub is, reaches one beyond it. The ranges are found to a whole degree, so a posture
        counts as beyond only when it is more than a degree outside.
        """
        arm = np.asarray(q, float)[10:16]
        for k, name in enumerate(resolve.JOINTS[:6]):
            if arm[k] < self.free[k, 0] - np.deg2rad(1) or arm[k] > self.free[k, 1] + np.deg2rad(1):
                return name
        return None

    def close_chain(self, q, steps=60):
        """Bend the legs of each row, the arm kept, until the right sole sits on its anchor (least change).

        The legs have no ankle roll joint. With the feet parallel they cannot move one sole
        sideways against the other, and an exact solve answers a sideways error of a hundredth of a
        millimetre with a degree at the hips, which shows as a jump between samples. So a direction
        the legs can barely move the sole in (CHAIN_RCOND) is left as it is; `check` still wants
        the sole within 0.2 mm and 0.15 degree of its anchor.
        """
        q = np.array(np.atleast_2d(q), float)
        for _ in range(steps):
            tip, foot, jacobian = pose_test.FK(q[:, :16], self.frames)
            error = pose_test.errors((tip[1], tip[0]), tip, foot)[:, 6:]
            bad = np.abs(error).max(axis=1) > 1e-10
            if not bad.any():
                break
            step = (np.linalg.pinv(jacobian[bad, 6:, :10], rcond=CHAIN_RCOND) @ error[bad][:, :, None])[:, :, 0]
            q[bad, :10] += step
            if np.abs(step).max() < 1e-13:
                break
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
    def path_rows(self, a, b, at_least=1):
        """Rows from a to b, at most 0.5 degree a joint apart, the legs bent so both soles stay planted.

        Bending the legs moves them between samples too, so the samples are counted again until
        the widest step, legs included, is inside 0.5 degree. A step that more samples do not
        shrink is a jump (an end whose legs the bending would put elsewhere): past eight times
        the first count the rows are returned as they are, and path_ok fails them.
        at_least: a smallest number of steps.
        """
        a, b = np.asarray(a, float), np.asarray(b, float)
        steps = max(1, at_least, int(np.ceil(np.abs(b - a).max() / STEP - 1e-9)))
        most = 8 * steps
        while True:
            rows = np.linspace(a, b, steps + 1)
            rows[1:-1] = self.close_chain(rows[1:-1])
            widest = np.abs(np.diff(rows, axis=0)).max()
            more = int(np.ceil(steps * widest / STEP * 1.05))
            if widest <= STEP * (1 + 1e-6) or more > most:
                return rows
            steps = more

    def path_ok(self, rows, pad_last=False, jaw=None):
        """Whether every row passes, and no joint moves more than 0.6 degree from one row to the next
        (the stored file's own limit: a jump in the legs is not a path)."""
        if np.abs(np.diff(rows[:, :16], axis=0)).max() > 1.2 * STEP or not self.light(rows).all():
            return False
        if jaw is not None:
            rows = np.c_[rows[:, :16], np.full(len(rows), jaw)]
        last = len(rows) - 1
        coarse = np.unique(np.r_[np.arange(0, len(rows), 8), last])
        if not self.check(rows[coarse], pad=[len(coarse) - 1] if pad_last else ()).all():
            return False
        return bool(self.check(rows, pad=[last] if pad_last else ()).all())

    def find_path(self, a, b, samples, pad_last=False, jaw=None):
        """A clear path from a to b, the jaw held at `jaw` (rad; None: closed): direct, else through one
        waypoint, else through several (graph_path). (rows, how) or (None, why)."""
        stop = self.beyond_stop(b)
        if stop is not None:
            return None, f"beyond the angle at which the links at {stop} meet: no path from the hub reaches it"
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
        found = self.graph_path(a, b, pad_last, jaw)
        if found is not None:
            return found
        return None, f"no clear path from the hub (direct, {len(vias)} single waypoints and a graph of {GRAPH_NODES} tried)"

    def graph_path(self, a, b, pad_last=False, jaw=None):
        """A path from a to b through several waypoints, for where no single one does it, or None.

        The way down to the pickup is the case: lowering the shoulder overloads it unless the
        forearm is folded and rolled first, and unfolded again below. Waypoints are drawn over the
        arm's range on the hub's side of every stop, with the legs between a's and b's. The cheap
        checks (joint limits, shoulder load) give the shortest route over them; then each of its
        waypoints and stretches is checked in full, one that fails is dropped, and the route is
        found again. A route that passes is shortened where two of its waypoints join directly.
        """
        import heapq

        rng = np.random.default_rng(26)
        low = np.maximum(self.low[10:], self.free[:, 0])
        high = np.minimum(self.high[10:], self.free[:, 1])
        drawn = np.tile(a, (GRAPH_NODES, 1))
        drawn[:, :10] = a[:10] + rng.random((GRAPH_NODES, 1)) * (b[:10] - a[:10])
        drawn[:, 10:] = low + rng.random((GRAPH_NODES, 6)) * (high - low)
        drawn = self.close_chain(drawn)
        nodes = np.vstack([a, b, drawn[self.light(drawn)]])        # 0: a, 1: b
        gap = np.abs(nodes[:, None, :] - nodes[None, :, :]).max(axis=2)
        near = [set() for _ in nodes]
        for i, row in enumerate(np.argsort(gap, axis=1)[:, 1:GRAPH_NEAREST + 1]):
            for j in row:
                near[i].add(int(j))
                near[int(j)].add(i)
        light, node_ok, stretch, dead = {}, {0: True, 1: True}, {}, set()

        def light_ok(i, j):
            key = (min(i, j), max(i, j))
            if key not in light:
                rows = np.linspace(nodes[i], nodes[j], max(2, int(np.ceil(gap[i, j] / np.deg2rad(3))) + 1))
                light[key] = bool(self.light(rows).all())
            return light[key]

        def route():
            best, back, heap = {0: 0.0}, {}, [(0.0, 0)]
            while heap:
                d, i = heapq.heappop(heap)
                if i == 1:
                    out = [1]
                    while out[-1] != 0:
                        out.append(back[out[-1]])
                    return out[::-1]
                if d > best.get(i, np.inf):
                    continue
                for j in near[i]:
                    if node_ok.get(j, True) and (min(i, j), max(i, j)) not in dead and d + gap[i, j] < best.get(j, np.inf) \
                            and light_ok(i, j):
                        best[j], back[j] = d + gap[i, j], i
                        heapq.heappush(heap, (d + gap[i, j], j))
            return None

        def full(i, j):
            """The checked rows from waypoint i to j, or None."""
            if (i, j) not in stretch:
                rows = self.path_rows(nodes[i], nodes[j])
                stretch[i, j] = rows if self.path_ok(rows, pad_last and j == 1, jaw) else None
                if stretch[i, j] is None:
                    dead.add((min(i, j), max(i, j)))
            return stretch[i, j]

        while len(stretch) < GRAPH_STRETCHES:
            way = route()
            if way is None:
                return None
            for i in way[1:-1]:
                if i not in node_ok:
                    node_ok[i] = bool(self.check(nodes[i] if jaw is None else np.r_[nodes[i], jaw]).all())
            if not all(node_ok[i] for i in way):
                continue
            if any(full(i, j) is None for i, j in zip(way[:-1], way[1:])):
                continue
            k = 0
            while k < len(way) - 2:                  # shorten: join a waypoint to the furthest later one it reaches
                for far in range(len(way) - 1, k + 1, -1):
                    if len(stretch) < GRAPH_STRETCHES and light_ok(way[k], way[far]) and full(way[k], way[far]) is not None:
                        way = way[:k + 1] + way[far:]
                        break
                k += 1
            parts = [full(i, j) for i, j in zip(way[:-1], way[1:])]
            rows = np.vstack([part[:-1] for part in parts[:-1]] + [parts[-1]])
            return rows, "one waypoint" if len(way) == 3 else f"{len(way) - 2} waypoints"
        return None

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
    """Rows of 16 angles for the 96 targets, which are covered at the current stance, why the rest are
    not, and the study's own count of the postures as stored.

    Covered: the study's checks (resolve.passes) within the shoulder load limit and the build
    limits, on the hub's side of every stop (Checker.beyond_stop), with 5 mm between the arm's
    own bodies. At the study's stance the postures as stored must give the study's count, 85
    reached within the load limit: that is the test that the model is the study's. Those of them
    that fail one of this search's further rules are searched again. At the walking stance every
    target is.
    """
    q, _ = postures.read_targets()
    positions, rotations, _ = postures.target_frames()
    everything = np.arange(96)

    def parts(rows, targets):
        study, _ = resolve.passes(c.robot, c.pairs, rows, targets, positions, rotations)
        load = postures.within_limit(c.robot, rows)
        built = c.built(rows)
        near = np.array([c.beyond_stop(row) is None for row in rows])
        clear = np.zeros(len(rows), bool)
        keep = np.flatnonzero(study & load & built & near)
        if len(keep):
            clear[keep] = c.self_clear(rows[keep])
        return study, load, built, near, clear

    study, load, built, near, clear = parts(q, everything)
    as_stored = int((study & load).sum())
    if stance == "study":
        say(f"  as stored: {int(study.sum())} reached, {as_stored} within the shoulder load limit (the study's count); of those "
            f"{int((study & load & ~built).sum())} beyond the build limits, {int((study & load & built & ~near).sum())} beyond a stop, "
            f"{int((study & load & built & near & ~clear).sum())} without the 5 mm")
        if as_stored != STUDY_GATE:
            raise SystemExit(f"study: the postures as stored give {as_stored} within the load limit, not the study's "
                             f"{STUDY_GATE}: the model or its inputs differ from the study's. Stop and report it")
        missing = np.flatnonzero(study & load & ~(built & near & clear))
    else:
        missing = np.flatnonzero(~(study & load & built & near & clear))
    if limit is not None:
        missing = missing[:limit]
    again = set(missing.tolist()) if stance == "study" else set()     # had a stored posture, and were searched again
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
        study, load, built, near, clear = parts(q, everything)
    # A target searched again without success still holds its posture as stored: the reason says what
    # that posture fails, and that the search found no other. It does not say which rule the others failed.
    reasons, none_other = {}, "; searched again, and no other posture passes every rule"
    for t in everything:
        if not study[t]:
            reasons[t] = "no posture passes at this stance"
        elif not load[t]:
            reasons[t] = "over the shoulder load limit"
        elif not built[t]:
            reasons[t] = "beyond the build limits of shoulder yaw or pitch (hollow/BUILD.md)"
            if t in again:
                reasons[t] = "as stored it is " + reasons[t] + none_other
        elif not near[t]:
            reasons[t] = (f"its only posture lies beyond the angle at which the links at {c.beyond_stop(q[t])} meet: "
                          "no path from the hub reaches it")
            if t in again:
                reasons[t] = (f"as stored it lies beyond the angle at which the links at {c.beyond_stop(q[t])} meet, "
                              "where no path from the hub reaches it" + none_other)
        elif not clear[t]:
            reasons[t] = "no posture keeps 5 mm between the arm's own bodies"
            if t in again:
                reasons[t] = "as stored it keeps less than 5 mm between the arm's own bodies" + none_other
    return q, study & load & built & near & clear, reasons, as_stored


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


def fine_clip(c, q, jaw):
    """The clip's frames joined at most 0.5 degree apart at every joint and at the jaw, the legs bent to stay planted."""
    rows, jaws = [q[:1]], [jaw[:1]]
    for k in range(len(q) - 1):
        part = c.path_rows(q[k], q[k + 1], at_least=int(np.ceil(abs(jaw[k + 1] - jaw[k]) / STEP - 1e-9)))
        rows.append(part[1:])
        jaws.append(np.linspace(jaw[k], jaw[k + 1], len(part))[1:])
    return np.vstack(rows), np.concatenate(jaws)


def pickup_motion(c, hub, samples):
    """The hub to the end of the pickup clip: (rows of 16, the jaw at each, how, the jaw for the way
    back), or None and why.

    The clip's frames are up to 3 degrees apart, so they are joined at 0.5 degree like any other
    path and checked at every sample. The clip descends with the jaw open. The jaw opens either
    above the cube, after a path with it closed, or at the hub, before a path with it open.

    The way back: the motion ends with the jaw closed on the cube, so the program runs it
    backwards with the jaw held as it ended. The whole path is checked once more with the jaw
    there; where that fails the jaw for the way back is None and the program has no way back.
    The cube in the jaw is not in the model.
    """
    clip = np.loadtxt(PICKUP, delimiter=",", skiprows=1)[:, 1:]
    if not c.check(np.c_[clip[:, :16], clip[:, 16]]).all():
        return None, "the clip fails at this stance"
    q, jaw = fine_clip(c, clip[:, :16], clip[:, 16])
    if not c.check(np.c_[q, jaw]).all():
        return None, "the clip fails between its frames"
    opening = np.linspace(0, jaw[0], max(2, int(np.ceil(jaw[0] / STEP)) + 1))
    found = None
    if c.check(np.c_[np.tile(q[0], (len(opening), 1)), opening]).all():
        rows, how = c.find_path(hub, q[0], samples)
        if rows is not None:
            rows = np.vstack([rows, np.tile(q[0], (len(opening) - 1, 1))])
            path_jaw = np.r_[np.zeros(len(rows) - len(opening) + 1), opening[1:]]
            found = np.vstack([rows, q[1:]]), np.r_[path_jaw, jaw[1:]], f"{how}, the jaw opened above the cube"
    if found is None and c.check(np.c_[np.tile(hub, (len(opening), 1)), opening]).all():
        rows, how = c.find_path(hub, q[0], samples, jaw=jaw[0])
        if rows is not None:
            rows = np.vstack([np.tile(hub, (len(opening) - 1, 1)), rows])
            path_jaw = np.r_[opening[:-1], np.full(len(rows) - len(opening) + 1, jaw[0])]
            found = np.vstack([rows, q[1:]]), np.r_[path_jaw, jaw[1:]], f"the jaw opened at the hub, {how}"
    if found is None:
        return None, "no clear path from the hub to the clip's first frame"
    rows, path_jaw, how = found
    if np.abs(np.diff(rows, axis=0)).max() > 1.2 * STEP:        # the clip's part did not go through path_ok
        return None, "the clip's legs jump between its frames"
    held = float(path_jaw[-1])
    back = held if c.check(np.c_[rows, np.full(len(rows), held)]).all() else None
    return (rows, path_jaw, how, back), None


def offset_legs(legs, nominal, dx, dy, turn):
    """The legs nearest to `legs` whose right sole, seen from the left one, sits dx, dy (m) along
    the floor from `nominal` and turned by `turn` (rad) about the upright. Its height and tilt follow."""
    legs = np.asarray(legs, float)
    want = math.atan2(nominal[1, 0], nominal[0, 0]) + turn

    def residual(q):
        rel, _ = right_from_left(q)
        return np.r_[q - legs, 1e6 * (rel[0, 3] - nominal[0, 3] - dx), 1e6 * (rel[1, 3] - nominal[1, 3] - dy),
                     1e4 * (math.atan2(rel[1, 0], rel[0, 0]) - want)]

    return least_squares(residual, legs, xtol=1e-14, ftol=1e-14, gtol=1e-14).x


def offset_state(legs, nominal, mm, deg, angle, sign):
    """Legs the program would read as (mm, deg) from the hub's: the right sole moved in the direction
    `angle` (deg) and turned to the side `sign`, the distance and the turn each scaled until what
    robot/soduck/arm.py feet_offset measures (distance in space, whole turn) is at the level in
    both. The height and tilt that follow count in the reading, so in some directions the legs
    cannot give both at once: there the two are scaled down together until neither reads over the
    level. Returns the legs and what they read."""
    def at(far, turn):
        reach = 0.001 * mm * far
        off = offset_legs(legs, nominal, reach * math.cos(math.radians(angle)), reach * math.sin(math.radians(angle)),
                          sign * math.radians(deg) * turn)
        return off, sole_offset(right_from_left(off)[0], nominal)

    far = turn = 1.0
    for _ in range(60):
        off, reads = at(far, turn)
        ratio = reads[0] / mm, reads[1] / deg
        if max(abs(ratio[0] - 1), abs(ratio[1] - 1)) < 0.005:
            return off, reads
        far, turn = min(4.0, far / max(ratio[0], 0.05)), min(4.0, turn / max(ratio[1], 0.05))
        if min(far, turn) < 0.02:       # one of the two is over its level whatever the other does
            break
    for _ in range(20):
        off, reads = at(far, turn)
        over = max(reads[0] / mm, reads[1] / deg)
        if abs(over - 1) < 0.005:
            break
        far, turn = far / over, turn / over
    return off, reads


def standing(c, legs, hub, park_rows):
    """What fails for a robot standing on these legs with the arm in the carry posture, and the
    smallest support margin (mm). Three things, as robot/soduck/modes.py does them:

    - "standing": the posture itself;
    - "settle": the legs' move from there to the hub's angles, the arm kept (modes.py "settle at
      the hub"; a stored motion to a target starts only from the hub);
    - "park": the park from there with the legs where they stopped (modes.py _park_from).

    Every posture is placed on the feet its own legs give it. Leaves that stance in force.
    """
    failing, margins = [], []
    carry = hub[10:]

    def passes(rows, pad=()):
        margins.append(float(1000 * c.margin(rows).min()))
        return bool(c.check(rows, pad=pad).all())

    use_stance(legs)
    if not passes(np.r_[legs, carry]):
        failing.append("standing")
    rows = park_rows.copy()
    rows[:, :10] = legs
    if not passes(rows, pad=[len(rows) - 1]):
        failing.append("park")
    steps = max(1, int(np.ceil(np.abs(legs - hub[:10]).max() / STEP)))
    for between in np.linspace(legs, hub[:10], steps + 1)[1:-1]:
        use_stance(between)
        if not passes(np.r_[between, carry]):
            failing.append("settle")
            break
    return failing, min(margins)


def tolerance_level(job):
    """One level of `tolerance`: its row of the table. The checker is the one _SHARED before the processes were made."""
    c, legs, hub, park_rows = _SHARED
    mm, deg = job
    nominal, _ = right_from_left(legs)
    failing, margin, tried, bent = set(), np.inf, [], 0.0
    for angle in np.arange(0, 360, 45):
        for sign in (-1, 1):
            off, reads = offset_state(legs, nominal, mm, deg, angle, sign)
            tried.append(reads)
            bent = max(bent, float(np.abs(off - np.asarray(legs, float)).max()))
            bad, least = standing(c, off, hub, park_rows)
            failing.update(bad)
            margin = min(margin, least)
    use_stance(legs)
    tried = np.array(tried, float)
    return {"mm": mm, "deg": deg, "failing": sorted(failing), "margin_mm": round(margin, 2),
            "tried_mm": [round(float(tried[:, 0].min()), 2), round(float(tried[:, 0].max()), 2)],
            "tried_deg": [round(float(tried[:, 1].min()), 2), round(float(tried[:, 1].max()), 2)],
            "legs_deg": round(math.degrees(bent), 2)}


_SHARED = None


def tolerance(c, legs, hub, park_rows, jobs=1):
    """For each level (mm, deg): what fails for a robot whose feet read that far from the hub's.

    The program reads the feet from the leg angles (arm.feet_offset) and takes the stance when
    they read inside the tolerance. So a level is tried with legs that read it: the legs nearest
    to the hub's whose right sole sits that far off, in eight directions and both turns
    (offset_state), and `standing` says what fails there. It is not tried with the feet planted
    apart and the legs solved again flat: that is a robot set down in a different stance, which
    walking does not produce at the study's stance and the legs cannot do sideways at the
    walking stance.
    """
    global _SHARED
    _SHARED = c, legs, hub, park_rows
    if jobs > 1:
        with get_context("fork").Pool(jobs) as pool:
            table = pool.map(tolerance_level, TOLERANCE_LEVELS, chunksize=1)
    else:
        table = [tolerance_level(level) for level in TOLERANCE_LEVELS]
    for row in table:
        say(f"  feet {row['mm']:.0f} mm, {row['deg']:.1f} deg off: {'passes' if not row['failing'] else 'fails: ' + ', '.join(row['failing'])}; "
            f"smallest margin {row['margin_mm']:.1f} mm; tried reading {row['tried_mm'][0]:.2f} to {row['tried_mm'][1]:.2f} mm and "
            f"{row['tried_deg'][0]:.2f} to {row['tried_deg'][1]:.2f} deg, the legs up to {row['legs_deg']:.1f} deg from the hub's")
    return table


def policy_stand(c, stand, legs, hub, park_rows, table, jobs=1):
    """Where the walking policy stops: how its feet read from the hub's, what fails there, and how far around it passes.

    The legs are where the policy put them, so the limits kept for stored postures do not count for them:
    the first walk's policy stands on a knee at 90 degrees, 2 beyond what this search allows itself."""
    passing = [level for k, level in enumerate(table) if not any(lower["failing"] for lower in table[:k + 1])]
    nominal, _ = right_from_left(legs)
    reads = sole_offset(right_from_left(stand)[0], nominal)
    kept = c.low.copy(), c.high.copy()
    c.low[:10], c.high[:10] = np.minimum(c.low[:10], stand - STAND_ROOM), np.maximum(c.high[:10], stand + STAND_ROOM)
    try:
        bad, least = standing(c, stand, hub, park_rows)
        inside = bool(passing and reads[0] <= passing[-1]["mm"] and reads[1] <= passing[-1]["deg"]) if table else None
        policy = {"legs": stand, "reads_mm": float(reads[0]), "reads_deg": float(reads[1]), "failing": bad,
                  "margin_mm": least, "inside_tolerance": inside, "tolerance": []}
        say(f"  where the policy stands: its feet read {reads[0]:.1f} mm, {reads[1]:.1f} deg from this hub's"
            + ("" if inside is None else ", inside the tolerance" if inside else
               ", outside the tolerance: only the stand's own tolerance below lets the program leave Walk there")
            + f"; there {'everything passes' if not bad else ', '.join(bad) + ' fail'}, smallest margin {least:.1f} mm")
        if table and not bad:
            say("  around where the policy stands:")
            policy["tolerance"] = tolerance(c, stand, hub, park_rows, jobs)
    finally:
        c.low, c.high = kept
        use_stance(legs)
    return policy


def build_set(c, stance, legs, carry, args, stand=None):
    """stand: ten leg angles at which the walking policy stands, to try against this hub's feet tolerance."""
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
    q, covered, reasons, as_stored = covered_targets(c, stance, args.starts, 4 if args.quick else None)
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
            rows, jaw, how, back = found
            motions["pickup"] = {"postures": rows, "jaw_path": jaw, "back_jaw": back, "via": how,
                                 "margin_mm": float(1000 * c.margin(np.c_[rows, jaw]).min())}
            say(f"  pickup: {how}, {len(rows)} samples; the way back with the jaw held at "
                + (f"{np.rad2deg(back):.1f} deg passes" if back is not None else f"{np.rad2deg(jaw[-1]):.1f} deg FAILS: no way back"))
    else:
        without["pickup"] = "stored at the study's stance only: the cube's place is on the floor template"
    table = tolerance(c, legs, hub, park_rows) if not args.no_tolerance else []
    passing = [level for k, level in enumerate(table) if not any(lower["failing"] for lower in table[:k + 1])]
    if table:
        say("  feet tolerance: " + (f"{passing[-1]['mm']:.0f} mm, {passing[-1]['deg']:.1f} deg" if passing else "none: the first level fails"))
    policy = None if stand is None else policy_stand(c, np.asarray(stand, float), legs, hub, park_rows, table)
    say(f"  {stance} done in {time.time() - t0:.0f} s")
    return {"legs": legs, "hub": hub, "hub_jaw": hub_jaw, "park": park, "park_motion": park_motion,
            "motions": motions, "without_path": without, "covered": [int(t) for t in np.flatnonzero(covered)],
            "as_stored": as_stored, "tolerance": table, "policy_stand": policy}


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


def search_stance(stance, legs, carry, args, stand):
    """One stance's set, and the number of postures checked for it."""
    c = Checker()
    return build_set(c, stance, legs, carry, args, stand), c.rows_checked


def restand(stand, jobs=1):
    """policy_stand again for the walking set of stored.json, whose other inputs must be those of now."""
    stored = json.loads(OUT.read_text(encoding="utf-8"))
    changed = [name for name in SOURCES if name != "spikes/stored_motions/search.py" and stored["sources"][name] != digest(ROOT / name)]
    if changed or stand.shape != (10,):
        raise SystemExit(f"search again in full: {', '.join(changed)} changed" if changed else "--restand takes ten angles")
    found, c = stored["sets"]["walking"], Checker()
    legs = np.array(found["legs"], float)
    use_stance(legs)
    found["policy_stand"] = policy_stand(c, stand, legs, np.array(found["hub"], float), np.array(found["park_motion"]["postures"], float),
                                         found["tolerance"], jobs)
    stored["walking_legs_given"] = stand
    stored["policy_stand_by"] = digest(Path(__file__))      # sources keeps the search.py that found the postures
    OUT.write_text(json.dumps(as_list(stored), separators=(",", ":")) + "\n", encoding="utf-8")
    say(f"Wrote where the policy stands into {OUT.relative_to(ROOT)}")


def recheck(jobs=1):
    """After a change of the parts that moves no joint: the feet tolerance and the policy's stand of stored.json, tried again on the
    parts of now. Writes nothing. What fails must not have grown. replay.py does the same for the postures of the export."""
    stored, worse = json.loads(OUT.read_text(encoding="utf-8")), []
    say("changed since the search: " + (", ".join(n for n in SOURCES if stored["sources"][n] != digest(ROOT / n)) or "nothing"))
    for stance, found in stored["sets"].items():
        say(f"== {stance}")
        c, legs, hub = Checker(), np.array(found["legs"], float), np.array(found["hub"], float)
        rows = np.array(found["park_motion"]["postures"], float)
        use_stance(legs)
        pairs = [(found["tolerance"], tolerance(c, legs, hub, rows, jobs))]
        if found.get("policy_stand"):
            before = found["policy_stand"]
            now = policy_stand(c, np.array(before["legs"], float), legs, hub, rows, pairs[0][1], jobs)
            pairs += [([before], [now]), (before.get("tolerance", []), now.get("tolerance", []))]
        for old, new in pairs:
            if len(new) < len(old) or any(set(n["failing"]) - set(o["failing"]) for o, n in zip(old, new)):
                worse.append(stance)
    say("recheck: " + (f"worse at {', '.join(worse)}" if worse else "nothing fails that passed at the search"))
    return int(bool(worse))


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--quick", action="store_true", help="four targets a stance, to try the script")
    parser.add_argument("--starts", type=int, default=128, help="starting postures per target search (walking)")
    parser.add_argument("--jobs", type=int, default=1, help="2: the two stances at the same time (2.8 GB each); with --restand, that many levels at once")
    parser.add_argument("--no-tolerance", action="store_true", help="skip the feet tolerance")
    parser.add_argument("--restand", metavar="LEGS", help="ten leg angles: only try again where the policy stands, for the "
                        "walking set already in stored.json, and write that into it")
    parser.add_argument("--recheck", action="store_true", help="only try the feet tolerance and the policy's stand of stored.json again on "
                        "the parts of now, and write nothing: exit 1 if something fails that passed")
    parser.add_argument("--walking-legs", help="ten leg angles in rad, the study's order (left five, right five), "
                        "where the policy stands after a stop; flattened as upstream's init_pos is. Default: init_pos")
    args = parser.parse_args()
    if args.recheck:
        raise SystemExit(recheck(args.jobs))
    if args.restand:
        restand(np.array([float(v) for v in args.restand.split(",")]), args.jobs)
        return
    t0 = time.time()
    c = Checker()
    carry = postures.read_arm("fold_waypoint")[0]
    given = None if args.walking_legs is None else np.array([float(v) for v in args.walking_legs.split(",")])
    if given is not None and given.shape != (10,):
        raise SystemExit("--walking-legs takes ten angles")
    walking = walking_legs() if given is None else flat_legs(given)
    inputs = {name: digest(ROOT / name) for name in SOURCES}
    sets = {}
    work = [(stance, legs, carry, args, None if stance == "study" else UPSTREAM_INIT if given is None else given)
            for stance, legs in (("study", STUDY_LEGS), ("walking", walking))]
    if args.jobs > 1:
        with Pool(2) as pool:                  # each stance has its own process: use_stance changes the study's modules
            done = pool.starmap(search_stance, work)
    else:
        done = [search_stance(*w) for w in work]
    for (stance, *_), (found, checked) in zip(work, done):
        sets[stance] = found
        c.rows_checked += checked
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
        "sources": inputs,
        "rows_checked": c.rows_checked,
        "seconds": round(time.time() - t0),
    }
    target = OUT.with_name("stored_quick.json") if args.quick else OUT
    target.write_text(json.dumps(as_list(out), separators=(",", ":")) + "\n", encoding="utf-8")
    say(f"Wrote {target.relative_to(ROOT)}: {c.rows_checked} postures checked in {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
