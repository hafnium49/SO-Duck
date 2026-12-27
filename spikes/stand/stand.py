"""The stand for bring-up stages 1 to 3, the feet's blocks for stage 2, and the tether for stages 4 and 5.

    python spikes/stand/stand.py --sheets > spikes/stand/stand.txt     # about 6 minutes on 4 cores
    python spikes/stand/stand.py --guard-jogs > spikes/stand/guard_jogs.txt     # under 2 minutes

Needs the model's meshes: scripts/restore_assets.py, then hollow/cad/build_parts.py --stock.

The stand is one board with one wooden post behind the robot. A beam runs forward from its top under the trunk's
centreline. A plate on the beam's front end carries the belly, held by hook-and-loop tape, and a shelf on the beam
carries the tail. There is no post under the belly or in front of it: over all the stored motions together the legs leave
free only a narrow strip along the centreline there, and in front the arm comes down to its pickup. On the stand the feet hang free, so
stage 3 can move the legs through every stored stance. For stage 2 the feet
stand on two blocks, one block height under the soles of the study's stance, which puts the ten unpowered leg
joints at the angles the stage 2 runner assumes.

Checked here, on the model (hollow/robot.xml, simulation only, nothing has been built):
- the distance from every piece to the legs and to the arm, over every posture of every stored motion of both
  stances and of the moves between the stances (robot/soduck/data/motions.json);
- the same with the trunk a little off its place on the stand, and with the legs hanging limp;
- how far the beam and the board give under the robot, and what the post's screws hold;
- what else the arm does there: the jogs up to the guard's limits of stages 2 and 3, and stage 2's sweeps and load
  postures (--guard-jogs, on its own);
- the stage 2 posture itself, the legs at the study hub, against the posts, the blocks and the arm's paths;
- what a trunk held a little too high, too low or tilted does to the ten leg angles and to the arm's clearance;
- where the weight sits over the board, for tipping;
- the tether of stages 4 and 5, a cord round the foot of the arm's mount, against the arm and the legs.

Distances are from points spaced 3 mm or less on every mesh, so a true gap can be a little smaller than the
figure. Where the legs come nearest it is measured on the meshes themselves too. The legs while walking under a policy are not among the stored stances.

Everything is in the trunk's frame, mm: x forward, y left, z up, the neck socket at the origin.
"""

import argparse
import hashlib
import itertools
import math
import multiprocessing
import re
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(REPO / "robot"))
from soduck import arm as armlib, bench, config, library  # noqa: E402

BLOCK = 76.0                # two layers of 38 mm timber under each foot
PAD = 4.0                   # hook-and-loop tape closed, between the plate and the belly
TIMBER = 38.0               # the thickness of 2x4 and 2x2 timber
WIDE = 89.0                 # the width of 2x4 timber
POST_FRONT = -175.0         # the post's front face. The legs come to x -170 beside the centreline
PLATE = (-40.0, 44.0, 35.0) # the belly plate: from and to along x, and half its width
SHELF = (-133.0, 30.0)      # where the tail shelf ends in front, the tail resting on its edge, and half its width
BOARD = 12.0                # the thickness of the board and of the plate
FOOT_IN = 15.0              # the board's rubber feet, inside its corners
SCREWS = (30.0, 9.0)        # the post's four screws at each end, from its axis: fore and aft, and sideways
STRIP, TAPE_N = 25.0, 20.0  # a strip of the tape on the plate, along x, and the pull in N it is taken to hold: assumed, on the low side
CLAMP = (50.0, 50.0, 60.0)  # room for a clamp on each of the board's back corners: along x, along y, and up
PAYLOAD_KG = 0.1            # the weight that stage 3 hangs on the gripper
SPACING = 3.0               # mm between the points taken on the meshes
LEG_ROOTS = ("hip_roll_assembly", "hip_roll_assembly_2")
TRUNK = "trunk_assembly"
GUARD = REPO / "robot" / "soduck" / "data" / "guard_data.json"


class Model:
    def __init__(self):
        self.m = mujoco.MjModel.from_xml_path(str(REPO / "hollow" / "robot.xml"))
        self.d = mujoco.MjData(self.m)
        self.trunk = self.m.body(TRUNK).id
        self.cols = [self.m.joint(j).qposadr[0] for j in config.JOINTS_16]
        self.jaw = self.m.joint("gripper").qposadr[0]
        legs = self._below([self.m.body(n).id for n in LEG_ROOTS])
        fixed = {b for b in range(self.m.nbody) if self._moves(b) is False}
        self.groups = {"legs": legs, "arm": set(range(1, self.m.nbody)) - legs - fixed}
        self.points = {b: self._sample(b) for b in range(self.m.nbody)}
        mujoco.mj_kinematics(self.m, self.d)
        self.fixed_points = np.vstack([self._place(b) for b in sorted(fixed) if len(self.points[b])])

    def _below(self, roots):
        out = set()
        for b in range(self.m.nbody):
            x = b
            while x > 0 and x not in roots:
                x = self.m.body_parentid[x]
            if x in roots:
                out.add(b)
        return out

    def _moves(self, b):
        """Whether a joint lies between this body and the trunk."""
        while b > 0 and b != self.trunk:
            if self.m.body_jntnum[b]:
                return True
            b = self.m.body_parentid[b]
        return False

    def mesh(self, g):
        """A mesh's corners in its body's frame, mm, and its triangles."""
        k = self.m.geom_dataid[g]
        v = self.m.mesh_vert[self.m.mesh_vertadr[k]:self.m.mesh_vertadr[k] + self.m.mesh_vertnum[k]] * 1000
        f = self.m.mesh_face[self.m.mesh_faceadr[k]:self.m.mesh_faceadr[k] + self.m.mesh_facenum[k]]
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, self.m.geom_quat[g])
        return v @ R.reshape(3, 3).T + self.m.geom_pos[g] * 1000, f

    def _sample(self, b):
        """Points on the body's meshes in the body's frame, mm, at most SPACING apart, thinned to a grid."""
        out = []
        for g in range(self.m.ngeom):
            if self.m.geom_bodyid[g] != b or self.m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
                continue
            v, f = self.mesh(g)
            t = v[f]
            longest = np.linalg.norm(t - np.roll(t, 1, axis=1), axis=2).max(axis=1)
            for n in np.unique(np.maximum(1, np.ceil(longest / SPACING)).astype(int)):
                tri = t[np.maximum(1, np.ceil(longest / SPACING)).astype(int) == n]
                i, j = np.meshgrid(np.arange(n + 1), np.arange(n + 1))
                keep = i + j <= n
                u, w = i[keep] / n, j[keep] / n
                out.append((tri[:, None, 0] * (1 - u - w)[None, :, None] + tri[:, None, 1] * u[None, :, None]
                            + tri[:, None, 2] * w[None, :, None]).reshape(-1, 3))
        if not out:
            return np.zeros((0, 3))
        p = np.vstack(out)
        _, first = np.unique(np.round(p / (SPACING / 2)).astype(int), axis=0, return_index=True)
        return p[first]

    def pose(self, joints, jaw=0.0):
        self.d.qpos[self.cols] = joints
        self.d.qpos[self.jaw] = jaw
        mujoco.mj_kinematics(self.m, self.d)

    def _place(self, b):
        R0, p0 = self.d.xmat[self.trunk].reshape(3, 3), self.d.xpos[self.trunk]
        R = R0.T @ self.d.xmat[b].reshape(3, 3)
        return self.points[b] @ R.T + (self.d.xpos[b] - p0) @ R0 * 1000

    def cloud(self, group):
        return np.vstack([self._place(b) for b in sorted(self.groups[group]) if len(self.points[b])])

    def com(self):
        mujoco.mj_comPos(self.m, self.d)
        R0, p0 = self.d.xmat[self.trunk].reshape(3, 3), self.d.xpos[self.trunk]
        return (self.d.subtree_com[1] - p0) @ R0 * 1000


    def grip(self):
        """The point between the gripper's tips."""
        mujoco.mj_kinematics(self.m, self.d)
        R0, p0 = self.d.xmat[self.trunk].reshape(3, 3), self.d.xpos[self.trunk]
        return (self.d.site_xpos[self.m.site("gripperframe").id] - p0) @ R0 * 1000


# ------------------------------------------------------------------ the pieces
def pieces(floor_z, belly):
    """name -> (low corner, high corner). floor_z: the soles' floor under the trunk's origin, the legs at the study hub.
    belly: the flat underside of the trunk."""
    top = floor_z - BLOCK                             # the board's top
    plate = belly - PAD
    beam = plate - BOARD
    x0, x1, half = PLATE
    out = {
        "board": ((-270, -150, top - BOARD), (120, 150, top)),
        "post": ((POST_FRONT - WIDE, -TIMBER / 2, top), (POST_FRONT, TIMBER / 2, beam - TIMBER)),
        "beam": ((POST_FRONT - WIDE, -TIMBER / 2, beam - TIMBER), (x1, TIMBER / 2, beam)),
        "belly plate": ((x0, -half, beam), (x1, half, plate)),
        "tail shelf": ((SHELF[0] - WIDE, -SHELF[1], beam), (SHELF[0], SHELF[1], beam + TIMBER)),
    }
    return {k: (np.array(a, float), np.array(b, float)) for k, (a, b) in out.items()}


# Assumed, on the low side: softwood and MDF along the bend, N/mm2; and their weight, kg/mm3.
E_WOOD, E_MDF = 7000.0, 2500.0
WOOD, MDF = 400e-9, 650e-9


def gives(stand, weight, x):
    """What gives under a load (N) on the beam at x: (mm it sinks there, degrees the beam leans nose down, N on each of the
    post's two rear screws). The board lies on its four rubber feet; the joints are taken as tight."""
    post, board = stand["post"], stand["board"]
    axis, front = (post[0][0] + post[1][0]) / 2, post[1][0]
    moment, reach = weight * (x - axis), x - front
    width, depth = board[1][1] - board[0][1], post[1][0] - post[0][0]
    span = board[1][0] - board[0][0] - 2 * FOOT_IN
    a = axis - board[0][0] - FOOT_IN
    turn = moment * (a ** 3 + (span - a) ** 3) / (3 * E_MDF * width * BOARD ** 3 / 12 * span ** 2)
    turn += moment * (post[1][2] - post[0][2]) / (E_WOOD * TIMBER * depth ** 3 / 12)
    bend = weight * reach ** 3 / (3 * E_WOOD * TIMBER ** 4 / 12)
    lever = depth / 2 + SCREWS[0] - 8                 # from the rear screws to where the front of the post presses
    return turn * (x - axis) + bend, math.degrees(turn), moment / lever / 2


def twists(stand, moment):
    """How far the plate turns sideways (deg) under a moment about the beam (N mm): the beam twisted, the post bent over its thin
    side, and the board bent across, of which 150 mm by the post are taken to carry."""
    post, board = stand["post"], stand["board"]
    reach = (PLATE[0] + PLATE[1]) / 2 - post[1][0]
    turn = moment * reach / (E_WOOD / 16 * 0.141 * TIMBER ** 4)
    turn += moment * (post[1][2] - post[0][2]) / (E_WOOD * (post[1][0] - post[0][0]) * TIMBER ** 3 / 12)
    turn += moment * (board[1][1] - board[0][1] - 2 * FOOT_IN) / 12 / (E_MDF * 150 * BOARD ** 3 / 12)
    return math.degrees(turn)


def top_of(stand):
    return stand["board"][1][2]


def blocks(floor_z):
    return {f"{side} foot's block": (np.array([-63.0, min(s * 49, s * 138), floor_z - BLOCK]),
                                     np.array([57.0, max(s * 49, s * 138), floor_z])) for side, s in (("left", 1), ("right", -1))}


def box_distances(P, box):
    return np.sqrt((np.maximum(np.maximum(box[0] - P, P - box[1]), 0) ** 2).sum(axis=1))


def to_box(P, box):
    return float(box_distances(P, box).min())


def cord_distances(P, points):
    """From each of P to a cord through the points given."""
    out = np.full(len(P), np.inf)
    for a, b in zip(points[:-1], points[1:]):
        t = np.clip((P - a) @ (b - a) / ((b - a) @ (b - a)), 0, 1)
        out = np.minimum(out, np.linalg.norm(P - a - t[:, None] * (b - a), axis=1))
    return out


def ray_distances(P, origin, direction, length=900.0):
    rel = P - origin
    t = np.clip(rel @ direction, 0, length)
    return np.linalg.norm(rel - t[:, None] * direction, axis=1)


# The tether: a cord round the foot of the arm's mount, just above the roof, led over the roof's right rear.
FOOT_CORD = (np.array([-68.0, -26.0, 108.0]), np.array([18.0, 26.0, 116.0]))
ROOF_LANE = (np.array([-150.0, -54.0, 108.0]), np.array([-65.0, -36.0, 114.0]))


def tether(azimuth_deg, up_deg):
    """The taut cord from the mount's right rear corner: azimuth from straight back towards the right, and up."""
    a, u = math.radians(azimuth_deg), math.radians(up_deg)
    return np.array([-68.0, -26.0, 112.0]), np.array([-math.cos(a) * math.cos(u), -math.sin(a) * math.cos(u), math.sin(u)])


# The hold-down of stages 2 and 3: the tether's cord from two screws on one side of the shelf, up over the tail, round the front of
# the mount's upright and back down to two screws on the other side.
CORD = 5.0                  # its thickness
CORD_PULL_N = 40.0          # how hard a hand pulls it tight before it is made fast, assumed: as much as lifting 4 kg
CORD_SLACK_N = 20.0         # and what is left of it once the cord has crept, assumed
CORD_EA_N = 1500.0          # its stiffness, pull per share of stretch, assumed for the soft 5 mm polypropylene cord of the purchase list: 1 % longer at 15 N
CLEATS = (27.0, 78.0, 19.0)  # the two screws on each side of the shelf: behind its front edge, and above its underside
BUMP = ((1.0, 0.5), (1.0, 1.0))  # a hand with its forearm that knocks the gripper: kg, m/s
LIMP_RAD_S = 4.9            # the fastest that a limp arm swung before it landed in spikes/falls


def hold_down(stand):
    """The cord's middle line, mm, one side after the other. Its corners lie on the roof, on the tail's slope and on the mount."""
    front, half, low = stand["tail shelf"][1][0], stand["tail shelf"][1][1], stand["tail shelf"][0][2]
    r = CORD / 2
    side = np.array([[front - CLEATS[0], half + r, low + CLEATS[2]], [-139.0, 36.5, 83.0 + r], [-118.0, 33.0, 108.0 + r],
                     [-104.0, 28.0 + r, 108.0 + r], [-62.0, 20.0 + r, 108.0 + r], [-11.0 + r, 20.0 + r, 108.0 + r]])
    return np.vstack([side, (side * (1, -1, 1))[::-1]])


class Held:
    """The robot as one stiff body on the plate, tipping over an edge of it, held by its weight and by the cord; hand formulas.
    The cord is taken to slide freely round its corners, which holds least."""

    def __init__(self, body, under, cord, tight):
        d, t = body.d, body.trunk
        R0 = d.xmat[t].reshape(3, 3)
        self.P, self.kg = (d.xipos - d.xpos[t]) @ R0 * 1000, body.m.body_mass.copy()
        self.under, self.cord, self.tight = under, cord, tight

    def turned(self, P, edge, angle):
        """Points after the robot has tipped by `angle` over the front, left or right edge of the plate."""
        k, sign, at = {"front": (0, 1, PLATE[1]), "left": (1, 1, PLATE[2]), "right": (1, -1, -PLATE[2])}[edge]
        out, a = np.array(P, float), sign * (P[:, k] - at)
        h = P[:, 2] - self.under
        out[:, k] = at + sign * (a * math.cos(angle) + h * math.sin(angle))
        out[:, 2] = self.under + h * math.cos(angle) - a * math.sin(angle)
        return out

    def energy(self, edge, angle):
        """What it takes to get there, N mm."""
        total = 9.81 * self.kg @ (self.turned(self.P, edge, angle) - self.P)[:, 2]
        if self.tight is not None:
            moved = self.turned(self.cord, edge, angle)
            moved[[0, -1]] = self.cord[[0, -1]]
            length = lambda c: np.linalg.norm(np.diff(c, axis=0), axis=1).sum()      # noqa: E731
            more = length(moved) - length(self.cord)
            total += self.tight * more + CORD_EA_N / length(self.cord) * more ** 2 / 2 if more > -self.tight * length(self.cord) / CORD_EA_N else 0
        return total

    def moment(self, edge, angle=0.0):
        return (self.energy(edge, angle + 1e-4) - self.energy(edge, angle)) / 1e-4

    def inertia(self, edge):
        k, at = {"front": (0, PLATE[1]), "left": (1, PLATE[2]), "right": (1, -PLATE[2])}[edge]
        return float(self.kg @ ((self.P[:, k] - at) ** 2 + (self.P[:, 2] - self.under) ** 2))      # kg mm2

    def knocked(self, edge, spin, more=0.0):
        """How far (deg) it tips when it sets off with the angular momentum `spin` (kg mm2/s) and `more` kg mm2 go along; None if it goes over."""
        start = spin ** 2 / 2 / (self.inertia(edge) + more) / 1000                       # N mm
        for deg in np.arange(0, 45, 0.25):
            if self.energy(edge, math.radians(deg)) >= start:
                return deg
        return None


def inputs(*more):
    """What a run stands on, as one checksum, whatever the line endings: the stored motions, the model with its meshes, and `more`.
    hollow/tests/test_stand.py holds it to today's files."""
    model = REPO / "hollow" / "robot.xml"
    text = model.read_text(encoding="utf-8")
    folder = re.search(r'meshdir="([^"]*)"', text)
    folder = model.parent / (folder[1] if folder else "")
    names = [folder / name for name in sorted(set(re.findall(r'<mesh [^>]*file="([^"]+)"', text)))]
    total = hashlib.sha256()
    for path in (library.MOTIONS, model, *names, *more):
        raw = path.read_bytes()
        total.update(raw if path.suffix == ".stl" else raw.replace(b"\r\n", b"\n"))
    return total.hexdigest()[:16]


def postures(sets, restance, step):
    """(sixteen joints, jaw) over every stored motion; the moves between the stances too."""
    for stance, stored in sets.items():
        for name, motion in stored.library.items():
            n = len(motion.postures)
            for i in sorted(set(range(0, n, step)) | {n - 1}):
                jaw = float(motion.jaw_path[i]) if motion.jaw_path is not None else motion.jaw[1]
                yield f"{stance} {name}", motion.postures[i], jaw
    for (a, b), motion in restance.items():
        if a < b:
            for i in range(0, len(motion.postures), step):
                yield f"{a} to {b}", motion.postures[i], 0.0


def guard_jogs(hub, step):
    """(name, what ends it, the postures) of every jog that stages 2 and 3 make up to the guard's limits, from the study hub: held until the guard has refused for a second in all."""
    from soduck.stage_arm import JOGS
    still = {"move": (0.0, 0.0, 0.0), "turn": (0.0, 0.0, 0.0)}
    for name, ways, _ in JOGS:
        free = armlib.FreeControl(margins=armlib.ON_STAND)
        free.take_over(hub, 0.0)
        path, reason = [hub], None
        for way, seconds in ways:
            refused = 0                     # with the key held, a short brake beside the arm's own parts is not yet the end of the way
            for _ in range(round((seconds or 40.0) / config.LOOP_S)):
                q, _, now = free.step({"move": tuple(map(float, way)), "turn": still["turn"]}, 0.0)
                path.append(np.array(q))
                reason, refused = now or reason, refused + bool(now)
                if refused * config.LOOP_S >= 1.0:
                    break
            while free.moving:
                path.append(np.array(free.step(still, 0.0)[0]))
        yield name, reason, path[::step] + [path[-1]]


# ------------------------------------------------------------------ stage 2: a trunk held not quite right
def legs_for(arm, legs, moved):
    """Leg angles whose soles stay on the floor's outlines when the trunk sits at `moved` (4x4, m) from where it should."""
    want = armlib.sole_frames(arm, legs)
    want = [np.linalg.inv(moved) @ S for S in want]
    q = np.array(legs, float)
    for _ in range(30):
        now = armlib.sole_frames(arm, q)
        err = np.concatenate([_twist(now[k], want[k]) for k in (0, 1)])
        J = np.zeros((12, 10))
        for j in range(10):
            dq = q.copy()
            dq[j] += 1e-6
            other = armlib.sole_frames(arm, dq)
            J[:, j] = np.concatenate([_twist(now[k], other[k]) for k in (0, 1)]) / 1e-6
        step = np.linalg.lstsq(J, err, rcond=None)[0]
        q += step
        if np.abs(step).max() < 1e-9:
            break
    return q


def _twist(A, B):
    from soduck.guard import matrix_to_rotvec
    return np.r_[B[:3, 3] - A[:3, 3], 0.1 * matrix_to_rotvec(B[:3, :3] @ A[:3, :3].T)]      # 0.1 m a radian


def tilted(roll=0.0, pitch=0.0, dz=0.0, dx=0.0, dy=0.0, yaw=0.0):
    from soduck.guard import rotvec_to_matrix
    T = np.eye(4)
    T[:3, :3] = rotvec_to_matrix(np.radians([roll, pitch, yaw]))
    T[:3, 3] = np.array([dx, dy, dz]) / 1000
    return T


def fixture_check(arm, stored, legs):
    """How many of the stage 2 paths the guard still passes with the legs at `legs` instead of the hub's."""
    fixed = bench.arm_paths(stored, arm)
    arm.set_stance(legs)
    bad = []
    for name, motion in fixed.library.items():
        for q in motion.postures[::5, 10:]:
            if not arm.check(q, 0.0, *arm.fk(q), clearance=0.0)[0]:
                bad.append(name)
                break
    arm.set_stance(stored.hub[:10])
    return len(fixed.library), bad


OFF_PLACE = (("5 mm high", {"dz": 5}), ("5 mm low", {"dz": -5}), ("5 mm forward", {"dx": 5}), ("5 mm left", {"dy": 5}),
             ("nose down 2 deg", {"pitch": 2}), ("nose up 1 deg", {"pitch": -1}), ("nose up 2 deg", {"pitch": -2}),
             ("leaning left 2 deg", {"roll": -2}),
             ("5 mm high, 5 forward, 5 left, 2 deg down and 2 deg right", dict(dz=5, dx=5, dy=5, pitch=2, roll=2)))


# how a trunk off its place looks to stage 3's check of the legs' zeros (soduck/stage_robot.py)
ZEROS = (("5 mm high", {"dz": 5}), ("5 mm forward", {"dx": 5}), ("nose down 2 deg", {"pitch": 2}), ("3 mm left", {"dy": 3}), ("leaning 2 deg", {"roll": 2}),
         ("3 mm high, 5 back, 3 left, 1 deg up and 1 deg right", dict(dz=3, dx=-5, dy=3, pitch=-1, roll=1)),
         OFF_PLACE[-1])


# the same where the wood is cut out of square: the post leans about its foot, or the plate on the beam. (label, turns: (about, roll, pitch))
FOOT, SEAT = "foot", "plate"
SAW = (("the post's foot 1 mm out over its 38 mm side", ((FOOT, math.degrees(1 / TIMBER), 0),)),
       ("the post's foot 2 mm out over its 38 mm side", ((FOOT, math.degrees(2 / TIMBER), 0),)),
       ("an end of the post 1 mm out over its 89 mm side, nose up", ((FOOT, 0, -math.degrees(1 / WIDE)),)),
       ("packed: the post and the plate 0.3 deg out to one side", ((FOOT, 0.3, 0), (SEAT, 0.3, 0))),
       ("packed: the post and the plate 0.5 deg out to one side", ((FOOT, 0.5, 0), (SEAT, 0.5, 0))),
       ("packed: 0.5 deg nose down", ((FOOT, 0, 0.5),)))


def leans(turns, stand):
    """The trunk's place (4x4, m) on a stand whose post or plate leans by the given degrees."""
    post = stand["post"]
    pivots = {FOOT: ((post[0][0] + post[1][0]) / 2, post[0][2]), SEAT: ((PLATE[0] + PLATE[1]) / 2, stand["belly plate"][0][2])}
    out = np.eye(4)
    for about, roll, pitch in turns:
        x, z = pivots[about]
        back = np.eye(4)
        back[:3, 3] = -x / 1000, 0, -z / 1000
        out = out @ np.linalg.inv(back) @ tilted(roll=roll, pitch=pitch) @ back
    return out


def saw(case):
    label, T = case
    from soduck.stage_robot import MIRROR
    arm, stored = armlib.load_arm(), library.load()[0]["study"]
    legs = stored.hub[:10]
    arm.set_stance(legs)
    q = legs_for(arm, legs, T)
    off = np.degrees(q - legs)
    n, bad = fixture_check(arm, stored, q)
    return f"  {label:58s} {np.abs(off).max():4.1f} deg   {np.abs(off[:5] - MIRROR * off[5:]).max():4.1f} deg   {len(bad)} of {n}"


def zeros(case):
    label, kw = case
    from soduck.stage_robot import MIRROR
    arm, legs = armlib.load_arm(), library.load()[0]["study"].hub[:10]
    arm.set_stance(legs)
    off = np.degrees(legs_for(arm, legs, tilted(**kw)) - legs)
    return f"  {label:58s} {np.abs(off).max():4.1f} deg   {np.abs(off[:5] - MIRROR * off[5:]).max():4.1f} deg"


def off_place(case):
    label, kw = case
    arm, stored = armlib.load_arm(), library.load()[0]["study"]
    legs = stored.hub[:10]
    arm.set_stance(legs)
    q = legs_for(arm, legs, tilted(**kw))
    n, bad = fixture_check(arm, stored, q)
    return (f"  {label:58s} {np.degrees(np.abs(q - legs)).max():4.1f} deg   {len(bad)} of {n}"
            + (" " + ", ".join(bad) if bad else ""))


# where the trunk may sit on the stand instead of its place, for the legs' clearance at stages 1 and 3: off by 5 mm or 2 degrees
# in one way, in two or three ways at once with every choice of sides, and in all five
AWRY = {"forward or back": "dx", "to a side": "dy", "leaning": "roll", "nose up or down": "pitch", "turned": "yaw"}


def set_down():
    """(how many ways off, the words, what tilted() takes) of every such place."""
    for n in (1, 2, 3, 5):
        for ways in itertools.combinations(AWRY, n):
            for signs in itertools.product((1, -1), repeat=n):
                yield n, ", ".join(ways), {AWRY[w]: sign * (5 if AWRY[w][0] == "d" else 2) for w, sign in zip(ways, signs)}


# where a front post cannot stand: the one of 2026-12-23, one ahead of the legs, and what is left between the legs
NO_POST = {"the front post of 2026-12-23": ((32, -19), (70, 19)), "a 38 mm post ahead of the legs": ((90, -19), (128, 19)),
           "a sheet of no thickness on the centreline": ((-40, 0), (90, 0))}


class Clouds:
    """The points of the moving bodies in clusters of some 20 mm, each in a ball. The nearest approach is looked for only in the
    clusters whose ball comes nearer than what was found so far. That skips nearly all and changes no result."""
    CELL = 20.0

    def __init__(self, body):
        self.body, self.sets = body, {}
        for g in ("legs", "arm"):
            bodies, middles, radii, points = [], [], [], []
            for b in sorted(body.groups[g]):
                P = body.points[b]
                if not len(P):
                    continue
                _, cell = np.unique(np.floor(P / self.CELL).astype(int), axis=0, return_inverse=True)
                for k in range(cell.max() + 1):
                    Q = P[cell.ravel() == k]
                    c = (Q.min(axis=0) + Q.max(axis=0)) / 2
                    bodies.append(b)
                    middles.append(c)
                    radii.append(np.linalg.norm(Q - c, axis=1).max() + 1e-6)
                    points.append(Q)
            self.sets[g] = np.array(bodies), np.array(middles), np.array(radii), points

    def frames(self):
        """Each body's turn and place in the trunk's frame, mm."""
        d, t = self.body.d, self.body.trunk
        R0 = d.xmat[t].reshape(3, 3)
        self.R = R0.T @ d.xmat.reshape(-1, 3, 3)
        self.p = (d.xpos - d.xpos[t]) @ R0 * 1000
        self.c = {g: np.einsum("nij,nj->ni", self.R[b], c) + self.p[b] for g, (b, c, _, _) in self.sets.items()}

    def nearest(self, g, distance, best, move=lambda P: P):
        """The least distance(points) over the group's points, or `best` if none is nearer."""
        b, _, r, points = self.sets[g]
        bound = distance(move(self.c[g])) - r
        for k in np.argsort(bound)[:np.count_nonzero(bound < best)]:
            if bound[k] >= best:
                break
            best = min(best, float(distance(move(points[k] @ self.R[b[k]].T + self.p[b[k]])).min()))
        return best


def exact(body, q, box):
    """The nearest approach of the legs to a box at one posture, on the meshes themselves instead of on points."""
    import fcl
    body.pose(q)
    frames = Clouds(body)
    frames.frames()
    low, high = box
    piece, best = fcl.CollisionObject(fcl.Box(*(high - low)), fcl.Transform((low + high) / 2)), math.inf
    for g in range(body.m.ngeom):
        b = body.m.geom_bodyid[g]
        if b not in body.groups["legs"] or body.m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        v, f = body.mesh(g)
        shape = fcl.BVHModel()
        shape.beginModel(len(v), len(f))
        shape.addSubModel(v, f)
        shape.endModel()
        best = min(best, fcl.distance(fcl.CollisionObject(shape, fcl.Transform(frames.R[b], frames.p[b])), piece))
    return best


def limp(body, start):
    """The ten leg joints where the legs hang without torque: downhill from `start` by gravity's own torque, inside the joints' ranges."""
    m, d = body.m, body.d
    joints = [m.joint(j).id for j in config.JOINTS_16[:10]]
    dofs, (low, high) = [m.jnt_dofadr[j] for j in joints], np.array([m.jnt_range[j] for j in joints]).T
    q, step = np.array(start, float), 0.5
    height = lambda: float(m.body_mass @ d.xipos[:, 2])      # noqa: E731
    body.pose(q)
    mujoco.mj_comPos(m, d)
    now = height()
    while step > 1e-5:
        pull = np.array([sum(m.body_mass[b] * mujoco_pull(m, d, b, dof) for b in body.groups["legs"]) for dof in dofs])
        trial = q.copy()
        trial[:10] = np.clip(q[:10] - step * pull, low, high)
        body.pose(trial)
        mujoco.mj_comPos(m, d)
        if height() < now - 1e-9:
            q, now = trial, height()
        else:
            step /= 2
            body.pose(q)
            mujoco.mj_comPos(m, d)
    return q


def mujoco_pull(m, d, b, dof):
    """How fast body b's centre of mass rises with this joint."""
    J = np.zeros((3, m.nv))
    mujoco.mj_jacBodyCom(m, d, J, None, b)
    return J[2, dof]


def sweep(todo, boxes, lines, stand=None, places=()):
    """The nearest approach of the legs and of the arm to every box and line over the postures given; and of the legs to the
    pieces of `stand` with the trunk at each of `places` (4x4, m)."""
    body = Model()
    clouds = Clouds(body)
    near = {g: {k: (math.inf, "", ()) for k in boxes} for g in ("legs", "arm")}
    ray = {g: {k: math.inf for k in lines} for g in ("legs", "arm")}
    off = [(math.inf, "", "")] * len(places)
    lowest, com, grips = math.inf, [], []
    for name, q, jaw in todo:
        body.pose(q, jaw)
        com.append(body.com())
        grips.append(body.grip())
        clouds.frames()
        for g in ("legs", "arm"):
            for k, box in boxes.items():
                d = clouds.nearest(g, lambda P: box_distances(P, box), near[g][k][0])
                if d < near[g][k][0]:
                    near[g][k] = d, name, tuple(q)
            for k, line in lines.items():
                far = ray_distances if isinstance(line, tuple) else lambda P, *points: cord_distances(P, np.array(points))
                ray[g][k] = clouds.nearest(g, lambda P: far(P, *line), ray[g][k])
        lowest = clouds.nearest("legs", lambda P: P[:, 2], lowest)
        for n, T in enumerate(places):
            for k, box in stand.items():
                d = clouds.nearest("legs", lambda P: box_distances(P, box), off[n][0], lambda P: P @ T[:3, :3].T + T[:3, 3] * 1000)
                if d < off[n][0]:
                    off[n] = d, k, name
    return near, ray, lowest, com, off, grips


def asked(body, under, mass, places, speeds):
    """What moving bodies ask of the plate beyond what their weight holds: N mm over each edge, more than 0 lifts the robot. mm, mm/s2."""
    push = mass[:, None] * (np.array([0, 0, -9810.0]) - speeds) / 1000
    h = places[:, 2] - under
    out = {"front": h @ push[:, 0] - (places[:, 0] - PLATE[1]) @ push[:, 2]}
    for name, s in (("left", 1), ("right", -1)):
        out[name] = s * (h @ push[:, 1]) - (s * places[:, 1] - PLATE[2]) @ push[:, 2]
    return out


def firmly(body, sets, restance, under, cord, step):
    """What the arm's own motions, a limp arm and a knock do to the robot on the plate, with and without the hold-down."""
    m, d = body.m, body.d
    grip = m.site("gripperframe").id

    def there(q, jaw):
        body.pose(q, jaw)
        R0, p0 = d.xmat[body.trunk].reshape(3, 3), d.xpos[body.trunk]
        return np.vstack([(d.xipos - p0) @ R0, [(d.site_xpos[grip] - p0) @ R0]]) * 1000

    dt, stop = 0.04, 0.05
    worst = {}
    for stance, stored in sets.items():
        for name, motion in list(stored.library.items())[::step]:
            times = np.arange(0, motion.duration + 2 * dt, dt)
            X = np.array([there(motion.at(t), 0.0) for t in times])
            V = np.gradient(X, dt, axis=0)
            A = np.gradient(V, dt, axis=0)
            for load in (0.0, PAYLOAD_KG):
                mass = np.r_[m.body_mass, load]
                for label, speeds in (("at rest", 0 * A), ("as the program moves it", A), (f"stopped dead in {1000 * stop:.0f} ms", -V / stop)):
                    for x, a in zip(X, speeds):
                        for edge, value in asked(body, under, mass, x, a).items():
                            key = (label, "front" if edge == "front" else "side")
                            worst[key] = max(worst.get(key, (-math.inf, "")), (value, f"{stance} {name}, {edge}, {1000 * load:.0f} g in the gripper"))
    print("\nHow firmly the robot sits on the plate. N mm that lift it over an edge, beyond what its weight holds; less than 0: it stays by itself")
    for (label, edge), (value, where) in worst.items():
        print(f"  the arm {label:28s} over the {edge:5s} edge {value:6.0f}   {where}")
    tape = {"front": sum(TAPE_N * (PLATE[1] - x) for x in (PLATE[1] - STRIP / 2, PLATE[0] + STRIP / 2)), "side": 2 * TAPE_N * PLATE[2]}
    print(f"  the two strips of tape hold, if each holds {TAPE_N:.0f} N, {tape['front']:.0f} over the front edge and {tape['side']:.0f} over a side edge")

    # a limp arm that lands, all its momentum handed over at once
    arm = body._below([m.body("shoulder_pitch_linkage").id])
    joint = m.joint("shoulder_pitch").id
    spin = {"front": (0.0, ""), "side": (0.0, "")}
    for name, q, jaw in list(postures(sets, restance, step))[::10]:
        x = there(q, jaw)
        R0, p0 = d.xmat[body.trunk].reshape(3, 3), d.xpos[body.trunk]
        axis, at = R0.T @ d.xaxis[joint], (d.xanchor[joint] - p0) @ R0 * 1000
        b = sorted(arm)
        v = m.body_mass[b][:, None] * np.cross(axis * LIMP_RAD_S, x[b] - at)
        turn = np.cross(x[b] - (PLATE[1], 0, under), v)[:, 1].sum()
        side = max(abs(np.cross(x[b] - (0, y, under), v)[:, 0].sum()) for y in (PLATE[2], -PLATE[2]))
        spin["front"], spin["side"] = max(spin["front"], (abs(turn), name)), max(spin["side"], (side, name))

    zero = np.r_[sets["study"].hub[:10], np.zeros(len(sets["study"].hub) - 10)]
    body.pose(zero)
    height, yaw = body.grip()[2] - under, (d.xpos[m.body("shoulder_yaw_linkage").id] - d.xpos[body.trunk])[2] * 1000 - under
    length = np.linalg.norm(np.diff(cord, axis=0), axis=1).sum()
    print(f"  the hold-down: {length:.0f} mm of cord from screw to screw, pulled to {CORD_PULL_N:.0f} N, {CORD_EA_N / length:.0f} N for each mm longer; all assumed")
    for label, tight in (("without tape and cord", None), ("held by the cord alone", CORD_PULL_N), (f"the cord crept to {CORD_SLACK_N:.0f} N", CORD_SLACK_N)):
        robot = Held(body, under, cord, tight)
        side = min(("left", "right"), key=robot.moment)
        print(f"  the robot with its arm upright in its zero pose, {label}:")
        for edge in ("front", side):
            first, five = robot.moment(edge), robot.moment(edge, math.radians(5))
            words = "forward" if edge == "front" else "sideways"
            print(f"    a push {words} lifts it from {first / height:5.1f} N at the gripper and {first / yaw:5.1f} N at the shoulder yaw horn; at 5 deg it takes {max(0.0, five) / height:5.1f} N at the gripper")
            for kg, speed in BUMP:
                far = robot.knocked(edge, 1000 * speed * kg * height, kg * height ** 2)
                print(f"      a hand of {kg:.0f} kg at {speed:.1f} m/s against the gripper: " + ("it goes over" if far is None else f"it tips by {far:.1f} deg and falls back"))
            most, where = spin["front" if edge == "front" else "side"]
            far = robot.knocked(edge, most)
            print(f"      a limp arm that lands at {LIMP_RAD_S:.1f} rad/s ({where}): " + ("it goes over" if far is None else f"it tips by {far:.1f} deg and falls back"))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--step", type=int, default=1, help="every n-th posture of each stored motion")
    p.add_argument("--jobs", type=int, default=4)
    p.add_argument("--sheets", action="store_true", help="write the drawing and the A3 sheets too")
    p.add_argument("--guard-jogs", action="store_true", help="only the jogs of stages 2 and 3 up to the guard's limits")
    args = p.parse_args()
    body = Model()
    arm = armlib.load_arm()
    sets, restance, _ = library.load()
    hub = sets["study"].hub
    arm.set_stance(hub[:10])
    floor_z = -1000 * arm.height
    body.pose(hub)
    fixed = body.fixed_points
    over = fixed[(np.abs(fixed[:, 1]) < SHELF[1]) & (fixed[:, 0] < SHELF[0])]
    tail_z = over[:, 2].min()
    below = fixed[(np.abs(fixed[:, 1]) < PLATE[2]) & (fixed[:, 0] > PLATE[0]) & (fixed[:, 0] < PLATE[1])]
    under = below[:, 2].min()
    stand, feet = pieces(floor_z, under), blocks(floor_z)
    if args.guard_jogs:
        print(f"Ran on the stored motions, the model and its meshes, and the guard's data with the checksum {inputs(GUARD)}.")
        print("The jogs of stages 2 and 3 up to the guard's limits, from the study hub. Nearest approach of the arm to the stand and the foot blocks, mm")
        for name, reason, path in guard_jogs(hub, args.step):
            near = sweep([(name, q, 0.0) for q in path], stand | feet, {})[0]["arm"]
            piece = min(near, key=lambda k: near[k][0])
            print(f"  {name:14s} {near[piece][0]:6.1f}  {piece:20s} {len(path):4d} postures; {reason}")
        from soduck.stage_arm import bench_set
        own = {k: m for k, m in bench_set(arm, sets["study"]).library.items() if "sweep" in k or "load" in k}
        todo = [(k, q, 0.0) for k, m in own.items() for q in m.postures]
        near = sweep(todo, stand | feet, {})[0]["arm"]
        piece = min(near, key=lambda k: near[k][0])
        print(f"\nStage 2's own sweeps of each joint and its load postures, {len(own)} paths, {len(todo)} postures: {near[piece][0]:.1f} mm, {piece}, {near[piece][1]}")
        return
    print("All in the trunk's frame, mm: x forward, y left, z up, the neck socket at the origin. Simulation only.")
    print(f"Ran on the stored motions, the model and its meshes, and the guard's data with the checksum {inputs(GUARD)}.")
    print(f"Soles' floor at the study hub: z {floor_z:.2f}. Belly: z {under:.2f}. Tail over the shelf: z {tail_z:.2f}, "
          f"{tail_z - stand['tail shelf'][1][2]:.1f} mm above it.")
    print("\nPieces")
    for k, (a, b) in (stand | feet).items():
        print(f"  {k:28s} x {a[0]:7.1f} to {b[0]:6.1f}  y {a[1]:7.1f} to {b[1]:6.1f}  z {a[2]:7.1f} to {b[2]:7.1f}"
              f"   size {b[0] - a[0]:.1f} x {b[1] - a[1]:.1f} x {b[2] - a[2]:.1f}")

    # stages 1 and 3: the feet free
    lines = {f"taut, {a} deg to the right of straight back, {u} deg up": tether(a, u) for a in (30, 45) for u in (0, 15, 30, 45)}
    cord = hold_down(stand)
    ways = {"the hold-down, left of the mount": cord[:6], "the hold-down, right of the mount": cord[6:], "the hold-down, in front of the mount": cord[5:7]}
    lanes = {"cord round the mount's foot": FOOT_CORD, "cord lying on the roof's right rear": ROOF_LANE}
    beam = stand["beam"][0][2]
    nowhere = {k: (np.array([*a, top_of(stand)], float), np.array([*b, beam], float)) for k, (a, b) in NO_POST.items()}
    a, b = stand["board"]
    corners = {f"room for a clamp, back {side}": (np.array([a[0], min(y, y - s * CLAMP[1]), b[2]]), np.array([a[0] + CLAMP[0], max(y, y - s * CLAMP[1]), b[2] + CLAMP[2]]))
               for side, s, y in (("left", 1, b[1]), ("right", -1, a[1]))}
    todo, places = list(postures(sets, restance, args.step)), list(set_down())
    with multiprocessing.Pool(args.jobs) as pool:
        parts = pool.starmap(sweep, [(todo[k::args.jobs], stand | lanes | nowhere | corners, lines | ways) for k in range(args.jobs)])
        few = todo[::3]
        moved = pool.starmap(sweep, [(few, {}, {}, stand, [tilted(**kw) for *_, kw in places[k::args.jobs]]) for k in range(args.jobs)])
    near = {g: {k: min(p[0][g][k] for p in parts) for k in stand | lanes | nowhere | corners} for g in ("legs", "arm")}
    ray = {g: {k: min(p[1][g][k] for p in parts) for k in lines | ways} for g in ("legs", "arm")}
    lowest, count = min(p[2] for p in parts), len(todo)
    com = [c for p in parts for c in p[3]]
    com = np.array(com)
    top = stand["board"][1][2]
    print(f"\nStages 1 and 3, the feet free: {count} postures of the stored motions. Nearest approach, mm")
    print(f"  {'piece':28s} {'legs':>6s}  {'arm':>6s}   where the legs, where the arm; the legs there on the meshes themselves")
    for k in stand:
        print(f"  {k:28s} {near['legs'][k][0]:6.1f}  {near['arm'][k][0]:6.1f}   {near['legs'][k][1]}; {near['arm'][k][1]}; {exact(body, near['legs'][k][2], stand[k]):.2f}")
    for k in corners:
        print(f"  {k:28s} {near['legs'][k][0]:6.1f}  {near['arm'][k][0]:6.1f}   {near['legs'][k][1]}; {near['arm'][k][1]}")
    print(f"  lowest point of a leg: z {lowest:.1f}, {lowest - top:.1f} mm above the board")
    print(f"  centre of mass: x {com[:, 0].min():.0f} to {com[:, 0].max():.0f}, y {com[:, 1].min():.0f} to {com[:, 1].max():.0f};"
          f" the board reaches x {stand['board'][0][0]:.0f} to {stand['board'][1][0]:.0f}, y -150 to 150")
    mass = body.m.body_subtreemass[1]
    weight = mass * 9.81
    low, high = stand["board"][0][:2] + FOOT_IN, stand["board"][1][:2] - FOOT_IN
    inside = np.minimum(com[:, :2] - low, high - com[:, :2]).min(axis=1)
    pieces_kg = np.array([np.prod(b - a) * (MDF if k in ("board", "belly plate") else WOOD) for k, (a, b) in stand.items()])
    own = pieces_kg.sum()
    all_com = (mass * com + pieces_kg @ np.array([(a + b) / 2 for a, b in stand.values()])) / (mass + own)
    edge = np.minimum(all_com[:, :2] - low, high - all_com[:, :2]).min(axis=1)
    push = (mass + own) * 9.81 * edge / (com[:, 2] - stand["board"][0][2])
    print(f"  tipping, over the lines through the board's rubber feet: the robot's weight stays {inside.min():.0f} mm inside them. With the stand's own "
          f"{own:.1f} kg it tips at {np.degrees(np.arctan2(edge, all_com[:, 2] - stand['board'][0][2])).min():.0f} deg, "
          f"or by {push.min():.0f} N sideways at the robot's centre of mass, in the least posture")
    board = stand["board"][0][2]
    body.pose(np.r_[hub[:10], np.zeros(len(hub) - 10)])
    zero, grip = body.com(), body.grip()
    robot_and_stand = (mass * zero + pieces_kg @ np.array([(a + b) / 2 for a, b in stand.values()])) / (mass + own)
    side_push, front_push = ((mass + own) * 9.81 * room / (grip[2] - board) for room in (min(high[1] - robot_and_stand[1], robot_and_stand[1] - low[1]), high[0] - robot_and_stand[0]))
    print(f"  a hand at the gripper, the arm upright in its zero pose, {grip[2] - board:.0f} mm above the rubber feet's lines, tips a stand that is not clamped with "
          f"{side_push:.1f} N sideways or {front_push:.1f} N forward")
    held = (mass * com + PAYLOAD_KG * np.array([c for p in parts for c in p[5]])) / (mass + PAYLOAD_KG)
    print(f"  with the {1000 * PAYLOAD_KG:.0f} g weight of stage 3 in the gripper the centre of mass reaches x {held[:, 0].max():.0f} and y {held[:, 1].min():.0f} to {held[:, 1].max():.0f}; the plate ends at x {PLATE[1]:.0f}")
    lift = zero[0] - PLATE[1]
    for words, strips in (("the front strip alone", (PLATE[1] - STRIP / 2,)), ("both strips", (PLATE[1] - STRIP / 2, PLATE[0] + STRIP / 2))):
        keep = -lift * weight + sum(TAPE_N * (PLATE[1] - x) for x in strips)
        print(f"  over the plate's front edge the robot in its zero pose is tipped by a hand at the gripper with {keep / (grip[2] - under):.1f} N forward when {words} hold{'s' if len(strips) == 1 else ''}, each taken at {TAPE_N:.0f} N")
    m, d = body.m, body.d                             # the arm half built: up to the elbow servo, the forearm about to go on
    fore = {m.body("forearm_pitch_linkage").id}
    for i in range(m.nbody):
        if m.body_parentid[i] in fore:
            fore.add(i)
    built = weight - 9.81 * sum(m.body_mass[i] for i in fore)
    elbow = float(((d.xpos[m.body("forearm_pitch_linkage").id] - d.xpos[body.trunk]) @ d.xmat[body.trunk].reshape(3, 3))[2] * 1000)
    loose, taped = (moment * PLATE[2] / (elbow - under) for moment in (built, built + 2 * TAPE_N))
    print(f"  over the plate's side edge the robot, its arm built up to the elbow and upright, is tipped by a sideways push at the elbow with {taped:.1f} N when both strips hold, and with {loose:.1f} N without tape")
    half = PLATE[2]
    beyond = max(0.0, np.abs(com[:, 1]).max() - half)
    print(f"  robot {mass:.2f} kg: the weight passes the belly plate's side edge by up to {beyond:.0f} mm, "
          f"{weight * beyond / 1000:.2f} N m, so the tape on the plate pulls with up to {weight * beyond / half / 2:.0f} N at its other edge")
    print("\nWhere a front post cannot stand, from the board to the beam's height. Nearest approach over the same postures, mm")
    for k in nowhere:
        print(f"  {k:44s} legs {near['legs'][k][0]:5.1f}   arm {near['arm'][k][0]:5.1f}   {near['legs'][k][1]}; {near['arm'][k][1]}")
    print(f"\nThe trunk off its place on the stand by 5 mm or 2 deg each way named, with every choice of sides; every third posture, {len(few)}. Nearest approach of the legs, mm")
    worst = {}
    for k in range(args.jobs):
        for (n, words, kw), found in zip(places[k::args.jobs], moved[k][4]):
            worst[n] = min(worst.get(n, (math.inf,)), (*found, words, " ".join(f"{a} {v:+d}" for a, v in kw.items())))
    for n, (gap, piece, name, words, how) in sorted(worst.items()):
        print(f"  {'one way' if n == 1 else f'{n} ways at once':20s} {gap:6.1f}  {piece}; {name}; {words} ({how})")
    hangs = limp(body, hub)
    body.pose(hangs)
    L = body.cloud("legs")
    gap, piece = min((to_box(L, stand[k]), k) for k in stand)
    print(f"\nThe blocks out and the legs without torque: they hang {gap:.1f} mm from the {piece}, the joints at "
          + ", ".join(f"{v:.0f}" for v in np.degrees(hangs[:10])) + " deg")
    print("\nSet down and lifted off, straight up by 0 to 260 mm and the arm parked. Nearest approach of the legs to any piece, mm")
    for stance in ("study", "walking"):
        for label, q in (("park", sets[stance].park), ("hub", sets[stance].hub)):
            body.pose(q)
            L = body.cloud("legs")
            gap, piece, up = min((to_box(L + (0, 0, up), stand[k]), k, up) for up in range(0, 261, 4) for k in stand)
            print(f"  legs at the {stance} stance, {label:5s} {gap:6.1f}  {piece}, lifted by {up} mm")
    print("\nWhat gives, worked out by hand formulas from assumed stiffnesses, the joints taken as tight")
    for label, load, x in (("the robot, its weight furthest forward", weight, com[:, 0].max()), ("the robot, its weight furthest back", weight, com[:, 0].min()),
                           ("100 N more, pressed down on the plate's front edge", weight + 100, (weight * com[:, 0].max() + 100 * PLATE[1]) / (weight + 100))):
        down, lean, pull = gives(stand, load, x)
        print(f"  {label:52s} {down:4.1f} mm lower there, {lean:4.2f} deg nose down, each rear screw of the post pulled by {pull:4.0f} N")

    side = weight * np.ptp(com[:, 1])
    print(f"  the weight going from one side to the other, {np.ptp(com[:, 1]):.0f} mm, turns the plate by {twists(stand, side):.1f} deg sideways in all")

    # stage 2: the legs at the hub, the feet on their blocks
    body.pose(hub)
    L = body.cloud("legs")
    print("\nStage 2, the legs at the study hub. Nearest approach of the legs, mm")
    for k in ("post", "beam", "belly plate", "tail shelf"):
        print(f"  {k:28s} {to_box(L, stand[k]):6.1f}")
    for k, box in feet.items():
        s = L[(L[:, 1] > 0) == (box[0][1] > 0)]
        sole = s[s[:, 2] < floor_z + 1.0]
        inside = np.minimum(sole[:, :2] - box[0][:2], box[1][:2] - sole[:, :2]).min()
        print(f"  {k}: the sole lies on it, {inside:.1f} mm inside its edges; rest of the leg "
              f"{(s[:, 2] - floor_z)[s[:, 2] >= floor_z + 1.0].min():.1f} mm or more above it")

    print("\nStage 2, a trunk not quite in place, the soles still on their outlines: largest change of a leg angle, and "
          "the stage 2 paths whose postures (every fifth) then touch the legs or leave the support")
    with multiprocessing.Pool(args.jobs) as pool:
        for line in pool.imap(off_place, OFF_PLACE):
            print(line)

    print("\nStage 3, the legs' zeros with the trunk off its place: a leg joint against the model, and against its twin in the other leg")
    with multiprocessing.Pool(args.jobs) as pool:
        for line in pool.imap(zeros, ZEROS):
            print(line)
    print("\nThe wood cut out of square, the soles still on their outlines: a leg joint against the model, against its twin, and the stage 2 paths lost")
    with multiprocessing.Pool(args.jobs) as pool:
        for line in pool.imap(saw, [(label, leans(turns, stand)) for label, turns in SAW]):
            print(line)

    firmly(body, sets, restance, under, cord, args.step)
    print("  nearest approach of its surface over the postures of stages 1 and 3, mm")
    for k in ways:
        print(f"    {k:50s} arm {ray['arm'][k] - CORD / 2:6.1f}   legs {ray['legs'][k] - CORD / 2:6.1f}")

    print("\nStages 4 and 5, the tether. Nearest approach, mm")
    for k in lanes:
        print(f"  {k:52s} arm {near['arm'][k][0]:6.1f}   legs {near['legs'][k][0]:6.1f}")
    for k in lines:
        print(f"  {k:52s} arm {ray['arm'][k]:6.1f}   legs {ray['legs'][k]:6.1f}")
    if args.sheets:
        import sheets
        for path in sheets.write(stand, feet):
            print(f"written: {path.relative_to(REPO).as_posix()}")


if __name__ == "__main__":
    main()
