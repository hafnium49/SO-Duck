"""The stand for bring-up stages 1 to 3, the feet's blocks for stage 2, and the tether for stages 4 and 5.

    python spikes/stand/stand.py --sheets > spikes/stand/stand.txt     # about 4 minutes on 4 cores
    python spikes/stand/stand.py --guard-jogs > spikes/stand/guard_jogs.txt     # about a minute

Needs the model's meshes: scripts/restore_assets.py, then hollow/cad/build_parts.py --stock.

The stand is one board with two wooden posts under the trunk's centreline. A bar on the front one carries the
belly, held by hook-and-loop tape, and a shelf on the rear one carries the tail. On it the feet hang free, so
stage 3 can move the legs through every stored stance. For stage 2 the feet
stand on two blocks, one block height under the soles of the study's stance, which puts the ten unpowered leg
joints at the angles the stage 2 runner assumes.

Checked here, on the model (hollow/robot.xml, simulation only, nothing has been built):
- the distance from every piece to the legs and to the arm, over the postures of every stored motion of both
  stances and of the moves between the stances (robot/soduck/data/motions.json);
- the jogs up to the guard's limits that stages 2 and 3 make, against the arm (--guard-jogs, on its own);
- the stage 2 posture itself, the legs at the study hub, against the posts, the blocks and the arm's paths;
- what a trunk held a little too high, too low or tilted does to the ten leg angles and to the arm's clearance;
- where the weight sits over the board, for tipping;
- the tether of stages 4 and 5, a cord round the foot of the arm's mount, against the arm and the legs.

Distances are from points spaced 3 mm or less on every mesh, so a true gap can be up to about 2 mm smaller than the
figure. The legs while walking under a policy are not among the stored stances.

Everything is in the trunk's frame, mm: x forward, y left, z up, the neck socket at the origin.
"""

import argparse
import math
import multiprocessing
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(REPO / "robot"))
from soduck import arm as armlib, bench, config, library  # noqa: E402

BLOCK = 76.0                # two layers of 38 mm timber under each foot
PAD = 4.0                   # hook-and-loop tape closed, on the front bar and the rear shelf
TIMBER = 38.0               # the thickness of 2x4 and 2x2 timber
SHELF_FRONT = -133.0        # where the rear shelf ends, and the tail rests on its edge
BOARD = 12.0                # the board's thickness
SPACING = 3.0               # mm between the points taken on the meshes
LEG_ROOTS = ("hip_roll_assembly", "hip_roll_assembly_2")
TRUNK = "trunk_assembly"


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

    def _sample(self, b):
        """Points on the body's meshes in the body's frame, mm, at most SPACING apart, thinned to a grid."""
        out = []
        for g in range(self.m.ngeom):
            if self.m.geom_bodyid[g] != b or self.m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
                continue
            k = self.m.geom_dataid[g]
            v = self.m.mesh_vert[self.m.mesh_vertadr[k]:self.m.mesh_vertadr[k] + self.m.mesh_vertnum[k]] * 1000
            f = self.m.mesh_face[self.m.mesh_faceadr[k]:self.m.mesh_faceadr[k] + self.m.mesh_facenum[k]]
            R = np.zeros(9)
            mujoco.mju_quat2Mat(R, self.m.geom_quat[g])
            t = v[f] @ R.reshape(3, 3).T + self.m.geom_pos[g] * 1000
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


# ------------------------------------------------------------------ the pieces
def pieces(floor_z, tail_z, belly):
    """name -> (low corner, high corner). floor_z: the soles' floor under the trunk's origin, the legs at the study hub.
    tail_z: the lowest point of the tail over the rear post. belly: the flat belly over the front post."""
    top = floor_z - BLOCK                             # the board's top
    bar, shelf = belly - PAD, tail_z - PAD
    out = {
        "board": ((-230, -150, top - BOARD), (130, 150, top)),
        "front post": ((32, -19, top), (70, 19, bar - TIMBER)),
        "front bar": ((-19, -35, bar - TIMBER), (70, 35, bar)),
        "rear post": ((-218, -19, top), (-180, 19, shelf - TIMBER)),
        "rear shelf": ((-218, -44.5, shelf - TIMBER), (SHELF_FRONT, 44.5, shelf)),
    }
    return {k: (np.array(a, float), np.array(b, float)) for k, (a, b) in out.items()}


def blocks(floor_z):
    return {f"{side} foot's block": (np.array([-63.0, min(s * 49, s * 138), floor_z - BLOCK]),
                                     np.array([57.0, max(s * 49, s * 138), floor_z])) for side, s in (("left", 1), ("right", -1))}


def to_box(P, box):
    return float(np.sqrt((np.maximum(np.maximum(box[0] - P, P - box[1]), 0) ** 2).sum(axis=1)).min())


def to_ray(P, origin, direction, length=900.0):
    rel = P - origin
    t = np.clip(rel @ direction, 0, length)
    return float(np.linalg.norm(rel - t[:, None] * direction, axis=1).min())


# The tether: a cord round the foot of the arm's mount, just above the roof, led over the roof's right rear.
FOOT_CORD = (np.array([-68.0, -26.0, 108.0]), np.array([18.0, 26.0, 116.0]))
ROOF_LANE = (np.array([-150.0, -54.0, 108.0]), np.array([-65.0, -36.0, 114.0]))


def tether(azimuth_deg, up_deg):
    """The taut cord from the mount's right rear corner: azimuth from straight back towards the right, and up."""
    a, u = math.radians(azimuth_deg), math.radians(up_deg)
    return np.array([-68.0, -26.0, 112.0]), np.array([-math.cos(a) * math.cos(u), -math.sin(a) * math.cos(u), math.sin(u)])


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
    """(name, what ends it, the postures) of every jog that stages 2 and 3 make up to the guard's limits, from the study hub."""
    from soduck.stage_arm import JOGS
    still = {"move": (0.0, 0.0, 0.0), "turn": (0.0, 0.0, 0.0)}
    for name, ways, _ in JOGS:
        free = armlib.FreeControl(margins=armlib.ON_STAND)
        free.take_over(hub, 0.0)
        path, reason = [hub], None
        for way, seconds in ways:
            for _ in range(round((seconds or 40.0) / config.LOOP_S)):
                q, _, reason = free.step({"move": tuple(map(float, way)), "turn": still["turn"]}, 0.0)
                path.append(np.array(q))
                if reason:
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


def tilted(roll=0.0, pitch=0.0, dz=0.0, dx=0.0, dy=0.0):
    from soduck.guard import rotvec_to_matrix
    T = np.eye(4)
    T[:3, :3] = rotvec_to_matrix(np.radians([roll, pitch, 0.0]))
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


def sweep(todo, boxes, lines):
    """The nearest approach of the legs and of the arm to every box and line over the postures given."""
    body = Model()
    near = {g: {k: (math.inf, "") for k in boxes} for g in ("legs", "arm")}
    ray = {g: {k: math.inf for k in lines} for g in ("legs", "arm")}
    lowest, com = math.inf, []
    for name, q, jaw in todo:
        body.pose(q, jaw)
        com.append(body.com())
        for g in ("legs", "arm"):
            P = body.cloud(g)
            if g == "legs":
                lowest = min(lowest, P[:, 2].min())
            for k, box in boxes.items():
                near[g][k] = min(near[g][k], (to_box(P, box), name))
            for k, (o, u) in lines.items():
                ray[g][k] = min(ray[g][k], to_ray(P, o, u))
    return near, ray, lowest, com


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--step", type=int, default=12, help="every n-th posture of each stored motion")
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
    over = fixed[(np.abs(fixed[:, 1]) < 44.5) & (fixed[:, 0] < SHELF_FRONT)]
    tail_z = over[:, 2].min()
    under = fixed[(np.abs(fixed[:, 1]) < 35) & (fixed[:, 0] > -19) & (fixed[:, 0] < 44)][:, 2].min()
    stand, feet = pieces(floor_z, tail_z, under), blocks(floor_z)
    if args.guard_jogs:
        print("The jogs of stages 2 and 3 up to the guard's limits, from the study hub. Nearest approach of the arm to the stand and the foot blocks, mm")
        for name, reason, path in guard_jogs(hub, args.step):
            near = sweep([(name, q, 0.0) for q in path], stand | feet, {})[0]["arm"]
            piece = min(near, key=lambda k: near[k][0])
            print(f"  {name:14s} {near[piece][0]:6.1f}  {piece:20s} {len(path):4d} postures; {reason}")
        return
    print("All in the trunk's frame, mm: x forward, y left, z up, the neck socket at the origin. Simulation only.")
    print(f"Soles' floor at the study hub: z {floor_z:.2f}. Belly: z {under:.2f}. Tail over the rear post: z {tail_z:.2f}.")
    print("\nPieces")
    for k, (a, b) in (stand | feet).items():
        print(f"  {k:28s} x {a[0]:7.1f} to {b[0]:6.1f}  y {a[1]:7.1f} to {b[1]:6.1f}  z {a[2]:7.1f} to {b[2]:7.1f}"
              f"   size {b[0] - a[0]:.1f} x {b[1] - a[1]:.1f} x {b[2] - a[2]:.1f}")

    # stages 1 and 3: the feet free
    lines = {f"taut, {a} deg to the right of straight back, {u} deg up": tether(a, u) for a in (30, 45) for u in (0, 15, 30, 45)}
    lanes = {"cord round the mount's foot": FOOT_CORD, "cord lying on the roof's right rear": ROOF_LANE}
    todo = list(postures(sets, restance, args.step))
    with multiprocessing.Pool(args.jobs) as pool:
        parts = pool.starmap(sweep, [(todo[k::args.jobs], stand | lanes, lines) for k in range(args.jobs)])
    near = {g: {k: min(p[0][g][k] for p in parts) for k in stand | lanes} for g in ("legs", "arm")}
    ray = {g: {k: min(p[1][g][k] for p in parts) for k in lines} for g in ("legs", "arm")}
    lowest, count = min(p[2] for p in parts), len(todo)
    com = [c for p in parts for c in p[3]]
    com = np.array(com)
    top = stand["board"][1][2]
    print(f"\nStages 1 and 3, the feet free: {count} postures of the stored motions. Nearest approach, mm")
    print(f"  {'piece':28s} {'legs':>6s}  {'arm':>6s}   where the legs, where the arm")
    for k in stand:
        print(f"  {k:28s} {near['legs'][k][0]:6.1f}  {near['arm'][k][0]:6.1f}   {near['legs'][k][1]}; {near['arm'][k][1]}")
    print(f"  lowest point of a leg: z {lowest:.1f}, {lowest - top:.1f} mm above the board")
    print(f"  centre of mass: x {com[:, 0].min():.0f} to {com[:, 0].max():.0f}, y {com[:, 1].min():.0f} to {com[:, 1].max():.0f};"
          f" the board reaches x -230 to 130, y -150 to 150")
    mass = body.m.body_subtreemass[1]
    beyond = max(0.0, np.abs(com[:, 1]).max() - 35)
    print(f"  robot {mass:.2f} kg: the weight passes the front bar's edge by up to {beyond:.0f} mm, "
          f"{mass * 9.81 * beyond / 1000:.2f} N m, so the pad on the bar pulls with up to {mass * 9.81 * beyond / 70:.0f} N at its other edge")

    # stage 2: the legs at the hub, the feet on their blocks
    body.pose(hub)
    L = body.cloud("legs")
    print("\nStage 2, the legs at the study hub. Nearest approach of the legs, mm")
    for k in ("front post", "front bar", "rear post", "rear shelf"):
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
    for case in ZEROS:
        print(zeros(case))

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
