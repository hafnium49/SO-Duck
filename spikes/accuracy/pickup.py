"""What the gripper forgives in the pickup, and an approach that keeps clearance.

    python spikes/accuracy/pickup.py                       # forgiveness of the stored clip
    python spikes/accuracy/pickup.py --propose             # the proposed clip, sized from the corrected budget
    python spikes/accuracy/pickup.py --propose --no-mesh   # the same without the fcl mesh screen
    python spikes/accuracy/pickup.py --propose --foot-mm 1 --foot-deg 0.5 --backlash-deg 0 --tag _pinned

The cube is the one the viewer stores for the pickup clip (20 mm, on the floor, turned
-2.8 deg about the vertical). The jaws are the model's meshes of the gripper body (fixed
jaw) and the moving jaw, sampled at vertices, edge midpoints and centroids, as
hollow/inspect_viewer.py samples them.

Forgiveness. The tool goes down a vertical line. A jaw point that ends below the cube's top
and inside its footprint has passed through the cube. So the descent is clear if no jaw
point at the bottom of the descent lies below the top inside the footprint. For each
direction, the largest shift of the whole gripper that keeps the descent clear is found by
bisection; downward, the limit is the lowest jaw point's height above the floor.

The proposed clip (--propose): descend with the jaw opened to --opening and the tool moved
back along the closing axis by --clearance, so the fixed jaw clears the near face; at the
bottom step forward by the same amount onto the stored grasp (raised by --raise); close;
lift 30 mm. By default the clearance is the corrected budget's x term rounded up, and the
raise balances the floor margin against the upward margin of the pads. Checks:
the tool path, joint limits with the 2 deg reserve, support margin, soles, floor and leg gaps
with the repository's own code (postures.fixed_legs), the jaw-cube clearance along the
descent, and the mesh pairs with python-fcl standing in for collision/bvh.so.
"""

import argparse
import csv
import json
import time

import numpy as np
from scipy.spatial.transform import Rotation

import common

import inspect_viewer
import params
import pose_test
import postures
import resolve
from model import tested_pairs
from replay import FINGER

OUT = common.SPIKE
JAWS = ("gripper", FINGER)
LIFT_MM = 30.0
TOUCH_MM = 0.05  # inspect_viewer.py counts a jaw within 0.05 mm of the cube as touching, not overlapping


def cube():
    data = inspect_viewer.load_viewer()
    world = inspect_viewer.decode_clip(data, "pickup")[1]
    k = data["bodies"].index("cube")
    half = np.abs(next(inspect_viewer.decode_mesh(g)[0] for g in data["meshes"] if g["color"] == "cube")).max(0) * 1e-4
    return world[0, k, :, 3].copy(), world[0, k, :, :3].copy(), half


def samples(robot):
    out = {}
    for name in JAWS:
        tri = robot.mesh[name]
        out[name] = np.concatenate([tri.reshape(-1, 3), tri.mean(1), (tri[:, 0] + tri[:, 1]) / 2,
                                    (tri[:, 1] + tri[:, 2]) / 2, (tri[:, 2] + tri[:, 0]) / 2])
    return out


def jaw_points(robot, pts, rows17):
    """World points of each jaw (m) for postures of 17 angles."""
    frames, _ = postures.place(robot, np.atleast_2d(rows17))
    tool = postures.tool(frames)
    return {n: np.einsum("fij,pj->fpi", frames[n][:, :3, :3], pts[n]) + frames[n][:, None, :3, 3] for n in JAWS}, tool


def perturbed(points, tool, shift=np.zeros(3), yaw=0.0, rotvec=None):
    """Points moved with the tool by a shift (m, world) and a turn (rad) about the tool point: about the vertical, or any rotation vector."""
    turn = Rotation.from_rotvec([0, 0, yaw] if rotvec is None else rotvec).as_matrix()
    centre = tool[:3, 3]
    return (points - centre) @ turn.T + centre + shift


def descent(points, box):
    """(penetration mm, clearance mm) of points at the bottom of a vertical descent against the cube.

    penetration > 0: some point below the top lies inside the footprint by that much.
    clearance: smallest horizontal distance of a point below the top to the footprint.
    """
    centre, rot, half = box
    local = (points - centre) @ rot
    below = local[:, 2] < half[2]
    if not below.any():
        return -np.inf, np.inf
    xy = local[below, :2]
    inside = (np.abs(xy) < half[:2]).all(1)
    depth = (half[:2] - np.abs(xy)).min(1)
    outside = np.linalg.norm(np.maximum(np.abs(xy) - half[:2], 0), axis=1)
    return 1000 * (depth[inside].max() if inside.any() else -outside.min()), 1000 * outside.min()


def clear_after(jaws, tool, box, shift=np.zeros(3), yaw=0.0, rotvec=None):
    return max(descent(perturbed(p, tool, shift, yaw, rotvec), box)[0] for p in jaws.values()) <= TOUCH_MM


def corners(jaws, tool, box, need_mm, need_deg):
    """The descent with the tool off by the budget in every corner: x and y shifts of either sign, down by z (and not),
    and turns of either sign about each axis. Returns (all clear, worst penetration mm, lowest point mm)."""
    worst, lowest = -np.inf, np.inf
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 0):
                for turn in np.array(np.meshgrid(*[(-1, 1)] * 3)).reshape(3, -1).T:
                    shift = np.array([sx * need_mm[0], sy * need_mm[1], sz * need_mm[2]]) / 1000
                    rot = np.deg2rad(turn * np.asarray(need_deg))
                    for p in jaws.values():
                        moved = perturbed(p, tool, shift, rotvec=rot)
                        worst = max(worst, descent(moved, box)[0])
                        lowest = min(lowest, 1000 * moved[:, 2].min())
    return bool(worst <= TOUCH_MM and lowest >= 0), float(worst), float(lowest)


def bisect(test, high, step, steps=40):
    """Largest value from 0 that passes `test` before the first failure. A large shift can carry the jaws past
    the cube and pass again, so the first failure is found by a scan in `step`s (the cube is 20 mm wide, so a
    failing stretch is far wider than a step), then refined by bisection. Returns `high` if nothing fails."""
    if not test(0.0):
        return 0.0
    low = 0.0
    for value in np.arange(step, high + step / 2, step):
        if not test(value):
            high = value
            break
        low = value
    else:
        return float(high)
    for _ in range(steps):
        mid = (low + high) / 2
        low, high = (mid, high) if test(mid) else (low, mid)
    return float(low)


def forgiveness(robot, pts, row17, box):
    """Shift (mm) or turn (deg) the gripper tolerates at the bottom of the descent, by direction."""
    jaws, tool = jaw_points(robot, pts, row17)
    jaws, tool = {n: p[0] for n, p in jaws.items()}, tool[0]
    centre, rot, half = box
    out = {}
    # +x moves the gripper away from the robot: the fixed jaw toward the near face. -x: the moving jaw toward the far face.
    for label, axis in (("+x", rot[:, 0]), ("-x", -rot[:, 0]), ("+y", rot[:, 1]), ("-y", -rot[:, 1])):
        out[label] = bisect(lambda s: clear_after(jaws, tool, box, s / 1000 * axis), 60.0, 0.25)
    for label, sign in (("yaw+ deg", 1), ("yaw- deg", -1)):
        out[label] = bisect(lambda a: clear_after(jaws, tool, box, yaw=sign * np.deg2rad(a)), 30.0, 0.1)
    out["down"] = 1000 * min(p[:, 2].min() for p in jaws.values())
    pen = {n: descent(p, box) for n, p in jaws.items()}
    out["fixed jaw clearance"] = pen["gripper"][1] if pen["gripper"][0] <= 0 else -pen["gripper"][0]
    out["moving jaw clearance"] = pen[FINGER][1] if pen[FINGER][0] <= 0 else -pen[FINGER][0]
    return out


def pads(robot, pts, row17, box, within=1.0):
    """y and z ranges (cube frame, mm) of the jaw points within `within` mm of the two x faces at the grasp."""
    jaws, _ = jaw_points(robot, pts, row17)
    centre, rot, half = box
    out = {}
    for name in JAWS:
        local = 1000 * (jaws[name][0] - centre) @ rot
        below = local[:, 2] < 1000 * half[2]
        faces = [below & (np.abs(sign * local[:, 0] - 1000 * half[0]) < within) for sign in (-1, 1)]
        near = max(faces, key=lambda m: m.sum())  # the face this jaw holds (the fixed jaw takes the far one when flipped)
        out[name] = (local[near, 1].min(), local[near, 1].max(), local[near, 2].min(), local[near, 2].max()) if near.any() else None
    return out


def grasp_y(pad):
    """Sideways shift (mm) of the cube that leaves at least half of each jaw's contact pad on its face."""
    out = np.inf
    for rng in pad.values():
        if rng is None:
            return 0.0
        y1, y2 = rng[0], rng[1]
        half = (y2 - y1) / 2
        out = min(out, 10.0 - y1 - half, 10.0 + y2 - half)
    return float(out)


def solve_path(robot, legs_and_arm, tool_frames, start):
    """Arm angles for each tool frame with the legs held. Frame `start` is solved first from `legs_and_arm`,
    then the frames before it walking backwards and the frames after it walking forwards, each from its
    neighbour, with damped Newton steps of at most 0.1 rad (as postures.search_pickup walks its path)."""
    chain = resolve.chain_frames(robot)
    rows = np.tile(legs_and_arm, (len(tool_frames), 1))
    positions, rotations = tool_frames[:, :3, 3], tool_frames[:, :3, :3]
    order = [(start, start)] + [(f, f + 1) for f in range(start - 1, -1, -1)] + [(f, f - 1) for f in range(start + 1, len(rows))]
    for f, seed in order:
        rows[f] = rows[seed]
        for _ in range(200):
            tip, foot, jacobian = pose_test.FK(rows[f : f + 1], chain)
            error = pose_test.errors((positions[f : f + 1], rotations[f : f + 1]), tip, foot)[0, :6]
            if np.abs(error).max() < 1e-10:
                break
            arm = jacobian[0, :6, 10:]
            step = np.linalg.solve(arm.T @ arm + 1e-8 * np.eye(6), arm.T @ error)
            rows[f, 10:] += step * min(1.0, 0.1 / np.abs(step).max())
    return rows


def grasp_z(pad, half=10.0):
    """Upward shift (mm) of the grasp that leaves at least half of each jaw's contact pad height on the face."""
    out = np.inf
    for rng in pad.values():
        if rng is None:
            return 0.0
        z1, z2 = rng[2], rng[3]
        out = min(out, half - z1 - (z2 - z1) / 2)
    return float(out)


def proposed(robot, clearance_mm, opening_deg, raise_mm, box, flip=False, crouch=None):
    """The new clip as rows of 17 angles, its tool frames, and the index ranges of its four parts.

    crouch: 16 angles to start from, solved for the bottom of the descent (frame 30), whose legs
    are held; without it the stored pickup crouch is used, starting at the grasp (frame 40).

    flip: turn the grasp half a turn about the vertical through the cube's centre, so the fixed
    jaw takes the far face and backs off away from the robot (the wrist roll moves by 180 deg)."""
    stored = postures.read_pickup()
    closed = stored[-1, 16]
    grasp = postures.pickup_path()[30].copy()
    seed = stored[30, :16].copy()
    if flip:
        about, turn = np.eye(4), np.eye(4)
        about[:3, 3] = box[0]
        turn[:3, :3] = Rotation.from_rotvec([0, 0, np.pi]).as_matrix()
        grasp = about @ turn @ np.linalg.inv(about) @ grasp
        seed[15] += -np.pi if seed[15] > 0 else np.pi
    grasp[2, 3] += raise_mm / 1000
    # along the closing axis, the fixed jaw away from its face: toward the robot, or away from it when flipped
    back = (1 if flip else -1) * box[1][:, 0] * clearance_mm / 1000
    top = grasp.copy()
    top[2, 3] += LIFT_MM / 1000
    frames = []
    for z in np.linspace(top[2, 3], grasp[2, 3], 31):          # descent, moved back
        f = grasp.copy(); f[:3, 3] = grasp[:3, 3] + back; f[2, 3] = z; frames.append(f)
    for t in np.linspace(0, 1, 11)[1:]:                        # step forward onto the grasp
        f = grasp.copy(); f[:3, 3] = grasp[:3, 3] + (1 - t) * back; frames.append(f)
    for _ in range(20):                                        # close
        frames.append(grasp.copy())
    for z in np.linspace(grasp[2, 3], top[2, 3], 31)[1:]:      # lift
        f = grasp.copy(); f[2, 3] = z; frames.append(f)
    frames = np.array(frames)
    rows = solve_path(robot, seed, frames, 40) if crouch is None else solve_path(robot, crouch, frames, 30)
    jaw = np.r_[np.full(41, np.deg2rad(opening_deg)), np.linspace(np.deg2rad(opening_deg), closed, 21)[1:], np.full(30, closed)]
    parts = {"descent": range(0, 31), "step": range(31, 41), "close": range(41, 61), "lift": range(61, 91)}
    return np.c_[rows, jaw], frames, parts


def search_crouch(robot, pairs, frames, starts, at=30, first=True):
    """A crouch (legs and arm) that passes resolve.passes along the whole new tool path, found as
    postures.search_pickup finds the stored one: Sobol starts per hip-yaw search of resolve.SEARCHES,
    solved for frame `at`, then the arm walked along the path with the legs held. Mesh checks use
    the fcl stand-in. Stops at the first search that passes when `first`. Returns (margin, row) or None."""
    positions, rotations = frames[:, :3, 3], frames[:, :3, :3]
    chain = resolve.chain_frames(robot)
    free = resolve.free_arm_ranges(robot, pairs)
    index = np.arange(len(frames))
    best = None
    for k, (yaw, spread, roll) in enumerate(resolve.SEARCHES):
        low, high = resolve.joint_limits(robot, yaw, free, roll)
        draws = resolve.qmc.Sobol(16, scramble=True, seed=700 + k).random(starts)
        start = np.tile(np.r_[pose_test.REF.ravel(), np.zeros(6)], (starts, 1))
        start[:, 10:] = low[10:] + (high[10:] - low[10:]) * draws[:, :6]
        start[:, :10] += (draws[:, 6:] - 0.5) * 2 * spread
        target = np.full(starts, at)
        crouch, solved = resolve.converge(start, chain, positions[target], rotations[target], low, high)
        crouch = crouch[solved]
        ok, margin = resolve.passes(robot, pairs, crouch, target[: len(crouch)], positions, rotations)
        walked = 0
        for row in crouch[ok][np.argsort(-margin[ok])][:6]:
            rows = solve_path(robot, row, frames, at)
            ok_path, margin_path = resolve.passes(robot, pairs, rows, index, positions, rotations)
            walked += int(ok_path.all())
            if ok_path.all() and (best is None or margin_path.min() > best[0]):
                best = (float(margin_path.min()), rows[at].copy())
        print(f"  hip yaw {yaw}, roll limit {roll}: {len(crouch)} crouches reach frame {at}, {int(ok.sum())} pass there, "
              f"{walked} pass along the path", flush=True)
        if first and best is not None:
            break
    return best


def check(robot, q, frames, parts, box, pts, budget_axes, budget_deg, mesh=True):
    """Every check this script can run. Returns a dict of results; raises on a failed kinematic check."""
    out = {}
    got = postures.tool(postures.place(robot, q)[0])
    mm, deg = postures.offsets(got, frames)
    out["tool_path_mm"] = float(mm.max())
    out["tool_path_deg"] = float(deg.max())
    low, high = resolve.joint_limits(robot)
    out["joint_limits_ok"] = bool(np.all(q[:, :16] >= low - 1e-7) and np.all(q[:, :16] <= high + 1e-7))
    out["jaw_range_deg"] = [float(np.rad2deg(q[:, 16]).min()), float(np.rad2deg(q[:, 16]).max())]
    jaw_low, jaw_high = robot.model.joint("gripper").range
    out["jaw_within_range"] = bool(q[:, 16].min() >= jaw_low and q[:, 16].max() <= jaw_high)
    jaws, tool = jaw_points(robot, pts, q)
    descent_rows = list(parts["descent"])
    fixed = np.array([descent(jaws["gripper"][f], box) for f in descent_rows])
    moving = np.array([descent(jaws[FINGER][f], box) for f in descent_rows])
    out["descent_fixed_jaw_min_clearance_mm"] = float(np.min(np.where(fixed[:, 0] <= 0, fixed[:, 1], -fixed[:, 0])))
    out["descent_moving_jaw_min_clearance_mm"] = float(np.min(np.where(moving[:, 0] <= 0, moving[:, 1], -moving[:, 0])))
    out["lowest_jaw_point_mm"] = float(1000 * min(p[:, :, 2].min() for p in jaws.values()))
    out["forgiveness_at_bottom"] = forgiveness(robot, pts, q[descent_rows[-1]], box)
    need = {"+x": budget_axes[0], "-x": budget_axes[0]}
    out["covers_budget"] = {k: bool(out["forgiveness_at_bottom"][k] >= v) for k, v in need.items()}
    closing = list(parts["descent"])[-1:] + list(parts["step"]) + list(parts["close"])
    out["lowest_jaw_point_descent_to_close_mm"] = float(1000 * min(p[closing, :, 2].min() for p in jaws.values()))
    out["covers_budget"]["down (floor)"] = bool(out["lowest_jaw_point_descent_to_close_mm"] >= budget_axes[2])
    grip = pads(robot, pts, q[parts["close"][-1]], box)
    out["grasp_y_mm"], out["grasp_z_up_mm"] = grasp_y(grip), grasp_z(grip)
    out["covers_budget"]["y (half pad on the face)"] = bool(out["grasp_y_mm"] >= budget_axes[1])
    out["covers_budget"]["up (half pad on the face)"] = bool(out["grasp_z_up_mm"] >= budget_axes[2])
    bottom = descent_rows[-1]
    out["corners_at_bottom"] = corners({n: p[bottom] for n, p in jaws.items()}, tool[bottom], box, budget_axes, budget_deg)
    out["corners_whole_descent"] = all(corners({n: p[f] for n, p in jaws.items()}, tool[f], box, budget_axes, budget_deg)[0]
                                       for f in descent_rows[::5] + [bottom])
    if mesh:
        start = time.time()
        pairs = tested_pairs(robot)
        try:
            postures.fixed_legs(robot, pairs, q, "Proposed pickup")
            out["fixed_legs_with_fcl"] = "passed"
        except AssertionError as error:
            out["fixed_legs_with_fcl"] = f"failed: {error}"
        out["mesh_seconds"] = time.time() - start
    else:
        frames_, com = postures.place(robot, q)
        out["support_margin_mm"] = float(1000 * pose_test.GROUND.margin(com).min())
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--propose", action="store_true")
    parser.add_argument("--clearance", type=float, default=None, help="mm the fixed jaw clears the near face by on the descent")
    parser.add_argument("--opening", type=float, default=None, help="jaw angle during the descent, deg")
    parser.add_argument("--raise", dest="raise_mm", type=float, default=None, help="grasp this much higher than stored, mm")
    parser.add_argument("--budget", default="corrected", help="which sum of budget.py sets the needed clearance: raw or corrected")
    parser.add_argument("--backlash-deg", type=float, default=None, help="override budget.Settings for this run")
    parser.add_argument("--foot-mm", type=float, default=None)
    parser.add_argument("--foot-deg", type=float, default=None)
    parser.add_argument("--tag", default="", help="suffix of the output files")
    parser.add_argument("--no-mesh", action="store_true")
    parser.add_argument("--flip", action="store_true", help="fixed jaw on the far face, backing off away from the robot")
    parser.add_argument("--keep-crouch", action="store_true", help="hold the stored crouch instead of searching a new one")
    parser.add_argument("--starts", type=int, default=128, help="starting postures per search, as postures.py")
    args = parser.parse_args()
    robot = common.robot()
    box = cube()
    pts = samples(robot)
    stored = postures.read_pickup()
    result = {"cube_centre_mm": (1000 * box[0]).tolist(), "cube_turn_deg": float(np.rad2deg(np.arctan2(box[1][1, 0], box[1][0, 0])))}
    print(f"Cube centre {np.round(1000 * box[0], 2)} mm, turned {result['cube_turn_deg']:.2f} deg; closing axis is the cube's x")
    for frame in (30, 50):
        f = forgiveness(robot, pts, stored[frame], box)
        result[f"stored_frame_{frame}"] = f
        print(f"Stored clip, frame {frame}, jaw {np.rad2deg(stored[frame, 16]):.2f} deg: " + ", ".join(f"{k} {v:.2f}" for k, v in f.items()))
    pad = pads(robot, pts, stored[50], box)
    result["pads_at_grasp"] = {k: list(map(float, v)) if v else None for k, v in pad.items()}
    result["grasp_y_mm"] = grasp_y(pad)
    print("Contact pads at the stored grasp (y min, y max, z min, z max in the cube frame, mm):", result["pads_at_grasp"])
    result["grasp_z_up_mm"] = grasp_z(pad)
    print(f"Sideways (y) error that leaves half of each pad on the cube: {result['grasp_y_mm']:.2f} mm; "
          f"upward error that leaves half of each pad's height on it: {result['grasp_z_up_mm']:.2f} mm")
    # How far the moving jaw clears the far face at the stored grasp position, for each opening.
    sweep = []
    for deg in range(5, 101, 5):
        row = stored[30].copy()
        row[16] = np.deg2rad(deg)
        jaws, _ = jaw_points(robot, pts, row)
        pen, gap = descent(jaws[FINGER][0], box)
        sweep.append((deg, gap if pen <= 0 else -pen, 1000 * jaws[FINGER][0][:, 2].min()))
    result["moving_jaw_gap_by_opening"] = sweep
    print("Moving jaw: opening deg -> clearance to the far face (mm), lowest point (mm): "
          + "; ".join(f"{d}: {g:.1f}, {z:.1f}" for d, g, z in sweep))
    if args.propose:
        import budget
        from dataclasses import replace

        s = budget.Settings()
        for field in ("backlash_deg", "foot_mm", "foot_deg"):
            if getattr(args, field) is not None:
                s = replace(s, **{field: getattr(args, field)})
        compliance = json.loads((OUT / "compliance.json").read_text())
        q30, jaw30, want = budget.pickup_posture()
        rows = budget.analyse(robot, q30, jaw30, budget.residual_of(robot, q30, jaw30, want), s, compliance)
        key = "corrected" if args.budget == "corrected" else "sum"
        axes = rows[key]["empty"]["worst_axis_mm"]
        turns = rows[key]["empty"]["worst_axis_deg"]
        clearance = args.clearance if args.clearance is not None else float(np.ceil(2 * (axes[0] + 0.5)) / 2)
        opening = args.opening if args.opening is not None else 60.0
        if args.raise_mm is None:  # raise the grasp so the floor margin and the upward pad margin are equal
            # At the stored grasp (the tool frame of the new clip there is the same): lowest jaw point while the
            # jaw goes from the opening to closed, and the upward pad margin when closed.
            closing = np.tile(stored[30], (21, 1))
            closing[:, 16] = np.linspace(np.deg2rad(opening), stored[-1, 16], 21)
            down0 = 1000 * min(p[:, :, 2].min() for p in jaw_points(robot, pts, closing)[0].values())
            up0 = grasp_z(pads(robot, pts, stored[50], box))
            args.raise_mm = float(max(0.0, np.round(2 * (up0 - down0) / 2) / 2))
            print(f"Grasp at the stored height: floor margin {down0:.2f} mm, upward pad margin {up0:.2f} mm; "
                  f"a raise of {args.raise_mm} mm gives each about {(up0 + down0) / 2:.2f} mm")
        print(f"Settings {s}")
        print(f"Needed (pickup, {args.budget} budget, worst case per axis, empty): x {axes[0]:.2f}, y {axes[1]:.2f}, z {axes[2]:.2f} mm; "
              f"turns {turns[0]:.2f}, {turns[1]:.2f}, {turns[2]:.2f} deg; sum {rows[key]['empty']['worst_mm']:.1f} mm worst, "
              f"{rows[key]['empty']['rss_mm']:.1f} mm root-sum-square")
        print(f"Proposed clip: back off {clearance} mm, jaw open {opening} deg on the descent, grasp raised {args.raise_mm} mm", flush=True)
        crouch, pairs = None, None
        if not args.keep_crouch:
            _, frames, _ = proposed(robot, clearance, opening, args.raise_mm, box, args.flip)
            pairs = tested_pairs(robot)
            start = time.time()
            found = search_crouch(robot, pairs, frames, args.starts)
            print(f"Crouch search: {time.time() - start:.0f} s; " + ("none passes" if found is None else
                  f"support margin along the path {1000 * found[0]:.2f} mm"), flush=True)
            if found is None:
                raise SystemExit("no crouch passes along the proposed path")
            crouch = found[1]
        q, frames, parts = proposed(robot, clearance, opening, args.raise_mm, box, args.flip, crouch)
        out = check(robot, q, frames, parts, box, pts, axes, turns, mesh=not args.no_mesh)
        out["crouch"] = "stored" if crouch is None else "searched"
        out["flip"] = bool(args.flip)
        # The budget again, at the new grasp posture (frame 40) of the new crouch.
        g = q[parts["close"][-1]]
        again = budget.analyse(robot, g[:16], float(np.rad2deg(g[16])), budget.residual_of(robot, g[:16], float(np.rad2deg(g[16])), frames[40]), s, compliance)
        out["budget_at_new_grasp"] = {k: {m: again[k]["empty"][m] for m in ("worst_mm", "rss_mm", "worst_axis_mm", "rss_axis_mm")}
                                      for k in ("sum", "corrected")}
        out.update(clearance_mm=clearance, opening_deg=opening, raise_mm=args.raise_mm, budget=args.budget, needed_axes_mm=axes,
                   needed_axes_deg=turns, settings=str(s), sum_worst_mm=rows[key]["empty"]["worst_mm"], sum_rss_mm=rows[key]["empty"]["rss_mm"])
        out["pads_at_new_grasp"] = {k: list(map(float, v)) if v else None for k, v in pads(robot, pts, q[parts["close"][-1]], box).items()}
        result["proposed"] = out
        for k, v in out.items():
            print(f"  {k}: {v}")
        with (OUT / f"pickup_proposed{args.tag}.csv").open("w", newline="") as handle:
            w = csv.writer(handle, lineterminator=chr(10))
            w.writerow(["frame"] + postures.COLUMNS + ["gripper_rad"])
            for i, row in enumerate(q):
                w.writerow([i] + [f"{v:.10f}" for v in row])
    (OUT / f"pickup{args.tag}.json").write_text(json.dumps(result, indent=1, default=float))


if __name__ == "__main__":
    main()
