"""Compliance of the three printed parts' servo seats, from the FEM of hollow/stiffness.py.

    python spikes/accuracy/compliance.py     # about 5 to 15 minutes; writes spikes/accuracy/compliance.json

hollow/stiffness.py loads each printed part with the carried weight of the zero pose only.
Here the same model (same grid, clamps, seat regions and solver) is loaded with a unit
force along each axis at the seat's centroid and a unit moment about each axis, and the
rigid motion of the seat is fitted each time. That gives a 6 x 6 compliance per part, so
the seat's motion under any posture's load is a matrix product (budget.py).

Check: the zero-pose load of stiffness.py, applied through the matrix, must give the tool
movements of hollow/stiffness.csv (4.34, 0.62 and 0.37 mm) to within its 2 % tolerance.
"""

import json
import sys
import time

import numpy as np

import common  # noqa: F401  (paths)

import stiffness  # hollow/stiffness.py
import stock
import params
import parts

OUT = common.SPIKE / "compliance.json"


def printed_cases(robot):
    """name, solid, clamp, seat box, frame body, carried root, servo centre (mm, frame body), zero-pose load."""
    yaw = stock.mesh("shoulder_yaw_case")
    in_socket = lambda nodes: nodes[:, 2] < parts.PLUG_Z_MM[1] - 3.0
    centre = lambda frame: (frame @ np.r_[stock.servo_mesh().center_mass, 1.0])[:3]
    on_horn = lambda nodes: stiffness.near_axis(nodes) & (nodes[:, 2] < 6.0)
    rows = [
        ("neck_socket_mount", parts.neck_mount(), in_socket,
         (yaw.bounds[0] - stiffness.SEAT_PAD_MM, yaw.bounds[1] + stiffness.SEAT_PAD_MM),
         "trunk_assembly", "shoulder_yaw_linkage", np.asarray(yaw.center_mass)),
    ]
    frame = parts.roll_servo_frame()
    rows.append(("elbow_to_forearm_roll", parts.forearm_link(), stiffness.near_axis, stiffness.servo_box(frame),
                 "forearm_pitch_linkage", "forearm_roll_linkage", centre(frame)))
    frame = parts.wrist_servo_frame()
    rows.append(("forearm_roll_to_wrist", parts.wrist_link(), on_horn, stiffness.servo_box(frame),
                 "forearm_roll_linkage", "wrist_flex_linkage", centre(frame)))
    for name, solid, clamp, seat, into, root, servo in rows:
        load = stiffness.carried_load(robot, root, into, servo)
        yield name, solid, clamp, seat, into, root, servo, load


def compliance(solid, clamped, seat, wall=None, infill=None, layers=None):
    """6 x 6 matrix: [force N at the centroid; moment N mm] to [shift mm at the centroid; turn rad]; and the centroid.

    wall, infill: the printed wall in mm and the infill, the part's own (params.part_wall_mm,
    params.part_infill), and layers its end layers (params.part_layers), as stiffness.py uses them.
    """
    body = stiffness.Voxels(stock.tessellate(solid, 0.05, 0.2), wall, infill, layers=layers)
    fixed = clamped(body.nodes)
    region = np.all((body.nodes > seat[0]) & (body.nodes < seat[1]), axis=1) & ~fixed
    body.clamp(fixed)
    centroid = body.nodes[region].mean(axis=0)
    matrix = np.zeros((6, 6))
    for k in range(6):
        force, moment = np.zeros(3), np.zeros(3)
        (force if k < 3 else moment)[k % 3] = 1.0
        moved = body.solve(body.spread(region, force=force, moment=moment))
        fit = np.linalg.lstsq(stiffness.rigid_columns(body.nodes[region] - centroid), moved[region].ravel(), rcond=None)[0]
        matrix[:, k] = fit  # shift (mm) then turn (rad)
    return matrix, centroid, int(region.sum()), len(body.nodes)


def motion(matrix, centroid, force, at):
    """Seat shift at the centroid (mm) and turn (rad) for a force (N) at a point (mm)."""
    moment = np.cross(np.asarray(at) - centroid, force)
    out = matrix @ np.r_[force, moment]
    return out[:3], out[3:]


def main():
    robot = common.robot()
    stored = {row["part"]: row for row in stiffness.read()}
    result = {}
    for name, solid, clamp, seat, into, root, servo, (kg, centre, tool) in printed_cases(robot):
        start = time.time()
        matrix, centroid, seat_nodes, nodes = compliance(solid, clamp, seat, params.part_wall_mm(name), params.part_infill(name), params.part_layers(name))
        pulls = []
        for direction in np.eye(3):
            shift, turn = motion(matrix, centroid, kg * stiffness.G * direction, centre)
            pulls.append(np.linalg.norm(shift + np.cross(turn, tool - centroid)))
        check = max(pulls)
        result[name] = {
            "frame_body": into, "carried_from": root, "servo_centre_mm": servo.tolist(),
            "seat_centroid_mm": centroid.tolist(), "matrix": matrix.tolist(),
            "zero_pose_tool_mm": check, "stiffness_csv_tool_mm": float(stored[name]["tool_mm"]),
            "nodes": nodes, "seat_nodes": seat_nodes,
        }
        print(f"{name}: {nodes} nodes, {seat_nodes} in the seat, {time.time() - start:.0f} s; "
              f"zero-pose tool movement {check:.2f} mm (stiffness.csv {stored[name]['tool_mm']} mm)", flush=True)
    OUT.write_text(json.dumps(result, indent=1))
    for name, row in result.items():
        a, b = row["zero_pose_tool_mm"], row["stiffness_csv_tool_mm"]
        assert abs(a - b) <= 0.02 * b + 0.005, f"{name}: {a:.3f} mm against stiffness.csv {b} mm"
    print(f"Wrote {OUT.relative_to(common.ROOT)}; the zero-pose check agrees with hollow/stiffness.csv")


if __name__ == "__main__":
    sys.exit(main())
