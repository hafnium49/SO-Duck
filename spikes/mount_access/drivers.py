"""Spike (throwaway), question 2: can a straight driver reach each of the mount's four neck screws?

    python spikes/mount_access/drivers.py      # prints the table, writes drivers.csv and drivers.png

Each M2 x 10 screw goes through a socket wall of trunk_top along y (params.NECK_SCREWS_MM).
Its head seats on the wall's outer face, found by a ray along the screw axis (|y| = 22.63 mm).
The head is taken as an ISO 7045 M2 pan head, 4.0 mm across and 1.6 mm tall (assumed, not
read from a supplier). The driver, as the brief gives it: a 3 mm shaft for 100 mm from the top
of the head, then a 25 mm handle for 100 mm more, on the screw axis, pointing away from the plug.
Every mesh is tested with fcl against the head, the shaft and the handle as cylinders.
Lengths in mm in the trunk frame.
"""
import csv
import sys
import numpy as np
import common
import params

WALL_FACE = 22.63
HEAD = (2.0, 1.6)            # radius, height
SHAFT = (1.5, 100.0)         # radius, length
HANDLE = (12.5, 100.0)
POSES = {"zero pose": (0, 0, 0, 0, 0, 0, 0), "assembly pose": (0.0, 48.0, -59.0, 0.0, 14.0, 8.0, 12.0)}  # postures.ASSEMBLY_DEG


def cylinder(axis_point, direction, s0, length, radius):
    """fcl cylinder from s0 to s0 + length along a unit direction (+y or -y) from axis_point."""
    import fcl
    from scipy.spatial.transform import Rotation
    rot = Rotation.from_euler('x', -90 if direction[1] > 0 else 90, degrees=True).as_matrix()  # z -> +y or -y
    centre = np.asarray(axis_point) + np.asarray(direction) * (s0 + length / 2)
    return fcl.CollisionObject(fcl.Cylinder(radius, length), fcl.Transform(rot, centre))


def hits(obj, mesh):
    import fcl
    target = common.fcl_object(mesh)
    target.setTransform(fcl.Transform())
    return fcl.collide(obj, target, fcl.CollisionRequest(), fcl.CollisionResult())


def gap(obj, mesh):
    import fcl
    target = common.fcl_object(mesh)
    target.setTransform(fcl.Transform())
    if fcl.collide(obj, target, fcl.CollisionRequest(), fcl.CollisionResult()):
        return 0.0
    return float(fcl.distance(obj, target, fcl.DistanceRequest(), fcl.DistanceResult()))


def tool_parts(screw):
    """(name, radius, s0, s1) along the outward axis, s from the wall face."""
    return [("head", HEAD[0], 0.0, HEAD[1]), ("shaft", SHAFT[0], HEAD[1], HEAD[1] + SHAFT[1]), ("handle", HANDLE[0], HEAD[1] + SHAFT[1], HEAD[1] + SHAFT[1] + HANDLE[1])]


def first_contact(point, direction, mesh, parts):
    """Smallest s (mm from the wall face) at which the tool, grown outward from the face, first touches the mesh; None if never."""
    for name, r, s0, s1 in parts:
        if not hits(cylinder(point, direction, s0, s1 - s0, r), mesh):
            continue
        lo, hi = s0, s1  # the contact lies in this piece: bisect its length
        while hi - lo > 0.05:
            mid = (lo + hi) / 2
            if hits(cylinder(point, direction, s0, max(mid - s0, 1e-3), r), mesh):
                hi = mid
            else:
                lo = mid
        return name, lo
    return None


def obstacles(arm):
    M = common.meshes(POSES[arm])
    sets = {"trunk frame and hip yaw servos": common.group(M, 'frame'), "body_middle_top": common.group(M, 'shell_top'),
            "rest of the shell": common.group(M, 'shell_rest'), "legs, standing": common.group(M, 'legs'),
            "mount and yaw servo": common.group(M, 'mount') + common.group(M, 'servo'), f"arm, {arm}": common.group(M, 'arm')}
    return M, sets


def main():
    rows = []
    results = {}
    for arm in POSES:
        M, sets = obstacles(arm)
        for i, (x, y, z) in enumerate(params.NECK_SCREWS_MM):
            side = 'left' if y > 0 else 'right'
            label = f"{'front' if x > 0 else 'rear'} {side}"
            direction = np.array([0.0, np.sign(y), 0.0])
            face = np.array([x, np.sign(y) * WALL_FACE, z])
            parts = tool_parts(i)
            for group_name, keys in sets.items():
                if group_name.startswith('arm') is False and arm != 'zero pose':
                    continue  # only the arm changes between the two poses
                blocks = []
                for k in keys:
                    hit = first_contact(face, direction, M[k], parts)
                    if hit:
                        blocks.append((hit[1], hit[0], common.short(k)))
                blocks.sort()
                rows.append({"screw": label, "x": x, "y": y, "z": z, "obstacles": group_name,
                             "first_contact_mm_from_wall_face": "" if not blocks else f"{blocks[0][0]:.2f}",
                             "tool_part": "" if not blocks else blocks[0][1],
                             "blocking_meshes": "; ".join(sorted({b[2] for b in blocks}))})
                results[(label, group_name)] = blocks
    for r in rows:
        print(f"{r['screw']:11s} {r['obstacles']:32s} {('clear' if not r['blocking_meshes'] else r['tool_part'] + ' meets it at ' + r['first_contact_mm_from_wall_face'] + ' mm: ' + r['blocking_meshes'])}")
    with open(common.SPIKE / 'drivers.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, list(rows[0]), lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
    # Room between the wall face and the hip yaw servo along each axis, as a plain distance.
    M = common.meshes()
    for x, y, z in params.NECK_SCREWS_MM:
        face = np.array([x, np.sign(y) * WALL_FACE, z])
        near = []
        for k in common.group(M, 'frame'):
            if 'hip yaw' not in common.short(k):
                continue
            hit, _, _ = M[k].ray.intersects_location([face], [[0, np.sign(y), 0]], multiple_hits=False)
            if len(hit):
                near.append(abs(hit[0][1]) - WALL_FACE)
        print(f"screw ({x}, {y}, {z}): along the axis itself, the hip yaw servo is {min(near):.2f} mm from the wall face" if near else f"screw ({x}, {y}, {z}): the axis itself meets no hip yaw servo")
    figure(M)


def figure(M):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    colour = lambda k: ('tab:green' if 'body_middle_top' in k else 'tab:purple' if 'hip yaw' in common.short(k) else 'k' if 'trunk_top' in k else
                        'tab:cyan' if 'shoulder_mount' in k else 'tab:pink' if k.split('/')[0] in common.LEG_BODIES else '0.6')
    keys = common.group(M, 'frame') + common.group(M, 'shell_top') + common.group(M, 'shell_rest') + common.group(M, 'legs') + common.group(M, 'mount')
    fig, axes = plt.subplots(3, 4, figsize=(26, 19))
    for col, (x, y, z) in enumerate(params.NECK_SCREWS_MM):
        s = np.sign(y)
        label = f"{'front' if x > 0 else 'rear'} {'left' if y > 0 else 'right'} screw ({x}, {y}, {z})"
        for row, (o, n, (a, b), xl, yl, title) in enumerate([
                ([0, 0, z], [0, 0, 1], (1, 0), (-240, 240), (x - 70, x + 50), f"{label}\nseen from above, section z = {z}"),
                ([x, 0, 0], [1, 0, 0], (1, 2), (-240, 240), (z - 60, z + 60), f"seen from the front, section x = {x}"),
                ([0, 0, z], [0, 0, 1], (1, 0), tuple(sorted((s * 12, s * 42))), (x - 15, x + 15), f"close-up at the screw head, section z = {z}")]):
            ax = axes[row, col]
            for k in keys:
                sec = M[k].section(plane_origin=o, plane_normal=n)
                if sec is None:
                    continue
                for e in sec.entities:
                    p = sec.vertices[e.points]
                    ax.plot(p[:, a], p[:, b], color=colour(k), lw=0.9)
            f = s * WALL_FACE
            other = z if row == 1 else x
            for (r, s0, s1, c) in [(HEAD[0], 0, HEAD[1], 'tab:red'), (SHAFT[0], HEAD[1], HEAD[1] + SHAFT[1], 'tab:red'), (HANDLE[0], HEAD[1] + SHAFT[1], HEAD[1] + SHAFT[1] + HANDLE[1], 'tab:orange')]:
                y0, y1 = f + s * s0, f + s * s1
                ax.add_patch(plt.Rectangle((min(y0, y1), other - r), abs(y1 - y0), 2 * r, fc=c, alpha=0.35, ec=c))
            ax.set_title(title, fontsize=9)
            ax.set_aspect('equal'); ax.set_xlim(*xl); ax.set_ylim(*yl); ax.grid(alpha=.3)
            ax.set_xlabel('y (mm), left is +y'); ax.set_ylabel('z (mm)' if row == 1 else 'x (mm)')
    fig.suptitle('Driver lines (red: 3 mm shaft, orange: 25 mm handle). Green: body_middle_top. Purple: hip yaw servos. Black: trunk_top. Cyan: mount. Pink: legs, standing.')
    fig.tight_layout(); fig.savefig(common.SPIKE / 'drivers.png', dpi=60)


if __name__ == '__main__' and not {'--raised', '--no-hip-servos'} & set(sys.argv):
    main()


def raised_shell():
    """With body_middle_top threaded onto the mount and held raised by d, which d leaves each driver line clear?

    The rear pair is taken with the hip yaw servos out, as it must be (before_hip_servos: the frame then
    leaves both rear lines clear), so only the shell is in the way. Rear pair added on 2026-12-09.

    python spikes/mount_access/drivers.py --raised
    """
    import fcl
    M = common.meshes()
    shell = M[common.group(M, 'shell_top')[0]]
    clear_from = {}
    for x, y, z in params.NECK_SCREWS_MM:
        direction = np.array([0.0, np.sign(y), 0.0])
        face = np.array([x, np.sign(y) * WALL_FACE, z])
        for d in np.arange(0.0, 60.01, 0.5):
            moved = shell.copy()
            moved.apply_translation([0, 0, d])
            if first_contact(face, direction, moved, tool_parts(0)) is None:
                clear_from[(x, y, z)] = d
                break
    for k, d in clear_from.items():
        which = "front screw" if k[0] > 0 else "rear screw, hip yaw servos out,"
        print(f"{which} {k}: the driver line is clear once body_middle_top is raised by {d:.1f} mm")
    return max(clear_from.values())


if __name__ == '__main__' and '--raised' in sys.argv:
    raised_shell()


def before_hip_servos():
    """The two rear screws checked against the trunk frame without the hip yaw servos, as before those are fitted.

    python spikes/mount_access/drivers.py --no-hip-servos
    """
    M = common.meshes()
    kept = [k for k in common.group(M, 'frame') if 'hip yaw servo' not in common.short(k)]
    print("rear screws, driver line checked against the trunk frame without the hip yaw servos (as before they are fitted):")
    print("  parts kept:", ', '.join(sorted({common.short(k) for k in kept})))
    for x, y, z in params.NECK_SCREWS_MM:
        if x > 0:
            continue
        d = np.array([0.0, np.sign(y), 0.0])
        face = np.array([x, np.sign(y) * WALL_FACE, z])
        hit = [(first_contact(face, d, M[k], tool_parts(0)), common.short(k)) for k in kept]
        hit = [h for h in hit if h[0] is not None]
        print(f"  screw ({x}, {y}, {z}):", "clear" if not hit else min(hit))


if __name__ == '__main__' and '--no-hip-servos' in sys.argv:
    before_hip_servos()
