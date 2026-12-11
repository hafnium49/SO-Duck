"""Spike (throwaway), question 1: the body shell over the mount.

    python spikes/mount_access/shell.py     # prints the findings, writes shell.png

The piece of the Duck's shell the neck passes through is body_middle_top (the model's name).
Three straight vertical moves are swept in 0.5 mm steps with fcl, in the trunk frame (mm):
  A. shell on first: the mount, with its yaw servo (and with the arm built on it), lowered into the socket;
  B. mount first: body_middle_top lowered over the fitted mount (and arm);
  C. the reverse of B: body_middle_top lifted off with the mount (and arm) fitted.
B and C are the same relative move. The footprints (union of horizontal sections above the roof's
underside) say by how much a part is too wide for the opening, or what gap it leaves.
"""
import numpy as np
import shapely.geometry as sg
from shapely.ops import unary_union
import common

POSES = {"zero pose": (0, 0, 0, 0, 0, 0, 0), "assembly pose": (0.0, 48.0, -59.0, 0.0, 14.0, 8.0, 12.0)}


def opening(M):
    top = M[common.group(M, 'shell_top')[0]]
    sec = top.section(plane_origin=[0, 0, 107.0], plane_normal=[0, 0, 1])
    loops = [sec.vertices[e.points] for e in sec.entities]
    inner = min(loops, key=lambda p: np.ptp(p[:, 0]))
    poly = sg.Polygon(inner[:, :2])
    # the roof's thickness at the edge of the opening, by vertical rays just outside it
    z = []
    for x, y in ((-24.0, 26.0), (-24.0, -26.0), (27.0, 0.0), (-75.0, 0.0)):
        h, _, _ = top.ray.intersects_location([[x, y, 300.0]], [[0, 0, -1.0]], multiple_hits=True)
        zz = np.sort(h[:, 2])[::-1]
        z.append((x, y, zz[0], zz[1]))
    return poly, z


def footprint(mesh, z0, z1, step=0.5):
    """Union of the horizontal sections of a mesh between z0 and z1 (its plan view over that band)."""
    polys = []
    lo, hi = max(z0, mesh.bounds[0][2] + 1e-3), min(z1, mesh.bounds[1][2] - 1e-3)
    for z in np.arange(lo, hi + step / 2, step):
        sec = mesh.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
        if sec is None:
            continue
        try:
            planar, to3 = sec.to_2D(to_2D=np.eye(4), check=False)
            polys += list(planar.polygons_full)
        except Exception:
            for e in sec.entities:
                p = sec.vertices[e.points][:, :2]
                if len(p) > 3:
                    polys.append(sg.Polygon(p).buffer(0))
    return unary_union([p.buffer(0) for p in polys]) if polys else sg.Polygon()


def protrusion(shape, hole):
    """How far a plan shape reaches outside the opening (mm, > 0), or the smallest gap left inside it (< 0)."""
    if shape.is_empty:
        return None
    outside = shape.difference(hole)
    if outside.area > 1e-3:
        return max(hole.exterior.distance(sg.Point(p)) for g in getattr(outside, 'geoms', [outside]) for p in g.exterior.coords)
    return -hole.exterior.distance(shape)


def sweep(moving, fixed, dmax, step=0.5):
    """Smallest clearance (mm) between the moving meshes, lifted by d in (0, dmax], and the fixed ones (name -> mesh), per fixed mesh."""
    out = {}
    for name, f in fixed.items():
        best = (np.inf, None)
        for d in np.arange(step, dmax + step / 2, step):
            for m in moving:
                c = common.clearance(m, f, common.shift(dz=d))
                if c < best[0]:
                    best = (c, d)
            if best[0] == 0:
                break
        out[name] = best
    return out


def report(title, result, names):
    print(title)
    for k, (c, d) in sorted(result.items(), key=lambda kv: kv[1][0])[:6]:
        print(f"    {names(k):45s} smallest clearance {c:6.2f} mm (at {d} mm)" + ("  BLOCKED" if c == 0 else ""))


def main():
    M = common.meshes()
    hole, roof = opening(M)
    x0, y0, x1, y1 = hole.bounds
    print(f"body_middle_top opening: x {x0:.1f} to {x1:.1f}, y {y0:.1f} to {y1:.1f} mm ({x1 - x0:.1f} x {y1 - y0:.1f} mm), square corners")
    for x, y, a, b in roof:
        print(f"    roof beside the opening at ({x}, {y}): top z {a:.1f}, underside z {b:.1f}")
    under = min(b for *_, b in roof)

    shell = common.group(M, 'shell_top')[0]
    mount, servo = common.group(M, 'mount')[0], common.group(M, 'servo')[0]
    # gap round the mount where it passes the roof
    band = footprint(M[mount], under, 108.0)
    bx0, by0, bx1, by1 = band.bounds
    print(f"mount's plan where it passes the roof (z {under:.1f}-108): x {bx0:.1f} to {bx1:.1f}, y {by0:.1f} to {by1:.1f}")
    print(f"    gaps to the opening: front {x1 - bx1:.1f}, back {bx0 - x0:.1f}, left {y1 - by1:.1f}, right {by0 - y0:.1f} mm; "
          f"open area round it {(hole.area - band.intersection(hole).area) / 100:.1f} cm2 of {hole.area / 100:.1f} cm2")
    above = {}
    for name, keys in (("mount", [mount]), ("yaw servo", [servo])):
        shape = unary_union([footprint(M[k], under, 400.0) for k in keys])
        above[name] = shape
        print(f"{name} above the roof's underside: reaches {protrusion(shape, hole):+.2f} mm beyond the opening (negative: gap left)")
    # where the mount is widest
    v = M[mount].vertices
    w = v[v[:, 1] > v[:, 1].max() - 0.8]  # within 0.8 mm of the widest point
    print(f"    the mount's widest point: y {v[:, 1].max():.2f} (left) / {v[:, 1].min():.2f} (right), the left one at x {w[:, 0].min():.1f}..{w[:, 0].max():.1f}, z {w[:, 2].min():.1f}..{w[:, 2].max():.1f}")

    # A: shell on first, mount (+servo, +arm) lowered into the socket
    fixed = common.group(M, 'shell_top') + common.group(M, 'shell_rest') + common.group(M, 'frame')
    res = sweep([M[mount], M[servo]], {k: M[k] for k in fixed}, 60.0)
    report("A. shell on, mount with yaw servo lowered into the socket (d = height above its place):", res, common.short)
    # with the arm: only parts that end below the roof can meet the shell on the way down
    for pose, angles in POSES.items():
        P = common.meshes(angles)
        arm = common.group(P, 'arm')
        low = min(P[k].bounds[0][2] for k in arm)
        print(f"    arm in its {pose}: lowest point z {low:.1f}, {'above' if low > 108 else 'BELOW'} the top of the shell (108): it never reaches the shell on the way down")

    # B/C: shell lowered over / lifted off the fitted mount
    res = sweep([M[shell]], {mount: M[mount], servo: M[servo]}, 140.0)
    report("B/C. body_middle_top lowered over (or lifted off) the fitted mount with its yaw servo (d = height of the shell above its place):", res, common.short)
    for pose, angles in POSES.items():
        P = common.meshes(angles)
        arm = common.group(P, 'arm')
        res = sweep([P[common.group(P, 'shell_top')[0]]], {k: P[k] for k in arm}, 480.0, step=1.0)
        report(f"    and the arm in its {pose}:", res, common.short)
    # any yaw: the shoulder stage's plan against the opening
    stage_keys = common.group(M, 'stage')
    plan = unary_union([footprint(M[k], under, 400.0) for k in stage_keys])
    from shapely import affinity
    worst = []
    for yaw in range(-108, 109, 2):
        turned = affinity.rotate(plan, yaw, origin=(1.0, 0.1))
        worst.append((protrusion(turned, hole), yaw))
    best = min(worst)
    print(f"shoulder stage (Rotation_Pitch, base motor holder, pitch servo): at its best yaw ({best[1]} deg) it still reaches {best[0]:.1f} mm beyond the opening; "
          f"at yaw 0 {dict((y, p) for p, y in worst)[0]:.1f} mm")
    sx0, sy0, sx1, sy1 = plan.bounds
    print(f"    its plan at yaw 0: x {sx0:.1f} to {sx1:.1f}, y {sy0:.1f} to {sy1:.1f} ({sy1 - sy0:.1f} mm wide against the opening's {y1 - y0:.1f})")
    figure(M, hole, band, above, plan, under)


def figure(M, hole, band, above, plan, under):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 3, figsize=(24, 8.5))
    ax = axes[0]
    ax.plot(*hole.exterior.xy, color='tab:green', lw=2, label='opening in body_middle_top (z 104-108)')
    for shape, c, lab in ((above['mount'], 'tab:cyan', 'mount above the roof'), (above['yaw servo'], 'tab:orange', 'yaw servo'), (band, 'b', 'mount where it passes the roof'), (plan, 'tab:red', 'shoulder stage, yaw 0')):
        for g in getattr(shape, 'geoms', [shape]):
            ax.plot(*g.exterior.xy, color=c, lw=1.2, label=lab); lab = None
    ax.set_title('Plan view: the opening and what must pass it'); ax.set_aspect('equal'); ax.grid(alpha=.3); ax.legend(fontsize=8, loc='lower left')
    ax.set_xlim(-90, 60); ax.set_ylim(-45, 45); ax.set_xlabel('x (mm), front is +x'); ax.set_ylabel('y (mm)')
    keys = {k: c for kind, c in (('shell_top', 'tab:green'), ('frame', 'k'), ('mount', 'tab:cyan'), ('servo', 'tab:orange'), ('stage', 'tab:red'), ('shell_rest', 'lime')) for k in common.group(M, kind)}
    for ax, (o, n, (a, b), title) in zip(axes[1:], [([-28.3, 0, 0], [1, 0, 0], (1, 2), 'Section x = -28.3 (through the holder\'s widest point), seen from the front'),
                                                    ([0, 0.1, 0], [0, 1, 0], (0, 2), 'Section y = 0, seen from the left')]):
        for k, c in keys.items():
            sec = M[k].section(plane_origin=o, plane_normal=n)
            if sec is None:
                continue
            for e in sec.entities:
                p = sec.vertices[e.points]
                ax.plot(p[:, a], p[:, b], color=c, lw=1)
        ax.set_title(title); ax.set_aspect('equal'); ax.grid(alpha=.3)
        ax.set_ylim(40, 250)
        ax.set_xlim((-70, 70) if a == 1 else (-130, 60))
        ax.set_xlabel('y (mm)' if a == 1 else 'x (mm)'); ax.set_ylabel('z (mm)')
    axes[1].axvline(25.0, color='tab:green', ls=':'); axes[1].axvline(-25.0, color='tab:green', ls=':')
    axes[1].annotate('holder 25.3 mm off centre\nopening edge at 25.0', (25.3, 161), (32, 200), arrowprops=dict(arrowstyle='->'))
    fig.tight_layout(); fig.savefig(common.SPIKE / 'shell.png', dpi=60)


if __name__ == '__main__':
    main()
