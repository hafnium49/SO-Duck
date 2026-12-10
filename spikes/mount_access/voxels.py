"""Spike (throwaway), question 3 part 1: free space round the socket and the roof, as 1 mm voxels.

    python spikes/mount_access/voxels.py     # prints the bottleneck of each way in, writes build/free.npz

Every mesh of the model (trunk, shell, mount, yaw servo, the plugs' spaces, the arm in its zero
pose, the legs in the study's standing posture) is marked on a 1 mm grid by its surface
(trimesh subdivision voxelizer plus surface samples every 0.35 mm). Below the top of the shell
(z < 108) everything outside the shell's outer box is marked as well, so that a path can enter
the body only through openings in the shell. The free space is then measured by its distance to
the nearest marked voxel: a round cable or plug of radius r passes where that distance exceeds
r + 0.5 mm (half a voxel). For each way in, the largest r that still joins the plugs' exit to the
trunk's interior is found. Lengths in mm in the trunk frame.
"""
import numpy as np
import trimesh
from scipy import ndimage
import common
import plugs

LO = np.array([-125.0, -60.0, -40.0])
HI = np.array([50.0, 60.0, 200.0])
PITCH = 1.0
SHAPE = tuple(int(v) for v in np.round((HI - LO) / PITCH) + 1)
SHELL_BOX = ((-114.0, 36.0), (-55.0, 55.0), 108.0)


def index(points):
    return np.round((np.asarray(points) - LO) / PITCH).astype(int)


def centres(*idx):
    return LO + PITCH * np.stack(idx, -1)


def occupancy(M, extra=()):
    occ = np.zeros(SHAPE, bool)
    def mark(points):
        I = index(points)
        keep = np.all((I >= 0) & (I < np.array(SHAPE)), 1)
        occ[tuple(I[keep].T)] = True
    for k, mesh in list(M.items()) + [(f"extra{i}", e) for i, e in enumerate(extra)]:
        lo, hi = mesh.bounds
        if np.any(hi < LO) or np.any(lo > HI):
            continue
        mark(mesh.voxelized(PITCH).points)
        n = int(max(2000, mesh.area / 0.35 ** 2))
        for start in range(0, n, 2_000_000):
            mark(trimesh.sample.sample_surface(mesh, min(2_000_000, n - start), seed=start)[0])
        mark(mesh.vertices)
    # outside the shell's outer box, below its top
    X, Y, Z = (LO[i] + PITCH * np.arange(SHAPE[i]) for i in range(3))
    (x0, x1), (y0, y1), ztop = SHELL_BOX
    outside = ((X[:, None, None] < x0) | (X[:, None, None] > x1) | (np.abs(Y[None, :, None]) > y1)) & (Z[None, None, :] < ztop)
    occ |= outside
    return occ


def source_mask():
    """Free voxels just under the plugs' lower ends: where the cable leaves them."""
    m = np.zeros(SHAPE, bool)
    for b in plugs.plug_boxes():
        lo, hi = b.bounds
        a = index([lo[0] + 1, lo[1] + 1, lo[2] - 4])
        z = index([hi[0] - 1, hi[1] - 1, lo[2] - 1])
        m[a[0]:z[0] + 1, a[1]:z[1] + 1, a[2]:z[2] + 1] = True
    return m


def target_mask():
    """The trunk's interior: inside the shell, below the underside of trunk_top's plate (z 44.8)."""
    m = np.zeros(SHAPE, bool)
    a, z = index([-110, -50, -20]), index([30, 50, 40])
    m[a[0]:z[0] + 1, a[1]:z[1] + 1, a[2]:z[2] + 1] = True
    return m


def bottleneck(dist, src, dst, allowed=None, radii=np.arange(0.5, 12.01, 0.25)):
    """Largest radius r (mm) for which a ball of radius r joins src to dst through free space; and the component at that r."""
    best, comp = None, None
    for r in radii:
        free = dist > (r + 0.5 * PITCH) / PITCH
        if allowed is not None:
            free &= allowed
        lab, _ = ndimage.label(free)
        s = np.unique(lab[src & free]); s = s[s > 0]
        t = np.unique(lab[dst & free]); t = t[t > 0]
        common_ = np.intersect1d(s, t)
        if len(common_):
            best, comp = r, np.isin(lab, common_)
        else:
            break
    return best, comp


def box(lo, hi):
    m = np.zeros(SHAPE, bool)
    a, z = index(lo), index(hi)
    m[a[0]:z[0] + 1, a[1]:z[1] + 1, a[2]:z[2] + 1] = True
    return m


def main():
    import sys
    saved = common.BUILD / 'free.npz'
    if saved.exists() and '--again' not in sys.argv:
        occ = np.load(saved)['occ']  # written by an earlier run of this script
    else:
        M = common.meshes()
        occ = occupancy(M, plugs.plug_boxes())
        np.savez_compressed(saved, occ=occ, lo=LO, pitch=PITCH)
    print(f"grid {SHAPE}, {occ.mean() * 100:.1f} % marked")
    dist = ndimage.distance_transform_edt(~occ)
    src, dst = source_mask() & ~occ, target_mask() & ~occ
    print(f"source voxels {src.sum()}, target voxels {dst.sum()}")
    r, comp = bottleneck(dist, src, dst)
    print(f"any way: a ball of radius {r} mm passes from the plugs to the trunk's interior")
    # each way through the roof's plane on its own: block the plane at z 104.9-108 except one window
    X, Y, Z = (LO[i] + PITCH * np.arange(SHAPE[i]) for i in range(3))
    roof = (Z >= 104) & (Z <= 108)
    windows = {
        "front of the upright (x > 15.5)": lambda x, y: x > 15.5,
        "left of the upright (y > 20)": lambda x, y: (y > 20.0) & (x <= 15.5) & (x >= -38.0),
        "right of the upright (y < -20)": lambda x, y: (y < -20.0) & (x <= 15.5) & (x >= -38.0),
        "behind the upright (x < -38)": lambda x, y: x < -38.0,
    }
    for name, win in windows.items():
        allowed = np.ones(SHAPE, bool)
        xx, yy = np.meshgrid(X, Y, indexing='ij')
        block = ~win(xx, yy)
        allowed[:, :, roof] &= ~block[:, :, None]
        rr, _ = bottleneck(dist, src, dst, allowed)
        print(f"through the roof {name}: largest ball radius {rr} mm")
    # where the narrowest place is: the plugs' exit, or further on
    front = box([17, -20, 109], [25, 20, 116]) & ~occ   # in front of the upright, just above the roof
    back = box([-72, -20, 109], [-45, 20, 116]) & ~occ  # behind it, just above the roof
    for name, mid in (("front", front), ("back", back)):
        a, _ = bottleneck(dist, src, mid)
        b, _ = bottleneck(dist, mid, dst)
        print(f"  {name}: plugs' exit to above the roof {a} mm; from there into the interior {b} mm")
    print("(radii are on a 1 mm grid whose marked surfaces take up to one voxel: they are low by up to about 1 mm)")


if __name__ == '__main__':
    main()
