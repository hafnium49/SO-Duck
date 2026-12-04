"""Throwaway spike: is there room for a 65 x 30 mm board inside the body shell of the SO-Duck model?
Only the modelled solids are counted; battery cells, boards and cables are not in the model."""
import sys
sys.path[:0] = ['hollow/cad', 'hollow', 'coverage', 'crosswise', 'study']
import numpy as np, mujoco, trimesh, model
robot = model.robot_model(); m = robot.model; d = robot.data
mujoco.mj_forward(m, d)
b = [k for k in range(m.nbody) if m.body(k).name == 'trunk_assembly'][0]
R = d.xmat[b].reshape(3, 3); p = d.xpos[b]
meshes = []
for g in range(m.ngeom):
    if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH: continue
    mid = m.geom_dataid[g]; a, n = m.mesh_vertadr[mid], m.mesh_vertnum[mid]; fa, fn = m.mesh_faceadr[mid], m.mesh_facenum[mid]
    V = ((m.mesh_vert[a:a + n] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]) - p) @ R
    if V[:, 0].max() < -0.16 or V[:, 0].min() > 0.05 or V[:, 2].min() > 0.11 or V[:, 2].max() < -0.04: continue
    meshes.append((m.body(m.geom_bodyid[g]).name + '/' + m.mesh(mid).name, trimesh.Trimesh(V, m.mesh_face[fa:fa + fn], process=False)))
print(len(meshes), 'solids near the body')
h = 0.004
xs = np.arange(-0.150, 0.0421, h); ys = np.arange(-0.051, 0.0511, h); zs = np.arange(-0.031, 0.1051, h)
shape = (len(xs), len(ys), len(zs)); origin = np.array([xs[0], ys[0], zs[0]])
P = np.stack(np.meshgrid(xs, ys, zs, indexing='ij'), -1).reshape(-1, 3)
occ = np.zeros(len(P), bool)
def mark(points):
    I = np.round((points - origin) / h).astype(int)
    keep = np.all((I >= 0) & (I < np.array(shape)), 1); I = I[keep]
    occ[np.ravel_multi_index(I.T, shape)] = True
for name, t in meshes:
    pts = trimesh.sample.sample_surface(t, int(max(2000, t.area / (0.0015 ** 2))))[0]
    mark(pts)
    if t.is_watertight and t.volume > 2e-6:
        try: mark(t.voxelized(h).fill().points)
        except Exception as e: print('fill failed', name, e)
print('occupied %.0f cm3' % (occ.sum() * h ** 3 * 1e6), flush=True)
occ = occ.reshape(len(xs), len(ys), len(zs))
# inside the shell: a point is enclosed if rays along +-y and +z all hit something before leaving the grid
def blocked(o, axis, rev):
    o2 = np.flip(o, axis) if rev else o
    c = np.cumsum(o2, axis) > 0
    c = np.flip(c, axis) if rev else c
    return c
# 'ahead of the point along that direction there is a solid'
enc = np.ones_like(occ)
for axis in (0, 1, 2):
    for rev in (False, True):
        o2 = np.flip(occ, axis) if not rev else occ
        c = np.cumsum(o2, axis) > 0
        c = np.flip(c, axis) if not rev else c
        enc &= c
free = ~occ & enc
print('free enclosed volume %.0f cm3 of %.0f cm3 in the box' % (free.sum() * h ** 3 * 1e6, free.size * h ** 3 * 1e6))
board = np.array([0.067, 0.032, 0.012])  # board 65 x 30, 12 mm for the parts, plugs not counted
from itertools import permutations
from scipy.ndimage import minimum_filter
found = {}
for perm in set(permutations(range(3))):
    size = board[list(perm)]; k = np.ceil(size / h).astype(int)
    ok = minimum_filter(free.astype(np.uint8), size=tuple(k), mode='constant', cval=0, origin=0) > 0
    n = int(ok.sum())
    if n:
        I = np.argwhere(ok); c = np.c_[xs[I[:, 0]], ys[I[:, 1]], zs[I[:, 2]]] * 1000
        found[tuple(np.round(size * 1000).astype(int))] = (n, c.min(0).round(0), c.max(0).round(0))
for size, (n, lo, hi) in sorted(found.items(), key=lambda kv: -kv[1][0]):
    print('box %s mm (x, y, z): %5d placements, centres x %4.0f..%4.0f  y %4.0f..%4.0f  z %4.0f..%4.0f' % (size, n, lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]))
if not found: print('no placement of the board box in the free enclosed space')
# what is in the big free zones: slab occupancy by x
for x0 in np.arange(-0.150, 0.04, 0.03):
    s = (xs >= x0) & (xs < x0 + 0.03)
    print('x %4.0f..%4.0f mm: free enclosed %.0f cm3' % (1000 * x0, 1000 * x0 + 30, free[s].sum() * h ** 3 * 1e6))
