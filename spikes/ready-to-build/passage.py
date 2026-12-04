"""Spike (throwaway): sections through the neck socket, to see where a cable can go from the yaw servo into the trunk."""
import sys
import numpy as np, mujoco, trimesh
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
h = mujoco.MjModel.from_xml_path('hollow/robot.xml'); d = mujoco.MjData(h); mujoco.mj_forward(h, d)
trunk = h.body('trunk_assembly').id; R0, p0 = d.xmat[trunk].reshape(3, 3), d.xpos[trunk]
groups = {}
for g in range(h.ngeom):
    if h.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH: continue
    b = h.geom_bodyid[g]; name = h.body(b).name
    if name not in ('trunk_assembly', 'trunk', 'upper_mount', 'shoulder_yaw_linkage'): continue
    mid = h.geom_dataid[g]; v = h.mesh_vert[h.mesh_vertadr[mid]:h.mesh_vertadr[mid] + h.mesh_vertnum[mid]]; f = h.mesh_face[h.mesh_faceadr[mid]:h.mesh_faceadr[mid] + h.mesh_facenum[mid]]
    w = d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T
    t = 1000 * (w - p0) @ R0
    groups.setdefault(name, []).append((h.mesh(mid).name, trimesh.Trimesh(t, f, process=False)))
for name, items in groups.items(): print(name, [(n, np.round(m.bounds[0]).tolist(), np.round(m.bounds[1]).tolist()) for n, m in items][:40])
colour = {'trunk_assembly': '0.35', 'trunk': '0.35', 'upper_mount': 'tab:cyan', 'shoulder_yaw_linkage': 'tab:orange'}
planes = [('y = 0 (side view, front to the right)', [0, 0, 0], [0, 1, 0], (0, 2)), ('y = 10', [0, 10, 0], [0, 1, 0], (0, 2)), ('z = 60 (top view through the socket)', [0, 0, 60], [0, 0, 1], (0, 1)), ('z = 50 (just under the socket floor)', [0, 0, 50], [0, 0, 1], (0, 1)), ('x = 2 (view from the front)', [2, 0, 0], [1, 0, 0], (1, 2)), ('z = 80 (above the roof)', [0, 0, 80], [0, 0, 1], (0, 1))]
fig, axes = plt.subplots(2, 3, figsize=(21, 14))
for ax, (title, origin, normal, (a, b)) in zip(axes.ravel(), planes):
    for name, items in groups.items():
        for mesh_name, m in items:
            s = m.section(plane_origin=origin, plane_normal=normal)
            if s is None: continue
            for e in s.entities:
                p = s.vertices[e.points]; ax.plot(p[:, a], p[:, b], color=colour[name], lw=1.4 if name == 'upper_mount' else 0.7)
    ax.set_title(title); ax.set_aspect('equal'); ax.set_xlim(-75, 75); ax.set_ylim((-60, 60) if b == 1 else (0, 150)); ax.grid(alpha=0.3)
fig.tight_layout(); fig.savefig(sys.argv[1], dpi=70)
