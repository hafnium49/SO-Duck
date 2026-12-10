"""Spike (throwaway): sections through the neck socket and the roof, with the cable route of route.py drawn.

    python spikes/mount_access/sections.py      # writes sections.png
"""
import numpy as np
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
import common
import plugs
import route

M = common.meshes()
path, _ = route.fillet(route.corners(route.PLUG_Y[0]))
left, _ = route.fillet(route.corners(route.PLUG_Y[1]))
COLOURS = (('shell_top', 'tab:green', 'body_middle_top'), ('shell_rest', 'lime', 'rest of the shell'), ('frame', 'k', 'trunk_top, trunk_bottom, hip yaw servos'),
           ('mount', 'tab:cyan', 'neck_socket_mount'), ('servo', 'tab:orange', 'yaw servo'), ('stage', 'tab:red', 'shoulder stage, yaw 0'), ('legs', 'tab:pink', 'legs, standing'))
PLANES = [
    ('Side view, section y = -4.4 (through the route and the right plug)', [0, -4.4, 0], [0, 1, 0], (0, 2), (-90, 50), (20, 190)),
    ('Front view, section x = 20.5 (the route\'s vertical run)', [20.5, 0, 0], [1, 0, 0], (1, 2), (-60, 60), (20, 190)),
    ('Front view, section x = -13 (through both plugs)', [-13, 0, 0], [1, 0, 0], (1, 2), (-60, 60), (20, 190)),
    ('Plan, section z = 106.4 (in the roof)', [0, 0, 106.4], [0, 0, 1], (0, 1), (-90, 50), (-60, 60)),
    ('Plan, section z = 64 (through the socket)', [0, 0, 64], [0, 0, 1], (0, 1), (-90, 50), (-60, 60)),
    ('Plan, section z = 125 (under the plugs)', [0, 0, 125], [0, 0, 1], (0, 1), (-90, 50), (-60, 60)),
]
fig, axes = plt.subplots(2, 3, figsize=(27, 17))
for ax, (title, o, n, (a, b), xl, yl) in zip(axes.ravel(), PLANES):
    for kind, c, label in COLOURS:
        for k in common.group(M, kind):
            sec = M[k].section(plane_origin=o, plane_normal=n)
            if sec is None:
                continue
            for e in sec.entities:
                p = sec.vertices[e.points]
                ax.plot(p[:, a], p[:, b], color=c, lw=1.0, label=label)
                label = None
    for box in plugs.plug_boxes():
        lo, hi = box.bounds
        if not (lo @ np.array(n) - 1e-6 <= np.dot(o, n) <= hi @ np.array(n) + 1e-6):
            continue  # the plane does not cut this plug
        ax.add_patch(plt.Rectangle((lo[a], lo[b]), hi[a] - lo[a], hi[b] - lo[b], fc='b', alpha=0.25, ec='b'))
    axis = 2 if b == 2 else None
    for pth, ls in ((path, '-'), (left, ':')):
        if n == [0, 1, 0] and ls == ':':
            continue
        if n[2] == 1:  # plan: draw the whole route projected, thicker where it crosses the plane
            ax.plot(pth[:, a], pth[:, b], color='m', lw=1.5, ls=ls)
            near = np.abs(pth[:, 2] - o[2]) < route.CABLE_R
            ax.scatter(pth[near, a], pth[near, b], s=60, c='m')
        else:
            ax.plot(pth[:, a], pth[:, b], color='m', lw=2 * route.CABLE_R * 2.2, alpha=0.35, solid_capstyle='round', ls=ls)
            ax.plot(pth[:, a], pth[:, b], color='m', lw=1, ls=ls)
    ax.set_title(title); ax.set_aspect('equal'); ax.set_xlim(*xl); ax.set_ylim(*yl); ax.grid(alpha=.3)
    ax.set_xlabel('xyz'[a] + ' (mm)'); ax.set_ylabel('xyz'[b] + ' (mm)')
axes[0, 0].legend(loc='lower left', fontsize=8)
axes[0, 0].annotate('roof opening, front edge x = 26', (26, 106.4), (30, 150), arrowprops=dict(arrowstyle='->'))
axes[0, 0].annotate('cable: down from the plug, forward under the stage,\nround the upright\'s front edge (R 5), down into the body', (5, 112), (-88, 175), arrowprops=dict(arrowstyle='->'))
fig.suptitle('Cable route (magenta, drawn 3.6 mm wide) from the yaw servo\'s right plug (blue boxes: the plugs\' spaces) into the trunk. Dotted: the same route from the left plug.', fontsize=13)
fig.tight_layout(); fig.savefig(common.SPIKE / 'sections.png', dpi=55)
