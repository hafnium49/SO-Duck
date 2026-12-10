"""Spike (throwaway), question 4: the yaw servo's two plugs and the shoulder stage that turns across them.

    python spikes/mount_access/plugs.py     # prints the findings, writes plugs.csv and plugs.png

The plugs belong to the yaw servo, which sits fixed in the mount; only the shoulder stage
(Rotation_Pitch_SO101, Motor_holder_SO101_Base and the shoulder pitch servo) turns. Each plug's
space is the repository's own box, stock.SERVO_CONNECTORS: 5 x 9 x 12 mm under the servo's
idler-side cover, entered from below. Over the yaw range the stage is turned about the yaw axis
and its overlap with each box is computed (manifold booleans). The stock SO-101 places the
same servo and Rotation_Pitch the same way; that is checked from collision/inputs/so101.xml.
Lengths in mm in the trunk frame.
"""
import csv
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation
import common
import params
import stock

AXIS = 1000 * np.array(params.FRAME["shoulder_yaw"][0])


def plug_boxes():
    F = stock.placement('shoulder_yaw_case')
    out = []
    for lo, hi in stock.SERVO_CONNECTORS:
        b = trimesh.creation.box(extents=np.subtract(hi, lo))
        b.apply_translation((np.array(lo) + np.array(hi)) / 2)
        b.apply_transform(F)
        out.append(b)
    return out


def turn(angle):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler('z', angle, degrees=True).as_matrix()
    T[:3, 3] = AXIS - T[:3, :3] @ AXIS
    return T


def stock_relation():
    """The yaw servo to Rotation_Pitch transform, in the hollow model and in the stock SO-101 (so101.xml), mm."""
    import parts
    import xml.etree.ElementTree as ET
    root = ET.parse(stock.ROOT / 'collision' / 'inputs' / 'so101.xml').getroot()
    body = root.find(".//body[@name='shoulder']")
    T_shoulder = parts._frame(1000 * np.fromstring(body.get('pos'), sep=' '), np.fromstring(body.get('quat'), sep=' '))
    servo_base = parts.so101('base', 'sts3215_03a_v1')
    link_shoulder = parts.so101('shoulder', 'rotation_pitch_so101_v1')
    stock_rel = np.linalg.inv(servo_base) @ T_shoulder @ link_shoulder
    T_yaw = parts._frame(AXIS, params.FRAME['shoulder_yaw'][1])
    hollow_rel = np.linalg.inv(stock.placement('shoulder_yaw_case')) @ T_yaw @ stock.placement('shoulder_pitch_link')
    return stock_rel, hollow_rel


def main():
    M = common.meshes()
    link = M[[k for k in common.group(M, 'stage') if 'shoulder_pitch_link' in k][0]]
    others = [M[k] for k in common.group(M, 'stage') if 'shoulder_pitch_link' not in k]
    boxes = plug_boxes()
    for i, b in enumerate(boxes):
        lo, hi = b.bounds
        r = np.hypot(*(b.vertices[:, :2] - AXIS[:2]).T)
        print(f"plug {i} ({'right' if lo[1] < -1 else 'left'}): x {lo[0]:.1f} to {hi[0]:.1f}, y {lo[1]:.1f} to {hi[1]:.1f}, z {lo[2]:.1f} to {hi[2]:.1f}; "
              f"{r.min():.1f} to {r.max():.1f} mm from the yaw axis, behind it")
    servo = M[common.group(M, 'servo')[0]]
    print(f"yaw servo: underside z {servo.bounds[0][2]:.1f}; stage's lowest point z {link.bounds[0][2]:.2f}; plugs' lower ends z {boxes[0].bounds[0][2]:.2f}")
    rows = []
    for angle in range(-108, 109, 1):
        L = link.copy()
        L.apply_transform(turn(angle))
        row = {"yaw_deg": angle}
        for i, b in enumerate(boxes):
            cut = trimesh.boolean.intersection([b, L], engine='manifold')
            vol = float(cut.volume) if not cut.is_empty else 0.0
            depth = float(b.bounds[1][0] - cut.bounds[0][0]) if vol > 0 else 0.0  # into the box from its face nearest the axis
            row[f"plug{i}_overlap_mm3"] = round(vol, 1)
            row[f"plug{i}_depth_mm"] = round(depth, 2)
        row["other_stage_parts_min_clearance_mm"] = round(min(_clear(o, b, angle) for o in others for b in boxes), 2)
        rows.append(row)
    with open(common.SPIKE / 'plugs.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, list(rows[0]), lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
    depth = np.array([[r['plug0_depth_mm'], r['plug1_depth_mm']] for r in rows])
    angles = np.array([r['yaw_deg'] for r in rows])
    base = np.median(depth.max(1))
    print(f"Rotation_Pitch's idler round end reaches into the plug boxes at every angle: depth {depth.max(1).min():.2f} to {depth.max(1).max():.2f} mm, median {base:.2f}")
    deep = angles[depth.max(1) > base + 0.3]
    if len(deep):
        neg, pos = deep[deep < 0], deep[deep > 0]
        print(f"deeper than the round end alone (> {base + 0.3:.2f} mm) beyond yaw {neg.max() if len(neg) else None} and {pos.min() if len(pos) else None} deg")
    for a in (-108, -105, -104.5, -100, -90, 0, 90, 100, 104.5, 105, 108):
        r = rows[int(round(a)) + 108]
        print(f"   yaw {a:7.1f}: plug 0 {r['plug0_overlap_mm3']:6.1f} mm3, {r['plug0_depth_mm']:.2f} mm deep; plug 1 {r['plug1_overlap_mm3']:6.1f} mm3, {r['plug1_depth_mm']:.2f} mm deep")
    print(f"the stage's other parts keep at least {min(r['other_stage_parts_min_clearance_mm'] for r in rows):.1f} mm from the plug boxes")
    stock_rel, hollow_rel = stock_relation()
    dr = np.degrees(np.linalg.norm(Rotation.from_matrix(stock_rel[:3, :3].T @ hollow_rel[:3, :3]).as_rotvec()))
    print(f"servo-to-Rotation_Pitch placement, hollow model against stock so101.xml: {np.linalg.norm(stock_rel[:3, 3] - hollow_rel[:3, 3]):.2f} mm and {dr:.2f} deg apart")
    figure(M, boxes, link, rows)


def _clear(o, b, angle):
    O = o.copy()
    O.apply_transform(turn(angle))
    return common.clearance(b, O)


def figure(M, boxes, link, rows):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 3, figsize=(24, 8))
    ax = axes[0]
    for angle, c in ((0, 'tab:red'), (90, 'tab:pink'), (-108, 'tab:purple'), (108, 'tab:brown')):
        L = link.copy(); L.apply_transform(turn(angle))
        sec = L.section(plane_origin=[0, 0, 135.0], plane_normal=[0, 0, 1])
        lab = f'Rotation_Pitch at yaw {angle}'
        for e in sec.entities:
            p = sec.vertices[e.points]; ax.plot(p[:, 0], p[:, 1], color=c, lw=1, label=lab); lab = None
    for k, c in (('mount', 'tab:cyan'), ('servo', 'tab:orange')):
        for key in common.group(M, k):
            sec = M[key].section(plane_origin=[0, 0, 135.0 if k == 'mount' else 145.0], plane_normal=[0, 0, 1])
            if sec is None: continue
            for e in sec.entities:
                p = sec.vertices[e.points]; ax.plot(p[:, 0], p[:, 1], color=c, lw=1)
    for b in boxes:
        lo, hi = b.bounds
        ax.add_patch(plt.Rectangle(lo[:2], *(hi - lo)[:2], fill=True, alpha=.3, fc='b', ec='b'))
    ax.plot(*AXIS[:2], 'k+', ms=12)
    ax.set_title('z = 135, through the plugs (blue) and the stage\'s lower arm'); ax.set_aspect('equal'); ax.grid(alpha=.3); ax.legend(fontsize=8)
    ax.set_xlim(-60, 60); ax.set_ylim(-55, 55); ax.set_xlabel('x (mm)'); ax.set_ylabel('y (mm)')
    ax = axes[1]
    for k, c in (('mount', 'tab:cyan'), ('servo', 'tab:orange'), ('stage', 'tab:red')):
        for key in common.group(M, k):
            sec = M[key].section(plane_origin=[-13.0, 0, 0], plane_normal=[1, 0, 0])
            if sec is None: continue
            for e in sec.entities:
                p = sec.vertices[e.points]; ax.plot(p[:, 1], p[:, 2], color=c, lw=1)
    for b in boxes:
        lo, hi = b.bounds
        ax.add_patch(plt.Rectangle((lo[1], lo[2]), hi[1] - lo[1], hi[2] - lo[2], fill=True, alpha=.3, fc='b', ec='b'))
    ax.axhline(link.bounds[0][2], color='tab:red', ls=':', label='lowest point of the turning stage')
    ax.set_title('Section x = -13, through both plugs, seen from the front'); ax.set_aspect('equal'); ax.grid(alpha=.3); ax.legend(fontsize=8)
    ax.set_xlim(-40, 40); ax.set_ylim(105, 185); ax.set_xlabel('y (mm)'); ax.set_ylabel('z (mm)')
    ax = axes[2]
    a = [r['yaw_deg'] for r in rows]
    ax.plot(a, [r['plug0_depth_mm'] for r in rows], label='right plug (y < 0)')
    ax.plot(a, [r['plug1_depth_mm'] for r in rows], label='left plug (y > 0)')
    for v in (-105, 104.5):
        ax.axvline(v, color='0.5', ls=':')
    ax.set_xlabel('shoulder yaw (deg)'); ax.set_ylabel('how far Rotation_Pitch reaches into the plug box (mm)')
    ax.set_title('Overlap of the turning stage with the plug spaces'); ax.grid(alpha=.3); ax.legend()
    fig.tight_layout(); fig.savefig(common.SPIKE / 'plugs.png', dpi=60)


if __name__ == '__main__':
    main()
