"""Spike (throwaway): arm postures whose weight sits where the Duck's head sat, clear of every checked pair."""
import sys, json
sys.path[:0] = ['hollow', 'hollow/cad', 'coverage']
import numpy as np, mujoco
import postures as P
from model import robot_model, tested_pairs
STOCK = np.array([-19.9, -1.2, 108.5])  # trunk with head, centre in the trunk frame, mm (from walk_arm.py)
robot = robot_model(); pairs = tested_pairs(robot)
arm = P.arm_starts(robot, 911, 16384)
rows = P.at_reference(arm)
ok = P.clear(robot, pairs, rows)
print('postures sampled', len(arm), 'clear of all pairs, balanced and inside the joint ranges', int(ok.sum()))
arm = arm[ok]
h = mujoco.MjModel.from_xml_path('hollow/robot.xml'); d = mujoco.MjData(h)
ARM = ('shoulder_yaw', 'shoulder_pitch', 'forearm_pitch', 'forearm_roll', 'wrist_flex', 'wrist_roll')
adr = [h.jnt_qposadr[h.joint(n).id] for n in ARM]; trunk = h.body('trunk_assembly').id
def under(b, roots):
    while b > 0:
        if h.body(b).name in roots: return True
        b = h.body_parentid[b]
    return False
ids = [b for b in range(h.nbody) if under(b, ('trunk_assembly',)) and not under(b, ('hip_roll_assembly', 'hip_roll_assembly_2'))]
C = np.empty((len(arm), 3)); top = np.empty(len(arm))
for i, a in enumerate(arm):
    d.qpos[adr] = a; mujoco.mj_kinematics(h, d); mujoco.mj_comPos(h, d)
    R0, p0 = d.xmat[trunk].reshape(3, 3), d.xpos[trunk]
    m = h.body_mass[ids]; C[i] = 1000 * ((m[:, None] * ((d.xipos[ids] - p0) @ R0)).sum(0) / m.sum()); top[i] = 1000 * ((d.xipos[ids] - p0) @ R0)[:, 2].max()
off = np.linalg.norm(C[:, :2] - STOCK[:2], axis=1)
print('centre of trunk with arm over the clear postures (mm): x %.0f..%.0f, y %.0f..%.0f, z %.0f..%.0f' % (C[:, 0].min(), C[:, 0].max(), C[:, 1].min(), C[:, 1].max(), C[:, 2].min(), C[:, 2].max()))
near = np.flatnonzero(off < 3.0)
print('within 3 mm of the stock centre in plan:', len(near), '; their height of centre %.0f..%.0f mm (stock 108.5)' % (C[near, 2].min(), C[near, 2].max()) if len(near) else '')
pick = {}
order = near[np.argsort(C[near, 2])]
for k, i in enumerate(order[:3]): pick['carry low %d' % (k + 1)] = i
i = np.argmin(off); pick['carry closest in plan'] = i
back = np.flatnonzero((np.abs(C[:, 1] - STOCK[1]) < 3) & (np.abs(C[:, 0] - (STOCK[0] + 8)) < 3)); 
if len(back): pick['carry 8 mm forward of stock'] = back[np.argmin(C[back, 2])]
out = {}
for name, i in pick.items():
    print('%-28s centre (mm) %s, highest body centre %.0f mm, arm (deg) %s' % (name, np.round(C[i], 1), top[i], np.round(np.degrees(arm[i]), 1)))
    out[name] = arm[i].tolist()
json.dump(out, open(sys.argv[1], 'w'))
