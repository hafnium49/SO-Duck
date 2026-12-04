"""Spike (throwaway): does the official walking policy carry the SO-Duck arm?

The official Duck model keeps its legs and its 14-joint contract. The head chain is made
almost massless and the trunk takes the mass, centre and inertia of the SO-Duck trunk plus
its arm held rigid in one posture. Nothing is trained and nothing is written outside scratch.
"""
import sys, csv, json
from pathlib import Path
import numpy as np, mujoco
DUCK, REPO = Path(sys.argv[1]), Path(sys.argv[2])
sys.path.insert(0, str(DUCK))
from benchmark import stop_benchmark as sb

ARM = ('shoulder_yaw', 'shoulder_pitch', 'forearm_pitch', 'forearm_roll', 'wrist_flex', 'wrist_roll')
LEGS = ('hip_roll_assembly', 'hip_roll_assembly_2')


def upper_body(angles):
    """Mass, centre and inertia tensor, in the trunk frame, of the SO-Duck trunk with its arm held at angles."""
    h = mujoco.MjModel.from_xml_path(str(REPO / 'hollow/robot.xml')); d = mujoco.MjData(h)
    for name, value in zip(ARM, angles):
        d.qpos[h.jnt_qposadr[h.joint(name).id]] = value
    mujoco.mj_forward(h, d)
    trunk = h.body('trunk_assembly').id
    def under(b, roots):
        while b > 0:
            if h.body(b).name in roots: return True
            b = h.body_parentid[b]
        return False
    ids = [b for b in range(h.nbody) if under(b, ('trunk_assembly',)) and not under(b, LEGS)]
    R0, p0 = d.xmat[trunk].reshape(3, 3), d.xpos[trunk]
    m = h.body_mass[ids]; c = (d.xipos[ids] - p0) @ R0
    M = m.sum(); C = (m[:, None] * c).sum(0) / M
    I = np.zeros((3, 3))
    for b, mb, cb in zip(ids, m, c):
        R = R0.T @ d.ximat[b].reshape(3, 3); r = cb - C
        I += R @ np.diag(h.body_inertia[b]) @ R.T + mb * (r @ r * np.eye(3) - np.outer(r, r))
    arm = [b for b in ids if b != trunk]
    return M, C, I, m[[ids.index(b) for b in arm]].sum()


def install(sim, M, C, I):
    m = sim.model
    for name in ('neck_pitch_assembly', 'head_pitch_to_yaw', 'neck_yaw_assembly', 'head_assembly'):
        b = m.body(name).id; m.body_mass[b] *= 1e-3; m.body_inertia[b] *= 1e-3
    t = m.body('trunk_assembly').id
    w, V = np.linalg.eigh(I)
    if np.linalg.det(V) < 0: V[:, 0] *= -1
    q = np.zeros(4); mujoco.mju_mat2Quat(q, V.ravel())
    m.body_mass[t], m.body_ipos[t], m.body_inertia[t], m.body_iquat[t] = M, C, w, q
    mujoco.mj_setConst(m, sim.data)
    mujoco.mj_resetDataKeyframe(m, sim.data, m.key('home').id); mujoco.mj_forward(m, sim.data)


def walk(case, policy, seconds=20.0):
    sim = sb.build(case); ctl = sb.Controller(policy); tilt = 0.0; x0 = None
    for i in range(round(seconds / sb.DT)):
        sensors, met = sim.read()
        if x0 is None: x0, y0 = met['xyz_m'][:2]
        tilt = max(tilt, met['tilt_deg'])
        if met['fell']: return 'FELL at %.1f s after %.2f m' % (i * sb.DT, met['xyz_m'][0] - x0)
        sim.write(ctl.step(sensors, np.array([sb.SPEED, 0, 0, 0, 0, 0, 0.0]))); sim.advance()
    _, met = sim.read()
    return 'walked %.2f m, drift %.2f m, largest tilt %.0f deg' % (met['xyz_m'][0] - x0, abs(met['xyz_m'][1] - y0), tilt)


def posture(file):
    rows = list(csv.DictReader(open(REPO / 'hollow' / file)))
    return [float(rows[-1][j + '_rad']) for j in ARM]


def main():
    policy = sb.Policy(sb.DEFAULT_CACHE / 'BEST_WALK_ONNX_2.onnx')
    stock = sb.build({'name': 'stock'}).model
    ids = [stock.body(n).id for n in ('trunk_assembly', 'neck_pitch_assembly', 'head_pitch_to_yaw', 'neck_yaw_assembly', 'head_assembly')]
    d = mujoco.MjData(stock); mujoco.mj_resetDataKeyframe(stock, d, stock.key('home').id); mujoco.mj_forward(stock, d)
    R0, p0 = d.xmat[ids[0]].reshape(3, 3), d.xpos[ids[0]]
    ms = stock.body_mass[ids]; cs = ((d.xipos[ids] - p0) @ R0)
    print('stock Duck: trunk with head %.3f kg, centre in the trunk frame (mm) %s; head chain alone %.3f kg' % (ms.sum(), np.round(1000 * (ms[:, None] * cs).sum(0) / ms.sum(), 1), ms[1:].sum()))
    cases = {'stock': None, 'arm parked': posture('park.csv'), 'arm at zero pose (upright)': [0] * 6, 'arm at fold waypoint': posture('fold_waypoint.csv'), 'arm at overhead reach': posture('overhead.csv')}
    extra = json.loads(sys.argv[3]) if len(sys.argv) > 3 else {}
    cases.update(extra)
    for name, angles in cases.items():
        case = {'name': name}
        if angles is not None:
            M, C, I, arm = upper_body(angles)
            install(sb.build(case), M, C, I)
            print('%s: trunk with arm %.3f kg (arm and mount %.3f kg), centre (mm) %s' % (name, M, arm, np.round(1000 * C, 1)))
        cells = []
        for imu in ('ok', 'zero'):
            for walk_s in sb.WALK_TIMES_S:
                r = sb.stop_run(case, imu, walk_s, policy)
                cells.append(('FELL %s %s' % (r['phase'], r['dir'][:4])) if r['fell'] else 'ok %.0f' % r['max_tilt_after_deg'])
            cells.append('|')
        print('   stop runs, IMU ok then IMU zero (walk %s s): %s' % (list(sb.WALK_TIMES_S), '  '.join(cells)))
        print('   20 s walk:', walk(case, policy), flush=True)


main()
