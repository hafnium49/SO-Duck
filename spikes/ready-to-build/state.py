
import sys
sys.path[:0] = ['hollow/cad', 'hollow', 'coverage', 'crosswise', 'study']
import numpy as np, postures, model, resolve, params
robot = model.robot_model(); pairs = model.tested_pairs(robot)
q, _ = postures.read_targets(); positions, rotations, _ = postures.target_frames()
ok, margin = resolve.passes(robot, pairs, q, np.arange(96), positions, rotations); inside = postures.within_limit(robot, q); cov = ok & inside
print('robot %.3f kg | reached %d, within the limit %d (front %d, broad %d) | failing %s | over the limit %s' % (robot.model.body_mass.sum(), ok.sum(), cov.sum(), cov[:64].sum(), cov[64:].sum(), np.flatnonzero(~ok).tolist(), np.flatnonzero(ok & ~inside).tolist()))
if cov.any():
    g = postures.tolerated_grams(robot, q[cov]); order = np.argsort(g)[:4]
    print('smallest margin of covered %.2f mm; least tolerant: %s' % (1000 * margin[cov].min(), [(int(np.flatnonzero(cov)[k]), round(float(g[k]), 1)) for k in order]))
for name, rows in postures.clip_rows().items():
    if name == 'targets': continue
    c = postures.clear(robot, pairs, rows[:, :17] if rows.shape[1] >= 17 else rows, pad_contact=[len(rows) - 1] if name in ('fold', 'park') else ())
    print('  clip %-9s %d of %d frames pass' % (name, int(c.sum()), len(rows)))
