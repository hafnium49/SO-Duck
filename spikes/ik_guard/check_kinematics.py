"""Check the NumPy kinematics and balance against MuJoCo and the repository's own functions.

    python spikes/ik_guard/check_kinematics.py

1. Tool point and every arm body frame, on 1,000 random postures over the model's full
   joint ranges (legs random too: the arm's kinematics in the trunk frame must not depend
   on them), against MuJoCo 3.17 on the model copy.
2. The 6 x 6 Jacobian against MuJoCo's mj_jacSite, and against finite differences.
3. Support margin and shoulder load against hollow/postures.py (pose_test.GROUND.margin
   and shoulder_torque, which is loads.arm_torques) at the study's reference stance, and
   the centre of mass and shoulder torque against MuJoCo at other leg angles.
"""

import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402
import armguard  # noqa: E402

OUT = common.SPIKE / "kinematics.txt"


def angle_deg(A, B):
    return np.degrees(Rotation.from_matrix(A.transpose(0, 2, 1) @ B).magnitude())


def main(count=1000, seed=1):
    import mujoco

    lines = []
    say = lambda text: (print(text, flush=True), lines.append(text))
    arm = armguard.load(common.SPIKE / "guard_data.json")
    model = common.mj_model()
    data = mujoco.MjData(model)
    rng = np.random.default_rng(seed)
    adr = [model.joint(j).qposadr[0] for j in common.ARM_JOINTS]
    dof = [model.joint(j).dofadr[0] for j in common.ARM_JOINTS]
    jaw_adr = model.joint("gripper").qposadr[0]
    leg_names = [f"{s}_{j}" for s in ("left", "right") for j in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle")]
    leg_adr = [model.joint(n).qposadr[0] for n in leg_names]
    ranges = np.array([model.joint(j).range for j in common.ARM_JOINTS])
    jaw_range = model.joint("gripper").range
    leg_ranges = np.array([model.joint(n).range for n in leg_names])
    trunk = model.body("trunk_assembly").id
    site = model.site("gripperframe").id
    bodies = [model.body(n).id for n in common.ARM_BODIES]

    worst = dict(tool_mm=0.0, tool_deg=0.0, body_mm=0.0, body_deg=0.0, jac=0.0, jac_fd=0.0)
    jac_p = np.zeros((3, model.nv))
    jac_r = np.zeros((3, model.nv))
    for _ in range(count):
        q = rng.uniform(ranges[:, 0], ranges[:, 1])
        jaw = rng.uniform(*jaw_range)
        data.qpos[:] = 0
        data.qpos[3:7] = Rotation.random(random_state=rng.integers(1 << 30)).as_quat()[[3, 0, 1, 2]]  # a random trunk pose
        data.qpos[:3] = rng.normal(size=3)
        data.qpos[adr] = q
        data.qpos[jaw_adr] = jaw
        data.qpos[leg_adr] = rng.uniform(leg_ranges[:, 0], leg_ranges[:, 1])
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        R0, p0 = data.xmat[trunk].reshape(3, 3), data.xpos[trunk]
        Rs, ps = arm.fk(q, jaw)
        tool_R = R0.T @ data.site_xmat[site].reshape(3, 3)
        tool_p = R0.T @ (data.site_xpos[site] - p0)
        worst["tool_mm"] = max(worst["tool_mm"], 1000 * np.linalg.norm(ps[7] - tool_p))
        worst["tool_deg"] = max(worst["tool_deg"], angle_deg(Rs[7][None], tool_R[None])[0])
        body_R = R0.T @ data.xmat[bodies].reshape(-1, 3, 3)
        body_p = (data.xpos[bodies] - p0) @ R0
        worst["body_mm"] = max(worst["body_mm"], 1000 * np.linalg.norm(ps[:7] - body_p, axis=1).max())
        worst["body_deg"] = max(worst["body_deg"], angle_deg(Rs[:7], body_R).max())
        mujoco.mj_jacSite(model, data, jac_p, jac_r, site)
        J_mj = np.r_[R0.T @ jac_p[:, dof], R0.T @ jac_r[:, dof]]
        J = arm.jacobian(Rs, ps)
        worst["jac"] = max(worst["jac"], np.abs(J - J_mj).max())
        # Finite differences of the tool pose.
        h = 1e-6
        J_fd = np.empty((6, 6))
        for k in range(6):
            dq = np.zeros(6)
            dq[k] = h
            R1, p1 = arm.fk(q + dq, jaw)
            J_fd[:3, k] = (p1[7] - ps[7]) / h
            J_fd[3:, k] = armguard.matrix_to_rotvec(R1[7] @ Rs[7].T) / h
        worst["jac_fd"] = max(worst["jac_fd"], np.abs(J - J_fd).max())
    say(f"Kinematics, {count} random postures over the model's full joint ranges, random leg angles and trunk pose, against MuJoCo {mujoco.__version__}:")
    say(f"  tool point: largest position difference {worst['tool_mm']:.2e} mm, largest angle difference {worst['tool_deg']:.2e} deg")
    say(f"  every arm body frame (7 bodies, jaw included): {worst['body_mm']:.2e} mm, {worst['body_deg']:.2e} deg")
    say(f"  Jacobian (m/rad and rad/rad): largest entry difference {worst['jac']:.2e} against mj_jacSite, {worst['jac_fd']:.2e} against finite differences (step 1e-6 rad)")

    # Balance at the study's reference stance, against the repository's functions.
    import postures
    import pose_test

    robot = common.robot()
    low, high = np.radians(common.limits_deg())
    n = 300
    qa = rng.uniform(low, high, size=(n, 6))
    rows = np.c_[np.tile(pose_test.REF.ravel(), (n, 1)), qa]
    _, com = postures.place(robot, rows)
    margin_repo = pose_test.GROUND.margin(com)
    torque_repo = postures.shoulder_torque(robot, rows)
    loaded_repo = postures.shoulder_torque(robot, rows, 0.1)
    arm.set_stance(pose_test.REF.ravel())
    mine = np.array([arm.balance(*arm.fk(q, 0.0)) for q in qa])
    say(f"Balance at the study's reference stance, {n} random postures inside the guard's limits, jaw closed, against hollow/postures.py:")
    say(f"  support margin: largest difference {1000 * np.abs(mine[:, 0] - margin_repo).max():.2e} mm (margins from {1000 * margin_repo.min():.0f} to {1000 * margin_repo.max():.0f} mm)")
    say(f"  shoulder torque empty: {np.abs(mine[:, 1] - torque_repo).max():.2e} N m; with 100 g: {np.abs(mine[:, 2] - loaded_repo).max():.2e} N m")
    within = postures.within_limit(robot, rows)
    mine_within = (mine[:, 1] <= arm.limit_empty) & (mine[:, 2] <= arm.limit_loaded)
    say(f"  load-limit verdict agrees on {int((within == mine_within).sum())} of {n}; limit {arm.limit_empty:.4f} N m empty, {arm.limit_loaded:.4f} N m with 100 g")

    # Other leg angles: centre of mass and shoulder torque against MuJoCo, margin against legs.Stance.margin.
    import legs as leg_model

    worst_com = worst_torque = worst_margin = 0.0
    for _ in range(200):
        legs = pose_test.REF.ravel() + rng.uniform(-0.15, 0.15, 10)
        q = rng.uniform(low, high)
        jaw = rng.uniform(*np.radians([-8, 98]))
        arm.set_stance(legs)
        Rs, ps = arm.fk(q, jaw)
        margin, torque, loaded = arm.balance(Rs, ps)
        data.qpos[:] = 0
        data.qpos[3] = 1
        data.qpos[adr], data.qpos[jaw_adr], data.qpos[leg_adr] = q, jaw, legs
        # Place the trunk as the study does: the left sole on its anchor.
        world = pose_test.ANCHOR[0] @ np.linalg.inv(leg_model.leg_fk("left", legs[:5])[0])
        data.qpos[:3] = world[:3, 3]
        data.qpos[3:7] = np.roll(Rotation.from_matrix(world[:3, :3]).as_quat(), 1)
        mujoco.mj_forward(model, data)
        R0, p0 = data.xmat[trunk].reshape(3, 3), data.xpos[trunk]
        com_mj = R0.T @ (data.subtree_com[model.body("base").id] - p0)
        centres = np.einsum("nij,nj->ni", Rs[:7], arm.c) + ps[:7]
        com = (arm.static_moment + arm.m @ centres) / arm.total_m
        worst_com = max(worst_com, np.linalg.norm(com - com_mj))
        torque_mj = abs(data.qfrc_bias[dof[1]])
        mujoco.mj_jacSite(model, data, jac_p, None, site)
        loaded_mj = abs(data.qfrc_bias[dof[1]] + jac_p[:, dof[1]] @ np.array([0, 0, 0.1 * 9.81]))
        worst_torque = max(worst_torque, abs(torque - torque_mj), abs(loaded - loaded_mj))
        stance = leg_model.stance(q=legs.reshape(2, 5))
        worst_margin = max(worst_margin, abs(margin - stance.margin(com, up=arm.up)))
    say("Balance at 200 other stances (each leg angle within 0.15 rad of the reference), random arm and jaw:")
    say(f"  centre of mass against MuJoCo subtree_com: {1000 * worst_com:.2e} mm; shoulder torque against MuJoCo qfrc_bias: {worst_torque:.2e} N m")
    say(f"  support margin against legs.Stance.margin with the same up direction: {1000 * worst_margin:.2e} mm")
    OUT.write_text("\n".join(lines) + "\n")
    print("Wrote", OUT)


if __name__ == "__main__":
    main()
