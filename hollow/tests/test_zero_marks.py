"""What hollow/BUILD.md's indexing checks and stage 2's zeros ask a hand to look for is there in the model."""

import math

import mujoco
import numpy as np
import pytest
import trimesh


@pytest.fixture(scope="module")
def model(root):
    m = mujoco.MjModel.from_xml_path(str(root / "hollow" / "robot.xml"))
    return m, mujoco.MjData(m)


def body_frame(m, d):
    """Rotation and place of the trunk: x forward, y left, z up."""
    i = m.body("trunk_assembly").id
    return d.xmat[i].reshape(3, 3), d.xpos[i]


def triangles(m, d, body):
    R0, p0 = body_frame(m, d)
    for g in range(m.ngeom):
        if m.geom_bodyid[g] == body and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
            k = m.geom_dataid[g]
            v = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]]
            f = m.mesh_face[m.mesh_faceadr[k]:m.mesh_faceadr[k] + m.mesh_facenum[k]]
            yield m.mesh(k).name, ((v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g] - p0) @ R0 * 1000)[f]


def test_the_open_jaw_hangs_straight_down(model, root):
    m, d = model
    jaw = m.joint("gripper")
    d.qpos[:] = m.qpos0
    d.qpos[jaw.qposadr[0]] = math.radians(90)
    mujoco.mj_kinematics(m, d)
    R0, p0 = body_frame(m, d)
    hinge = (d.xanchor[jaw.id] - p0) @ R0 * 1000
    points = np.vstack([t.reshape(-1, 3) for _, t in triangles(m, d, jaw.bodyid[0])])
    low = points[points[:, 2] < points[:, 2].min() + 3] - hinge
    tip = (low.min(axis=0) + low.max(axis=0)) / 2                    # the middle of its end, against the hinge
    assert tip[2] < -75 and abs(math.degrees(math.atan2(tip[0], -tip[2]))) < 10, tip      # seen from the side
    R = d.xmat[jaw.bodyid[0]].reshape(3, 3)
    axis = (R @ jaw.axis) @ R0
    assert abs(axis[1]) > 0.99 and abs(axis[2]) < 0.06                 # its hinge lies level across the robot
    assert "it must hang straight down" in (root / "hollow" / "BUILD.md").read_text(encoding="utf-8")


def test_the_gripper_s_flat_top_leans_as_the_guide_says(model, root):
    """The largest face of the gripper that looks up: a gauge on it reads this lean when the wrist roll is at zero."""
    m, d = model
    d.qpos[:] = m.qpos0
    mujoco.mj_kinematics(m, d)
    faces = {}
    for name, T in triangles(m, d, m.joint("gripper").bodyid[0] - 1):
        n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
        area = np.linalg.norm(n, axis=1) / 2
        n = n / np.maximum(2 * area, 1e-12)[:, None]
        for a, u, t in zip(area, n, T):
            if u[2] > 0.95 and "wrist_roll" in name.lower():
                key = (*u.round(3), round(float(u @ t[0])))
                sum_, size = faces.get(key, (0.0, 0.0))
                faces[key] = sum_ + a * u, size + a
    up = max(faces.values(), key=lambda f: f[1])[0]
    up = up / np.linalg.norm(up)
    lean = math.degrees(math.acos(up[2]))
    assert lean == pytest.approx(2.8, abs=0.1)
    assert up[1] > 0                                   # the face looks a little to the left: it is higher on the robot's right
    assert "leans 2.8°, higher on the robot's right" in (root / "hollow" / "BUILD.md").read_text(encoding="utf-8")


def own_mesh(m, body, part=lambda v: np.ones(len(v), bool)):
    """A body's meshes on its own axes, m, as one; part: which points to keep."""
    out = []
    for g in range(m.ngeom):
        if m.geom_bodyid[g] == body and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
            k = m.geom_dataid[g]
            R = np.zeros(9)
            mujoco.mju_quat2Mat(R, m.geom_quat[g])
            v = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]] @ R.reshape(3, 3).T + m.geom_pos[g]
            f = m.mesh_face[m.mesh_faceadr[k]:m.mesh_faceadr[k] + m.mesh_facenum[k]]
            out.append(trimesh.Trimesh(v, f[part(v)[f].all(axis=1)], process=False))
    return trimesh.util.concatenate(out) if out else None


def place(d, body):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = d.xmat[body].reshape(3, 3), d.xpos[body]
    return T


def test_the_jaw_s_zero_is_open_and_its_mark_is_where_the_tips_touch(model, root):
    """What stage 2 stores: a hand brings the tips together, and that is JAW_SHUT_DEG, not zero."""
    m, d = model
    from soduck import armprep, config, library
    jaw = m.joint("gripper")
    body = int(jaw.bodyid[0])
    finger = own_mesh(m, body, lambda v: v[:, 1] < -0.050)                      # the end of the finger, where the cube is held
    gripper = trimesh.collision.CollisionManager()
    gripper.add_object("gripper", own_mesh(m, body - 1))

    def gap(degrees):
        d.qpos[:] = m.qpos0
        d.qpos[jaw.qposadr[0]] = math.radians(degrees)
        mujoco.mj_kinematics(m, d)
        gripper.set_transform("gripper", place(d, body - 1))
        return 0.0 if gripper.in_collision_single(finger, place(d, body)) else 1000 * gripper.min_distance_single(finger, place(d, body))

    assert gap(0.0) == pytest.approx(15.8, abs=0.1)
    assert 0.0 < gap(config.JAW_SHUT_DEG + 0.4) < 1.0 and gap(config.JAW_SHUT_DEG - 0.2) == 0.0
    held = library.load()[0]["study"].library["hub_to_pickup"].back_jaw
    assert gap(math.degrees(held)) == pytest.approx(20.0, abs=0.1)              # the cube
    assert armprep.MARK_DEG == {config.JAW: config.JAW_SHUT_DEG} and armprep.ZERO[-1][3] == "closed, tip on tip"
    assert "16 mm apart at their tips" in (root / "hollow" / "BUILD.md").read_text(encoding="utf-8")


@pytest.mark.parametrize("stance", ["study", "walking"])
def test_a_jaw_shut_by_hand_touches_nothing_where_a_motion_starts(model, stance):
    """The motions were searched with the jaw at 0. A start also takes one that a hand has shut (modes._read_inside)."""
    m, d = model
    from soduck import config, library
    assert m.body("park_pad").id > 0                                            # what the fixed finger lies on
    stored, jaw = library.load()[0][stance], m.joint("gripper")
    body = int(jaw.bodyid[0])
    finger, rest = own_mesh(m, body), trimesh.collision.CollisionManager()
    others = [b for b in range(1, m.nbody) if b not in (body, body - 1) and own_mesh(m, b) is not None]
    for b in others:
        rest.add_object(str(b), own_mesh(m, b))
    joints = [int(m.joint(j).qposadr[0]) for j in config.JOINTS_16]
    starts = {"hub": stored.hub, "park": stored.park} | {k: v.postures[-1] for k, v in stored.library.items() if k.startswith("hub_to_")}
    assert len(starts) > 50
    for name, q in starts.items():
        for degrees in (config.JAW_SHUT_DEG + 0.4, config.JAW_SHUT_DEG / 2):
            d.qpos[:] = m.qpos0
            d.qpos[joints] = q
            d.qpos[jaw.qposadr[0]] = math.radians(degrees)
            mujoco.mj_kinematics(m, d)
            for b in others:
                rest.set_transform(str(b), place(d, b))
            hit, what = rest.in_collision_single(finger, place(d, body), return_names=True)
            assert not hit, (name, degrees, [m.body(int(b)).name for b in what])
