"""Spike (throwaway) helpers: load the hollow model without writing outside spikes/mount_access/.

The model hollow/robot.xml names hollow/parts/stock/*.stl, which the repository derives and
does not commit. Here they are written to spikes/mount_access/build/stock/ instead, and a
copy of robot.xml with its mesh paths pointed there is written to build/robot.xml.
The collision library (collision/bvh.so) builds only on Linux, so screen.collision_api is
stubbed: models load for kinematics and masses only; no collision call is made through it.
Lengths in millimetres in the trunk frame (the frame of body trunk_assembly) unless named.
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SPIKE = Path(__file__).resolve().parent
BUILD = SPIKE / "build"
for folder in ("study", "crosswise", "coverage", "collision", "hollow", "hollow/cad"):
    p = str(ROOT / folder)
    if p not in sys.path:
        sys.path.insert(0, p)
sys.path.insert(0, str(SPIKE))

import numpy as np
import trimesh


class FakeLib:
    """Stand-in for collision/bvh.so: loads nothing, answers no collision query."""
    def load(self, ptr, n):
        return 0

    def collisions(self, *a):
        raise RuntimeError("collision library stubbed in this spike")


def stub_collision():
    import screen
    screen.collision_api = lambda: FakeLib()


def ensure_stock():
    """Write the stock SO-101 links and servos to build/stock and a robot.xml copy that uses them."""
    if not (BUILD / "stock" / "shoulder_yaw_case.stl").exists():
        import build_parts
        build_parts.write_stock(BUILD)
    xml = (ROOT / "hollow" / "robot.xml").read_text(encoding="utf-8")
    xml = xml.replace('file="../', 'file="@@UP@@').replace('file="parts/stock/', 'file="stock/').replace('file="parts/', 'file="../../../hollow/parts/').replace('@@UP@@', '../../../')
    (BUILD / "robot.xml").write_text(xml, encoding="utf-8")
    return BUILD / "robot.xml"


def mj_model(xml=None):
    import mujoco
    path = ensure_stock() if xml is None else xml
    return mujoco.MjModel.from_xml_path(str(path))


def robot_model():
    """hollow/model.HollowRobot on the build/robot.xml copy, with the collision library stubbed."""
    stub_collision()
    ensure_stock()
    import model
    model.HERE = BUILD  # HollowRobot reads HERE / "robot.xml"
    return model.robot_model()


def geom_meshes(m, d, bodies, frame_body="trunk_assembly"):
    """(body, geom index, mesh name, trimesh in mm in the frame of frame_body) for the mesh geoms of the bodies."""
    import mujoco
    fb = m.body(frame_body).id
    R0, p0 = d.xmat[fb].reshape(3, 3), d.xpos[fb]
    out = []
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        b = m.geom_bodyid[g]
        name = m.body(b).name
        if name not in bodies:
            continue
        mid = m.geom_dataid[g]
        v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
        f = m.mesh_face[m.mesh_faceadr[mid]:m.mesh_faceadr[mid] + m.mesh_facenum[mid]]
        w = d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T
        t = 1000 * (w - p0) @ R0
        out.append((name, g, m.mesh(mid).name, trimesh.Trimesh(t, f.copy(), process=False)))
    return out


SHELL = ("body_front", "body_back", "body_middle_bottom", "battery_pack_lid", "body_middle_top")
NECK_SERVO = {"wj-wk00-0123middlecase_56", "wj-wk00-0124bottomcase_45", "wj-wk00-0122topcabinetcase_95", "drive_palonier", "passive_palonier"}


ARM_JOINTS = ("shoulder_yaw", "shoulder_pitch", "forearm_pitch", "forearm_roll", "wrist_flex", "wrist_roll", "gripper")
ARM_BODIES = ("shoulder_yaw_linkage", "shoulder_pitch_linkage", "forearm_pitch_linkage", "forearm_roll_linkage", "wrist_flex_linkage", "gripper", "moving_jaw_so101_v1")
LEG_BODIES = ("hip_roll_assembly", "left_roll_to_pitch_assembly", "knee_and_ankle_assembly", "knee_and_ankle_assembly_2", "foot_assembly", "left_foot",
              "hip_roll_assembly_2", "right_roll_to_pitch_assembly", "knee_and_ankle_assembly_3", "knee_and_ankle_assembly_4", "foot_assembly_2", "right_foot")


def posed(arm_deg=(0, 0, 0, 0, 0, 0, 0), standing=True):
    """MjModel and MjData with the arm at the given angles (degrees, six joints and the jaw) and the legs in the study's reference stance."""
    import mujoco
    m = mj_model()
    d = mujoco.MjData(m)
    if standing:
        import pose_test, screen
        names = [f"{s}_{j}" for s in screen.legs.SIDES for j in screen.legs.NAMES]
        for n, q in zip(names, pose_test.REF.ravel()):
            d.qpos[m.joint(n).qposadr[0]] = q
    for n, q in zip(ARM_JOINTS, np.deg2rad(np.asarray(arm_deg, float))):
        d.qpos[m.joint(n).qposadr[0]] = q
    mujoco.mj_kinematics(m, d)
    return m, d


def meshes(arm_deg=(0, 0, 0, 0, 0, 0, 0), standing=True):
    """Every mesh of the model in the trunk frame (mm), as a dict 'body/mesh#geom' -> trimesh, and the groups."""
    m, d = posed(arm_deg, standing)
    bodies = ("trunk_assembly", "upper_mount", *ARM_BODIES, *LEG_BODIES)
    out = {}
    for body, g, mn, t in geom_meshes(m, d, bodies):
        out[f"{body}/{mn}#{g}"] = t
    return out


def group(keys, kind):
    """Names of meshes of one kind: 'shell_top', 'shell', 'frame', 'mount', 'servo', 'arm', 'legs'."""
    def mesh(k):
        return k.split('/')[1].split('#')[0]
    def body(k):
        return k.split('/')[0]
    if kind == 'shell_top':
        return [k for k in keys if mesh(k) == 'body_middle_top']
    if kind == 'shell_rest':
        return [k for k in keys if body(k) == 'trunk_assembly' and mesh(k) in SHELL and mesh(k) != 'body_middle_top']
    if kind == 'frame':
        return [k for k in keys if body(k) == 'trunk_assembly' and mesh(k) not in SHELL]
    if kind == 'mount':
        return [k for k in keys if mesh(k) == 'shoulder_mount']
    if kind == 'servo':
        return [k for k in keys if mesh(k) == 'shoulder_yaw_case']
    if kind == 'arm':
        return [k for k in keys if body(k) in ARM_BODIES]
    if kind == 'stage':
        return [k for k in keys if body(k) == 'shoulder_yaw_linkage']
    if kind == 'legs':
        return [k for k in keys if body(k) in LEG_BODIES]
    raise KeyError(kind)


_FCL = {}


def fcl_object(mesh):
    import fcl
    key = id(mesh)
    if key not in _FCL:
        shape = fcl.BVHModel()
        shape.beginModel(len(mesh.vertices), len(mesh.faces))
        shape.addSubModel(np.ascontiguousarray(mesh.vertices, float), np.ascontiguousarray(mesh.faces, np.int64))
        shape.endModel()
        _FCL[key] = (fcl.CollisionObject(shape, fcl.Transform()), mesh)
    return _FCL[key][0]


def clearance(a, b, move_a=None):
    """Smallest distance in mm between two meshes (0 if they intersect); move_a is a 4x4 applied to a."""
    import fcl
    oa, ob = fcl_object(a), fcl_object(b)
    T = np.eye(4) if move_a is None else move_a
    oa.setTransform(fcl.Transform(np.ascontiguousarray(T[:3, :3]), np.ascontiguousarray(T[:3, 3])))
    ob.setTransform(fcl.Transform())
    if fcl.collide(oa, ob, fcl.CollisionRequest(), fcl.CollisionResult()):
        oa.setTransform(fcl.Transform())
        return 0.0
    out = float(fcl.distance(oa, ob, fcl.DistanceRequest(), fcl.DistanceResult()))
    oa.setTransform(fcl.Transform())
    return out


def shift(dx=0.0, dy=0.0, dz=0.0):
    T = np.eye(4)
    T[:3, 3] = (dx, dy, dz)
    return T


def short(key):
    """'body/mesh#geom' -> a readable name."""
    body, rest = key.split('/')
    mesh = rest.split('#')[0]
    names = {'wj-wk00-0123middlecase_56': 'servo case (middle)', 'wj-wk00-0124bottomcase_45': 'servo case (bottom)', 'wj-wk00-0122topcabinetcase_95': 'servo case (top)',
             'drive_palonier': 'servo horn', 'passive_palonier': 'servo idler horn'}
    if body == 'trunk_assembly' and mesh in names:
        return 'hip yaw ' + names[mesh]
    return mesh if body in ('trunk_assembly', 'upper_mount') else f"{body}:{mesh}"
