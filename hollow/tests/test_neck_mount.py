import mujoco
import numpy as np
import pytest
import trimesh
from scipy.spatial.transform import Rotation

import checks
import params
import parts
import stock
import strength

YAW_TURN_DEG = range(-108, 109, 6)
# The Duck's neck servo and its two horns leave the trunk: the mount takes their place.
NECK_SERVO = {"wj-wk00-0123middlecase_56", "wj-wk00-0124bottomcase_45", "wj-wk00-0122topcabinetcase_95", "drive_palonier", "passive_palonier"}


def trunk_meshes():
    """The trunk's meshes of hollow/robot.xml in the trunk frame, millimetres, by name."""
    model = mujoco.MjModel.from_xml_path(str(stock.ROOT / "hollow" / "robot.xml"))
    trunk = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "trunk_assembly")
    out = []
    for geom in range(model.ngeom):
        if model.geom_bodyid[geom] != trunk or model.geom_type[geom] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        mesh = model.geom_dataid[geom]
        vertices = model.mesh_vert[model.mesh_vertadr[mesh] : model.mesh_vertadr[mesh] + model.mesh_vertnum[mesh]]
        faces = model.mesh_face[model.mesh_faceadr[mesh] : model.mesh_faceadr[mesh] + model.mesh_facenum[mesh]]
        turn = Rotation.from_quat(np.roll(model.geom_quat[geom], -1)).as_matrix()
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_MESH, mesh)
        out.append((name, trimesh.Trimesh(1000 * (vertices @ turn.T + model.geom_pos[geom]), faces.copy(), process=False)))
    return out


@pytest.fixture(scope="module")
def trunk(robot):  # the robot fixture writes the stock meshes the model file names
    return trunk_meshes()


@pytest.fixture(scope="module")
def mount():
    return parts.neck_mount()


@pytest.fixture(scope="module")
def mesh(mount):
    return checks.tessellate(mount)


def probe_is_clear(mesh, start, end, radius=1.0):
    """Whether a rod of the given radius from start to end meets no surface of the mesh."""
    start, end = np.asarray(start, dtype=float), np.asarray(end, dtype=float)
    along = (end - start) / np.linalg.norm(end - start)
    side = np.cross(along, [0.0, 0.0, 1.0])
    side /= np.linalg.norm(side)
    up = np.cross(along, side)
    ring = [np.zeros(3)] + [radius * (np.cos(a) * side + np.sin(a) * up) for a in np.linspace(0, 2 * np.pi, 8, endpoint=False)]
    origins = np.array([start + offset for offset in ring])
    hits, _, _ = mesh.ray.intersects_location(origins, np.tile(along, (len(origins), 1)), multiple_hits=True)
    hits = np.asarray(hits).reshape(-1, 3)
    return not np.any((hits - start) @ along < np.linalg.norm(end - start))


def test_recorded_screws_are_real_holes(trunk):
    top = next(mesh for name, mesh in trunk if name == "trunk_top")
    review = trimesh.load(stock.ROOT / "hollow" / "review-meshes" / "neck-socket-mount.preview.stl")
    assert len(params.NECK_SCREWS_MM) == 4
    for x, y, z in params.NECK_SCREWS_MM:
        outward = np.sign(y)
        assert probe_is_clear(top, (x, 15.5 * outward, z), (x, 23.5 * outward, z)), (x, y, z)  # through the socket wall
        assert probe_is_clear(review, (x, 10.0 * outward, z), (x, 16.5 * outward, z)), (x, y, z)  # through the review tab
        assert not probe_is_clear(top, (x, 15.5 * outward, z + 5.0), (x, 23.5 * outward, z + 5.0))  # the wall is there


def test_one_printable_solid(mount, mesh):
    assert mount.isValid() and len(mount.Solids()) == 1 and mesh.is_watertight
    assert checks.min_wall_mm(mount) >= params.MIN_WALL_MM
    assert checks.fits_bed(mount)


@pytest.mark.parametrize("centre", params.NECK_SCREWS_MM)
def test_tabs_take_the_four_neck_screws(mount, centre):
    # M2 screws cut their own thread in a 1.8 mm hole through the tab
    assert checks.hole_is_open(mount, centre, params.NECK_SCREW_AXIS, radius=0.8, depth=4.6)
    assert not checks.hole_is_open(mount, centre, params.NECK_SCREW_AXIS, radius=1.1, depth=4.6)


def test_yaw_servo_is_held_where_the_model_has_it(mesh):
    assert checks.servo_penetration_mm(mesh, "shoulder_yaw_case") <= checks.SERVO_ALLOWANCE_MM
    assert checks.clearance_mm(mesh, stock.mesh("shoulder_yaw_case")) < 0.3


@pytest.mark.parametrize("x, y, z", parts.YAW_SERVO_SCREWS_MM)
def test_yaw_servo_is_screwed_from_below(mount, x, y, z):
    # an M2 screw through the shelf into the servo's tapped hole, and a 4 mm driver below it
    assert checks.hole_is_open(mount, (x, y, z - 2.5), (0, 0, 1), radius=1.0, depth=4.6)
    assert checks.hole_is_open(mount, (x, y, z - 35.5), (0, 0, 1), radius=2.0, depth=60.0)


def test_the_plastic_under_the_yaw_servos_screw_heads_is_what_the_strength_check_takes(mesh):
    """The servo's way in passes between each head and the servo, so less is left there than the shelf's own thickness."""
    turn = np.linspace(0, 2 * np.pi, 72, endpoint=False)
    for pair, z, way in ((parts.YAW_SERVO_SCREWS_MM, strength.LOWER_HEAD_Z_MM, 1.0), (parts.YAW_SERVO_TOP_SCREWS_MM, strength.UPPER_HEAD_Z_MM, -1.0)):
        for screw in pair:
            start = np.c_[screw[0] + 1.9 * np.cos(turn), screw[1] + 1.9 * np.sin(turn), np.full(72, z + 0.05 * way)]
            hits, rays, _ = mesh.ray.intersects_location(start, np.tile([0.0, 0.0, way], (72, 1)))
            left = [np.abs(hits[rays == k, 2] - z).min() for k in range(72)]
            assert np.mean(left) == pytest.approx(strength.under_head_mm(screw, z), abs=0.1), screw
            assert np.mean(left) > 2.6 and min(left) > 0.8, screw


def held_share(mesh, screw, way, face):
    """How much of a ring round a yaw servo screw has plastic within 0.15 mm of the servo's face there: under the edge of a 3.8 mm head."""
    turn = np.linspace(0, 2 * np.pi, 72, endpoint=False)
    ring = np.c_[screw[0] + 1.9 * np.cos(turn), screw[1] + 1.9 * np.sin(turn), np.full(72, face - 0.02 * way)]
    hits, rays, _ = mesh.ray.intersects_location(ring, np.tile([0.0, 0.0, way], (72, 1)), multiple_hits=False)
    return np.sum(np.abs(hits[:, 2] - face) <= 0.15) / 72


def test_the_yaw_servo_lies_on_plastic_at_its_four_screws(mesh):
    """Each screw pulls the servo's face onto the mount. Under the lower two only the outer half can carry: the idler's disc slides in over the inner one."""
    servo = stock.mesh("shoulder_yaw_case")
    for pair, way, share in ((parts.YAW_SERVO_SCREWS_MM, -1.0, 0.3), (parts.YAW_SERVO_TOP_SCREWS_MM, 1.0, 0.9)):
        for screw in pair:
            beside = [screw[0], screw[1] + 2.0 * np.sign(screw[1]), 158.0]  # from inside the case out through that face
            hits, _, _ = servo.ray.intersects_location([beside], [[0.0, 0.0, way]])
            face = screw[2]
            assert np.abs(hits[:, 2] - face).min() < 0.05, screw
            assert held_share(mesh, screw, way, face) >= share, screw
    loose = mesh.copy()  # the control: the same mount 0.3 mm further from the lower face, which is less than it stood until this test was written
    loose.apply_translation([0, 0, -0.3])
    assert all(held_share(loose, screw, -1.0, screw[2]) == 0 for screw in parts.YAW_SERVO_SCREWS_MM)


def test_screws_meet_the_servo_holes():
    servo = stock.mesh("shoulder_yaw_case")

    def first_surface(x, y, below=True):
        hits, _, _ = servo.ray.intersects_location([[x, y, 100.0 if below else 200.0]], [[0.0, 0.0, 1.0 if below else -1.0]], multiple_hits=False)
        return float(np.asarray(hits).reshape(-1, 3)[0, 2])

    for x, y, z in parts.YAW_SERVO_TOP_SCREWS_MM:
        assert first_surface(x, y, below=False) < z - 1.0, (x, y)  # a hole in the servo's horn face

    for x, y, z in parts.YAW_SERVO_SCREWS_MM:
        assert first_surface(x, y) > z + 1.0, (x, y)  # a hole in the servo's back face
        assert abs(first_surface(x + 3.0, y) - z) < 0.05  # and the face itself beside it


def bare_yaw_servo():
    """The yaw servo without its horn, a disc of 20 mm on the shaft: its mesh in the trunk frame."""
    servo = stock.mesh("shoulder_yaw_case")
    corners = servo.vertices[servo.faces]
    out = np.hypot(*np.moveaxis(corners[:, :, :2] - 1000 * np.asarray(params.FRAME["shoulder_yaw"][0][:2]), -1, 0))
    horn = np.any((corners[:, :, 2] > parts.YAW_SERVO_TOP_SCREWS_MM[0][2] + 0.2) & (out > 4.0) & (out < 11.0), axis=1)
    return trimesh.Trimesh(servo.vertices, servo.faces[~horn], process=False)


def way_in(mesh, servo, out):
    """The distance between the mount and the yaw servo drawn out straight back by `out` mm; 0 if they touch."""
    scene = trimesh.collision.CollisionManager()
    scene.add_object("mount", mesh)
    return scene.min_distance_single(servo, transform=trimesh.transformations.translation_matrix([-out, 0, 0]))


def test_yaw_servo_can_be_inserted(mesh):
    """Without its horn it slides in from behind, through the rear wall's window; with the horn on it does not pass the bridge."""
    servo = bare_yaw_servo()
    for out in range(1, 80):  # over the last millimetre the stock horseshoe closes on its nose, as in the stock arm
        assert way_in(mesh, servo, out) > 0.03, out
    behind = trimesh.intersections.slice_mesh_plane(mesh, [-1, 0, 0], [-20, 0, 0])
    assert way_in(behind, servo, 0) > 0.05  # in its place it clears the neck, whose shelf and bridge the screws pull it to
    assert way_in(mesh, stock.mesh("shoulder_yaw_case"), 28) == 0
    assert way_in(mesh, servo.copy().apply_translation([0, 0, -0.15]), 4) == 0  # the control: 0.15 mm lower it would not pass


@pytest.mark.parametrize("x, y, z", parts.YAW_SERVO_TOP_SCREWS_MM)
def test_yaw_servo_is_screwed_from_above(mount, x, y, z):
    # an M2 screw through the bridge into the tapped hole beside the horn, and a 4 mm driver above it
    assert checks.hole_is_open(mount, (x, y, z + 1.5), (0, 0, 1), radius=1.0, depth=2.6)
    assert checks.hole_is_open(mount, (x, y, z + 18.0), (0, 0, 1), radius=2.0, depth=29.0)
    assert not checks.hole_is_open(mount, (x, y, z + 1.5), (0, 0, 1), radius=1.6, depth=2.0)  # plastic under the head


def test_the_holder_keeps_its_rear(mount):
    """The donor's rear wall and ears are there, but for the window the servo comes in through."""
    holder = parts._base_holder()
    assert holder.BoundingBox().xmin < parts.HOLDER_REAR_MM + 0.1
    rear = holder.intersect(parts._box(-100, -52, -100, 100, 0, 300))
    for space in parts._servo_way():
        rear = rear.cut(space)
    assert rear.Volume() > 5000 and sum(solid.Volume() for solid in rear.cut(mount).Solids()) < 1.0


def test_connectors_are_open(mount):
    assert checks.connector_blocked_mm3(mount, "shoulder_yaw_case") < 1.0


def test_mount_clears_the_trunk(mesh, trunk):
    assert not [name for name, part in trunk if name in NECK_SERVO and part.bounds.mean(axis=0)[0] > -5.0]  # the neck servo is gone
    for name, part in trunk:
        least = 0.03 if name.startswith("trunk_bracket") else 0.05  # their screws draw the brackets against the mount
        assert checks.clearance_mm(mesh, part) >= least, name


@pytest.mark.parametrize("shift", [(0.1, 0, 0), (0, 0, -0.25)])
def test_saddle_and_hook_stand_close_to_the_block(mesh, trunk, shift):
    """The hook's ribs meet the block's rear face, and the saddle its top, after these small moves."""
    block = next(part for name, part in trunk if name == "trunk_top")
    saddle = mesh.slice_plane([-25, 0, 0], [-1, 0, 0])  # behind the socket: nothing else is there to touch
    assert checks.clearance_mm(saddle, block) >= 0.05
    assert checks.clearance_mm(saddle, block, move_b=trimesh.transformations.translation_matrix(np.negative(shift))) == 0


def test_yaw_turn_keeps_clearance(mesh):
    position, quaternion = params.FRAME["shoulder_yaw"]
    frame = np.eye(4)
    frame[:3, :3] = Rotation.from_quat(np.roll(quaternion, -1)).as_matrix()
    frame[:3, 3] = 1000 * np.asarray(position)
    about_axis = mesh.copy()
    about_axis.apply_transform(np.linalg.inv(frame))  # the mount in the yaw body's frame
    # the stage sits on the servo's horn and on its idler; skip those seats
    seat = lambda points: np.hypot(points[:, 0], points[:, 1]) < 13.0
    for angle in YAW_TURN_DEG:
        turn = np.eye(4)
        turn[:3, :3] = Rotation.from_euler("z", angle, degrees=True).as_matrix()
        for name in ("shoulder_pitch_link", "shoulder_collar", "shoulder_pitch_case"):
            assert checks.clearance_mm(about_axis, stock.mesh(name), skip=seat, move_b=turn) >= params.MOVING_CLEARANCE_MM, (angle, name)
