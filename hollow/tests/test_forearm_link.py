import numpy as np
import pytest
from scipy.spatial.transform import Rotation

import checks
import params
import parts
import stock

ELBOW_SWING_DEG = range(-95, 96, 5)

SEAT_TOUCH_MM = 0.01  # the band is opened by the stock holder's 0.40 mm overlap, so the servo may not cut into it


@pytest.fixture(scope="module")
def link():
    return parts.forearm_link()


@pytest.fixture(scope="module")
def mesh(link):
    return checks.tessellate(link)


def parent_at(angle_deg):
    """Where the upper arm's parts are, in the forearm frame, with the elbow at an angle."""
    position, quaternion = params.FRAME["forearm_pitch"]
    frame = np.eye(4)
    frame[:3, :3] = Rotation.from_quat(np.roll(quaternion, -1)).as_matrix()
    frame[:3, 3] = 1000 * np.asarray(position)
    turn = np.eye(4)
    turn[:3, :3] = Rotation.from_euler("z", -angle_deg, degrees=True).as_matrix()
    return turn @ np.linalg.inv(frame)


def test_one_printable_solid(link, mesh):
    assert link.isValid() and len(link.Solids()) == 1 and mesh.is_watertight
    assert checks.min_wall_mm(link) >= params.MIN_WALL_MM
    assert checks.fits_bed(link)


def test_roll_servo_sits_at_the_chosen_length(mesh):
    frame = parts.roll_servo_frame()
    shortened = stock.placement("forearm_roll_case")[:3, 3] - [1000 * params.FOREARM_SHORTEN, 0, 0]
    assert np.allclose(frame[:3, 3], shortened)
    assert checks.servo_penetration_mm(mesh, "forearm_roll_case", placement=frame) <= SEAT_TOUCH_MM
    seated = stock.servo_mesh().copy()
    seated.apply_transform(frame)
    assert checks.clearance_mm(mesh, seated) < 0.3  # the pocket holds the servo, it does not float near it


def test_roll_servo_can_be_inserted(mesh):
    for out in range(4, 44, 4):  # pulled out along the servo's long axis, away from the pocket
        depth = checks.servo_penetration_mm(mesh, "forearm_roll_case", shift=(out, 0, 0), placement=parts.roll_servo_frame())
        assert depth <= SEAT_TOUCH_MM, (out, depth)


def test_roll_servo_is_screwed_to_its_seat(link):
    assert len(parts.seat_screws(parts.roll_servo_frame())) == 4
    for centre, axis in parts.seat_screws(parts.roll_servo_frame()):
        assert checks.hole_is_open(link, centre, axis, radius=0.9, depth=5.0), centre  # the stock 2 mm passage
        assert not checks.hole_is_open(link, centre, axis, radius=1.4, depth=5.0), centre  # with a wall under the screw's head


def test_every_seat_screw_has_its_pad(link):
    """The way of the servo's raised cover ran on past one screw, and left a third of the ring under its head as a 0.05 mm leaf."""
    for centre, axis in parts.seat_screws(parts.roll_servo_frame()):
        assert checks.least_pad_mm(link, centre, axis) > 1.5, centre


def test_seat_holds_the_roll_servo_on_all_sides(mesh):
    # pushed 2 mm toward the tail, either flank or either face, the servo meets the seat
    for push in ((-2, 0, 0), (0, 2, 0), (0, -2, 0), (0, 0, 2), (0, 0, -2)):
        assert checks.servo_penetration_mm(mesh, "forearm_roll_case", shift=push, placement=parts.roll_servo_frame()) > 1.5, push


def test_connectors_are_open(link):
    assert checks.connector_blocked_mm3(link, "forearm_roll_case", placement=parts.roll_servo_frame()) < 1.0


@pytest.mark.parametrize("z, length", parts.ELBOW_BORES_MM)
@pytest.mark.parametrize("x, y", parts.HORN_HOLES_MM)
def test_a_screwdriver_reaches_the_elbow_horn_screws(link, x, y, z, length):
    assert checks.hole_is_open(link, (x, y, z), (0, 0, 1), radius=1.45, depth=length)  # M3 screws


def test_round_ends_sit_on_the_elbow_servo(mesh):
    placement = parent_at(0.0) @ stock.placement("forearm_pitch_case")
    assert checks.servo_penetration_mm(mesh, "forearm_pitch_case", placement=placement) <= 0.1
    assert checks.clearance_mm(mesh, stock.mesh("forearm_pitch_case"), move_b=parent_at(0.0)) < 0.05  # they touch


def test_elbow_swing_keeps_clearance(mesh):
    upper_arm, elbow_servo = stock.mesh("forearm_pitch_link"), stock.mesh("forearm_pitch_case")
    # the cheeks sit on the elbow servo's horn and idler; skip that seat
    seat = lambda points: np.hypot(points[:, 0], points[:, 1]) < parts.CHEEK_RADIUS_MM + 1.0
    for angle in ELBOW_SWING_DEG:
        move = parent_at(angle)
        assert checks.clearance_mm(mesh, upper_arm, move_b=move) >= params.MOVING_CLEARANCE_MM, angle
        assert checks.clearance_mm(mesh, elbow_servo, skip=seat, move_b=move) >= params.MOVING_CLEARANCE_MM, angle


def test_roll_servo_clears_the_upper_arm(mesh):
    seated = stock.servo_mesh().copy()
    seated.apply_transform(parts.roll_servo_frame())
    upper_arm = stock.mesh("forearm_pitch_link")
    for angle in ELBOW_SWING_DEG:
        assert checks.clearance_mm(seated, upper_arm, move_b=parent_at(angle)) >= params.MOVING_CLEARANCE_MM, angle


def thickness_mm(link, start, end):
    """How much of the line between two points runs through the part."""
    points = np.linspace(start, end, 1 + int(round(np.linalg.norm(np.subtract(end, start)) / 0.25)))
    return 0.25 * sum(link.isInside(tuple(point)) for point in points)


def test_the_fork_is_as_deep_as_the_stock_under_arm(link):
    """30 mm from the elbow, both arms are the donor's 16 mm deep."""
    stock_arm = parts._turned_under_arm()
    for z0, z1 in ((-60.0, 18.0), (18.0, 90.0)):
        depth = thickness_mm(link, (30.0, -4.0, z0), (30.0, -4.0, z1))
        donor = thickness_mm(stock_arm, (30.0, 0.0, z0), (30.0, 0.0, z1))
        assert 16.0 <= donor <= 16.5 and depth >= donor - 0.5, (depth, donor)
        for x in (15.0, 20.0, 25.0):
            assert thickness_mm(link, (x, -4.0, z0), (x, -4.0, z1)) >= 10.5, x


def test_a_web_joins_the_two_arms(link):
    """Right behind the upper arm's swing, from one arm to the other, with the hole of the stock arm behind it."""
    x0, x1 = parts.FORK_SQUARE_MM[0], parts.FORK_HOLE_X_MM
    for z in np.linspace(-20.0 + 8.0, 46.0, 12):
        assert link.isInside(((x0 + x1) / 2, -10.0, float(z))), z
    assert not link.isInside((x0 - 1.0, -10.0, 18.0))  # the elbow side stays open for the upper arm
    assert not link.isInside((x1 + 3.0, -30.0, 18.0))  # and the space behind the web for the servo and its plugs


def test_the_cable_clip_stands_on_the_idler_arm(link):
    """Two hooks with a slit between them, as on the donor."""
    x, face = parts.CLIP_AT_MM, parts._fork_line(parts.FORK_HIGH_MM, parts.CLIP_AT_MM)
    lean = np.arctan2(*np.subtract(parts.FORK_HIGH_MM[1], parts.FORK_HIGH_MM[0])[::-1])
    at = lambda y, out: (x - out * np.sin(lean), y, face + out * np.cos(lean))
    assert link.isInside(at(-3.5, 3.5)) and link.isInside(at(3.5, 3.5))
    assert not link.isInside(at(0.0, 3.5))


def faces_z(mesh, x, y):
    """Where a line along z through (x, y) crosses a mesh, from below."""
    corners = mesh.triangles[:, :, :2] - (x, y)
    after = np.roll(corners, -1, axis=1)
    areas = np.roll(corners[:, :, 0] * after[:, :, 1] - corners[:, :, 1] * after[:, :, 0], -1, axis=1)  # each corner's weight
    hit = ((areas > 0).all(axis=1) | (areas < 0).all(axis=1))
    return np.sort((areas[hit] * mesh.triangles[hit][:, :, 2]).sum(axis=1) / areas[hit].sum(axis=1))


def seat_joint(mesh):
    """How far each arm's joint with its seat plate is solid, mm of 32 along the seat, and the least depth of each arm in front of it."""
    joined, depth = [], []
    for low, high, corner in ((-5.0, 0.5, parts.FORK_HOLE_Z_MM[0]), (31.5, 38.0, parts.FORK_HOLE_Z_MM[1])):
        solid = []
        for x in np.arange(62.03, 94):
            z = faces_z(mesh, x, -46.03)
            solid.append(len(z) % 2 == 0 and np.searchsorted(z, low) % 2 == 1 and not ((z > low) & (z < high)).any())
        joined.append(sum(solid))
        for x in np.arange(60.03, 92, 4):
            z = faces_z(mesh, x, -42.23)
            depth.append(z[1] - z[0] if corner < 0 else z[-1] - z[-2])
    return joined, depth


def test_both_arms_hold_the_seat_along_its_whole_length(mesh):
    # The seat's plate on the idler side lies 1.3 mm lower than the rim of the wall before it. An arm that
    # stopped at the rim held the seat by a strip 4 mm long, and only cubes finer than 0.9 mm showed it.
    # In front of the seat the arms were 2 mm deep where they turn in; now they are 4 mm.
    joined, depth = seat_joint(mesh)
    assert min(joined) >= 30 and min(depth) >= 3.5, (joined, depth)


def test_an_arm_that_stops_at_the_rim_is_seen(monkeypatch):
    monkeypatch.setattr(parts, "SEAT_LAP_Z_MM", (-1.75, 34.65))
    joined, _ = seat_joint(checks.tessellate(parts.forearm_link()))
    assert joined[1] <= 5 < 30 <= joined[0], joined
