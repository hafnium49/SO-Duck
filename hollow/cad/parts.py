"""The three custom parts of the hollow arm, built from SO-101 solids. Millimetres.

Each part is given in the frame of the model body that carries it. Where a part holds a
servo it reuses the SO-101 feature that holds the same servo in the stock arm, placed
by the same servo-to-holder relation, so the fit is the stock one.
"""

import xml.etree.ElementTree as ET
from functools import lru_cache

import cadquery as cq
import numpy as np
from scipy.spatial.transform import Rotation

import params
import stock

# The STS3215 horn's four tapped M3 holes about its axis. The round ends of the SO-101
# under arm have a 3.0 mm hole at each, centred on the joint axis, with a 5.4 mm recess
# for the screw head.
HORN_HOLES_MM = [(-4.95, -4.95), (-4.95, 4.95), (4.95, -4.95), (4.95, 4.95)]

# --- elbow-to-forearm-roll link, in the frame of forearm_pitch_linkage -----------------
# The frame's origin is on the elbow axis, z along it. The elbow servo's horn is at z = 0
# and its idler near z = 36.4. The forearm runs along +x.
CHEEK_RADIUS_MM = 12.4  # the SO-101 cheek is a 12 mm disc
# The screw passages run through the whole thickness of each cheek, so that a screwdriver
# reaches the horn from outside: centre and length along z, for the horn and the idler side.
ELBOW_BORES_MM = ((-6.0, 11.8), (42.2, 11.4))
CHEEK_Z_MM = ((-12.5, 2.0), (34.5, 48.0))  # the two cheeks; above 48 the donor has only ribs
# The upper arm passes between the plates when the elbow folds. Outside this band of z
# it is absent near the elbow, so the plates run below and above it.
PLATE_LOW_MM = (-12.0, -8.8)
PLATE_HIGH_MM = (45.0, 48.0)
# Over the elbow's swing the upper arm leaves free, at plate height, a corridor of this
# half-width along the forearm, and everything beyond this x at any height.
CORRIDOR_HALF_MM = 9.0
CORRIDOR_END_MM = 50.0
# The donor's own web leaves each cheek along the arm. This much of it is kept, at plate
# height, as the root of each plate: it carries the screw passages and the donor's fillets.
ROOT_END_MM = 18.0
ROOT_HALF_MM = 10.5
PLATE_START_MM = 14.0  # the plates begin here, inside the root and beyond the screw passages
# A plate's weight follows its area and hardly its thickness, so the plates are thick,
# sections like the stock arm's printed with walls and infill, and have no windows.
# Along the corridor a plate can only grow outward, away from the upper arm: within 48 mm
# of the elbow axis the upper arm stays between z = -9.5 and z = 45.9, and a second, wider
# layer lies outside that band with 1.5 mm to spare. The folded gripper passes close to
# the plates' outer faces, so that layer is kept thin. Beyond the corridor's end the upper
# arm never comes, and there the upper plate grows inward instead, down to the seat.
OUTER_LOW_MM = (-14.0, -11.0)
OUTER_HIGH_MM = (47.4, 50.4)
OUTER_START_MM = 9.0  # beyond the recesses of the horn screws
OUTER_HALF_MM = 14.0
FAN_LOW_MM = (-14.0, -8.8)
FAN_HIGH_MM = (37.0, 48.0)
FAN_HALF_MM = 14.0
STRIP_MM = 6.0  # width of the strips joining the plates to the near side of the seat
# Continue the 8.2 and 16 mm sections up to the near face of the donor seat.
# The middle stays open for the gripper at target 91 and for the roll servo plugs.
UPPER_BEVEL_MM = 10.0  # 45 degree cut on the free edge, away from the seat
SLAB_LOW_TOP_MM = -5.8
SLAB_HIGH_BOTTOM_MM = 32.0  # the servo's top is at z = 30.6
SLAB_LOW_TO_MM = 2.0  # y; beyond this the upper arm sweeps over the lower plate
HORN_PLANE_GAP_MM = 1.5  # the link ends this far before the roll joint's plane
# Three kinds of inside corner held most of the link's flex (LINK_STIFFNESS.md), and each is
# filled where nothing moves past it:
# - where a plate's root leaves the round end, the outer layer runs on round the end, as wide
#   as the plate, outside the four horn screws' recesses;
# - where the corridor meets the fan, a 45-degree gusset in the outer layer;
# - where a plate's strip stands on the seat, two 45-degree ribs, clear of the seat's screws.
ROOT_LOBE_FROM_Y_MM = 8.4  # the recesses end 7.65 mm from the middle
ROOT_LOBE_X_MM = (-3.0, 9.5)
FAN_GUSSET_MM = 10.0
SEAT_RIB_X_MM = ((56.0, 62.0), (92.0, 98.0))
SEAT_RIB_MM = 11.0


def _frame(position, wxyz):
    out = np.eye(4)
    out[:3, :3] = Rotation.from_quat(np.roll(np.asarray(wxyz, dtype=float), -1)).as_matrix()
    out[:3, 3] = position
    return out


def _box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


def _invalid(shape):
    """Bounding boxes of the faces that make a shape invalid, for an error message."""
    from OCP.BRepCheck import BRepCheck_Analyzer

    out = []
    for face in shape.Faces():
        if not BRepCheck_Analyzer(face.wrapped).IsValid():
            box = face.BoundingBox()
            out.append([round(v, 1) for v in (box.xmin, box.xmax, box.ymin, box.ymax, box.zmin, box.zmax)])
    return out


def _join(name, first, *more):
    """Fuse pieces one at a time into one valid solid, or say where it went wrong."""
    shape = first
    for index, piece in enumerate(more, start=1):
        shape = shape.fuse(piece).clean()
        if not shape.isValid():
            raise ValueError(f"{name}: invalid after piece {index}, at faces {_invalid(shape)[:4]}")
    solids = shape.Solids()
    if len(solids) != 1 or not solids[0].isValid():
        raise ValueError(f"{name}: {len(solids)} solids")
    return solids[0]


@lru_cache(maxsize=None)
def so101(body, mesh):
    """Where the stock SO-101 puts a part in one of its bodies: 4x4, millimetres."""
    root = ET.parse(stock.ROOT / "collision" / "inputs" / "so101.xml")
    geom = root.find(f".//body[@name='{body}']/geom[@mesh='{mesh}'][@class='visual']")
    frame = _frame(1000 * np.fromstring(geom.get("pos"), sep=" "), np.fromstring(geom.get("quat"), sep=" "))
    frame.setflags(write=False)
    return frame


def roll_servo_frame():
    """The forearm-roll servo in the forearm frame, moved back by the chosen shortening."""
    frame = stock.placement("forearm_roll_case").copy()
    frame[0, 3] -= 1000 * params.FOREARM_SHORTEN
    return frame


SERVO_FACE_MM = 15.9  # the servo's two wide faces lie this far either side of its centre
# The stock wrist motor holder overlaps the servo's mesh by up to 0.40 mm at the back of the
# case, beside the raised cover. As a separate clip it can flex; here it is one closed band,
# so it is opened there, 0.15 mm clear. (x, y, z) from and to, in the servo's frame.
HOLDER_RELIEF_MM = (
    ((-24.0, 5.0, -SERVO_FACE_MM - 0.15), (0.0, 12.45, -14.0)),  # the back face of the case
    ((-24.0, 5.0, -17.85), (0.0, 9.35, -14.0)),  # the raised cover's back and side
)
# The four screws that hold a servo in its seat: (x, y) in the servo's frame and the face
# they go into (-1 back, +1 horn side). The end of the under arm takes the two at -y, the
# wrist motor holder the two at +y, as in the stock arm.
SEAT_SCREWS_MM = (
    ((-20.30, -10.27), -1),
    ((-16.58, -10.25), 1),
    ((-20.30, 10.27), -1),
    ((-16.58, 10.25), 1),
)


def _stock_wrist_seat():
    """Return the donor seat and its servo frame in the original SO-101 lower arm.

    It is the end of the under arm and the wrist motor holder that clips onto it,
    printed as one band. The under arm is kept as far toward the elbow as the holder
    reaches, so the two meet as they do in the stock arm. The servo slides in along its
    long axis and is held on all sides and by four screws.
    """
    under, holder, servo = (so101("lower_arm", m) for m in ("under_arm_so101_v1", "motor_holder_so101_wrist_v1", "sts3215_03a_v1"))
    clip = stock.moved(params.donor("Motor_holder_SO101_Wrist"), holder)  # in the lower arm's frame
    reach = clip.BoundingBox().xmax  # the elbow is toward +x
    for low, high in HOLDER_RELIEF_MM:
        clip = clip.cut(stock.moved(_box(*(v for pair in zip(low, high) for v in pair)), servo))
    seat = stock.moved(params.donor("Under_arm_SO101"), under).intersect(_box(-200, reach, -100, 100, -100, 100))
    return _join("servo seat", seat, clip), servo


def _servo_seat(servo_frame):
    """Move the stock interface as one piece; do not redraw it for each joint."""
    seat, donor_servo = _stock_wrist_seat()
    return stock.moved(seat, servo_frame @ np.linalg.inv(donor_servo))


def seat_screws(servo_frame):
    """Centre and outward direction of the seat's four screw passages, where servo_frame puts them."""
    out = []
    for (x, y), side in SEAT_SCREWS_MM:
        centre = np.array([x, y, side * (SERVO_FACE_MM + 3.0), 1.0])
        out.append((tuple((servo_frame @ centre)[:3]), tuple(servo_frame[:3, 2] * side)))
    return out


def _horn_cheek():
    """The horn-side round end of the SO-101 under arm, hole pattern on the z axis.

    As in the stock arm: the horn's face at z = 0, the cheek below it, a lip around the horn above.
    """
    centred = stock.moved(params.donor("Under_arm_SO101"), so101("lower_arm", "under_arm_so101_v1"))
    z0, z1 = CHEEK_Z_MM[0]
    return _join("horn cheek", centred.intersect(cq.Solid.makeCylinder(CHEEK_RADIUS_MM, z1 - z0, cq.Vector(0, 0, z0))))


def _elbow_roots():
    """The donor's material at the elbow: its two round ends, each with the start of its web.

    Returned for the horn side and the idler side, hole patterns on the elbow axis.
    """
    # Half a turn about the joint axis puts the side the SO-101 arm leaves from toward +x.
    turned = stock.moved(params.donor("Under_arm_SO101"), _frame([0, 0, 0], [0, 0, 0, 1]) @ so101("lower_arm", "under_arm_so101_v1"))
    roots = []
    for (z0, z1), plate in zip(CHEEK_Z_MM, (PLATE_LOW_MM, PLATE_HIGH_MM)):
        disc = cq.Solid.makeCylinder(CHEEK_RADIUS_MM, z1 - z0, cq.Vector(0, 0, z0))
        # at plate height only: between the plates the upper arm passes
        web = _box(0, ROOT_END_MM, -ROOT_HALF_MM, ROOT_HALF_MM, max(plate[0], z0), min(plate[1], z1))
        roots.append(_join("elbow root", turned.intersect(disc.fuse(web))))
    return roots


def _fan(z, x0, x1, y_near):
    """The part of a plate beyond the corridor: it fans out to the near side of the seat."""
    z0, z1 = z
    outline = [
        (CORRIDOR_END_MM, FAN_HALF_MM),
        (x1, y_near),
        (x1, y_near - STRIP_MM),
        (x0, y_near - STRIP_MM),
        (CORRIDOR_END_MM, -FAN_HALF_MM),
    ]
    return cq.Workplane("XY").workplane(offset=z0).polyline(outline).close().extrude(z1 - z0).val()


def _upper_bevel(x1, y_near):
    """Remove the inside corner along the sloping edge, keeping the full strip over the seat."""
    x, y, z = CORRIDOR_END_MM, FAN_HALF_MM, SLAB_HIGH_BOTTOM_MM
    dx, dy = x1 - x, y_near - y
    # Along the edge from the corridor to the seat, local x points into the plate and y down.
    edge = cq.Plane((x, y, z), xDir=(dy, -dx, 0), normal=(dx, dy, 0))
    d = UPPER_BEVEL_MM
    wedge = cq.Workplane(edge).polyline([(0, 0), (d, 0), (0, -d)]).close().extrude(np.hypot(dx, dy))
    return wedge.val().intersect(_box(x, x1, y_near, y, z, z + d))


def _forearm_gussets(seat):
    """Fill the inside corners that held most of the link's flex. seat is the bounding box of the servo seat."""
    for z0, z1 in (OUTER_LOW_MM, OUTER_HIGH_MM):
        end = cq.Solid.makeCylinder(OUTER_HALF_MM, z1 - z0, cq.Vector(0, 0, z0))
        for y0, y1 in ((ROOT_LOBE_FROM_Y_MM, 20.0), (-20.0, -ROOT_LOBE_FROM_Y_MM)):
            yield end.intersect(_box(*ROOT_LOBE_X_MM, y0, y1, z0, z1))
        x, y, size = CORRIDOR_END_MM + 0.5, 0.2 - OUTER_HALF_MM, FAN_GUSSET_MM  # 0.5 and 0.2 mm inside the plates
        profile = [(x - 0.5 - size, y), (x, y), (x, y - 0.2 - size)]
        yield cq.Workplane("XY").workplane(offset=z0).polyline(profile).close().extrude(z1 - z0).val()
    y, over, sink = seat.ymax - STRIP_MM, 0.6, 0.7  # each rib starts this far inside the strip and the seat
    for x0, x1 in SEAT_RIB_X_MM:
        for face, out, top in ((seat.zmin, -1, PLATE_LOW_MM[0] + 0.05), (seat.zmax, 1, PLATE_HIGH_MM[1] - 0.05)):
            size = min(SEAT_RIB_MM, abs(top - face))
            profile = [(y + over, face - out * sink), (y + over, face + out * size), (y, face + out * size), (y - size, face), (y - size, face - out * sink)]
            yield cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(profile).close().extrude(x1 - x0).val()


def forearm_link():
    """Elbow-to-forearm-roll link: the SO-101 ends on the elbow horns, two thick plates, the SO-101 seat for the roll servo."""
    pocket = _servo_seat(roll_servo_frame())
    box = pocket.BoundingBox()
    x0 = box.xmin
    x1 = min(box.xmax, 1000 * (params.FRAME["forearm_roll"][0][0] - params.FOREARM_SHORTEN) - HORN_PLANE_GAP_MM)
    y_near = box.ymax
    root_low, root_high = _elbow_roots()
    halves = []
    for root, inner, outer, fan, (z0, z1) in (
        (root_low, PLATE_LOW_MM, OUTER_LOW_MM, FAN_LOW_MM, (PLATE_LOW_MM[0], box.zmin + 0.2)),
        (root_high, PLATE_HIGH_MM, OUTER_HIGH_MM, FAN_HIGH_MM, (box.zmax - 0.2, PLATE_HIGH_MM[1])),
    ):
        end = CORRIDOR_END_MM + 2.0
        corridor = _box(PLATE_START_MM, end, -CORRIDOR_HALF_MM, CORRIDOR_HALF_MM, *inner).fuse(_box(OUTER_START_MM, end, -OUTER_HALF_MM, OUTER_HALF_MM, *outer))
        # A strip along the near side of the seat joins the plate to it.
        strip = _box(x0, x1, y_near - STRIP_MM, y_near, z0, z1)
        halves.append(_join("forearm plate", root, corridor, _fan(fan, x0, x1, y_near), strip))
    slab = lambda z0, z1, y1: _fan((z0, z1), x0, x1, y_near).intersect(_box(-200, 300, y_near, y1, -200, 200))
    slabs = [slab(PLATE_LOW_MM[1], SLAB_LOW_TOP_MM, SLAB_LOW_TO_MM), slab(SLAB_HIGH_BOTTOM_MM, FAN_HIGH_MM[0], 200)]
    upper = _join("upper plate", halves[1], slabs[1]).cut(_upper_bevel(x1, y_near))
    return _join("forearm link", pocket, halves[0], slabs[0], upper, *_forearm_gussets(box))


# --- forearm-roll-to-wrist link, in the frame of forearm_roll_linkage ------------------
# The origin is on the roll axis, z along it, away from the roll servo. The screw face of
# the servo's horn is at z = 0. The wrist-flex servo lies across the axis with its tail over it.
ROLL_HORN_FACE_MM = 0.0  # the horn's screw face; only its centre hub reaches z = 1.5, into the cheek's recess
ROLL_SEAT_BORE_MM = (6.0, 11.8)  # centre and length along z of the screw passages in the seat
# The forearm link's pocket reaches 8.2 mm past the roll joint's plane, 16.3 mm from the
# axis. The seat turns inside it; the bridge starts above it.
BRIDGE_Z_MM = (10.0, 36.5)
# The bridge is a solid block, a section like the stock arm's, printed with walls and infill.
BRIDGE_X_MM = (-12.5, 10.0)
BRIDGE_HALF_MM = 14.0
# Three 45-degree gussets spread the bridge into the underside of the wrist seat.
# Each starts 0.1 mm inside the bridge so it fuses along the slope.
SIDE_GUSSET_MM = (28.0, 35.0)  # z limits, flaring toward each side of the pocket
SIDE_GUSSET_END_X_MM = 3.5
REAR_GUSSET_MM = (27.2, 35.6)  # z limits, flaring toward the back of the pocket
GUSSET_OVERLAP_MM = 0.1
# The four screws of the round end go in from beyond the seat, before the wrist servo does.
# Each seats in the round end's own recess, 5.4 mm wide, as in the stock arm. A wider bore
# above the recess lets the head and the driver down to it.
ROLL_BORE_RADIUS_MM = 3.1
ROLL_BORE_FROM_MM = 9.0  # the bores start inside the round end, in its recesses
ROLL_DRIVER_PATH_MM = (41.0, 62.0)  # centre and length along z of the bores, from the round end to above the seat
ROLL_HEAD_PATH_MM = (37.8, 68.0)  # the same for a screw head's whole way down, from above the seat to its shoulder


def wrist_servo_frame():
    """The wrist-flex servo in the roll body's frame, moved by the chosen shortening."""
    frame = stock.placement("wrist_flex_case").copy()
    frame[0, 3] += 1000 * params.WRIST_SIDE_SHORTEN
    frame[2, 3] -= 1000 * params.WRIST_AXIAL_SHORTEN
    return frame


def _wrist_gussets():
    """Support the seat at the two sides and the back, outside the four driver paths."""
    back = BRIDGE_X_MM[0]
    start = BRIDGE_HALF_MM - GUSSET_OVERLAP_MM
    low, high = SIDE_GUSSET_MM
    for sign in (-1, 1):
        profile = [(sign * start, low), (sign * (start + high - low), high), (sign * start, high)]
        plane = cq.Workplane("YZ", origin=(back, 0, 0))
        yield plane.polyline(profile).close().extrude(SIDE_GUSSET_END_X_MM - back).val()

    low, high = REAR_GUSSET_MM
    start = back + GUSSET_OVERLAP_MM
    profile = [(start, low), (start - (high - low), high), (start, high)]
    yield cq.Workplane("XZ").polyline(profile).close().extrude(BRIDGE_HALF_MM, both=True).val()


def wrist_link():
    """Forearm-roll-to-wrist link: an SO-101 cheek on the roll horn, a tapered bridge, the SO-101 seat for the wrist servo."""
    # The cheek turned over: its horn face on the roll horn, the cheek beyond it.
    seat = stock.moved(_horn_cheek(), _frame([0, 0, ROLL_HORN_FACE_MM], [0, 1, 0, 0]))
    pocket = _servo_seat(wrist_servo_frame())
    (x0, x1), (z0, z1), half = BRIDGE_X_MM, BRIDGE_Z_MM, BRIDGE_HALF_MM
    bridge = _box(x0, x1, -half, half, z0, z1)
    link = _join("wrist link", pocket, bridge, seat)
    top = ROLL_DRIVER_PATH_MM[0] + ROLL_DRIVER_PATH_MM[1] / 2 + 10
    for x, y in HORN_HOLES_MM:
        path = cq.Solid.makeCylinder(ROLL_BORE_RADIUS_MM, top - ROLL_BORE_FROM_MM, cq.Vector(x, y, ROLL_BORE_FROM_MM))
        link = _join("wrist link", link.cut(path))
    return _join("wrist link", link, *_wrist_gussets())


# --- neck socket mount, in the trunk frame ---------------------------------------------
# The socket in the trunk top that held the Duck's neck servo: floor at z = 54.9, side
# walls 16.1 mm either side of the middle, up to z = 72.5, a back wall at x = -11.4.
PLUG_X_MM = (-11.2, 15.5)
PLUG_HALF_MM = 15.9
PLUG_Z_MM = (55.0, 73.0)
PLUG_TAB_MM = 4.9  # depth over which a neck screw holds, in the hand calculation of strength.py
PILOT_TO_MM = 8.6  # half-width at which the pilot holes end: an M2 x 10 screw's tip reaches 9.6 mm from the middle
NECK_PILOT_RADIUS_MM = 0.9  # an M2 screw cuts its own thread
NECK_SCREW_ROWS_MM = (57.27, 61.02)  # either row may be the one a wall uses
# The upright is one solid body, as deep and as wide as the room allows, printed with
# walls and infill like the stock SO-101 links. Side profile, (x, z): straight up from
# the plug, then leaning back to a neck behind the yaw servo. The shoulder stage hooks
# under that servo and sweeps z 131 to 144 out to 51 mm from the yaw axis, except behind
# x = -35, so the neck stays behind x = -36.
# Behind the servo's tail (x = -34.2) it fills the space between the holder's two walls,
# as high as the room between the shoulder stage's arms (HOLDER_ROOM_Z_MM).
BEHIND_SERVO_MM = -37.5  # the servo's tail ends at x = -34.2
HOLDER_ROOM_Z_MM = (146.6, 171.6)  # between the shoulder stage's two arms, which reach z 145.1 from below and z 173.1 from above
UPRIGHT_PROFILE_MM = [
    (15.5, 71.0),
    (15.5, 84.0),
    (-36.0, 127.5),
    (-36.0, 150.5),
    (BEHIND_SERVO_MM, 150.5),
    (BEHIND_SERVO_MM, HOLDER_ROOM_Z_MM[1]),
    (-62.0, HOLDER_ROOM_Z_MM[1]),
    (-62.0, 125.8),
    (-11.2, 88.0),
    (-11.2, 71.0),
]
UPRIGHT_HALF_MM = 15.9  # in the socket
# Above the socket walls (z = 72.5) the body flares to 20 mm, and above the trunk's cover, whose
# opening is 43 mm across, to 22 mm: (z, half-width). It flares slowly, because the layers lie
# square to y and a step there pulls them apart in a fall.
UPRIGHT_FLARE_MM = ((73.5, UPRIGHT_HALF_MM), (86.0, 20.0), (126.0, 20.0), (129.0, 22.0), (138.0, 22.0), (HOLDER_ROOM_Z_MM[0], 24.0))
# Behind this the stock holder is a 1 mm cover over the SO-101 base's electronics. It is left off.
HOLDER_BACK_MM = -52.0
# The stock holder is a horseshoe round the servo, open at the back, and the mount can
# hold it only from behind: the shoulder stage turns round the servo with one arm over
# the holder, one arm under it and a spine in front. Like a stock SO-101 link, whose body
# runs into its servo holder at full width, the body behind the servo spreads into a
# collar beside the holder's two walls, where the stage never comes: between the stage's
# arms (HOLDER_ROOM_Z_MM) and in the sector behind the servo.
BACK_SECTOR_DEG = 42.0  # either side of straight back; the stage's spine turns to 134 degrees from the front
COLLAR_HALF_MM = 24.0
COLLAR_FRONT_MM = -25.0  # forward of this the holder's walls step in to grip the servo
HOLDER_INNER_HALF_MM = 14.34  # the holder walls' inside faces: the collar fills behind each wall right up to it
# The STS3215 has two tapped M2 holes on its back face near the tail. A bracket under
# the tail carries the servo's weight and takes two screws from below.
YAW_SERVO_HOLES_MM = [(-20.30, 10.27), (-20.30, -10.27)]  # in the servo's frame
YAW_SERVO_BACK_FACE_MM = -15.9
SHELF_MM = 2.9  # of plastic under each screw head
BRACKET_FROM_MM = 118.0  # the bracket under the tail starts at this z, inside the upright, so that no slot is left under it
SHELF_X_MM = (-36.5, -29.2)  # the servo's back is flat only this far from the tail; then its cover stands proud
BRACKET_FRONT_MM = -26.0  # below the shelf the bracket reaches further forward, under that cover
SHELF_HALF_MM = 15.5
SERVO_SCREW_RADIUS_MM = 1.2
SERVO_HEAD_RADIUS_MM = 2.25  # the screw's head and the driver go up this bore
# The Duck's shell (body_middle_top) is lowered over the fitted mount; its opening is
# y -25.0 to 25.0. The stock holder's left wall bulged to y 25.3, 0.30 mm beyond it, so
# the mount is trimmed to this half-width, where its right side already was: 1.0 mm a
# side for a straight move (spikes/mount_access, BUILD_PLAN section 4). Only the outer
# rounding of the holder's left wall is cut: at least 6.5 mm of wall stay outside the servo.
SHELL_PASS_HALF_MM = 24.0


def _yaw_servo_screws():
    """Where the two shelf screws enter the yaw servo: trunk frame, on its back face."""
    frame = stock.placement("shoulder_yaw_case")
    return [tuple(float(v) for v in (frame @ [x, y, YAW_SERVO_BACK_FACE_MM, 1.0])[:3]) for x, y in YAW_SERVO_HOLES_MM]


YAW_SERVO_SCREWS_MM = _yaw_servo_screws()


# The saddle. Behind the socket the trunk's top is one solid block, flat at z = 85.8 from x = -59.1
# to -21.4, with an upright rear face. The body behind the plug reaches back over that block and
# hooks down behind it. In a fall the arm tips the mount in its socket: forward, the hook pulls on
# the block's rear face; backward, the heel presses on its top. Both reach 60 mm from the neck
# screws, which are 20 mm apart, so the block takes the load and the screws only keep the mount in
# (SOCKET_LOADS.md). It slides on with the plug, straight down. Two narrow ribs on the hook stand
# closest to the block and take up the slack.
BLOCK_TOP_MM = 85.8
BLOCK_REAR_MM = -59.11
BLOCK_CHAMFER_X_MM = -21.4  # 45 degrees from here down to the back wall of the socket, x = -11.4
SADDLE_GAP_MM = 0.17  # over the block and behind it
SADDLE_HALF_MM = 15.6  # outside the driver's paths to the two shelf screws, which pass through it
SADDLE_ROOT_MM = ((-14.0, 19.8), (-36.0, SADDLE_HALF_MM))  # (x, half-width): as wide as the upright where it leaves it
HOOK_MM = 5.5  # thickness, front to back
HOOK_TO_MM = 79.8  # the hook's lower end
HOOK_LEAD_MM = 1.2  # 45 degree lead-in at that end
HOOK_RIBS_MM = ((-11.0, -8.0), (8.0, 11.0))  # y
HOOK_RIB_GAP_MM = 0.07  # between the ribs and the block
SADDLE_FRONT_MM = ((PLUG_X_MM[0] + 1.0, 81.5), (-18.5, 83.2))  # its underside in front, above the block's chamfer
SADDLE_REAR_MM = ((-64.65, 92.0), (-59.0, 105.0), (-57.5, 111.0), (-58.0, 116.5), (-60.5, 122.5))  # the rear edge, curving into the slope of the upright


def _base_holder():
    """Reuse the SO-101 base holder at the stock servo-to-holder transform.

    The rear crop removes the electronics cover outside the servo interface.
    The Duck-side upright, collar and lower support are separate additions.
    """
    holder, servo = so101("base", "base_motor_holder_so101_v1"), so101("base", "sts3215_03a_v1")
    placed = stock.moved(params.donor("Base_motor_holder_SO101"), stock.placement("shoulder_yaw_case") @ np.linalg.inv(servo) @ holder)
    return _join("base holder", placed.intersect(_box(HOLDER_BACK_MM, 100, -100, 100, 0, 300)))


def _extrude_xz(points, half):
    """A side profile given as (x, z) points, extruded to both sides of y = 0."""
    return cq.Workplane("XZ").polyline(points).close().extrude(half, both=True).val()


def _flared(steps, z0, z1):
    """A slab as deep as needed, whose half-width follows the given (z, half-width) points."""
    side = [(steps[0][1], z0), *((half, z) for z, half in steps), (steps[-1][1], z1)]
    return cq.Workplane("YZ").polyline(side + [(-y, z) for y, z in reversed(side)]).close().extrude(200, both=True).val()


def _collar():
    """The body behind the servo, spread beside the stock holder's two walls as far forward as the stage's sweep allows."""
    z0, z1 = HOLDER_ROOM_Z_MM
    x, y = (1000 * value for value in params.FRAME["shoulder_yaw"][0][:2])
    reach = 150.0
    spread = np.radians(BACK_SECTOR_DEG)
    corners = [(x, y), (x - reach * np.cos(spread), y + reach * np.sin(spread)), (x - reach * np.cos(spread), y - reach * np.sin(spread))]
    sector = cq.Workplane("XY").workplane(offset=z0).polyline(corners).close().extrude(z1 - z0).val()
    back = min(px for px, _ in UPRIGHT_PROFILE_MM)
    collar = _box(back, COLLAR_FRONT_MM, -COLLAR_HALF_MM, COLLAR_HALF_MM, z0, z1).intersect(sector)
    return collar.cut(_box(BEHIND_SERVO_MM, 100, -HOLDER_INNER_HALF_MM, HOLDER_INNER_HALF_MM, z0 - 1, z1 + 1))


# The mount's most stressed places are inside corners (STRENGTH.md), and three are rounded,
# each as large as the room allows:
# - where each holder wall leaves the collar's front face (x = COLLAR_FRONT_MM): the collar's
#   side edge is 2.6 mm beyond the wall's outer face. Below the wall the fillet stops above the
#   collar's floor; above, the collar's top cuts it flat;
# - where the collar's floor meets the upright below it: 3.6 mm at the front, 1.9 mm at the sides,
#   where the collar reaches 2 mm beyond the upright;
# - where the neck behind the servo meets the collar's inside faces (x = BEHIND_SERVO_MM,
#   y = +-HOLDER_INNER_HALF_MM): 6 mm, which stays clear of the servo's tail (1.2 mm at its tail face).
HOLDER_WALL_MM = (17.0, 20.76, 150.3, 170.3)  # a holder wall at the collar's face: y from, y to, z from, z to
HOLDER_ROOT_FILLET_MM = 2.4
COLLAR_FLOOR_FILLET_MM = (3.6, 1.9)  # at the upright's front face, at its sides
NECK_FILLET_MM = 6.0
# A fall loads the mount harder than anything else it carries (STRENGTH.md). Besides the
# fillets the mount is thickened where nothing moves past it, and it is printed with three
# perimeters (params.PRINT_FACTOR):
# - behind the servo's tail a block fills from the shelf up to the collar, as wide as the shelf
#   (wider, its overhang made a notch at the shelf's sides);
# - the inside corners where the shelf's sides meet the upright's front face are rounded;
# Cladding the holder walls' outsides, out to the room the turning stage leaves, was tried and
# left out: the forearm touched it in one stored motion, and a shorter strip below the forearm's
# path only moved the peak to the strip's end.
TAIL_BLOCK_X_MM = (-36.2, -34.9)  # behind the servo's tail (x = -34.2), from the shelf's top to the collar
TAIL_BLOCK_TOP_MM = 146.9
SHELF_CORNER_FROM_MM = 124.0  # inside the upright's slope, which reaches the vertical face at z 127.5
SHELF_CORNER_FILLET_MM = 3.0


def _holder_root_fillets():
    """Round each holder wall's root into the collar's front face: lofted from the wall's section grown by the fillet's offset."""
    y0, y1, z0, z1 = HOLDER_WALL_MM
    r = HOLDER_ROOT_FILLET_MM
    steps = [(-0.4, r)] + [(r - r * np.cos(a), r - r * np.sin(a)) for a in np.radians(np.linspace(0, 90, 10))] + [(r + 0.4, 0.0)]
    for side in (1, -1):
        sections = []
        for u, grow in steps:
            plane = cq.Workplane("YZ", origin=(COLLAR_FRONT_MM + u, 0, 0)).center(side * (y0 + y1) / 2, (z0 + z1) / 2)
            wall = plane.rect(y1 - y0, z1 - z0).val().offset2D(-1.0, "arc")[0].offset2D(1.0, "arc")[0]  # its corners are rounded 1 mm
            sections.append(wall.offset2D(grow, "arc")[0] if grow > 1e-6 else wall)
        root = cq.Solid.makeLoft(sections, False)
        inside = (HOLDER_INNER_HALF_MM, COLLAR_HALF_MM) if side > 0 else (-COLLAR_HALF_MM, -HOLDER_INNER_HALF_MM)
        yield root.intersect(_box(COLLAR_FRONT_MM - 1, COLLAR_FRONT_MM + r + 1, *inside, *HOLDER_ROOM_Z_MM))


def _quarter(r, steps=10):
    """(distance from the face, growth) along a fillet of radius r, from the face to the member and 0.4 mm past each end."""
    return [(-0.4, r)] + [(r - r * np.cos(a), r - r * np.sin(a)) for a in np.radians(np.linspace(0, 90, steps))] + [(r + 0.4, 0.0)]


def _grown(r, d):
    """A fillet of radius r grows the member by this much at distance d from the face."""
    return r if d <= 0 else (0.0 if d >= r else r - np.sqrt(r * r - (r - d) ** 2))


def _collar_floor_fillet():
    """Round the corner under the collar's floor, all round the upright: sections of the upright grown toward the floor, lofted."""
    front_r, side_r = COLLAR_FLOOR_FILLET_MM
    back, front = min(x for x, _ in UPRIGHT_PROFILE_MM), -36.0  # the upright's back and front faces under the collar
    half = 22.0
    floor = HOLDER_ROOM_Z_MM[0]
    sections = []
    for d, _ in _quarter(front_r):
        grow_x, grow_y = _grown(front_r, d), _grown(side_r, d)
        x1, y1, z = front - 0.05 + grow_x, half - 0.05 + grow_y, floor - d  # beyond the fillet, 0.05 mm inside the upright's faces
        wire = cq.Wire.makePolygon([cq.Vector(back + 1, -y1, z), cq.Vector(x1, -y1, z), cq.Vector(x1, y1, z), cq.Vector(back + 1, y1, z)], close=True)  # its back end inside the upright
        wire = wire.fillet2D(max(min(grow_y, grow_x), 0.05), [v for v in wire.Vertices() if v.X > x1 - 0.01])
        sections.append(wire)
    root = cq.Solid.makeLoft(sections, False)
    root = root.intersect(_box(back, COLLAR_FRONT_MM, -COLLAR_HALF_MM, COLLAR_HALF_MM, floor - front_r - 1, floor + 0.5))
    return root.cut(_box(BEHIND_SERVO_MM, 100, -HOLDER_INNER_HALF_MM, HOLDER_INNER_HALF_MM, 0, 300))


def _neck_fillets():
    """Round the two upright corners where the neck behind the servo meets the collar's inside faces."""
    r = NECK_FILLET_MM
    z0, z1 = TAIL_BLOCK_TOP_MM - 0.4, HOLDER_ROOM_Z_MM[1]  # from the block behind the servo's tail up
    x = BEHIND_SERVO_MM
    for side in (1, -1):
        y = side * HOLDER_INNER_HALF_MM
        inward = y - side * r
        arc_mid = (x + r - r / np.sqrt(2), inward + side * r / np.sqrt(2))
        profile = (
            cq.Workplane("XY").workplane(offset=z0)
            .moveTo(x - 0.1, y + side * 0.1)  # 0.1 mm into the neck and the collar
            .lineTo(x + r, y + side * 0.1).lineTo(x + r, y)
            .threePointArc(arc_mid, (x, inward)).lineTo(x - 0.1, inward).close()
        )
        yield profile.extrude(z1 - z0).val()


def _shelf_corner_fillets(middle, seat):
    """Round the inside corners where the shelf's sides meet the upright's vertical front face, up to the shelf's top."""
    r, face = SHELF_CORNER_FILLET_MM, UPRIGHT_PROFILE_MM[2][0]
    z0, z1 = SHELF_CORNER_FROM_MM, seat
    for side in (1, -1):
        y = middle + side * SHELF_HALF_MM
        corner = _box(face - 0.2, face + r, min(y, y + side * r), max(y, y + side * r), z0, z1)
        yield corner.cut(cq.Solid.makeCylinder(r, z1 - z0 + 2, cq.Vector(face + r, y + side * r, z0 - 1)))


def _saddle():
    """The part of the mount that sits on the trunk's block and hooks behind it, and the hook's two contact ribs."""
    bottom, inner = BLOCK_TOP_MM + SADDLE_GAP_MM, BLOCK_REAR_MM - SADDLE_GAP_MM
    corner = BLOCK_CHAMFER_X_MM - 0.4 * SADDLE_GAP_MM  # the gap is the same square to the chamfer
    root, outer = PLUG_X_MM[0] + 1.0, inner - HOOK_MM  # it starts 1 mm inside the upright
    end = SADDLE_REAR_MM[-1]
    profile = [
        *SADDLE_FRONT_MM, (corner, bottom), (inner, bottom), (inner, HOOK_TO_MM + HOOK_LEAD_MM), (inner - HOOK_LEAD_MM, HOOK_TO_MM),
        (outer, HOOK_TO_MM), *SADDLE_REAR_MM, (end[0] + 2.0, end[1] + 2.0), (root, 89.0),
    ]
    (x0, wide), (x1, narrow) = SADDLE_ROOT_MM
    outline = [(root, wide), (x0, wide), (x1, narrow), (outer - 1, narrow)]
    outline += [(x, -y) for x, y in reversed(outline)]
    body = _extrude_xz(profile, wide).intersect(cq.Workplane("XY").workplane(offset=60).polyline(outline).close().extrude(80).val())
    body = body.intersect(_flared(UPRIGHT_FLARE_MM, 60.0, UPRIGHT_FLARE_MM[-1][0] + 1))
    ribs = [_box(inner - 0.5, BLOCK_REAR_MM - HOOK_RIB_GAP_MM, y0, y1, HOOK_TO_MM + HOOK_LEAD_MM, bottom + 0.5) for y0, y1 in HOOK_RIBS_MM]
    return body, *ribs


def neck_mount():
    """Neck socket mount: a plug in the trunk's neck socket, a solid upright, the SO-101 base holder with a collar behind it."""
    (x0, x1), (z0, z1) = PLUG_X_MM, PLUG_Z_MM
    plug = _box(x0, x1, -PLUG_HALF_MM, PLUG_HALF_MM, z0, z1)
    top = max(z for _, z in UPRIGHT_PROFILE_MM)
    upright = _extrude_xz(UPRIGHT_PROFILE_MM, UPRIGHT_FLARE_MM[-1][1]).intersect(_flared(UPRIGHT_FLARE_MM, z0, top + 1))
    middle = stock.placement("shoulder_yaw_case")[1, 3]
    seat = stock.placement("shoulder_yaw_case")[2, 3] + YAW_SERVO_BACK_FACE_MM - 0.1
    bracket = _box(SHELF_X_MM[0], SHELF_X_MM[1], middle - SHELF_HALF_MM, middle + SHELF_HALF_MM, BRACKET_FROM_MM, seat).fuse(
        _box(SHELF_X_MM[0], BRACKET_FRONT_MM, middle - SHELF_HALF_MM, middle + SHELF_HALF_MM, BRACKET_FROM_MM, seat - SHELF_MM)
    )
    tail_block = _box(*TAIL_BLOCK_X_MM, middle - SHELF_HALF_MM, middle + SHELF_HALF_MM, seat, TAIL_BLOCK_TOP_MM)
    mount = _join(
        "neck mount", _base_holder(), upright, plug, bracket, tail_block, _collar(), *_holder_root_fillets(), _collar_floor_fillet(),
        *_neck_fillets(), *_saddle(), *_shelf_corner_fillets(middle, seat),
    )
    for x, y, z in YAW_SERVO_SCREWS_MM:
        mount = mount.cut(cq.Solid.makeCylinder(SERVO_SCREW_RADIUS_MM, SHELF_MM + 2, cq.Vector(x, y, seat - SHELF_MM - 1)))
        mount = mount.cut(cq.Solid.makeCylinder(SERVO_HEAD_RADIUS_MM, 80, cq.Vector(x, y, seat - SHELF_MM - 80)))
    for x in sorted({centre[0] for centre in params.NECK_SCREWS_MM}):
        for z in NECK_SCREW_ROWS_MM:
            for sign in (1, -1):
                start = cq.Vector(x, sign * PILOT_TO_MM, z)
                mount = mount.cut(cq.Solid.makeCylinder(NECK_PILOT_RADIUS_MM, PLUG_HALF_MM + 0.5 - PILOT_TO_MM, start, cq.Vector(0, sign, 0)))
    mount = mount.intersect(_box(-200, 200, -SHELL_PASS_HALF_MM, SHELL_PASS_HALF_MM, -100, 400))
    return _join("neck mount", mount)
