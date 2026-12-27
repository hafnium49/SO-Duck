"""The three custom parts of the hollow arm, built from SO-101 solids, and the trunk's two brackets. Millimetres.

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
CHEEK_Z_MM = ((-12.5, 2.0), (34.5, 48.0))  # the two cheeks; above 48 the donor has only its cable clip (_cable_clip)
# The upper arm passes between the fork's two arms when the elbow folds. Outside this band of z
# it is absent near the elbow; the arms run below and above it.
PLATE_LOW_MM = (-12.0, -8.8)
PLATE_HIGH_MM = (45.0, 48.0)
# The donor's own web leaves each cheek along the arm. This much of it is kept, at that height,
# as the root of each arm: it carries the screw passages and the donor's fillets.
ROOT_END_MM = 18.0
ROOT_HALF_MM = 10.5
# The fork is the SO-101 under arm's: two deep hollow arms that leave the round ends, a web that
# joins them, a rounded hole behind the web, rounded edges and the cable clip. One thing differs.
# The stock arm's elbow never folds as far, so its arms close inward to a point 41 mm from the
# elbow. Here the elbow turns 95 degrees either way, and over that swing the upper arm fills the
# whole square between the arms out to 45 mm from the axis, on both sides. So the arms get their
# depth, 16 mm as in the stock arm, outward, and the web stands right behind the swing.
FORK_SQUARE_MM = (46.0, 7.0)  # the web's front face, x, and the radius of its two inside corners
FORK_LOW_MM = ((-6.0, -11.7), (34.0, -26.6), (58.0, -15.2))  # (x, z) of the outer face, from the donor's round end to the seat
FORK_HIGH_MM = ((-2.0, 44.0), (32.0, 64.8), (52.0, 50.0))
FORK_BEND_MM = 16.0  # radius of the outer faces' bends
FORK_START_MM = (10.8, 5.5)  # inside this x the donor's own round end takes over, and near the idler's screws from the second on
# Seen along the elbow axis: round the joint, then across to the near side of the seat.
FORK_PLAN_MM = [(-12, -12), (-12, 12), (20, 12), (48, 4.5), (96, -43), (96, -51), (52, -51), (45, -46), (31, -29.5), (8, -12)]
FORK_PLAN_RADII_MM = [11.9, 11.9, 30, 14, 5, 4, 4, 8, 14, 20]
# Seen along the forearm: the two arms close in on the seat's two faces, y falling toward the seat.
# Each arm runs out on the seat's side in one slope. Where it ended there in a sharp corner, a fall split it first (LINK_STRENGTH.md).
FORK_FOOT_MM = ((-31.0, -22.0, 54.8), (-66.0, -1.9, 34.75))  # (y, z on the horn's side, z on the idler's) where the slope starts and ends
FORK_FOOT_BEND_MM = 14.0
FORK_FOOT_FROM_MM = -43.5  # the y from which it is a piece of its own, over the seat
FORK_FOOT_X_MM = (47.5, 60.5, 95.0)  # from here at its root, from here at its end, and to here
FORK_ROOT_MM = ((-42.4, -8.9, 41.6), 4.0, (46.5, 95.0))  # where the arms' inner faces meet the seat, (y, z, z): the radius there, and from which x to which
SEAT_FROM_MM = 60.2  # x where the seat's two side walls begin
# The seat's plates end at z = -2.0 and 33.6. The one at 33.6 lies 1.3 mm lower than the rim of the
# wall in front of it, so an arm that stops at the rim holds the seat by 4 mm of its 35 mm only.
SEAT_LAP_Z_MM = (-1.0, 33.35)
# The upper arm's corners reach further out below the web: there the arms' inner faces lean outward.
SWING_LOW_MM = ((-18.0, -8.8), (-36.0, -12.7), (-50.0, -15.6))  # (y, z)
SWING_HIGH_MM = ((-18.0, 45.0), (-36.0, 48.9), (-50.0, 51.8))
SWING_CORNER_MM = 10.0  # radius of the corner between that y and the web's face, and
SWING_EDGE_MM = 5.0  # between the arms and that face: sharp ones split first in a fall
SWING_END_MM = -34.0  # beyond this y nothing of the arms is left in front of the web's face
FORK_HUB_MM = (12.0, 4.0, 10.4)  # the round ends' radius, the radius of the corner between them and the arms' inner faces, and its half-width
FORK_NECK_MM = (2.0, 9.5)  # from this x on and beyond this y the horn-side arm keeps its full height beside the round end
# With the wrist folded back the gripper passes over the forward corner of the web, on both sides. There the outer faces lie
# lower, so that every stored motion keeps its 5 mm: (z there, x and y from which the full depth is reached), and the slopes' run.
FORK_DIPS_MM = ((48.3, 67.0, -33.0), (-14.25, 70.0, -34.0))
FORK_DIP_RUN_MM = 5.0
FORK_RIM_LOW_MM = (-20.0, -5.5)  # the donor's round ends have rounded rims, which the fork fills between these heights
FORK_RIM_HIGH_MM = (38.5, 60.0)
# The hole behind the web, over the roll servo and its two plugs.
FORK_HOLE_X_MM = 54.5  # the web is 8.5 mm thick
FORK_HOLE_Y_MM = -17.5  # the web's lower edge
FORK_HOLE_Z_MM = (-8.8, 41.5)
FORK_HOLE_RADII_MM = (8.0, 9.0)  # beside the web, below it
FORK_EDGE_MM = 2.0  # radius of the fork's edges, the donor's
FORK_HIGH_EDGE_MM = 1.7  # on the idler side's outer face, where the arm is thinnest
HOLE_EDGE_MM = 1.0
HORN_BORE_RADIUS_MM = 3.0  # over each recess of the round ends, for the screw's head and the driver
CENTRE_BORE_RADIUS_MM = 2.0  # over the hole in the middle of the horn side's round end
# The donor's cable clip stands on its idler-side arm, above CHEEK_Z_MM's cut: two hooks with a slit
# between them, 11 mm along the arm. It moves out with the arm's outer face.
CLIP_BOX_MM = (9.0, 23.6, -8.6, 8.8, 47.0, 57.0)  # around it, in the donor
CLIP_AT_MM = 16.1  # its middle, along the arm
CLIP_BASE_MM = 48.1  # the donor's face, 0.1 mm inside the new one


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


def _outline(points, radii):
    """A closed polygon whose corners are rounded by tangent arcs: for each corner (from, middle, to), without a middle where it stays sharp."""
    points = [np.array(point, dtype=float) for point in points]
    corners = []
    for index, (point, radius) in enumerate(zip(points, radii)):
        back, ahead = points[index - 1] - point, points[(index + 1) % len(points)] - point
        room = min(np.linalg.norm(back), np.linalg.norm(ahead))
        back, ahead = back / np.linalg.norm(back), ahead / np.linalg.norm(ahead)
        half = np.arccos(np.clip(back @ ahead, -1, 1)) / 2
        if not radius or np.pi - 2 * half < 1e-3:
            corners.append((point, None, point))
            continue
        reach, inward = radius / np.tan(half), (back + ahead) / np.linalg.norm(back + ahead)
        if reach >= room:
            raise ValueError(f"corner {index} has no room for a radius of {radius} mm")
        corners.append((point + reach * back, point + inward * (radius / np.sin(half) - radius), point + reach * ahead))
    return corners


def _rounded(plane, points, radii, depth, origin=(0, 0, 0)):
    """A prism over a polygon with rounded corners, from the origin along the plane's normal."""
    corners = _outline(points, radii)
    wire = cq.Workplane(plane, origin=origin).moveTo(*corners[0][2])
    for start, middle, end in corners[1:] + corners[:1]:
        wire = wire.lineTo(*start)
        if middle is not None:
            wire = wire.threePointArc(tuple(middle), tuple(end))
    return wire.close().extrude(depth).val()


def _along(edge):
    """Five points of an edge, ends included."""
    return [edge.positionAt(t) for t in (0, 0.25, 0.5, 0.75, 1)]


def _round_edges(name, shape, radius, where):
    """Fillet the edges at which two faces meet at an angle and whose five points pass `where`."""
    faces, edges = {}, {}
    for face in shape.Faces():
        for edge in face.Edges():
            key = edge.hashCode()
            faces.setdefault(key, []).append(face)
            edges[key] = edge
    chosen = []
    for key, edge in edges.items():
        if len(faces[key]) != 2 or edge.Length() < 0.05 or not where(_along(edge)):
            continue
        first, second = faces[key]
        if min(first.normalAt(p).getAngle(second.normalAt(p)) for p in _along(edge)[1:4]) > np.radians(8):  # the others only join tangent faces
            chosen.append(edge)
    rounded = shape.fillet(radius, chosen)
    if not rounded.isValid() or len(rounded.Solids()) != 1:
        raise ValueError(f"{name}: the fillet of {len(chosen)} edges failed")
    return rounded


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
    ((-17.55, 5.0, -17.85), (0.0, 9.35, -14.0)),  # the raised cover's back and side; the cover ends at x -17.4, short of the seat screw's pad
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


def _turned_under_arm():
    """The donor's under arm on the elbow axis, half a turn about it: the side the SO-101 arm leaves from points toward +x."""
    return stock.moved(params.donor("Under_arm_SO101"), _frame([0, 0, 0], [0, 0, 0, 1]) @ so101("lower_arm", "under_arm_so101_v1"))


def _elbow_roots():
    """The donor's material at the elbow: its two round ends, each with the start of its web.

    Returned for the horn side and the idler side, hole patterns on the elbow axis.
    """
    turned = _turned_under_arm()
    roots = []
    for (z0, z1), plate in zip(CHEEK_Z_MM, (PLATE_LOW_MM, PLATE_HIGH_MM)):
        disc = cq.Solid.makeCylinder(CHEEK_RADIUS_MM, z1 - z0, cq.Vector(0, 0, z0))
        # at plate height only: between the plates the upper arm passes
        web = _box(0, ROOT_END_MM, -ROOT_HALF_MM, ROOT_HALF_MM, max(plate[0], z0), min(plate[1], z1))
        roots.append(_join("elbow root", turned.intersect(disc.fuse(web))))
    return roots


def _fork_line(points, x):
    """z of an arm's outer face at x, along the straight run that leaves the donor's round end."""
    (x0, z0), (x1, z1), _ = points
    return z0 + (x - x0) * (z1 - z0) / (x1 - x0)


def _fork_body():
    """The two arms and the web as one solid with rounded edges, before the seat's and the screws' passages are cut, and the plastic that rounds the arms' corners with the web."""
    (inner_low, inner_high), (square, corner) = (PLATE_LOW_MM[1], PLATE_HIGH_MM[0]), FORK_SQUARE_MM
    behind, far, start = -14.0, 112.0, FORK_START_MM[0]  # behind the round end, beyond the seat
    low, high = _fork_line(FORK_LOW_MM, behind), _fork_line(FORK_HIGH_MM, behind)
    deep = 14.0  # the arms run on through the round ends this thick while their edges are rounded, and are cut back after
    side = [
        ((behind, low), 0), (FORK_LOW_MM[1], FORK_BEND_MM), (FORK_LOW_MM[2], FORK_BEND_MM), ((far, FORK_LOW_MM[2][1]), 0),
        ((far, FORK_HIGH_MM[2][1]), 0), (FORK_HIGH_MM[2], FORK_BEND_MM), (FORK_HIGH_MM[1], FORK_BEND_MM), ((behind, high), 0),
        ((behind, high - deep), 0), ((start, high - deep), 0), ((start, inner_high), 0), ((square, inner_high), corner),
        ((square, inner_low), corner), ((start, inner_low), 0), ((start, low + deep), 0), ((behind, low + deep), 0),
    ]
    points, radii = zip(*side)
    body = _rounded("XZ", points, radii, 90, origin=(0, 14, 0))
    body = body.intersect(_rounded("XY", FORK_PLAN_MM, FORK_PLAN_RADII_MM, 120, origin=(0, 0, -40)))
    (y0, low, high), (y1, _, _) = FORK_FOOT_MM
    seen = [(14, -60), (14, 90), (-10, 90), (y0, high), (y1, FORK_FOOT_MM[1][2]), (y1, FORK_FOOT_MM[1][1]), (y0, low), (-10, -60)]
    body = body.intersect(_rounded("YZ", seen, [0, 0, 0, FORK_FOOT_BEND_MM, 0, 0, FORK_FOOT_BEND_MM, 0], 130, origin=(-20, 0, 0))).clean()

    def on_square(p):
        if not (p.x < square + 0.01 and inner_low - 0.02 < p.z < inner_high + 0.02):
            return False
        above, below = inner_high - corner, inner_low + corner
        if p.x > square - corner and not below <= p.z <= above:
            return abs(np.hypot(p.x - (square - corner), p.z - (above if p.z > above else below)) - corner) < 0.02
        return min(abs(p.z - inner_low), abs(p.z - inner_high), abs(p.x - square)) < 0.02

    def rim(sign):
        """The square's edges on one side of the arms, without those that run across them."""
        across = lambda e: np.ptp([p.x for p in e]) < 0.02 and np.ptp([p.y for p in e]) > 5
        return lambda e: all(map(on_square, e)) and e[2].x > start + 0.1 and not across(e) and sign * (e[2].y + 5) > 0

    def outer(upper):
        def where(e):
            if max(p.y for p in e) < -44 or (e[0].z > 20) != upper:  # those lie in the seat
                return False
            if min(p.x for p in e) < 12:
                return all(p.z > _fork_line(FORK_HIGH_MM, p.x) - 1 if upper else p.z < _fork_line(FORK_LOW_MM, p.x) + 1 for p in e)
            return all(p.z > inner_high + 1 if upper else p.z < inner_low - 1 for p in e)

        return where

    for name, radius, where in (
        ("fork, inside", FORK_EDGE_MM, rim(1)), ("fork, inside below", FORK_EDGE_MM, rim(-1)),
        ("horn arm", FORK_EDGE_MM, outer(False)), ("idler arm", FORK_HIGH_EDGE_MM, outer(True)),
    ):
        body = _round_edges(name, body, radius, where)
    swing = [(14, SWING_LOW_MM[0][1]), *SWING_LOW_MM, *reversed(SWING_HIGH_MM), (14, SWING_HIGH_MM[0][1])]
    swept = _rounded("YZ", swing, [0, 8, 20, 0, 0, 20, 8, 0], square - start - 1, origin=(start + 1, 0, 0))
    rounded = _round_edges("swing", swept, SWING_EDGE_MM, lambda e: all(abs(p.x - square) < 0.01 and not 0 < p.z < 40 for p in e))
    # beside the web's own rounded edges, which come later, the two would meet in a point
    corners = [
        body.intersect(swept.cut(rounded)).intersect(_box(0, square + 1, -100, -19, *ends)).fuse(_box(square - 0.4, square + FORK_EDGE_MM + 0.5, SWING_END_MM - SWING_CORNER_MM, -19, *full))
        for ends, full in (((-100, inner_low), (inner_low - 3, inner_low)), ((inner_high - 3.5, 100), (inner_high - 3.5, inner_high)))
    ]
    return body.cut(swept), corners


def _fork_ends(fork):
    """Cut the fork back at the round ends: there it stays under the donor's own surface and fills its rounded rim, and beside them it laps 1 mm into the donor."""
    disc = cq.Solid.makeCylinder(12.3, 200, cq.Vector(0, 0, -100))  # just beyond the round end
    (start, near), inner_high = FORK_START_MM, PLATE_HIGH_MM[0]
    for x, z0, z1, rim in (
        (start, FORK_LOW_MM[0][1] + 1, 20, FORK_RIM_LOW_MM), (near, 20, FORK_HIGH_MM[0][1] - 1, FORK_RIM_HIGH_MM), (start, 20, inner_high, FORK_RIM_HIGH_MM)
    ):
        away = _box(-20, x, -30, 30, z0, z1).cut(disc.intersect(_box(-20, 20, -20, 20, *rim)))
        if z0 < 0:
            for side in (-1, 1):
                away = away.cut(_box(FORK_NECK_MM[0], x + 1, *sorted((side * FORK_NECK_MM[1], side * 40)), z0 - 1, PLATE_LOW_MM[1]))
        fork = fork.cut(away)
    return fork


def _fork_hubs():
    """Rounded corners between the two round ends and the arms' inner faces."""
    hub, radius, half = FORK_HUB_MM
    for z, side in ((PLATE_LOW_MM[1], 1), (PLATE_HIGH_MM[0], -1)):
        ring = cq.Solid.makeCylinder(hub + radius, radius + 0.5, cq.Vector(0, 0, z - 0.5 * side), cq.Vector(0, 0, side))
        ring = ring.cut(cq.Solid.makeCylinder(hub - 0.5, 20, cq.Vector(0, 0, z - 10)))
        ring = ring.cut(cq.Solid.makeTorus(hub + radius, radius, cq.Vector(0, 0, z + side * radius), cq.Vector(0, 0, 1)))
        yield ring.intersect(_box(0, 30, -half, half, z - 10, z + 10))


def _fork_dips():
    """What the gripper's way takes off the web's forward corner, above and below."""
    for z, x, y in FORK_DIPS_MM:
        out = 1 if z > 20 else -1
        full = out * 1.75 + z
        far = z + 20 * out
        along = _rounded("XZ", [(x - FORK_DIP_RUN_MM, full), (x, z), (130, z), (130, far), (x - FORK_DIP_RUN_MM, far)], [0] * 5, 100, origin=(0, 30, 0))
        yield along.intersect(_rounded("YZ", [(y - FORK_DIP_RUN_MM, full), (y, z), (30, z), (30, far), (y - FORK_DIP_RUN_MM, far)], [0] * 5, 200))


def _fork_hole():
    """The space behind the web, for the roll servo and its plugs, in two prisms: down to the seat, and through the web's far side."""
    x, y, (z0, z1), (beside, below) = FORK_HOLE_X_MM, FORK_HOLE_Y_MM, FORK_HOLE_Z_MM, FORK_HOLE_RADII_MM
    yield _rounded("YZ", [(y, z0), (y, z1), (-42.4, z1), (-42.4, z0)], [below, below, 0, 0], 100, origin=(30, 0, 0))
    z0, z1 = z0 - 0.2, z1 + 0.2  # its floor not flush with the other's: two bends that end in one point leave a crack in the mesh
    yield _rounded("XZ", [(x, z0), (130, z0), (130, z1), (x, z1)], [beside, 0, 0, beside], 70, origin=(0, 27.6, 0))


def _fork_feet():
    """The slopes in which the two arms run out on the seat's sides, and the rounded corners inside the arms where they reach it."""
    ((y, low, high), (y1, low1, high1)), (x0, x_end, x1), y0 = FORK_FOOT_MM, FORK_FOOT_X_MM, FORK_FOOT_FROM_MM
    plan = _rounded("XY", [(x0, y0), (x1, y0), (x1, y1), (x_end, y1)], [0] * 4, 200, origin=(0, 0, -100))
    for start, end, inside in ((low, low1, 1.0), (high, high1, -1.5)):
        start += (end - start) * (y0 - y) / (y1 - y)
        yield _rounded("YZ", [(y0, start), (y1, end), (y1, end + inside), (y0, end + inside)], [0] * 4, x1 - x0, origin=(x0, 0, 0)).intersect(plan)
    (y, *faces), radius, (x0, x1) = FORK_ROOT_MM
    for z, side in zip(faces, (1, -1)):
        block = _box(x0, x1, y - 0.5, y + radius, min(z - 0.5 * side, z + radius * side), max(z - 0.5 * side, z + radius * side))
        yield block.cut(cq.Solid.makeCylinder(radius, 200, cq.Vector(0, y + radius, z + radius * side), cq.Vector(1, 0, 0)))


def _cable_clip():
    """The donor's cable clip, turned onto the sloping outer face of the idler-side arm."""
    clip = _turned_under_arm().intersect(_box(*CLIP_BOX_MM))
    (x0, z0), (x1, z1), _ = FORK_HIGH_MM
    lean = -np.degrees(np.arctan2(z1 - z0, x1 - x0))
    clip = clip.moved(cq.Location(cq.Vector(-CLIP_AT_MM, 0, -CLIP_BASE_MM)))
    clip = clip.moved(cq.Location(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), lean))
    return clip.moved(cq.Location(cq.Vector(CLIP_AT_MM, 0, _fork_line(FORK_HIGH_MM, CLIP_AT_MM)))).Solids()


def forearm_link():
    """Elbow-to-forearm-roll link: the SO-101 round ends on the elbow horns, the under arm's fork and web, the SO-101 seat for the roll servo."""
    frame = roll_servo_frame()
    pocket = _servo_seat(frame)
    fork, corners = _fork_body()
    for space in _fork_hole():
        fork = fork.cut(space)
    x, y, radius = FORK_HOLE_X_MM, FORK_HOLE_Y_MM, FORK_HOLE_RADII_MM[1]
    fork = _round_edges(
        "web", fork, HOLE_EDGE_MM,
        lambda e: all(abs(p.y - y) < 0.02 or (y - radius - 0.1 < p.y < y and abs(p.x - x) < 8) for p in e),
    )
    fork = _join("fork", _fork_ends(fork), *corners)
    # Where the leaning inner faces meet the outer ones, no feather edge is left.
    face = FORK_SQUARE_MM[0]
    fork = fork.cut(_rounded("XY", [(-20, -100), (face, -100), (face, SWING_END_MM), (-20, SWING_END_MM)], [0, 0, SWING_CORNER_MM, 0], 300, origin=(0, 0, -100)))
    for piece in (*_fork_feet(), *_fork_hubs()):
        fork = fork.fuse(piece).clean()
    for dip in _fork_dips():
        fork = fork.cut(dip)
    for x, y in HORN_HOLES_MM:
        fork = fork.cut(cq.Solid.makeCylinder(HORN_BORE_RADIUS_MM, 65, cq.Vector(x, y, -60))).cut(cq.Solid.makeCylinder(HORN_BORE_RADIUS_MM, 85, cq.Vector(x, y, 35)))
    fork = fork.cut(cq.Solid.makeCylinder(CENTRE_BORE_RADIUS_MM, 65, cq.Vector(0, 0, -60)))
    for low, high in stock.SERVO_CONNECTORS:
        fork = fork.cut(stock.moved(_box(*(v for pair in zip(low, high) for v in pair)), frame))
    # In front of the seat the arms stay out of its band. Over it they lap 0.25 mm into its two plates.
    box = pocket.BoundingBox()
    fork = fork.cut(_box(40, SEAT_FROM_MM, box.ymin - 1, box.ymax - 0.1, box.zmin + 0.25, box.zmax - 0.25))
    fork = fork.cut(_box(SEAT_FROM_MM, 160, box.ymin - 1, box.ymax - 0.1, *SEAT_LAP_Z_MM))
    return _join("forearm link", pocket, _join("fork", fork, *_cable_clip()), *_elbow_roots())


# --- forearm-roll-to-wrist link, in the frame of forearm_roll_linkage ------------------
# The origin is on the roll axis, z along it, away from the roll servo. The screw face of
# the servo's horn is at z = 0. The wrist-flex servo lies across the axis with its tail over it.
ROLL_HORN_FACE_MM = 0.0  # the horn's screw face; only its centre hub reaches z = 1.5, into the cheek's recess
ROLL_SEAT_BORE_MM = (6.0, 11.8)  # centre and length along z of the screw passages in the seat
# The forearm link's pocket reaches 8.2 mm past the roll joint's plane, 16.3 mm from the
# axis. The seat turns inside it, so the arm between the round end and the servo's seat keeps
# to the round end's own radius that far up and widens above.
# The arm has the stock arm's shape: it leaves the round end at its width, flares into the
# seat's full width, leans back under the servo's tail, is rounded on its edges and hollow, with
# one rounded hole through it. The hole shares its space with the driver's four bores.
WRIST_ARM_FROM_MM = 7.0  # inside the round end, which is 12.5 mm deep
WRIST_ARM_TO_MM = 36.0  # inside the seat's floor
WRIST_FRONT_MM = ((12.0, 15.0, 12.0), (22.0, 33.0, 6.0))  # (half-width, z, radius) of the flare's two bends, seen along x
WRIST_BACK_MM = ((-11.8, 19.0, 12.0), (-19.0, 33.0, 5.0))  # (x, z, radius) of the bends of the edge under the tail, seen along y
WRIST_NOSE_MM = ((11.8, 14.0, 8.0), (10.2, 27.0, 8.0))  # and of the opposite edge
WRIST_CONE_MM = (12.0, 10.0, 1.2)  # radius of the round end, the z up to which the arm keeps to it, and the rise per mm outward above
WRIST_EDGE_MM = 3.0
WRIST_HOLE_MM = (9.5, 14.5, 32.0, 7.0)  # half-width, z from, z to, corner radius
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


def _wrist_arm():
    """The hollow arm between the round end and the servo's seat: a flare seen from the front, a lean seen from the side."""
    foot, head = WRIST_ARM_FROM_MM, WRIST_ARM_TO_MM
    (narrow, z0, r0), (wide, z1, r1) = WRIST_FRONT_MM
    right = [(narrow, foot), (narrow, z0), (wide, z1), (wide, head)]
    arm = _rounded("YZ", right + [(-y, z) for y, z in reversed(right)], [0, r0, r1, 0, 0, r1, r0, 0], 80, origin=(-40, 0, 0))
    (b0, bz0, br0), (b1, bz1, br1) = WRIST_BACK_MM
    (n0, nz0, nr0), (n1, nz1, nr1) = WRIST_NOSE_MM
    side = [(b0, foot), (n0, foot), (n0, nz0), (n1, nz1), (n1, head), (b1, head), (b1, bz1), (b0, bz0)]
    arm = arm.intersect(_rounded("XZ", side, [0, 0, nr0, nr1, 0, 0, br1, br0], 80, origin=(0, 40, 0))).clean()
    long_edge = lambda e: max(p.z for p in e) < head - 0.01 and min(p.z for p in e) > foot - 0.01 and abs(e[0].z - e[-1].z) > 1
    arm = _round_edges("wrist arm", arm, WRIST_EDGE_MM, long_edge)
    radius, straight, rise = WRIST_CONE_MM
    top = straight + 45 * rise
    cone = cq.Workplane("XZ").polyline([(0, foot), (radius, foot), (radius, straight), (radius + 45, top), (0, top)]).close().revolve(360, (0, 0, 0), (0, 1, 0)).val()
    half, low, high, corner = WRIST_HOLE_MM
    hole = _rounded("YZ", [(-half, low), (half, low), (half, high), (-half, high)], [corner] * 4, 80, origin=(-40, 0, 0))
    arm = arm.intersect(cone).clean().cut(hole)
    for x, y in HORN_HOLES_MM:  # over the round end's own recesses, whose shoulders the screw heads sit on
        arm = arm.cut(cq.Solid.makeCylinder(ROLL_BORE_RADIUS_MM, 100, cq.Vector(x, y, 0)))
    return arm


def wrist_link():
    """Forearm-roll-to-wrist link: an SO-101 round end on the roll horn, a flared hollow arm, the SO-101 seat for the wrist servo."""
    # The round end turned over: its horn face on the roll horn, the arm beyond it.
    seat = stock.moved(_horn_cheek(), _frame([0, 0, ROLL_HORN_FACE_MM], [0, 1, 0, 0]))
    frame = wrist_servo_frame()
    link = _join("wrist link", _servo_seat(frame), _wrist_arm(), seat)
    top = ROLL_DRIVER_PATH_MM[0] + ROLL_DRIVER_PATH_MM[1] / 2 + 10
    for x, y in HORN_HOLES_MM:
        link = link.cut(cq.Solid.makeCylinder(ROLL_BORE_RADIUS_MM, top - ROLL_BORE_FROM_MM, cq.Vector(x, y, ROLL_BORE_FROM_MM)))
    for low, high in stock.SERVO_CONNECTORS:
        link = link.cut(stock.moved(_box(*(v for pair in zip(low, high) for v in pair)), frame))
    return _join("wrist link", link)


# --- neck socket mount, in the trunk frame ---------------------------------------------
# The socket in the trunk top that held the Duck's neck servo: floor at z = 54.9, side
# walls 16.1 mm either side of the middle, up to z = 72.5, a back wall at x = -11.4.
PLUG_X_MM = (-11.2, 15.5)
PLUG_HALF_MM = 15.9
PLUG_Z_MM = (55.3, 73.0)  # its underside stays 0.4 mm off the socket's floor, so that the saddle lies on the block first: pushed there, the floor cracks (TRUNK_BRACKETS.md)
PLUG_TOP_MM = 74.0  # the plug runs on into the upright
# Both side walls of the socket are recessed in the middle, 1.1 and 1.9 mm deep and open at the top. A pad on each side of the
# plug fills its recess with the plug's own 0.2 mm to spare: (side, x from, to, outer |y|, z from). A sideways fall
# presses the plug on these walls, and without the pads only on a few narrow strips of them (saddle_loads.py).
PLUG_PADS_MM = ((1, -5.7, 7.65, 17.0, 55.3), (-1, -7.95, 9.95, 17.8, 60.5))
PLUG_PAD_TOP_MM = 82.0  # inside the flare of the upright
PLUG_TAB_MM = 4.9  # depth over which a neck screw holds, in the hand calculation of strength.py
PILOT_TO_MM = 8.6  # half-width at which the pilot holes end: an M2 x 10 screw's tip reaches 9.6 mm from the middle
NECK_PILOT_RADIUS_MM = 0.9  # an M2 screw cuts its own thread
NECK_SCREW_ROWS_MM = (57.27, 61.02)  # either row may be the one a wall uses
# The upright is one hollow body like the stock SO-101 links: as deep and as wide as the room
# allows, bends rounded, long edges rounded, printed with walls and infill. Side profile, (x, z):
# straight up from the plug, then leaning back to a neck beside the yaw servo's tail. The shoulder stage
# hooks under that servo at z 131 to 144. Over its whole turn, 108 degrees either way, it stays in front of
# x = -24.4 within the neck's width. Its back leans on out to the holder's rear wall.
HOLDER_ROOM_Z_MM = (146.6, 171.6)  # between the shoulder stage's two arms, which reach z 145.1 from below and z 173.1 from above
HOLDER_REAR_MM = -65.05  # just outside the donor's rear wall
NECK_FRONT_MM = -30.0
UPRIGHT_PROFILE_MM = [
    (15.5, 71.0),
    (15.5, 84.0),
    (NECK_FRONT_MM, 122.4),
    (NECK_FRONT_MM, HOLDER_ROOM_Z_MM[0] + 1.0),
    (HOLDER_REAR_MM, HOLDER_ROOM_Z_MM[0] + 1.0),
    (-62.0, 125.8),
    (-11.2, 88.0),
    (-11.2, 71.0),
]
UPRIGHT_BENDS_MM = (0, 14.0, 12.0, 0, 0, 10.0, 0, 0)  # radii at those corners
UPRIGHT_HALF_MM = 15.9  # in the socket
# Above the socket walls (z = 72.5) the body flares to 20 mm, and above the trunk's cover, whose
# opening is 43 mm across, to 22 mm: (z, half-width). It flares slowly, because the layers lie
# square to y and a step there pulls them apart in a fall.
UPRIGHT_FLARE_MM = ((75.0, UPRIGHT_HALF_MM), (87.0, 20.0), (126.0, 20.0), (134.0, 22.4), (142.0, 24.0), (HOLDER_ROOM_Z_MM[0], 24.0))
UPRIGHT_FLARE_BENDS_MM = (8.0, 28.0, 25.0, 25.0, 25.0, 0)
UPRIGHT_FRONT_EDGE_MM = 3.0  # radius of the front's long edges; the plug below keeps its square corners, which bear on the socket
UPRIGHT_REAR_EDGE_MM = 2.0
# The SO-101 base holder is kept whole: the horseshoe round the servo, its two high ears and its
# rear wall. Only the slot for the base's electronics cover, outside on that wall, is filled in. The mount can hold it only from
# behind: the shoulder stage turns round the servo with one arm over the holder, one arm under it
# and a spine in front. Like a stock SO-101 link, whose body runs into its servo holder at full
# width, the body behind the servo spreads round the holder's rear as one rounded box, where the
# stage never comes: between the stage's arms (HOLDER_ROOM_Z_MM), or in the sector behind the servo.
BACK_SECTOR_DEG = 42.0  # either side of straight back; the stage's spine turns to 134 degrees from the front
COLLAR_HALF_MM = 24.0
COLLAR_FRONT_MM = -25.0  # forward of this the holder's walls step in to grip the servo
COLLAR_EDGE_MM = 3.0  # radius of the box's top and rear edges
HOLDER_INNER_HALF_MM = 14.34  # the holder walls' inside faces: the collar fills behind each wall right up to it
HOLDER_TOP_MM = 181.75  # just over the donor's ears
REAR_TOP_MM = 183.3  # the rear wall alone: over the slot for the servo's shaft it was 2.5 mm thin
HOLDER_REAR_INNER_MM = -60.2  # the inside of its rear wall
# The yaw servo is held as in the stock arm, by four M2 screws: two into its back face, from
# below, and two into its horn face, from above. The STS3215 has the tapped holes near the tail.
# For the upper two a bridge joins the holder's ears over the tail. With that bridge the servo can
# no longer come in from above. It slides in from behind along its length, as into the seats of
# the other two parts, without its horn: through a window in the rear wall, nose first.
YAW_SERVO_HOLES_MM = [(-20.30, 10.27), (-20.30, -10.27)]  # in the servo's frame, in its back face
YAW_SERVO_TOP_HOLES_MM = [(-16.58, 10.25), (-16.58, -10.25)]  # in its horn face
YAW_SERVO_BACK_FACE_MM = -15.9
YAW_SERVO_HORN_FACE_MM = 15.9
YAW_SERVO_GAP_MM = 0.1  # from shelf and bridge to the servo's two faces
SHELF_MM = 2.9  # below the servo's back face, the shelf that stands proud under its tail
SHELF_SCREW_MM = 4.9  # of plastic between the servo's back face and each lower screw's head
BRIDGE_X_MM = (-44.0, -23.9)  # over the servo's tail
BRIDGE_ROOT_MM = 5.0  # radius of the inside corners of the opening behind it
BRIDGE_FROM_MM = 174.2 + YAW_SERVO_GAP_MM  # above the servo's horn face
BRIDGE_SCREW_MM = 2.9  # of plastic between the servo's horn face and each upper screw's head
BRACKET_FROM_MM = 118.0  # the bracket under the tail starts at this z, inside the upright, so that no slot is left under it
SHELF_X_MM = (-36.5, -29.2)  # the servo's back is flat only this far from the tail; then its cover stands proud
BRACKET_FRONT_MM = -26.0  # below the shelf the bracket reaches further forward, under that cover
# Below the turning stage's sweep (z = 131) the bracket is as wide as the upright, and it narrows to the shelf at 45 degrees.
BRACKET_FLARE_MM = ((125.0, 20.0), (129.5, 15.5))  # (z, half-width)
BRACKET_FOOT_MM = ((-26.0, 125.0), (-18.0, 112.5))  # (x, z): its front runs out onto the upright's slope
SHELF_HALF_MM = 15.5
SERVO_SCREW_RADIUS_MM = 1.2
SERVO_HEAD_RADIUS_MM = 2.25  # the screw's head and the driver go up this bore
# The servo's way in, without its horn: (half-width, z from, z to, the x it runs to). The case, 24.6 mm
# wide, with 0.6 mm to spare a side behind its place; the raised cover on its back; the idler's disc;
# the two plugs; the cover round the output shaft; and the shaft.
SERVO_WAY_MM = (
    (12.9, 141.9, 174.6, -34.0),
    (12.72, 142.4 - YAW_SERVO_GAP_MM, BRIDGE_FROM_MM, -20.0),
    (10.3, 140.4, BRIDGE_FROM_MM, -20.0),
    (8.95, 138.3, 150.0, -20.0),
    (8.0, 170.0, 177.0, -20.0),
    (4.5, 170.0, 179.2, -20.0),
)
# Behind its place the way is 0.5 mm wider than the servo below and 0.4 mm above, so that it slides in loosely. At the servo's place
# floor and roof stand YAW_SERVO_GAP_MM from its two faces, where the four screws pull it: this is how far that narrowing takes.
SERVO_WAY_RAMP_MM = 1.0
SERVO_SEAT_ROUND_MM = 1.0  # radius of the four long corners of that place
SERVO_SEAT_CORNER_MM = ((12.1, 143.25), (12.1, 173.35))  # y and z of the same rounds moved outward there, because the servo's own edge is sharp near its tail
SERVO_WAY_ROUND_MM = ((9.5, 145.3, 5.0), (8.25, 139.0, 1.0))  # y, z and radius of a round groove along each lower corner, and along those of the idler's disc: sharp corners there were the mount's weakest places
SERVO_WAY_TOP_ROUND_MM = ((12.0, 173.7, 1.4), (3.8, 178.5, 1.0))  # the same along its upper corners, and along the slot for the shaft
SERVO_WAY_REAR_ROUND_MM = (10.8, 172.6, 3.2, -46.0)  # wider along the upper corners of the window in the rear wall, up to this x
SERVO_WAY_EDGES_MM = ((-90.0, -34.0, 9.25, 139.0, 141.0), (-59.5, -46.0, 14.0, 172.6, 176.0))  # x from, to, half-width and z: plain steps in place of the thin lips the grooves would leave beside the disc's way and the top opening
# The stock holder stands 1.8 mm off the servo's sides. The mount fills that to the width of the servo's way in, from its rear to
# where the holder closes on the servo's nose: x from, to, |y| from, and the holder wall's own z from, to in front of the collar.
HOLDER_LINING_MM = (-62.0, 4.0, 12.9, 150.6, 170.1)
# The Duck's shell (body_middle_top) is lowered over the fitted mount; its opening is
# y -25.0 to 25.0. The stock holder's left wall bulged to y 25.3, 0.30 mm beyond it, so
# the mount is trimmed to this half-width, where its right side already was: 1.0 mm a
# side for a straight move (spikes/mount_access, BUILD_PLAN section 4). Only the outer
# rounding of the holder's left wall is cut: at least 6.5 mm of wall stay outside the servo.
SHELL_PASS_HALF_MM = 24.0


def _yaw_servo_screws(holes, face):
    """Where the screws enter the yaw servo: trunk frame, on its back or its horn face."""
    frame = stock.placement("shoulder_yaw_case")
    return [tuple(float(v) for v in (frame @ [x, y, face, 1.0])[:3]) for x, y in holes]


YAW_SERVO_SCREWS_MM = _yaw_servo_screws(YAW_SERVO_HOLES_MM, YAW_SERVO_BACK_FACE_MM)  # the two from below
YAW_SERVO_TOP_SCREWS_MM = _yaw_servo_screws(YAW_SERVO_TOP_HOLES_MM, YAW_SERVO_HORN_FACE_MM)  # the two from above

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
SADDLE_HALF_MM = 17.0  # outside the driver's paths to the two shelf screws, which pass through it
SADDLE_ROOT_MM = ((-14.0, 19.8), (-36.0, SADDLE_HALF_MM))  # (x, half-width): as wide as the upright where it leaves it
HOOK_MM = 7.0  # thickness, front to back
HOOK_TO_MM = 79.8  # the hook's lower end
HOOK_LEAD_MM = 1.2  # 45 degree lead-in at that end
HOOK_RIBS_MM = ((-12.0, -4.0), (4.0, 12.0))  # y; 8 mm wide, so that the hook's root behind each is not pulled in one spot
HOOK_RIB_GAP_MM = 0.07  # between the ribs and the block
# Its underside in front runs along the block's chamfer, this far above it, and is rounded where it leaves the plug and where it
# turns level: a fall bends the mount there. The larger radius asks for that distance, to clear the block's edge.
SADDLE_OVER_CHAMFER_MM = 2.45
SADDLE_UNDER_ROUND_MM = (9.0, 8.0)
SADDLE_REAR_MM = ((-66.0, 91.0), (-60.4, 104.0), (-58.4, 110.0), (-59.0, 116.0), (-61.2, 122.5), (-62.4, 128.0))  # the rear edge, curving into the upright's own
SADDLE_TOP_MM = ((104.0, SADDLE_HALF_MM), (122.0, 20.0))  # (z, half-width): over this height it widens to the upright, so that no notch is left where they meet
HOOK_CORNER_MM = 2.0  # radius of the round groove in the corner between saddle and hook, cut into the saddle more than into the hook
HOOK_CORNER_AT_MM = (1.7, -1.0)  # its middle, from that corner: x, z
HOOK_FACE_TOP_MM = 83.9  # the groove takes the hook's face above this; the ribs end here
HEEL_REAR_MM = -55.8  # and the saddle's underside behind this

# The trunk's two brackets, one a side of the saddle, mirror images of each other. The Duck's neck socket is thin-walled plastic that
# held a head. An arm that rocks with every step would crack it within minutes (TRUNK_BRACKETS.md). So the saddle's flat sides are
# screwed to a bracket each, and the bracket stands on the trunk's top plate, held by the four screws that hold the hip yaw servo
# under it: the arm's load goes round the socket into the servos' cases, which carry the robot's weight already.
BRACKET_SCREWS_MM = tuple((x, 94.5) for x in (-46.5, -37.5))  # x and z of the two that go into each side of the saddle, along y
BRACKET_PILOT_TO_MM = 10.4  # half-width at which their pilot holes end; an M2 x 10 reaches 10.6
HIP_SERVO_HOLES_MM = ((-51.75, -27.3), (24.8, 45.2))  # x, and y either side: upstream's holes in the plate over the hip yaw servos
BRACKET_GAP_MM = 0.1  # to the saddle's side; the screws draw it shut, for the bracket's own holes leave it room to slide
HIP_SERVO_PLUGS_MM = ((-35.5, -30.5), (26.0, 44.0), 93.6)  # where a hip yaw servo's two plugs stand up through the slot in the plate: x, y either side, and their top
BRACKET_SERVO_SCREWS_MM = tuple((x, y) for x in HIP_SERVO_HOLES_MM[0] for y in HIP_SERVO_HOLES_MM[1])
BRACKET_X_MM = (-57.5, -37.0, -35.6, -22.2)  # its rear end, the front of the block behind the plugs, the front of the upright, the front of the beam
BRACKET_FLARE_AWAY_MM = 2.4  # ahead of the upright the mount's flank spreads
BRACKET_BEAM_TO_MM = 24.9  # y of the beam's outer side, past the plugs
BRACKET_BEAM_TOP_MM = 96.0  # at its front
BRACKET_PAD_MM = (-29.5, 28.4)  # x and y to which the front screw's seat reaches
BRACKET_ARM_MM = (-29.5, 2.4)  # (rear x, height): a low arm ahead of the plugs, from the front inner screw to the fourth hole; the cables come out of the plugs above it
BRACKET_TOP_MM = 100.0
BRACKET_BASE_MM = 2.4  # under the outer screws' heads
BRACKET_SEAT_MM = 4.2  # under the inner screws' heads, beside the upright, where the arm pulls
BRACKET_UPRIGHT_MM = 7.0
BRACKET_SLOPE_TO_MM = 39.0  # y where the solid slope from the upright's top meets the base
BRACKET_OUTER_MM = 1.9  # from the outer screws' axis to its outer edge: the body's roof slopes in there
BRACKET_HOLE_RADIUS_MM = 1.15  # an M2 screw with room to slide
BRACKET_HEAD_RADIUS_MM = 2.4  # a head and the driver
BRACKET_INNER_SEAT_MM = (2.1, 1.0)  # radius of an inner screw's seat, and the radius its bore widens over from there: a sharp corner cracks (TRUNK_BRACKETS.md). It lets the driver lean outward by 10 degrees too, past the mount's holder overhead


def _base_holder():
    """The whole SO-101 base holder at the stock servo-to-holder transform, but for what the Duck's shell takes off its cable clip."""
    holder, servo = so101("base", "base_motor_holder_so101_v1"), so101("base", "sts3215_03a_v1")
    placed = stock.moved(params.donor("Base_motor_holder_SO101"), stock.placement("shoulder_yaw_case") @ np.linalg.inv(servo) @ holder)
    return _join("base holder", placed.intersect(_box(-100, 100, -SHELL_PASS_HALF_MM, SHELL_PASS_HALF_MM, 0, 300)))


def _seat_box(x0, x1, half, z0, z1):
    """The yaw servo's place, its four long corners rounded."""
    solid = cq.Workplane(obj=_box(x0, x1, -half, half, z0, z1))
    return solid.edges("|X").fillet(SERVO_SEAT_ROUND_MM - (SERVO_WAY_MM[0][0] - half)).val()


def _extrude_xz(points, half):
    """A side profile given as (x, z) points, extruded to both sides of y = 0."""
    return cq.Workplane("XZ").polyline(points).close().extrude(half, both=True).val()


def _flared(steps, z0, z1):
    """A slab as deep as needed, whose half-width follows the given (z, half-width) points."""
    side = [(steps[0][1], z0), *((half, z) for z, half in steps), (steps[-1][1], z1)]
    return cq.Workplane("YZ").polyline(side + [(-y, z) for y, z in reversed(side)]).close().extrude(200, both=True).val()


def _behind_servo(z0, z1):
    """The space that the turning shoulder stage never enters: the sector straight behind the servo."""
    x, y = (1000 * value for value in params.FRAME["shoulder_yaw"][0][:2])
    reach, spread = 150.0, np.radians(BACK_SECTOR_DEG)
    corners = [(x, y), (x - reach * np.cos(spread), y + reach * np.sin(spread)), (x - reach * np.cos(spread), y - reach * np.sin(spread))]
    return cq.Workplane("XY").workplane(offset=z0).polyline(corners).close().extrude(z1 - z0).val()


def _collar():
    """The body behind the servo: a rounded box round the holder's rear, open inside, with the bridge over the servo's tail."""
    (z0, z1), top, back, half = HOLDER_ROOM_Z_MM, HOLDER_TOP_MM, HOLDER_REAR_MM, COLLAR_HALF_MM
    lap = 6.0
    upright_edge = lambda e: all(abs(p.x - back) < 0.01 and abs(abs(p.y) - half) < 0.01 for p in e)
    low = _round_edges("collar", _box(back, COLLAR_FRONT_MM, -half, half, z0, z1), COLLAR_EDGE_MM, upright_edge)
    high = _box(back, BRIDGE_X_MM[1], -half, half, z1 - lap, top)
    high = _round_edges("holder's rear", high, COLLAR_EDGE_MM, lambda e: upright_edge(e) or all(abs(p.z - top) < 0.01 for p in e))
    high = high.cut(_box(COLLAR_FRONT_MM, 100, -100, 100, 0, z1))
    body = low.fuse(high).intersect(_behind_servo(z0 - 1, top + 1).fuse(_box(-100, UPRIGHT_PROFILE_MM[2][0], -half, half, z0 - 1, top + 1))).clean()
    inner = HOLDER_INNER_HALF_MM
    body = body.cut(_box(HOLDER_REAR_INNER_MM, 100, -inner, inner, z0 - 5, BRIDGE_FROM_MM))
    opening = _box(HOLDER_REAR_INNER_MM, BRIDGE_X_MM[0], -inner, inner, BRIDGE_FROM_MM - 1, top + 5)
    opening = _round_edges("opening", opening, BRIDGE_ROOT_MM, lambda e: all(min(abs(p.x - BRIDGE_X_MM[0]), abs(p.x - HOLDER_REAR_INNER_MM)) < 0.01 and abs(abs(p.y) - inner) < 0.01 for p in e))
    body = body.cut(opening)
    x0, x1, y, low_z, high_z = HOLDER_LINING_MM
    for side in (1, -1):
        for a, b, c, d in ((x0, COLLAR_FRONT_MM, z0, BRIDGE_FROM_MM + 0.2), (COLLAR_FRONT_MM - 1, x1, low_z, high_z)):
            body = body.fuse(_box(a, b, *sorted((side * y, side * (inner + 0.3))), c, d))
    ridge = _box(back, HOLDER_REAR_INNER_MM, -14.0, 14.0, top - 4, REAR_TOP_MM)
    ridge = _round_edges("rear wall's top", ridge, 1.5, lambda e: all(abs(p.z - REAR_TOP_MM) < 0.01 for p in e) or all(abs(abs(p.y) - 14.0) < 0.01 and abs(p.x - back) < 0.01 for p in e))
    return body.fuse(ridge).clean()


def _upright():
    """The body from the plug to the collar: the side profile and the flare with rounded bends, and rounded long edges."""
    base, top, wide = 60.0, 160.0, 40.0
    points = [(x, base if z < 72 else z) for x, z in UPRIGHT_PROFILE_MM]
    side = _rounded("XZ", points, UPRIGHT_BENDS_MM, 2 * wide, origin=(0, wide, 0))
    right = [(UPRIGHT_FLARE_MM[0][1], base), *((half, z) for z, half in UPRIGHT_FLARE_MM), (UPRIGHT_FLARE_MM[-1][1], top)]
    bends = [0, *UPRIGHT_FLARE_BENDS_MM, 0]
    flare = _rounded("YZ", right + [(-y, z) for y, z in reversed(right)], bends + bends[::-1], 200, origin=(-120, 0, 0))
    body = side.intersect(flare).clean()
    front, foot, neck = UPRIGHT_PROFILE_MM[1], UPRIGHT_PROFILE_MM[6], UPRIGHT_PROFILE_MM[2]
    rear = UPRIGHT_PROFILE_MM[5]

    def off(p, a, b):
        """How far a point lies from the line through two corners of the side profile."""
        return abs((p.x - a[0]) * (b[1] - a[1]) - (p.z - a[1]) * (b[0] - a[0])) / np.hypot(b[0] - a[0], b[1] - a[1])

    one_side = lambda e: min(p.y for p in e) * max(p.y for p in e) > 0 and min(abs(p.y) for p in e) > 14
    along_rear = lambda e: off(e[2], rear, foot) < 0.05 or (e[2].x < -55 and e[2].z > 118)
    along_front = lambda e: (e[2].x > 11.5 and e[2].z < 90) or abs(e[2].x - neck[0]) < 0.05 or (e[2].x > neck[0] - 0.5 and off(e[2], front, neck) < 3)
    body = _round_edges("upright's front", body, UPRIGHT_FRONT_EDGE_MM, lambda e: one_side(e) and e[2].z > 74 and along_front(e) and not along_rear(e))
    return _round_edges("upright's rear", body, UPRIGHT_REAR_EDGE_MM, lambda e: one_side(e) and along_rear(e))


# The mount's most stressed places are inside corners (STRENGTH.md), and three are rounded,
# each as large as the room allows:
# - where each holder wall leaves the collar's front face (x = COLLAR_FRONT_MM): the collar's
#   side edge is 2.6 mm beyond the wall's outer face. Below the wall the fillet stops above the
#   collar's floor; above, the collar's top cuts it flat;
# - where the collar's floor meets the upright below it: 3.6 mm at the front, 1.9 mm at the sides,
#   where the collar reaches 2 mm beyond the upright;
# - along the two lower corners of the servo's way in (SERVO_WAY_ROUND_MM).
HOLDER_WALL_MM = (17.0, 20.76, 150.3, 170.3)  # a holder wall at the collar's face: y from, y to, z from, z to
HOLDER_WALL_SLOPE = 0.125  # its outside closes in by this much per mm towards the front
HOLDER_ROOT_FILLET_MM = 2.4
HOLDER_WEB_X_MM = (-20.0, -5.0)  # the webs under the walls run out between these x
HOLDER_ROOT_LONG_MM = 5.0  # its reach along the wall
COLLAR_FLOOR_FILLET_MM = (3.6, 1.9)  # at the upright's front face, at its sides
BEHIND_SERVO_MM = -37.5  # the servo's tail ends at x = -34.2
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
    y0, y1, _, z1 = HOLDER_WALL_MM
    z0 = HOLDER_ROOM_Z_MM[0] + 0.6  # down to the web under the wall
    r = HOLDER_ROOT_FILLET_MM
    long = HOLDER_ROOT_LONG_MM
    steps = [(-0.4, r)] + [(long - long * np.cos(a), r - r * np.sin(a)) for a in np.radians(np.linspace(0, 90, 10))] + [(long + 0.4, 0.0)]
    for side in (1, -1):
        sections = []
        for u, grow in steps:
            outer = y1 - HOLDER_WALL_SLOPE * u
            plane = cq.Workplane("YZ", origin=(COLLAR_FRONT_MM + u, 0, 0)).center(side * (y0 + outer) / 2, (z0 + z1) / 2)
            wall = plane.rect(outer - y0, z1 - z0).val().offset2D(-1.0, "arc")[0].offset2D(1.0, "arc")[0]  # its corners are rounded 1 mm
            sections.append(wall.offset2D(grow, "arc")[0] if grow > 1e-6 else wall)
        root = cq.Solid.makeLoft(sections, False)
        inside = (HOLDER_INNER_HALF_MM, COLLAR_HALF_MM) if side > 0 else (-COLLAR_HALF_MM, -HOLDER_INNER_HALF_MM)
        yield root.intersect(_box(COLLAR_FRONT_MM - 1, COLLAR_FRONT_MM + long + 1, *inside, *HOLDER_ROOM_Z_MM))


def _quarter(r, steps=10):
    """(distance from the face, growth) along a fillet of radius r, from the face to the member and 0.4 mm past each end."""
    return [(-0.4, r)] + [(r - r * np.cos(a), r - r * np.sin(a)) for a in np.radians(np.linspace(0, 90, steps))] + [(r + 0.4, 0.0)]


def _grown(r, d):
    """A fillet of radius r grows the member by this much at distance d from the face."""
    return r if d <= 0 else (0.0 if d >= r else r - np.sqrt(r * r - (r - d) ** 2))


def _collar_floor_fillet():
    """Round the corner under the collar's floor, all round the upright: sections of the upright grown toward the floor, lofted."""
    front_r, side_r = COLLAR_FLOOR_FILLET_MM
    back, front = min(x for x, _ in UPRIGHT_PROFILE_MM) + 3.0, NECK_FRONT_MM  # inside the upright's rounded back edges, and its front face under the collar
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
    inner = HOLDER_LINING_MM[2]
    return root.cut(_box(BEHIND_SERVO_MM, 100, -inner, inner, 0, 300))


def _shelf_corner_fillets(middle, seat):
    """Round the inside corners where the shelf's sides meet the upright's vertical front face, up to the shelf's top."""
    r, face = SHELF_CORNER_FILLET_MM, UPRIGHT_PROFILE_MM[2][0]
    z0, z1 = SHELF_CORNER_FROM_MM, seat - SHELF_MM  # above, the shelf is no longer than the neck
    for side in (1, -1):
        y = middle + side * SHELF_HALF_MM
        corner = _box(face - 0.2, face + r, min(y, y + side * r), max(y, y + side * r), z0, z1)
        yield corner.cut(cq.Solid.makeCylinder(r, z1 - z0 + 2, cq.Vector(face + r, y + side * r, z0 - 1)))


def _saddle():
    """The part of the mount that sits on the trunk's block and hooks behind it, and the hook's two contact ribs."""
    bottom, inner = BLOCK_TOP_MM + SADDLE_GAP_MM, BLOCK_REAR_MM - SADDLE_GAP_MM
    back, root, outer = PLUG_X_MM[0], PLUG_X_MM[0] + 1.0, inner - HOOK_MM  # it starts 1 mm inside the upright
    chamfer = lambda z: BLOCK_CHAMFER_X_MM + BLOCK_TOP_MM - z + np.sqrt(2) * SADDLE_OVER_CHAMFER_MM  # x of the underside over the chamfer
    foot = BLOCK_TOP_MM + BLOCK_CHAMFER_X_MM - back + np.sqrt(2) * SADDLE_OVER_CHAMFER_MM  # z where it meets the plug
    end = SADDLE_REAR_MM[-1]
    points = [
        (root, 73.0), (back, 73.0), (back, foot), (chamfer(bottom), bottom), (inner, bottom), (inner, HOOK_TO_MM + HOOK_LEAD_MM), (inner - HOOK_LEAD_MM, HOOK_TO_MM),
        (outer, HOOK_TO_MM), *SADDLE_REAR_MM, (end[0] + 4.0, end[1] + 1.0), (root, 89.0),
    ]
    radii = [0, 0, *SADDLE_UNDER_ROUND_MM] + [0] * (len(points) - 4)
    (x0, wide), (x1, narrow) = SADDLE_ROOT_MM
    outline = [(root, wide), (x0, wide), (x1, narrow), (outer - 1, narrow)]
    outline += [(x, -y) for x, y in reversed(outline)]
    whole = _rounded("XZ", points, radii, 2 * wide, origin=(0, wide, 0))
    body = whole.intersect(cq.Workplane("XY").workplane(offset=60).polyline(outline).close().extrude(80).val())
    body = body.fuse(whole.intersect(_flared(SADDLE_TOP_MM, SADDLE_TOP_MM[0][0] - 1, end[1] + 2))).clean()
    body = body.cut(cq.Solid.makeCylinder(HOOK_CORNER_MM, 80, cq.Vector(inner + HOOK_CORNER_AT_MM[0], -40, bottom + HOOK_CORNER_AT_MM[1]), cq.Vector(0, 1, 0)))
    body = body.intersect(_flared(UPRIGHT_FLARE_MM, 60.0, UPRIGHT_FLARE_MM[-1][0] + 1))
    ribs = [_box(inner - 0.5, BLOCK_REAR_MM - HOOK_RIB_GAP_MM, y0, y1, HOOK_TO_MM + HOOK_LEAD_MM, HOOK_FACE_TOP_MM) for y0, y1 in HOOK_RIBS_MM]
    return body, *ribs


def _servo_way():
    """The space the yaw servo passes on its way in from behind, without its horn."""
    (_, z0, z1, end), (half, floor, roof, seat_end) = SERVO_WAY_MM[:2]
    end_wide = end - 1.0
    yield _seat_box(-90, seat_end, half, floor, roof)
    for wide, low, high, to in (SERVO_WAY_MM[0], *SERVO_WAY_MM[2:]):
        yield _box(-90, to, -wide, wide, low, high)
    narrowing = [(end - 0.5, z0), (end, z0), (end + SERVO_WAY_RAMP_MM, floor), (end + SERVO_WAY_RAMP_MM, roof), (end, z1), (end - 0.5, z1)]
    yield _extrude_xz(narrowing, half - SERVO_SEAT_ROUND_MM)
    ends = (SERVO_WAY_MM[0], SERVO_WAY_MM[0], SERVO_WAY_MM[0], SERVO_WAY_MM[5])  # the second ends before the lower screws
    for (y, z, radius), (*_, end) in zip(SERVO_WAY_ROUND_MM + SERVO_WAY_TOP_ROUND_MM, ends):
        for side in (1, -1):
            yield cq.Solid.makeCylinder(radius, 90 + end, cq.Vector(-90, side * y, z), cq.Vector(1, 0, 0))
    y, z, radius, end = SERVO_WAY_REAR_ROUND_MM
    for side in (1, -1):
        yield cq.Solid.makeCylinder(radius, 90 + end, cq.Vector(-90, side * y, z), cq.Vector(1, 0, 0))
    for y, z in SERVO_SEAT_CORNER_MM:
        for side in (1, -1):
            yield cq.Solid.makeCylinder(SERVO_SEAT_ROUND_MM, seat_end - end_wide, cq.Vector(end_wide, side * y, z), cq.Vector(1, 0, 0))
    for a, b, half, z0, z1 in SERVO_WAY_EDGES_MM:
        yield _box(a, b, -half, half, z0, z1)


def _holder_wall_webs():
    """Under each holder wall a web runs out from the collar, in the room the turning stage leaves below it."""
    (x0, x1), low, high = HOLDER_WEB_X_MM, HOLDER_ROOM_Z_MM[0], HOLDER_WALL_MM[2] + 0.5
    side_view = _extrude_xz([(COLLAR_FRONT_MM - 1, low), (x0, low), (x1, high), (COLLAR_FRONT_MM - 1, high)], 30.0)
    y0, y1 = HOLDER_LINING_MM[2], HOLDER_WALL_MM[1] - 0.1
    out = lambda x: y1 - HOLDER_WALL_SLOPE * (x - COLLAR_FRONT_MM)
    a, b = COLLAR_FRONT_MM - 1, x1 + 1
    for side in (1, -1):
        plan = [(a, side * y0), (b, side * y0), (b, side * out(b)), (a, side * out(a))]
        yield side_view.intersect(cq.Workplane("XY").workplane(offset=low - 5).polyline(plan).close().extrude(20).val())


def neck_mount():
    """Neck socket mount: a plug in the trunk's neck socket, a hollow upright, the whole SO-101 base holder in a collar round its rear."""
    (x0, x1), (z0, _) = PLUG_X_MM, PLUG_Z_MM
    plug = _box(x0, x1, -PLUG_HALF_MM, PLUG_HALF_MM, z0, PLUG_TOP_MM)
    pads = [_box(a, b, *sorted((side * (PLUG_HALF_MM - 1), side * y)), z, PLUG_PAD_TOP_MM) for side, a, b, y, z in PLUG_PADS_MM]
    frame = stock.placement("shoulder_yaw_case")
    middle, seat = frame[1, 3], frame[2, 3] + YAW_SERVO_BACK_FACE_MM - YAW_SERVO_GAP_MM
    bracket = _box(SHELF_X_MM[0], SHELF_X_MM[1], middle - SHELF_HALF_MM, middle + SHELF_HALF_MM, BRACKET_FROM_MM, seat).fuse(
        _box(SHELF_X_MM[0], BRACKET_FRONT_MM, middle - SHELF_HALF_MM, middle + SHELF_HALF_MM, BRACKET_FROM_MM, seat - SHELF_MM)
    )
    # Outside the way of the idler's disc the servo's back is flat further forward, so the shelf goes on there under its edges.
    way, rail_from = SERVO_WAY_MM[2][0], SHELF_X_MM[1] - 0.5
    rails = [_box(rail_from, BRACKET_FRONT_MM, *sorted((side * way, side * SHELF_HALF_MM)), seat - SHELF_MM - 0.5, seat) for side in (1, -1)]
    foot = [(-37.0, 110.0), (-37.0, BRACKET_FLARE_MM[-1][0]), (BRACKET_FRONT_MM, BRACKET_FLARE_MM[-1][0]), *BRACKET_FOOT_MM, (-18.0, 110.0)]
    foot = _extrude_xz(foot, 30.0).intersect(_flared(BRACKET_FLARE_MM, 100.0, 140.0))
    tail_block = _box(*TAIL_BLOCK_X_MM, middle - SHELF_HALF_MM, middle + SHELF_HALF_MM, seat, TAIL_BLOCK_TOP_MM)
    mount = _join(
        "neck mount", _base_holder(), _collar(), _upright(), plug, *pads, bracket, *rails, foot, tail_block, *_holder_root_fillets(), *_holder_wall_webs(),
        *_saddle(), *_shelf_corner_fillets(middle, seat), _collar_floor_fillet(),
    )
    for space in _servo_way():
        mount = mount.cut(space)
    mount = mount.cut(_seat_box(SERVO_WAY_MM[0][3] - 1.0, NECK_FRONT_MM + 6.0, SERVO_WAY_MM[0][0], seat, BRIDGE_FROM_MM))  # the servo's own place in the neck
    for x, y, z in YAW_SERVO_SCREWS_MM:
        head = seat - SHELF_SCREW_MM
        mount = mount.cut(cq.Solid.makeCylinder(SERVO_SCREW_RADIUS_MM, SHELF_SCREW_MM + 2, cq.Vector(x, y, head - 1)))
        mount = mount.cut(cq.Solid.makeCylinder(SERVO_HEAD_RADIUS_MM, 80, cq.Vector(x, y, head - 80)))
    for x, y, z in YAW_SERVO_TOP_SCREWS_MM:
        head = BRIDGE_FROM_MM + BRIDGE_SCREW_MM
        mount = mount.cut(cq.Solid.makeCylinder(SERVO_SCREW_RADIUS_MM, 9, cq.Vector(x, y, head - 4)))
        mount = mount.cut(cq.Solid.makeCylinder(SERVO_HEAD_RADIUS_MM, 20, cq.Vector(x, y, head)))
    for x in sorted({centre[0] for centre in params.NECK_SCREWS_MM}):
        for z in NECK_SCREW_ROWS_MM:
            for sign in (1, -1):
                start = cq.Vector(x, sign * PILOT_TO_MM, z)
                mount = mount.cut(cq.Solid.makeCylinder(NECK_PILOT_RADIUS_MM, PLUG_HALF_MM + 0.5 - PILOT_TO_MM, start, cq.Vector(0, sign, 0)))
    for x, z in BRACKET_SCREWS_MM:
        for sign in (1, -1):
            mount = mount.cut(cq.Solid.makeCylinder(NECK_PILOT_RADIUS_MM, SADDLE_HALF_MM + 1.0 - BRACKET_PILOT_TO_MM, cq.Vector(x, sign * BRACKET_PILOT_TO_MM, z), cq.Vector(0, sign, 0)))
    mount = mount.intersect(_box(-200, 200, -SHELL_PASS_HALF_MM, SHELL_PASS_HALF_MM, -100, 400))
    return _join("neck mount", mount)


# --- the trunk's two brackets -----------------------------------------------------------------------------------------


def trunk_bracket(side):
    """The bracket on the robot's left (side 1) or right (-1), in the trunk's frame."""
    (rear, block, step, front), floor, top, inner = BRACKET_X_MM, BLOCK_TOP_MM, BRACKET_TOP_MM, SADDLE_HALF_MM + BRACKET_GAP_MM
    (servo_rear, servo_front), servo_y = HIP_SERVO_HOLES_MM
    outer, foot, beam = servo_y[1] + BRACKET_OUTER_MM, floor + BRACKET_BASE_MM, inner + BRACKET_FLARE_AWAY_MM
    pad_x, pad_y = BRACKET_PAD_MM

    # behind the slot for the servo's plugs: the base, the upright against the saddle and a solid slope between them
    plan = [(rear, inner), (block, inner), (block, outer), (-52.0, outer), (rear + 3.0, outer - 2.5), (rear + 3.0, 30.0), (rear, 27.6)]
    base = cq.Workplane("XY").workplane(offset=floor).polyline(plan).close().extrude(BRACKET_BASE_MM).val()
    upright = _box(rear, step, inner, inner + BRACKET_UPRIGHT_MM, floor, top)
    slope = [(inner + 0.5, floor + 0.5), (inner + 0.5, top), (inner + BRACKET_UPRIGHT_MM, top), (BRACKET_SLOPE_TO_MM, foot), (BRACKET_SLOPE_TO_MM, floor + 0.5)]
    behind = cq.Workplane("YZ").workplane(offset=rear).polyline(slope).close().extrude(block - rear).val()
    # past the slot, between it and the mount, a beam runs to the front inner screw; there the mount's flank spreads, so it draws back
    side_view = [(step - 1.0, floor), (step - 1.0, top), (step + 0.5, top), (front, BRACKET_BEAM_TOP_MM), (front, floor)]
    ahead = cq.Workplane("XZ", origin=(0, beam, 0)).polyline(side_view).close().extrude(-(BRACKET_BEAM_TO_MM - beam)).val()
    pad = _box(pad_x, front, beam, pad_y, floor, floor + BRACKET_SEAT_MM)
    more = [_box(BRACKET_ARM_MM[0], front, pad_y - 1.0, outer, floor, floor + BRACKET_ARM_MM[1])] if BRACKET_ARM_MM else []
    bracket = _join("trunk bracket", base, upright, behind, ahead, pad, *more)
    for x, y in BRACKET_SERVO_SCREWS_MM:
        bracket = bracket.cut(cq.Solid.makeCylinder(BRACKET_HOLE_RADIUS_MM, 20, cq.Vector(x, y, floor - 1)))
        if y == servo_y[0]:
            flat, round_ = BRACKET_INNER_SEAT_MM
            turned = cq.Workplane("XZ").lineTo(flat, 0).radiusArc((flat + round_, round_), -round_).lineTo(flat + round_, 40).lineTo(0, 40).close().revolve(360, (0, 0, 0), (0, 1, 0))
            bracket = bracket.cut(turned.val().translate(cq.Vector(x, y, floor + BRACKET_SEAT_MM)))
        else:
            bracket = bracket.cut(cq.Solid.makeCylinder(BRACKET_HEAD_RADIUS_MM, 40, cq.Vector(x, y, floor + BRACKET_BASE_MM)))
    for x, z in BRACKET_SCREWS_MM:
        bracket = bracket.cut(cq.Solid.makeCylinder(BRACKET_HOLE_RADIUS_MM, 40, cq.Vector(x, inner - 1, z), cq.Vector(0, 1, 0)))
        bracket = bracket.cut(cq.Solid.makeCylinder(BRACKET_HEAD_RADIUS_MM, 60, cq.Vector(x, inner + BRACKET_UPRIGHT_MM, z), cq.Vector(0, 1, 0)))
    bracket = _join("trunk bracket", bracket)
    return bracket if side > 0 else bracket.mirror("XZ")
