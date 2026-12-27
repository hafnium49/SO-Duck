"""Every dimension, clearance and mass rule of the buildable hollow arm.

Lengths are metres here and in the model, millimetres in the CAD. The joint frames
below were read once from the model reconstructed from the viewer (hollow/model.py)
and are the arm's kinematics before any shortening.
"""

from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
DONOR_COMMIT = "141aea7bcac2744d92998e30268c413202a56f96"  # TheRobotStudio/SO-ARM100

# Joint name: position (m) and quaternion (w, x, y, z) of the joint's body in its parent.
FRAME = {
    "shoulder_yaw": ((0.001000000011, 9.999971545e-05, 0.177000007), (1.0, -6.177711678e-10, 2.242059479e-10, 2.750608807e-06)),
    "shoulder_pitch": ((0.0303991998, -0.01827775876, 0.05419999652), (0.6678264187, -0.6678264172, 0.2323959454, 0.2323959455)),
    "forearm_pitch": ((-0.0479319306, -0.1056339645, -4.13096353e-08), (-0.4354342695, 2.506430322e-10, -6.718601977e-10, 0.9002205268)),
    "forearm_roll": ((0.1400000007, -0.02600000073, 0.01819999992), (0.5000003498, 0.4999996508, 0.5000003493, 0.4999996502)),
    "wrist_flex": ((-0.08000000012, -0.01870000033, 0.06199999952), (-0.4999985457, 0.4999985454, 0.5000014539, 0.500001455)),
    "wrist_roll": ((7.562153178e-10, -0.06110000031, 0.01809999854), (0.01721081203, -0.01721081204, 0.7068972967, 0.7068972965)),
    "gripper": ((0.0202, 0.0188, -0.0234), (0.707107, 0.707107, -1.85362e-08, 1.85362e-08)),
}

# Shortening of the two links, metres. Chosen by hollow/cad/lengths.py from the load limit.
FOREARM_SHORTEN = 0.040  # elbow axis to forearm-roll joint, along the forearm
WRIST_SIDE_SHORTEN = 0.040  # wrist-flex axis toward the roll axis
WRIST_AXIAL_SHORTEN = 0.012  # wrist-flex axis along the roll axis
FOREARM_RANGE = (0.040, 0.055)
WRIST_SIDE_RANGE = (0.040, 0.050)
WRIST_AXIAL_MAX = 0.012

# The Duck's neck servo sat in a socket in the trunk top, held by four M2 screws through
# the socket's two side walls. Hole centres in the trunk frame, millimetres, at the middle
# of the mount's tabs; measured on trunk_top of coverage/robot.xml.
NECK_SCREWS_MM = [(-9.25, -13.45, 57.27), (11.25, -13.45, 57.27), (-9.25, 13.45, 61.02), (11.25, 13.45, 61.02)]
NECK_SCREW_AXIS = (0.0, 1.0, 0.0)
# Arm joint ranges of the built model, degrees. Each is inside the sweep that the part
# tests cover, or for the two joints between stock parts inside the earlier range, and
# inside the range in which the neighbouring links stay apart (hollow/tests/test_build.py).
RANGES_DEG = {
    "shoulder_yaw": (-108.0, 108.0),
    "shoulder_pitch": (-81.0, 100.0),
    "forearm_pitch": (-95.0, 95.0),
    "forearm_roll": (-155.0, 155.0),
    "wrist_flex": (-95.0, 95.0),
    "wrist_roll": (-143.0, 162.0),  # as before; postures between -117.5 and -115 are refused (model.STOCK_WRIST_JOINT)
}
# Tool poses of the clips, in the world frame of the reference stance: millimetres, and
# quaternions (w, x, y, z). They are those of the earlier design, so the cube, the pad
# and the way the gripper meets them are unchanged.
PAD_XY_MM = (-104.0, 23.0)  # centre of the parking pad on the roof, trunk frame
CUBE_XY_MM = (182.098, -0.102)  # centre of the 20 mm cube on the floor
PICKUP_TOOL_XY_MM = (172.107, 0.172)
PICKUP_TOOL_Z_MM = (40.375, 10.375)  # above the cube, and at the grasp
PICKUP_TOOL_QUAT = (0.7069126, 0.0172385, 0.7068812, -0.0172154)
PARK_TOOL_MM = (-101.185, 23.347, 281.359)
PARK_TOOL_QUAT = (0.6714828, -0.0351548, 0.6269751, -0.3934173)
OVERHEAD_XY_MM = (200.0, 0.0)  # the overhead posture holds the tool on the centre line, as high as it passes
MOVING_CLEARANCE_MM = 1.5  # between parts that move relative to each other
MIN_WALL_MM = 1.6
BED_MM = 180.0
DENSITY = 1240.0  # kg/m3, solid PLA; printed parts are weighed by printed_grams below
# Printed parts are weighed as printed, not as solid: walls of this thickness on every
# surface, and this infill inside. These values reproduce the plastic masses of the six
# stock SO-101 bodies in collision/inputs/so101.xml (hollow/tests/test_build.py), so the
# custom parts and the stock parts they are compared with are weighed alike. The 15 %
# infill is the SO-101 guide's; the guide gives no wall count, and 0.9 mm is fitted. It
# equals two perimeters of 0.45 mm.
PRINT_WALL_MM = 0.9
PRINT_INFILL = 0.15
# The stock masses do not pin the rule. These (wall mm, infill) pairs all reproduce them
# within the same bounds. On the parts as drawn since the sectioned redraw, the heaviest,
# 1.15 mm and 5 %, weighs the three custom parts about 8 g more than the first (worked out
# 2026-12-23). The coverage gate has to hold under every one of them (hollow/tests).
FITTING_RULES = ((0.9, 0.15), (0.95, 0.15), (1.05, 0.10), (1.15, 0.05))

# Solid zones inside two other parts, (x0, x1, y0, y1, z0, z1) in mm in the part's own frame: walking tires both within minutes
# without them (LINK_STRENGTH.md). The shoulder part's are its neck, between the horn's round end and the servo's holder, and where
# it meets the holder. The forearm link's are many small boxes, chosen by how hard each piece of its plastic works.
FOREARM_ZONES = Path(__file__).resolve().parent / "forearm_zones.csv"
LINK_ZONES_MM = {
    "Rotation_Pitch_SO101": ((0.0, 28.0, -13.0, 13.0, -2.0, 10.5), (17.0, 26.0, -13.0, 13.0, 10.0, 18.5)),
    "elbow_to_forearm_roll": tuple(tuple(float(v) for v in line.split(",")) for line in FOREARM_ZONES.read_text().split()[1:]),
}


def link_zones(name):
    return LINK_ZONES_MM.get(name, ())


# How each part is printed: the settings of the print project (print_project.py, BUILD.md).
# Walls are perimeters, caps are the solid layers at each end of the print, and up is the body
# axis that points up on the bed. All use a 0.4 mm nozzle, 0.2 mm layers, 0.45 mm lines, gyroid.
LINE_MM = 0.45
LAYER_MM = 0.2
PRINT_PROFILE = {
    "neck_socket_mount": {"walls": 3, "caps": 4, "infill": 0.12, "up": "+y"},
    "elbow_to_forearm_roll": {"walls": 2, "caps": 3, "infill": 0.065, "up": "+y"},
    "forearm_roll_to_wrist": {"walls": 2, "caps": 3, "infill": 0.13, "up": "+x"},
    "Rotation_Pitch_SO101": {"walls": 2, "caps": 3, "infill": 0.15, "up": "+y"},
}
# The trunk's two brackets (parts.trunk_bracket) are solid. They stand on their rear ends, so that the arm's pull runs along the layers.
BRACKET_PROFILE = {f"trunk_bracket_{side}": {"walls": 3, "caps": 4, "infill": 1.0, "up": "+x"} for side in ("left", "right")}
# The rule above does not weigh end layers, solid zones or the plastic the slicer adds under
# sloping faces. These multiples of its walls and of its infill make it give what the slicer
# lays down for each part: 93.7, 56.9, 27.2 and 38.5 g (print_project.py --slice holds them to it
# within 0.5 g).
# They weigh the parts only; stiffness.py and strength.py use the infill above. The multiples
# also apply to FITTING_RULES.
PRINT_FACTOR = {"neck_socket_mount": (1.5, 1.38), "elbow_to_forearm_roll": (1.0, 0.987), "forearm_roll_to_wrist": (1.0, 1.08), "Rotation_Pitch_SO101": (1.0, 1.870)}
# Where the slicer's plastic has its centre of mass, from the centre of the part's solid volume,
# mm in the part's frame: walls and solid zones weigh more than infill. Held by --slice as well.
PRINT_SHIFT_MM = {"neck_socket_mount": (1.10, -0.03, 3.43), "elbow_to_forearm_roll": (0.10, -1.24, -1.27), "forearm_roll_to_wrist": (-0.30, -0.73, 0.22), "Rotation_Pitch_SO101": (-4.88, 0.03, 4.18)}
# What the solid zones of a reprinted stock part add to the same print without them, by the slicer: g, and where, mm in its body's frame.
REPRINT_ADDS = {"Rotation_Pitch_SO101": (6.99, (17.8, -0.1, 6.1))}
# Solid zones inside the mount, (x0, x1, y0, y1, z0, z1) in mm in the trunk frame, each on both
# sides of y = 0. A fall pulls its layers apart at ten pairs of places, and
# the shaking of a walk tires it first at the last three (STRENGTH.md).
MOUNT_ZONES_MM = (
    (-44.0, -24.0, 7.0, 25.0, 139.0, 153.0),  # beside the servo's tail and the shelf
    (-46.0, -24.0, 11.0, 21.0, 136.0, 146.0),  # under the lower corners of the servo's way in
    (-68.0, -59.0, 11.0, 20.0, 137.0, 146.0),  # and at their rear ends
    (-31.0, -20.0, 11.0, 20.0, 123.0, 134.0),  # where the bracket under the shelf leaves the upright
    (-13.0, -4.0, 11.0, 21.0, 58.0, 92.0),  # the plug's rear corners, and where the body leaves the socket behind them
    (-68.0, -54.0, 0.0, 18.0, 78.0, 92.0),  # the hook behind the trunk's block and its root
    (-39.0, -12.0, 6.0, 20.0, 77.0, 91.0),  # the saddle's underside, from the plug past the holes for the screwdriver
    (3.0, 15.0, 5.0, 25.0, 148.0, 173.0),  # the front ends of the holder's walls
    (-38.0, -20.0, 11.0, 25.0, 168.0, 173.0),  # the holder's upper edge where it meets the collar
    (4.0, 15.5, 13.0, 21.0, 55.0, 86.0),  # the plug's front corners: the pads' steps, the front neck screws and past the socket's edge
    (-66.0, -58.0, 10.0, 16.0, 172.0, 178.0),  # the rear corners between the holder's walls and its roof
    (-58.0, -20.0, 11.0, 14.5, 173.0, 176.0),  # the edges between them, forward of there
    (-66.0, -60.0, 2.0, 8.0, 177.0, 182.0),  # the upper corners of the window in the rear wall
    (-50.0, -34.0, 8.0, 17.5, 90.0, 99.0),  # round the screws of the trunk's two brackets (TRUNK_BRACKETS.md)
)


def part_wall_mm(name):
    """Wall thickness of a printed part, mm, by its file name."""
    return PRINT_WALL_MM * PRINT_FACTOR.get(name, (1.0, 1.0))[0]


def part_infill(name):
    """Infill of a printed part, a fraction, by its file name."""
    return PRINT_PROFILE[name]["infill"]


def part_layers(name):
    """The body axis across the layers (0, 1 or 2) and the thickness of the solid layers at each end, mm."""
    profile = PRINT_PROFILE[name]
    return "xyz".index(profile["up"][1]), profile["caps"] * LAYER_MM


def printed_grams(volume_mm3, area_mm2, wall_mm=None, infill=None):
    """Mass of a printed part from its solid volume and surface area; walls and infill of the rule unless given."""
    walls = min(volume_mm3, area_mm2 * (PRINT_WALL_MM if wall_mm is None else wall_mm))
    return DENSITY * 1e-6 * (walls + (PRINT_INFILL if infill is None else infill) * (volume_mm3 - walls))


def part_grams(name, solid):
    """A printed part's mass, g, by its file name, with that part's multiples of the rule."""
    return printed_grams(solid.Volume(), solid.Area(), part_wall_mm(name), PRINT_INFILL * PRINT_FACTOR.get(name, (1.0, 1.0))[1])


def bracket_grams(solid):
    """A trunk bracket's mass, g: solid plastic."""
    return DENSITY * 1e-6 * solid.Volume()


def part_centre_mm(name, solid):
    """Centre of mass of a printed part, mm in its own frame, by its file name."""
    centre = solid.centerOfMass(solid)
    return np.array([centre.x, centre.y, centre.z]) + PRINT_SHIFT_MM[name]


SERVO_KG = 0.055
PAYLOAD_KG = 0.1  # at the gripperframe site
LOAD_SAMPLES = 20000


def joint_frames(forearm=None, wrist_side=None, wrist_axial=None):
    """Joint frames with the shortening applied. Arguments default to the chosen values."""
    forearm = FOREARM_SHORTEN if forearm is None else forearm
    wrist_side = WRIST_SIDE_SHORTEN if wrist_side is None else wrist_side
    wrist_axial = WRIST_AXIAL_SHORTEN if wrist_axial is None else wrist_axial
    frames = {name: (np.array(position), np.array(quaternion)) for name, (position, quaternion) in FRAME.items()}
    frames["forearm_roll"][0][0] -= forearm
    frames["wrist_flex"][0][0] += wrist_side
    frames["wrist_flex"][0][2] -= wrist_axial
    return frames


def donor(name):
    """An SO-101 donor solid in millimetres, as published."""
    import cadquery as cq

    shapes = cq.importers.importStep(str(HERE / "donors" / f"{name}.step")).vals()
    solids = [solid for shape in shapes for solid in shape.Solids()]
    return max(solids, key=lambda solid: solid.Volume())
