"""Joints, IDs and the servo settings table (DESIGN 7.3 and 7.4).

The leg and head names and the leg IDs are upstream's (Open_Duck_Mini_Runtime at c1876c5,
mini_bdx_runtime/rustypot_position_hwi.py), in the order the walking policy uses. The arm's
IDs are 40 to 46 from the trunk outward (DESIGN 7.3). Arm ranges are hollow/cad/params.py's.
"""

import math

LEGS_LEFT = ("left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle")
HEAD = ("neck_pitch", "head_pitch", "head_yaw", "head_roll")
LEGS_RIGHT = ("right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle")
POLICY_JOINTS = LEGS_LEFT + HEAD + LEGS_RIGHT          # the 14 joints of the policy's observation
LEG_IDS = dict(zip(LEGS_LEFT, range(20, 25))) | dict(zip(LEGS_RIGHT, range(10, 15)))

ARM = ("shoulder_yaw", "shoulder_pitch", "forearm_pitch", "forearm_roll", "wrist_flex", "wrist_roll")
JAW = "gripper"
ARM_IDS = dict(zip(ARM + (JAW,), range(40, 47)))
ALL_IDS = dict(LEG_IDS) | ARM_IDS                       # 17 servos on one bus
OLD_HEAD_IDS = (30, 31, 32, 33)                         # must not answer once converted

ARM_RANGES_DEG = {                                      # hollow/cad/params.py RANGES_DEG
    "shoulder_yaw": (-108.0, 108.0),
    "shoulder_pitch": (-81.0, 100.0),
    "forearm_pitch": (-95.0, 95.0),
    "forearm_roll": (-155.0, 155.0),
    "wrist_flex": (-95.0, 95.0),
    "wrist_roll": (-143.0, 162.0),
}
RESERVE_DEG = 2.0                                       # stored motions stay this far inside each range
BUILD_LIMITS_DEG = {"shoulder_yaw": (-105.0, 104.5), "shoulder_pitch": (None, 98.75)}   # hollow/BUILD.md
WRIST_ROLL_GAP_DEG = (-117.5, -115.0)                   # refused: the meshes cross there (model.STOCK_WRIST_JOINT)
# The jaw's angles are the model's. At 0, which the program calls closed, the tips are 15.8 mm apart; the 20 mm cube is met
# at 3.3 degrees; and the tips touch at JAW_SHUT_DEG (hollow/tests/test_zero_marks.py measures all three on the meshes).
JAW_SHUT_DEG = -11.4
JAW_RANGE_DEG = (-14.0, 98.0)
JAW_CLOSED_DEG = 1.7                                    # half way from closed to the cube: a reading below is an empty jaw, one above holds something

STUDY_LEGS = LEGS_LEFT + LEGS_RIGHT                     # the study's order: left five, then right five
JOINTS_16 = STUDY_LEGS + ARM                            # a stored posture: ten legs, then six arm joints

# Each arm servo's direction against the model's joint (+1 or -1) and its offset (rad), found in
# stage 2 of bring-up and kept in ~/duck_config.json as "arm_signs" and "arm_offsets". Until then:
ARM_SIGNS = {name: 1 for name in ARM + (JAW,)}

LOOP_HZ = 50
LOOP_S = 1 / LOOP_HZ


def arm_limits_rad():
    """Joint limits the program enforces: the model's ranges, 2 deg inside each end, and the build limits."""
    out = {}
    for name, (low, high) in ARM_RANGES_DEG.items():
        low, high = low + RESERVE_DEG, high - RESERVE_DEG
        b_low, b_high = BUILD_LIMITS_DEG.get(name, (None, None))
        low = max(low, b_low) if b_low is not None else low
        high = min(high, b_high) if b_high is not None else high
        out[name] = (math.radians(low), math.radians(high))
    return out


# ------------------------------------------------------------------ the settings table (7.4)
# Written to each servo, one at a time, after its registers are read and filed, and read back.
ARM_GAINS = {"P_Coefficient": 16, "I_Coefficient": 0, "D_Coefficient": 32}    # LeRobot's SO follower
GRIPPER_LIMITS = {"Torque_Limit": 500, "Protection_Current": 250, "Overload_Torque": 25}   # LeRobot's SO follower
COMMON = {
    "Return_Delay_Time": 0,       # the minimum (spikes/bus_timing): 500 us would not fit 17 servos in 20 ms
    "Response_Status_Level": 1,   # answer reads and pings, not sync writes
    "Operating_Mode": 0,          # position
    "Baud_Rate": 0,               # 1 Mbaud
    "Maximum_Acceleration": 0,    # no limit, as in the Duck's legs. A builder found 50 in new ones, and 0.2 s behind the goal for it instead of 0.08 (jyxddd/open-duck-mini-notes)
}
# The protection registers, written explicitly so that a used follower's servo and a new one protect themselves alike.
# Meanings, units and the standard values: Waveshare's ST servo memory table. Two values are this project's own:
# Max_Voltage_Limit 9.0 V is above a full 2S pack (8.4 V) and below a 12 V supply; Unloading_Condition lets a servo
# release its torque on overload (32), too much current (8) and heat (4), but not on voltage (1): a sag of the
# battery must not drop the arm, and the program's battery watch acts on it instead. In most joints only heat can act: with
# their Torque_Limit below 80 % they never reach the overload, and a stall takes less than 3.25 A. The program's own watch of
# the torque limit acts within a fraction of a second; were it gone too, a jammed joint would warm to 70 C and let go.
ARM_PROTECTION = {
    "Max_Temperature_Limit": 70,            # C
    "Max_Voltage_Limit": 90,                # 0.1 V
    "Min_Voltage_Limit": 40,                # 0.1 V
    "Unloading_Condition": 44,
    "LED_Alarm_Condition": 47,
    "Protection_Current": 500,              # 6.5 mA each, 3.25 A
    "Protective_Torque": 20,                # %, what is left after an overload
    "Protection_Time": 200,                 # 10 ms each, 2 s over Overload_Torque
    "Overload_Torque": 80,                  # %
    "Over_Current_Protection_Time": 200,    # 10 ms each, 2 s over Protection_Current
}

# The arm's own supply at stage 2 and on the bench, V. Below: BatteryWatch's critical level, where the program stops
# the arm (a 5 V supply, as some SO-101 guides give for this servo, lands here). Above: more than a full pack, less
# than the servos' own Max_Voltage_Limit; a 12 V supply lands here.
SUPPLY_RANGE_V = (6.6, 8.8)


def supply_problem(volts):
    """What is wrong with the arm's supply, or None. volts: the servos' own readings."""
    volts = sorted(volts)
    if not volts:
        return "no voltage read"
    middle, (low, high) = volts[len(volts) // 2], SUPPLY_RANGE_V
    if not middle >= low:                    # written so that a reading that is not a number is refused
        return (f"{middle:.1f} V at the servos, below {low} V: the program stops the arm there. The 7.5 V supply of "
                "WIRING.md belongs here, not a 5 V one")
    if not middle <= high:
        return f"{middle:.1f} V at the servos, above {high} V: a 12 V supply harms 7.4 V servos. Switch it off now"
    return None


def arm_settings(joint, torque_limit, offset_steps, limits_steps):
    """Registers for one arm servo. torque_limit in 0.1 % of the largest torque (see data/torque_limits.json)."""
    table = dict(COMMON) | dict(ARM_PROTECTION) | dict(ARM_GAINS) | {"Torque_Limit": torque_limit, "Max_Torque_Limit": torque_limit,
                                              "Homing_Offset": 0, "Min_Position_Limit": limits_steps[0],
                                              "Max_Position_Limit": limits_steps[1]}
    if joint == JAW:
        table |= GRIPPER_LIMITS
    table["_offset_steps"] = offset_steps   # kept in ~/duck_config.json, not in the servo
    return table


# What upstream's configure_motor.py writes to a leg's servo at c1876c5, the return delay that stage 3 writes to every leg, the places that a servo from elsewhere may have been given, and a voltage
# limit above a full battery's 8.4 V: new ones have been seen with 8.0
NEW_LEG_SERVO = {"Operating_Mode": 0, "Homing_Offset": 0, "Min_Position_Limit": 0, "Max_Position_Limit": 4095, "Maximum_Acceleration": 0, "P_Coefficient": 32, "Max_Voltage_Limit": 90,
                 "I_Coefficient": 0, "D_Coefficient": 0, "Return_Delay_Time": 0}


def leg_settings():
    """Legs keep what the Duck has (7.4): only the return delay changes, after it has been read."""
    return {"Return_Delay_Time": 0}
