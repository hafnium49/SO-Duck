"""The Feetech STS bus protocol: packets, the STS3215 register table and value encodings.

Pure Python, no third-party imports. Used by the serial bus (bus.py) and the simulated
bus (simbus.py), so both speak exactly the same bytes.

Sources (read 2026-12-07 and 2026-12-08):
- Frame format, checksum, SYNC READ and SYNC WRITE: Waveshare's servo communication
  protocol page, and pollen-robotics/rustypot at c8b8223 (src/protocol/feetech.rs), the
  library the Duck's program uses.
- Register addresses and sizes: LeRobot v0.3.3, src/lerobot/motors/feetech/tables.py
  (STS_SMS_SERIES_CONTROL_TABLE), Apache-2.0; the same addresses as Waveshare's ST memory
  table.
- Sign-magnitude registers: LeRobot v0.3.3 tables.py (STS_SMS_SERIES_ENCODINGS_TABLE) and
  utils/encoding_utils.py. Present load (bit 10 the direction, magnitude in 0.1 % of the
  largest torque): Waveshare's ST memory table.
"""

HEADER = b"\xff\xff"
BROADCAST = 0xFE

PING, READ, WRITE, REG_WRITE, ACTION, RESET = 0x01, 0x02, 0x03, 0x04, 0x05, 0x06
SYNC_READ, SYNC_WRITE = 0x82, 0x83

# name: (address, size in bytes). EEPROM below 40, SRAM from 40.
REGISTERS = {
    "Firmware_Major_Version": (0, 1),
    "Firmware_Minor_Version": (1, 1),
    "Model_Number": (3, 2),
    "ID": (5, 1),
    "Baud_Rate": (6, 1),
    "Return_Delay_Time": (7, 1),
    "Response_Status_Level": (8, 1),
    "Min_Position_Limit": (9, 2),
    "Max_Position_Limit": (11, 2),
    "Max_Temperature_Limit": (13, 1),
    "Max_Voltage_Limit": (14, 1),
    "Min_Voltage_Limit": (15, 1),
    "Max_Torque_Limit": (16, 2),
    "Phase": (18, 1),
    "Unloading_Condition": (19, 1),
    "LED_Alarm_Condition": (20, 1),
    "P_Coefficient": (21, 1),
    "D_Coefficient": (22, 1),
    "I_Coefficient": (23, 1),
    "Minimum_Startup_Force": (24, 2),
    "CW_Dead_Zone": (26, 1),
    "CCW_Dead_Zone": (27, 1),
    "Protection_Current": (28, 2),
    "Angular_Resolution": (30, 1),
    "Homing_Offset": (31, 2),
    "Operating_Mode": (33, 1),
    "Protective_Torque": (34, 1),
    "Protection_Time": (35, 1),
    "Overload_Torque": (36, 1),
    "Over_Current_Protection_Time": (38, 1),
    "Torque_Enable": (40, 1),
    "Acceleration": (41, 1),
    "Goal_Position": (42, 2),
    "Goal_Time": (44, 2),
    "Goal_Velocity": (46, 2),
    "Torque_Limit": (48, 2),
    "Lock": (55, 1),
    "Present_Position": (56, 2),
    "Present_Velocity": (58, 2),
    "Present_Load": (60, 2),
    "Present_Voltage": (62, 1),
    "Present_Temperature": (63, 1),
    "Status": (65, 1),
    "Moving": (66, 1),
    "Present_Current": (69, 2),
    "Maximum_Acceleration": (85, 1),
}
EEPROM_END = 40          # writes below this address persist through a power cycle only with Lock = 0
SIGN_BIT = {"Homing_Offset": 11, "Goal_Velocity": 15, "Present_Velocity": 15, "Present_Load": 10,
            "Present_Position": 15, "Goal_Position": 15}      # below zero only with a homing offset. LeRobot v0.3.3 had it unsigned, later ones and Feetech's own library have the sign
STEPS_PER_TURN = 4096    # 360 / 4096 degrees per step
CENTRE = 2048

# One read that gives position, speed, load, voltage and temperature (8 bytes from 56).
STATE_ADDRESS, STATE_SIZE = 56, 8
CURRENT_OFFSET = REGISTERS["Present_Current"][0] - STATE_ADDRESS
ELECTRICAL_SIZE = CURRENT_OFFSET + REGISTERS["Present_Current"][1]


def checksum(body):
    return (~sum(body)) & 0xFF


def packet(servo_id, instruction, params=b""):
    body = bytes([servo_id, len(params) + 2, instruction]) + bytes(params)
    return HEADER + body + bytes([checksum(body)])


def sync_read_packet(ids, address, size):
    ids = list(ids)
    if not ids or len(set(ids)) != len(ids) or any(not 0 <= i < BROADCAST for i in ids):
        raise ValueError(f"bad id list {ids}")
    return packet(BROADCAST, SYNC_READ, bytes([address, size] + ids))


def sync_write_packet(address, size, values):
    """values: {id: bytes of length size}."""
    params = bytearray([address, size])
    for servo_id, data in values.items():
        if len(data) != size:
            raise ValueError(f"servo {servo_id}: {len(data)} bytes, expected {size}")
        params += bytes([servo_id]) + bytes(data)
    return packet(BROADCAST, SYNC_WRITE, params)


def status_length(size):
    """Bytes of one status packet that carries `size` data bytes."""
    return size + 6


def parse_status(data, ids, size):
    """Status packets in a byte stream -> {id: (error_byte, payload)}. Noise is skipped."""
    found, i, data, ids = {}, 0, bytes(data), set(ids)
    while i + 6 <= len(data):
        if data[i] == 0xFF and data[i + 1] == 0xFF and data[i + 3] == size + 2:
            n = 4 + data[i + 3]
            frame = data[i:i + n]
            if len(frame) == n and frame[-1] == checksum(frame[2:-1]) and frame[2] in ids:
                found[frame[2]] = (frame[4], bytes(frame[5:5 + size]))
                i += n
                continue
        i += 1
    return found


def parse_instruction(data):
    """One instruction packet -> (id, instruction, params), or None if it is not valid."""
    data = bytes(data)
    if len(data) < 6 or data[:2] != HEADER or data[3] != len(data) - 4 or data[-1] != checksum(data[2:-1]):
        return None
    return data[2], data[4], data[5:-1]


def encode(name, value):
    """A register value -> its little-endian bytes, with the register's sign convention."""
    size = REGISTERS[name][1]
    value = int(value)
    if name in SIGN_BIT:
        bit = SIGN_BIT[name]
        if abs(value) >= 1 << bit:
            raise ValueError(f"{name}: {value} is out of range")
        value = (1 << bit if value < 0 else 0) | abs(value)
    if not 0 <= value < 1 << (8 * size):
        raise ValueError(f"{name}: {value} is out of range")
    return value.to_bytes(size, "little")


def decode(name, raw, offset=0):
    """Bytes (at `offset` into the register's own position) -> the register's value."""
    size = REGISTERS[name][1]
    value = int.from_bytes(bytes(raw[offset:offset + size]), "little")
    if name in SIGN_BIT:
        bit = SIGN_BIT[name]
        sign = value >> bit & 1
        value &= (1 << bit) - 1
        value = -value if sign else value
    return value


def decode_state(raw):
    """The 8 bytes from 56, optionally through 70 for raw current counts."""
    state = {
        "position": decode("Present_Position", raw, 0),
        "speed": decode("Present_Velocity", raw, 2),
        "load": decode("Present_Load", raw, 4),
        "voltage": raw[6] / 10.0,
        "temperature": raw[7],
    }
    if len(raw) == ELECTRICAL_SIZE:
        state["current_raw"] = decode("Present_Current", raw, CURRENT_OFFSET)
    return state


def steps_to_rad(steps, offset=0):
    """Present position -> joint angle, radians, with 2048 at zero (as the study's horn indexing)."""
    import math
    return (steps - CENTRE - offset) * 2 * math.pi / STEPS_PER_TURN


def rad_to_steps(angle, offset=0):
    import math
    return int(round(angle * STEPS_PER_TURN / (2 * math.pi))) + CENTRE + offset
