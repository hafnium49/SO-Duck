"""A simulated bus of STS3215 servos, behind a fake serial port, for tests without hardware.

SimPort takes the bytes the program writes, answers as the servos would, and keeps a
modelled wire time (bytes at 1 Mbaud plus each servo's return delay). Each SimServo holds a
register file and moves toward its goal at the servo's no-load speed, sagging under the
load a test gives it by the stiffness its P gain gives (spikes/accuracy, from Rhoban's BAM
identification of the STS3215 at 7.4 V).

Writes below EEPROM_END take effect at once but are saved through a power cycle only
with Lock = 0 (power_cycle() shows the difference).

Present_Load is modelled as the share of the datasheet's stall torque the load takes. On a real
servo it is the duty cycle driving the motor, which also carries the back-EMF and friction (SimServo.gears); robot/tools/
saturation.py converts between the two.

Faults a test can inject: a servo that does not answer, a servo that lets go (torque off by
itself, as the firmware's overload protection may do), a voltage, a temperature.

Values marked ASSUMED are not from a source; they only make the simulator behave plausibly.
"""

import math
import os

from . import feetech as ft

NO_LOAD_STEPS_S = 52 / 60 * ft.STEPS_PER_TURN     # 52 rpm at 7.4 V (Feetech STS3215 specification, A/0)
STALL_NM = 19.5 * 0.0980665                       # 19.5 kg.cm at 7.4 V (same)
STIFFNESS_NM_RAD_PER_P = 0.661                    # BAM m6 at 7.4 V: 7.4 * kt / R * 0.166 * ratio
DAMPING_NM_S = 0.59                               # BAM m6: kt^2 / R, the motor's back-EMF
NM_PER_A = 8 * 0.0980665                          # 8 kg.cm per A at 7.4 V (the same specification)
A_PER_COUNT = 0.0065                              # Present_Current
DUTY_LOAD = 0.558                                 # a real reading per simulated one, at rest at 7.4 V (data/saturation.json)
FACTORY_RETURN_DELAY = 250                        # 500 us, as LeRobot's driver states (feetech.py, v0.3.3)

FACTORY = {                                       # register values of a new servo
    "Model_Number": 777,                          # STS3215 (LeRobot tables.py, MODEL_NUMBER_TABLE)
    "Baud_Rate": 0, "Return_Delay_Time": FACTORY_RETURN_DELAY, "Response_Status_Level": 1,
    "Min_Position_Limit": 0, "Max_Position_Limit": 4095,
    "Max_Temperature_Limit": 70, "Max_Voltage_Limit": 80, "Min_Voltage_Limit": 40,   # ASSUMED
    "Max_Torque_Limit": 1000, "P_Coefficient": 32, "D_Coefficient": 32, "I_Coefficient": 0,
    "CW_Dead_Zone": 1, "CCW_Dead_Zone": 1,       # Waveshare ST memory table: one step each
    "Protection_Current": 500, "Overload_Torque": 80, "Protection_Time": 200,          # ASSUMED
    "Homing_Offset": 0, "Operating_Mode": 0, "Torque_Enable": 0, "Acceleration": 0, "Maximum_Acceleration": 50,
    "Goal_Position": ft.CENTRE, "Torque_Limit": 1000, "Lock": 1,
    "Present_Position": ft.CENTRE, "Present_Voltage": 74, "Present_Temperature": 30,
}


class SimServo:
    def __init__(self, servo_id, position=ft.CENTRE, **registers):
        self.mem = bytearray(256)
        for name, value in {**FACTORY, "ID": servo_id, "Present_Position": position,
                            "Goal_Position": position, **registers}.items():
            self.set(name, value)
        self.saved = bytearray(self.mem)             # the EEPROM area as it survives a power cycle
        self.true_position = float(position)
        self.external_nm = lambda servo: 0.0     # a test's load on the output, N m, signed
        self.load_scale = 1.0                    # Present_Load for the same torque: DUTY_LOAD reads as a real servo at rest does
        self.friction_nm = 0.0                   # the gears' friction: a smaller push than this does not move it
        self.gears = None                        # or a function of the load (N m), as real gears have it: then Present_Load is the motor's, not the load's
        self.damping = DAMPING_NM_S              # N m s/rad: a servo follows its goal late by this over its stiffness. 0: at once
        self.tremble = None                      # a random.Random: readings that change by a step at rest, as a real servo's do
        self.mute = False                        # answers nothing
        self.overloaded_s = 0.0
        self.eased = False                       # or the Torque_Limit from before let_go took it down
        self.starts_locked = 1                   # after power-on. One table gives 0

    # registers
    def get(self, name):
        address, size = ft.REGISTERS[name]
        return ft.decode(name, self.mem[address:address + size])

    def set(self, name, value):
        address, size = ft.REGISTERS[name]
        self.mem[address:address + size] = ft.encode(name, value)

    @property
    def id(self):
        return self.mem[ft.REGISTERS["ID"][0]]

    def write_bytes(self, address, data):
        """A write takes effect at once. Below EEPROM_END it is also saved, to survive a power cycle,
        only with Lock = 0 (Waveshare ST memory table: with the lock on, a value written to the
        EEPROM area is not saved at power off). Upstream's start-up writes P this way."""
        self.mem[address:address + len(data)] = data
        goal = ft.REGISTERS["Goal_Position"][0]
        if address <= goal < address + len(data):
            if "on" in GOAL and not self.get("Torque_Enable"):
                self.set("Torque_Enable", 1)
                self.eased = False
            if "clears" in GOAL and self.mem[ft.REGISTERS["Status"][0]]:
                self.mem[ft.REGISTERS["Status"][0]], self.overloaded_s = 0, 0.0
                if self.eased:
                    self.set("Torque_Limit", self.eased)
                    self.eased = False
        if address < ft.EEPROM_END and not self.get("Lock"):
            self.saved[address:address + len(data)] = data
        return 0

    def power_cycle(self):
        """Off and on: the EEPROM area comes back as last saved, torque is off, the lock on, and Torque_Limit
        starts at Max_Torque_Limit (address 16), as the ST memory table gives its power-on value. No fault is kept."""
        self.mem[:ft.EEPROM_END] = self.saved[:ft.EEPROM_END]
        self.set("Torque_Enable", 0)
        self.set("Goal_Position", 0)                     # its initial value in the same table: torque before a goal would send the joint there
        self.set("Lock", self.starts_locked)
        self.set("Torque_Limit", self.get("Max_Torque_Limit"))
        self.mem[ft.REGISTERS["Status"][0]] = 0
        self.eased = False

    def _trembles(self, by):
        return 0 if self.tremble is None else self.tremble.randint(-by, by)

    # motion
    def step(self, dt):
        load_nm = self.external_nm(self)
        if self.get("Torque_Enable"):
            goal = min(max(self.get("Goal_Position"), self.get("Min_Position_Limit")), self.get("Max_Position_Limit"))
            p_gain = max(self.get("P_Coefficient"), 1)
            sag = load_nm / (STIFFNESS_NM_RAD_PER_P * p_gain) * ft.STEPS_PER_TURN / (2 * math.pi)
            target = goal + sag
            friction = self.friction_nm if self.gears is None else max(self.friction_nm, self.gears(load_nm))
            band = friction / (STIFFNESS_NM_RAD_PER_P * p_gain) * ft.STEPS_PER_TURN / (2 * math.pi)
            off = target - self.true_position
            target = self.true_position if abs(off) <= band else target - math.copysign(band, off)
            limit = self.get("Torque_Limit") / 1000 * STALL_NM
            if abs(load_nm) > limit:              # the motor cannot hold: it is pushed by the load
                target = self.true_position + math.copysign(NO_LOAD_STEPS_S * dt, load_nm)
            follows = 1 - math.exp(-dt * STIFFNESS_NM_RAD_PER_P * p_gain / self.damping) if self.damping else 1.0
            move = max(-NO_LOAD_STEPS_S * dt, min(NO_LOAD_STEPS_S * dt, follows * (target - self.true_position)))
            self.true_position += move
            if self.gears is not None and abs(load_nm) <= limit:
                load_nm = -(goal - self.true_position) * 2 * math.pi / ft.STEPS_PER_TURN * STIFFNESS_NM_RAD_PER_P * p_gain
            load_share = min(abs(load_nm) / STALL_NM, 1.0)
            self.set("Present_Load", max(-1000, min(1000, int(round(math.copysign(min(load_share * self.load_scale, 1.0) * 1000, -load_nm))) + self._trembles(8))))
            self.set("Present_Current", max(0, int(round(abs(load_nm) / NM_PER_A / A_PER_COUNT)) + self._trembles(2)))
            self.set("Present_Velocity", int(round(move / dt)) if dt else 0)
            if load_share * (100 if self.gears is None else 100 * self.load_scale) > self.get("Overload_Torque"):
                self.overloaded_s += dt
                if self.overloaded_s > self.get("Protection_Time") * 0.01:  # ASSUMED: units of 10 ms
                    self.let_go(status_bit=5)
            else:
                self.overloaded_s = 0.0
        else:
            self.set("Present_Load", 0)
            self.set("Present_Current", 0)
            self.set("Present_Velocity", 0)
        self.set("Present_Position", (int(round(self.true_position)) + self._trembles(1)) % ft.STEPS_PER_TURN)

    def let_go(self, status_bit=5, keeps=None):
        """Torque off by itself, as overload protection does, with the status bit set. keeps: so many thousandths of its torque stay, and the register
        says on. By the maker's table it is this, a fifth (Protective_Torque), and nobody has seen it here."""
        if keeps is None:
            self.set("Torque_Enable", 0)
        else:
            self.eased = self.eased or self.get("Torque_Limit")
            self.set("Torque_Limit", keeps)
        self.mem[ft.REGISTERS["Status"][0]] |= 1 << status_bit


# What a goal does besides, on a real servo, and nobody has seen it on this robot's: "on": it switches the torque on (the makers' demonstration programs
# move a servo and never switch it on); "clears": it ends an overload ("reissue the position command", the data sheet). The tests run with neither and with both.
GOAL = os.environ.get("SODUCK_SIM_GOAL", "").split()


class SimPort:
    """A fake serial port in front of SimServos. Writes are answered at once; time is modelled, not slept."""

    def __init__(self, servos, baud=1_000_000):
        self.servos = {s.id: s for s in servos}
        self.byte_s = 10 / baud
        self.timeout = 0.01
        self.pending = bytearray()
        self.wire_s = 0.0
        self.log = []                              # (instruction, address) of every packet, for tests
        self.world = None                          # called at each step, before the servos move (World)

    def reset_input_buffer(self):
        self.pending.clear()

    def read(self, n):
        out = bytes(self.pending[:n])
        del self.pending[:n]
        return out

    def step(self, dt):
        if self.world is not None:
            self.world(self)
        for s in self.servos.values():
            s.step(dt)

    def _answer(self, servo, error=0, data=b""):
        if servo.mute:
            return
        body = bytes([servo.id, len(data) + 2, error]) + bytes(data)
        frame = ft.HEADER + body + bytes([ft.checksum(body)])
        self.pending += frame
        self.wire_s += servo.get("Return_Delay_Time") * 2e-6 + len(frame) * self.byte_s

    def write(self, data):
        self.wire_s += len(data) * self.byte_s
        parsed = ft.parse_instruction(data)
        if parsed is None:
            return len(data)
        servo_id, instruction, params = parsed
        self.log.append((instruction, params[0] if params else None))
        if instruction == ft.SYNC_READ:
            address, size = params[0], params[1]
            for i in params[2:]:
                if i in self.servos:
                    s = self.servos[i]
                    self._answer(s, s.mem[ft.REGISTERS["Status"][0]] & 0x3F, s.mem[address:address + size])
        elif instruction == ft.SYNC_WRITE:
            address, size = params[0], params[1]
            for k in range(2, len(params), size + 1):
                s = self.servos.get(params[k])
                if s is not None and not s.mute:
                    s.write_bytes(address, params[k + 1:k + 1 + size])
        elif servo_id in self.servos:
            s = self.servos[servo_id]
            if instruction == ft.PING:
                self._answer(s)
            elif instruction == ft.READ:
                self._answer(s, 0, s.mem[params[0]:params[0] + params[1]])
            elif instruction == ft.WRITE:
                err = 0 if s.mute else s.write_bytes(params[0], params[1:])
                if not s.mute and params[0] == ft.REGISTERS["ID"][0] and err == 0:
                    self.servos[s.id] = self.servos.pop(servo_id)
                self._answer(s, err)
        return len(data)


class World:
    """Gravity on the simulated arm, from the guard's masses: each arm servo carries its joint's torque where the arm
    truly stands. scale: how much heavier the arm is than the model says. friction_nm: at every arm joint. gears: friction that grows with the load, as a function of it."""

    def __init__(self, arm, scale=1.0, friction_nm=0.0, payload=0.0, signs=None, offsets=None, load_scale=1.0, gears=None):
        self.arm, self.scale, self.friction_nm, self.payload = arm, scale, friction_nm, payload
        self.signs, self.offsets = signs or {}, offsets or {}
        self.load_scale, self.gears = load_scale, gears

    def angles(self, port):
        from . import config
        return [self.signs.get(n, 1) * (ft.steps_to_rad(port.servos[config.ARM_IDS[n]].true_position) - self.offsets.get(n, 0.0))
                for n in config.ARM + (config.JAW,)]

    def __call__(self, port):
        from . import config
        from .settle import gravity
        q = self.angles(port)
        for name, torque in zip(config.ARM, self.scale * gravity(self.arm, q[:6], q[6], self.payload)):
            servo = port.servos[config.ARM_IDS[name]]
            servo.friction_nm, servo.load_scale, servo.gears = self.friction_nm, self.load_scale, self.gears
            servo.external_nm = lambda _, load=self.signs.get(name, 1) * float(torque): load


def duck(ids, **registers):
    """A SimPort with one servo per ID, each at the centre."""
    return SimPort([SimServo(i, **registers) for i in ids])
