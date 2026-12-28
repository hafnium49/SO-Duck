"""One servo bus over a serial port: reads that name the servo that did not answer, and a short timeout.

The port is anything with pyserial's write(), read(n), reset_input_buffer() and a settable
timeout: a serial.Serial on the robot, or simbus.SimPort in tests. Every byte goes through
feetech.py, so the simulator and the robot share one code path.

Why not rustypot 0.1.0, which the Duck's program uses: it waits 1 s for a missing answer and
does not say which servo failed, and upstream's loop then skips its write (spikes/bus_timing).
Here a read waits only a few milliseconds longer than the answers should take.
"""

import contextlib
import math
import sys
import time

from . import feetech as ft

BAUD = 1_000_000
BYTE_S = 10 / BAUD                  # 8N1: ten bits a byte
ANSWER_ALLOWANCE_S = 0.0006         # per answer: the return delay at its minimum plus the servo's reaction (spikes/bus_timing)
WINDOWS = sys.platform == "win32"
FIXED_ALLOWANCE_S = 0.003           # USB turnaround and scheduling, once per read
LATE_S = 0.01                       # for how long an answer that did not come in its time is still waited for, where one register is read


class BusError(Exception):
    def __init__(self, message, missing=()):
        super().__init__(message)
        self.missing = list(missing)


@contextlib.contextmanager
def hurried(bus):
    """No waiting for late answers, as within the loop's turn."""
    before, bus.patient = getattr(bus, "patient", True), False
    try:
        yield
    finally:
        bus.patient = before


class PortError(BusError, OSError):
    """The USB port itself fails, so no servo is to blame."""


def open_serial(device, baud=BAUD):
    import serial  # pyserial: on the robot only
    try:
        return serial.Serial(device, baud, timeout=0.01, exclusive=True)    # two programs on one bus would each send the servos their own goals
    except serial.SerialException as exc:
        if "Permission denied" not in str(exc):                             # on Linux; Windows says "Access is denied" of a port in use
            raise
        raise serial.SerialException(f"{exc}. Linux does not let this user have the port: type sudo usermod -aG dialout $USER   then log out of the PC and in again") from None


BOARDS = {(0x1A86, 0x55D3), (0x1A86, 0x7523)}       # the USB chips of Waveshare's and Feetech's servo boards (CH343, CH340)


def find_port(ports=None):
    """The one servo board plugged into this computer. ValueError with what to do when there is none, or more than one."""
    if ports is None:
        from serial.tools import list_ports
        ports = list_ports.comports()
    found = sorted(p.device for p in ports if (p.vid, p.pid) in BOARDS)
    if len(found) != 1:
        raise ValueError("no servo board is plugged into this computer: plug its USB cable in, then run it again" if not found else
                         f"{len(found)} servo boards are plugged in ({', '.join(found)}): leave only the arm's, then run it again")
    return found[0]


try:
    from termios import error as _TERMIOS_ERROR
except ImportError:                          # Windows
    _TERMIOS_ERROR = OSError
PORT_ERRORS = (OSError, _TERMIOS_ERROR)      # pyserial's own is an OSError. termios.error, from a cable pulled out, is not


class Bus:
    def __init__(self, port, baud=BAUD):
        self.port = port
        self.byte_s = 10 / baud
        self.port_error = None           # what the port said when it last failed, until it works again
        self.forgiving = False           # True: a port's error counts as no answer (hwi.py)
        self.patient = True              # False: no waiting for late answers. In the loop (HWI.hurried) each servo is asked for one register, and time is short
        self.came_whole = False          # as many bytes came as were asked for: every servo answered, and whoever is not among them came damaged
        self.came_late = []              # the servos whose answers to the last question for all came after its time
        self.owed = 0.0                  # s: an answer did not come in the loop. It may still, in the way of the first question after it, so long after its time
        self.twice = []                                      # who was asked once more by read_twice, since hwi.read() began
        self.stats = {"reads": 0, "writes": 0, "missed": 0, "asked_again": 0, "bus_s": 0.0}

    # ---------------------------------------------------------------- timing
    def read_timeout(self, n_answers, size):
        out = 0  # the request is already sent when the timeout starts
        answers = n_answers * ft.status_length(size) * self.byte_s
        return out + answers + n_answers * ANSWER_ALLOWANCE_S + FIXED_ALLOWANCE_S

    def _exchange(self, request, expect_bytes, timeout):
        if self.patient and self.owed and expect_bytes:          # not before a write, which the walk makes in the middle of its loop
            longer, self.owed = self.owed, 0.0
            self._late(512, longer)
        start = time.perf_counter()
        try:
            self.came_whole = False
            data = self._sent(request, expect_bytes, timeout)
            self.port_error, self.came_whole = None, len(data) >= expect_bytes
            if not self.patient and not self.came_whole:
                self.owed = timeout      # the next question may be served by this one's answer, and its own then comes after that
            return data
        except PORT_ERRORS as exc:
            if not self.forgiving:
                raise PortError(f"the servo board's USB port fails: {type(exc).__name__}: {exc}") from exc
            self.port_error = f"{type(exc).__name__}: {exc}"        # the controller tells it
            return b""
        finally:
            self.stats["bus_s"] += time.perf_counter() - start

    def wait_out(self):
        """Lets go by what is still on its way."""
        self._late(512)

    def _late(self, expect_bytes, longer=0.0):
        """What still comes of an answer after its time."""
        if self.port_error is not None:
            return b""
        start = time.perf_counter()
        try:
            self.port.timeout = max(LATE_S, 0.015 if WINDOWS else 0.0) + longer
            return self.port.read(expect_bytes)
        except PORT_ERRORS:                              # the next question says so
            return b""
        finally:
            self.stats["bus_s"] += time.perf_counter() - start

    def _sent(self, request, expect_bytes, timeout):
        self.port.reset_input_buffer()
        self.port.write(request)
        if WINDOWS:                         # pyserial there cuts a timeout to whole ms, and each new one sets the whole port up again
            timeout = max(0.015, math.ceil(1000 * timeout) / 1000)
        if self.port.timeout != timeout:
            self.port.timeout = timeout
        return self.port.read(expect_bytes) if expect_bytes else b""

    # ---------------------------------------------------------------- reads
    def sync_read(self, ids, address, size):
        """{id: payload bytes} for the servos that answered, and the list of those that did not.

        Never raises for a missing servo: the caller decides what a gap means."""
        ids = list(ids)
        request = ft.sync_read_packet(ids, address, size)
        whole = len(ids) * ft.status_length(size)
        data = self._exchange(request, whole, self.read_timeout(len(ids), size))
        found, self.came_late = ft.parse_status(data, ids, size), []
        if self.patient and len(data) < whole:           # outside the loop also what is late: it would lie in the way of the next question's answer
            in_time, found = found, ft.parse_status(data + self._late(whole - len(data)), ids, size)
            self.came_late = [i for i in found if i not in in_time]
        missing = [i for i in ids if i not in found]
        self.stats["reads"] += 1
        self.stats["missed"] += len(missing)
        return {i: payload for i, (_, payload) in found.items()}, missing, {i: err for i, (err, _) in found.items() if err}

    def read_state(self, ids, electrical=False):
        """One sync read starting at 56, extended through current only while recording."""
        size = ft.ELECTRICAL_SIZE if electrical else ft.STATE_SIZE
        found, missing, errors = self.sync_read(ids, ft.STATE_ADDRESS, size)
        return {i: ft.decode_state(raw) for i, raw in found.items()}, missing, errors

    def read_twice(self, ids, electrical=False, gone=()):
        """read_state, and whoever did not answer asked once more: a bit lost on the wire is no loose plug, and one lost from the
        question silences them all. Not the servos in `gone`: they are known to be silent, and asking costs the loop its time.
        A third time only where an answer came and was damaged: a servo that is there, and a silent one has not cost its time twice."""
        found, missing, errors = self.read_state(ids, electrical)
        damaged = self.came_whole
        for tries in range(2):
            again = [i for i in missing if i not in gone]
            if not again or tries and not damaged:
                break
            self.stats["asked_again"] += len(again)
            self.twice += again
            late, _, more = self.read_state(again, electrical)
            damaged |= self.came_whole
            found, errors = found | late, errors | more
            missing = [i for i in missing if i not in late]
        return found, missing, errors

    def _ask(self, servo_id, request, size, wait=True):
        """One servo's answer, asked for once more if it does not come, and twice if one comes damaged. wait: also for a late one. An answer does
        not say of which register it is, or which write it confirms, so a late one would be taken for that of the next question. Two in a row
        that are both more than 14 ms late, and not alike, can still be."""
        whole, wait, usual, awaited = ft.status_length(size), wait and self.patient, self.read_timeout(1, size), False
        damaged = False
        for tries in range(3):
            if tries == 2 and not damaged:               # a third time only where an answer came and was damaged
                break
            data = self._exchange(request, whole, usual)
            found = ft.parse_status(data, [servo_id], size)
            if servo_id not in found and wait and len(data) < whole:         # not where it came damaged
                found = ft.parse_status(data + self._late(whole), [servo_id], size)
            if servo_id in found:
                break
            awaited, damaged = awaited or wait and len(data) < whole, damaged or self.came_whole
            self.stats["asked_again"] += 1
        if awaited:                                      # what came was the first question's perhaps, and the second one's is on its way for as long as
            self._late(whole if servo_id in found else 2 * whole, usual + 0.001)         # the first was waited for
        return found

    def read_register(self, servo_id, name):
        address, size = ft.REGISTERS[name]
        found = self._ask(servo_id, ft.packet(servo_id, ft.READ, bytes([address, size])), size)
        if servo_id not in found:
            raise BusError(f"servo {servo_id} did not answer a read of {name}", [servo_id])
        return ft.decode(name, found[servo_id][1])

    def read_each(self, ids, name):
        """{id: value} of one register for the servos that answered, all of them asked in one question: one by one eight answers take the Pi more than
        a whole turn of the loop. Whoever did not answer is asked once more."""
        (address, size), out = ft.REGISTERS[name], {}
        for tries in range(2):
            missing = [i for i in ids if i not in out]
            if missing:
                self.stats["asked_again"] += tries * len(missing)
                found = self.sync_read(missing, address, size)[0]
                out.update({i: ft.decode(name, data) for i, data in found.items()})
        return out

    def read_registers(self, servo_id, names):
        return {name: self.read_register(servo_id, name) for name in names}

    def ping(self, servo_id, wait=True):
        return servo_id in self._ask(servo_id, ft.packet(servo_id, ft.PING), 0, wait)

    # ---------------------------------------------------------------- writes
    def sync_write(self, name, values):
        """values: {id: register value}. No answer is awaited, as on the Duck."""
        address, size = ft.REGISTERS[name]
        request = ft.sync_write_packet(address, size, {i: ft.encode(name, v) for i, v in values.items()})
        self._exchange(request, 0, 0)
        self.stats["writes"] += 1

    def write_register(self, servo_id, name, value):
        """One write with its status answer. An EEPROM register is saved through a power cycle only after unlock()."""
        address, size = ft.REGISTERS[name]
        request = ft.packet(servo_id, ft.WRITE, bytes([address]) + ft.encode(name, value))
        found = self._ask(servo_id, request, 0)          # written twice is written once
        if servo_id not in found:
            raise BusError(f"servo {servo_id} did not acknowledge {name} = {value}", [servo_id])
        return found[servo_id][0]

    def unlock(self, servo_id):
        self.write_register(servo_id, "Lock", 0)

    def lock(self, servo_id):
        self.write_register(servo_id, "Lock", 1)
