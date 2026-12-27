"""The driver on the real serial library, over a made-up cable (a pseudo-terminal) with the simulated servos at its far end, in real time.
Everywhere else in the suite the simulated bus stands in for the library too."""

import contextlib
import math
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

ROBOT = Path(__file__).resolve().parents[1]
pty = pytest.importorskip("pty", reason="no pseudo-terminals here (Windows)")
pytest.importorskip("serial", reason="python -m pip install -r robot/requirements-test.txt")
import select  # noqa: E402
import tty  # noqa: E402

from soduck import armprep, config, library  # noqa: E402
from soduck import arm as armlib  # noqa: E402
from soduck import bus as buslib  # noqa: E402
from soduck.simbus import SimPort, SimServo, World, duck  # noqa: E402

from test_armprep import TRUE_SIGNS, TRUE_ZERO_DEG, calibrated, steps_at  # noqa: E402

IDS = list(config.ALL_IDS.values())


class Cable:
    """name: the device to open. The servos move on by the real time. meanwhile(): called before each of their moves."""

    def __init__(self, port, meanwhile=lambda: None):
        self.sim, self.meanwhile, (self.far, self.near) = port, meanwhile, pty.openpty()
        tty.setraw(self.near)
        self.name, self.whole, self.at = os.ttyname(self.near), True, time.monotonic()
        self.late_s = 0.0                                # every answer takes so much longer
        self.thread = threading.Thread(target=self._serve, daemon=True)
        self.thread.start()

    def _serve(self):
        came = b""
        while self.whole:
            ready, now = select.select([self.far], [], [], 0.01)[0], time.monotonic()
            if now - self.at > 0.009:
                self.meanwhile()
                left, self.at = now - self.at, now
                while left > 1e-6:                       # after a rest too: the servos did not wait
                    self.sim.step(min(left, config.LOOP_S))
                    left -= config.LOOP_S
            if ready:
                came += os.read(self.far, 4096)
                while len(came) > 3 and len(came) >= came[3] + 4:       # one packet after another, as the servos see them
                    packet, came = came[:came[3] + 4], came[came[3] + 4:]
                    self.sim.write(packet)
                    time.sleep(self.late_s)
                    os.write(self.far, self.sim.read(4096))

    def pull(self):
        if self.whole:
            self.whole = False
            self.thread.join()
            os.close(self.far)
            os.close(self.near)


@pytest.fixture
def plugged():
    cables = []

    def plug(port):
        cables.append(Cable(port))
        return cables[-1]
    yield plug
    for cable in cables:
        cable.pull()


def test_the_driver_on_the_real_library(plugged):
    port = duck(IDS)
    cable = plugged(port)
    bus = buslib.Bus(buslib.open_serial(cable.name))
    assert bus.port.baudrate == 1_000_000 and bus.ping(41) and not bus.ping(99)
    found, missing, _ = bus.read_state(IDS, electrical=True)
    assert sorted(found) == sorted(IDS) and not missing
    bus.sync_write("Goal_Position", {41: 2100, 42: 1999})
    assert [bus.read_register(i, "Goal_Position") for i in (41, 42)] == [2100, 1999]
    port.servos[43].mute = True
    began = time.perf_counter()
    assert bus.read_twice(IDS)[1] == [43] and time.perf_counter() - began < 0.1         # it does not wait for ever
    port.servos[43].mute = False
    assert not bus.read_twice(IDS)[1]


def test_a_second_program_does_not_get_the_same_bus(plugged):
    """Two windows, a walk in each: both programs sent the servos their goals."""
    cable = plugged(duck(IDS))
    first = buslib.open_serial(cable.name)
    with pytest.raises(OSError, match="lock"):
        buslib.open_serial(cable.name)
    first.close()
    buslib.open_serial(cable.name).close()


def test_a_cable_pulled_out_is_an_error_of_the_port_and_none_of_the_servos(plugged):
    cable = plugged(duck(IDS))
    bus = buslib.Bus(buslib.open_serial(cable.name))
    assert bus.ping(41)
    cable.pull()
    for ask in (lambda: bus.read_state(IDS), lambda: bus.sync_write("Goal_Position", {41: 2000}), lambda: bus.ping(41)):
        with pytest.raises(buslib.PortError, match="USB port fails"):
            ask()
    bus.forgiving = True                                 # as the loop has it: no answer, and it goes on
    assert bus.read_twice(IDS)[1] == IDS and bus.port_error


def the_arm():
    """Its seven servos at the study's hub, with gravity, their zeros and their directions, on the supply of stage 2."""
    hub, limits = library.load()[0]["study"].hub[10:], armprep.torque_limits()
    port = SimPort([SimServo(config.ARM_IDS[n], position=steps_at(n, math.degrees(a)), Present_Voltage=75, Return_Delay_Time=0, P_Coefficient=16,
                             Torque_Limit=armprep.plan(n, limits)[1]["Torque_Limit"], Max_Torque_Limit=armprep.plan(n, limits)[1]["Torque_Limit"])
                    for n, a in zip(config.ARM + (config.JAW,), [*hub, 0.0])])
    port.world = World(armlib.load_arm(), 1.1, 0.03, signs=TRUE_SIGNS, offsets={j: math.radians(d) for j, d in TRUE_ZERO_DEG.items()})
    return port


def test_an_answer_that_comes_late_is_not_read_as_that_of_the_next_register(plugged):
    """A servo's answer does not say of which register it is. With answers 6 ms late each reading was the one before it (found by the real
    clock on a busy computer: stage 3 stopped for two registers that nothing had changed)."""
    port = duck(IDS)
    cable = plugged(port)
    bus = buslib.Bus(buslib.open_serial(cable.name))
    names = ["ID", "Return_Delay_Time", "P_Coefficient", "Max_Temperature_Limit", "Torque_Enable", "Lock"]
    want = {name: port.servos[41].get(name) for name in names}
    assert len(set(want.values())) > 3
    cable.late_s = 0.006
    assert bus.read_registers(41, names) == want and bus.read_registers(41, reversed(names)) == want


@pytest.mark.parametrize("ends", ["Ctrl-C", "the cable is pulled out"])
def test_the_program_as_its_own_process_on_a_real_port_and_in_real_time(tmp_path, plugged, ends):
    """Its own clock, terminal and serial library. The arm sets off to a target, and both ends leave it held, with a word on what to do."""
    port = the_arm()
    cable, shoulder = plugged(port), port.servos[config.ARM_IDS["shoulder_pitch"]]
    program = subprocess.Popen([sys.executable, "-u", "-m", "soduck", "run", "--port", cable.name, "--no-pad", "--bench-study-fixture", "--config",
                                str(calibrated(tmp_path))], cwd=ROBOT, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                               preexec_fn=lambda: signal.signal(signal.SIGINT, signal.default_int_handler))      # a suite in the background ignores Ctrl-C
    said = []
    reader = threading.Thread(target=lambda: said.extend(iter(program.stdout.readline, "")), daemon=True)
    reader.start()

    def until(seen, seconds=30.0):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not seen():
            time.sleep(0.02)
        assert seen(), "".join(said)

    def type_(line):
        program.stdin.write(line + "\n")
        program.stdin.flush()
    try:
        until(lambda: any("stage 2 idle" in line for line in said))
        type_("start")
        until(lambda: all(s.get("Torque_Enable") for s in port.servos.values()) and any("started in Arm" in line for line in said))
        stood = shoulder.true_position
        for _ in range(6):                               # on a crowded computer the cable's thread may answer too late, and the program stops the arm for it
            type_("go 02")
            with contextlib.suppress(AssertionError):
                until(lambda: abs(shoulder.true_position - stood) > 100, 5.0)
                break
        assert abs(shoulder.true_position - stood) > 100, "".join(said)
        if ends == "Ctrl-C":
            program.send_signal(signal.SIGINT)
        else:
            cable.pull()
        code = program.wait(10)
    finally:
        program.kill()
        reader.join(5)
        program.stdin.close()
        program.stdout.close()
    last = "".join(said)
    assert "Traceback" not in last and all(s.get("Torque_Enable") for s in port.servos.values()), last
    assert (code, "stopped by Ctrl-C: torque left as it was" in last, "USB port fails" in last and "support the arm and press the stop" in last) == \
        ((0, True, False) if ends == "Ctrl-C" else (1, False, True)), last
