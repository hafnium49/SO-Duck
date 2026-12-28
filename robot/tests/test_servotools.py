"""status, on, off and the step test (soduck/servotools.py, python -m soduck status|on|off|step) on the simulated bus."""

import json
import math

import pytest

from soduck import cli, config, servotools
from soduck import feetech as ft
from soduck.bus import Bus
from soduck.simbus import SimPort, SimServo, duck


class Clock:
    """Time for the step test: each wait moves the simulated servos."""

    def __init__(self, port):
        self.port, self.t = port, 0.0

    def now(self):
        return self.t

    def wait(self, seconds):
        dt = max(seconds, 0.003)                    # a bus read takes a few ms
        self.port.step(dt)
        self.t += dt


def args(*argv):
    return cli.parser().parse_args(list(argv))


def test_status_reads_all_seventeen_and_names_what_is_wrong():
    port = duck(config.ALL_IDS.values())
    said = []
    assert cli.cmd_status(args("status", "--port", "x"), Bus(port), said.append) == 0
    assert said[-3] == "17 of 17 answer" and "7.4 V" in said[-2] and ": ok" in said[-2] and said[-1] == "old head IDs: none answers"
    assert all("torque off" in line and "return delay 250" in line for line in said[:17])
    port = SimPort([SimServo(i, Present_Voltage=68) for i in config.ALL_IDS.values()] + [SimServo(31)])
    port.servos[44].mute = True
    said = []
    assert cli.cmd_status(args("status", "--port", "x"), Bus(port), said.append) == 1
    assert any(line.split() == ["44", "wrist_flex", "does", "not", "answer"] for line in said)
    assert "missing [44]" in said[-3] and ": low" in said[-2] and said[-1] == "old head IDs: ANSWER [31]"


@pytest.mark.parametrize("lost", [None, "P_Coefficient", "Goal_Position"])
def test_on_holds_each_servo_where_it_is_and_gives_back_its_own_p(lost):
    from test_walk_faults import drops_the_first
    port = SimPort([SimServo(i, position=ft.CENTRE + 100 + i, P_Coefficient=16 if i >= 40 else 32)
                    for i in config.ALL_IDS.values()])
    for s in port.servos.values():
        s.set("Goal_Position", 0)                   # as after a power cycle
    seen = {}
    if lost:
        drops_the_first(port, lost)

    def wait(seconds):                              # during the second at low stiffness
        port.step(seconds)
        seen.update({i: (s.get("P_Coefficient"), s.get("Torque_Enable")) for i, s in port.servos.items()})

    assert cli.cmd_on(args("on", "--port", "x"), Bus(port), lambda s: None, wait=wait) == 0
    assert all(v == (servotools.LOW_P, 1) for v in seen.values())
    for i, s in port.servos.items():
        assert s.get("Torque_Enable") == 1 and s.get("Present_Position") == ft.CENTRE + 100 + i
        assert s.get("P_Coefficient") == (16 if i >= 40 else 32)
        s.power_cycle()
        assert s.get("P_Coefficient") == (16 if i >= 40 else 32)       # written with the lock on: not saved low
    port.servos[13].mute = True
    said = []
    assert cli.cmd_on(args("on", "--port", "x", "--servos", "legs"), Bus(port), said.append, wait=wait) == 1
    assert "not answering: [13]" in said[0]


def test_off_needs_the_robot_supported():
    port = duck(config.ALL_IDS.values(), Torque_Enable=1)
    said = []
    assert cli.cmd_off(args("off", "--port", "x"), Bus(port), said.append) == 1
    assert "--supported" in said[0] and all(s.get("Torque_Enable") == 1 for s in port.servos.values())
    assert cli.cmd_off(args("off", "--port", "x", "--servos", "arm", "--supported"), Bus(port), said.append) == 0
    assert all(s.get("Torque_Enable") == (0 if i >= 40 else 1) for i, s in port.servos.items())


def test_the_step_test_steps_one_arm_servo_and_back_and_files_it(tmp_path):
    port = duck([42])
    clock = Clock(port)
    said = []
    code = cli.cmd_step(args("step", "--port", "x", "--id", "42", "--deg", "10", "--dir", str(tmp_path)), Bus(port),
                        said.append, now=clock.now, wait=clock.wait)
    assert code == 0, said
    record = json.loads(next(tmp_path.glob("servo_42_step_*.json")).read_text())
    assert record["goal"] - record["start"] == ft.rad_to_steps(math.radians(10)) - ft.CENTRE
    out, back = record["out"], record["back"]
    assert 0 < out["rise_s"] < 0.1 and abs(out["final_error_deg"]) < 0.2 and out["overshoot_pct"] == 0
    assert abs(back["final_error_deg"]) < 0.2
    assert port.servos[42].get("Present_Position") == record["start"] and port.servos[42].get("Torque_Enable") == 0
    assert said[0].startswith("out: rise (10 to 90 %)") and said[-1].startswith("filed:")


def test_the_step_test_refuses_legs_large_steps_and_steps_that_could_leave_the_range():
    port = SimPort([SimServo(12), SimServo(43, position=ft.rad_to_steps(math.radians(150)))])
    for argv, why in ((["--id", "12"], "not an arm servo"), (["--id", "43", "--deg", "20"], "at most 15"),
                      (["--id", "43", "--deg", "5"], "outside the range in one direction")):
        said = []
        assert cli.cmd_step(args("step", "--port", "x", *argv), Bus(port), said.append, wait=lambda s: None) == 1
        assert why in said[0], said
    assert port.servos[43].get("Torque_Enable") == 0


@pytest.mark.parametrize("start,step", [(-110, -10), (110, 10), (-120, 10), (116, 1)])
def test_step_checks_the_whole_wrist_segment_before_power(start, step):
    port = SimPort([SimServo(45, position=ft.rad_to_steps(math.radians(start)))])
    with pytest.raises(ValueError, match="interference"):
        servotools.step_test(Bus(port), 45, step, wait=lambda _: None, hold_s=0.)
    assert port.servos[45].get("Torque_Enable") == 0


def test_calibrated_wrist_and_default_jaw_step():
    start = ft.rad_to_steps(math.radians(90))
    with pytest.raises(ValueError, match="interference"):
        servotools.step_target("wrist_roll", start, 10, sign=-1, offset=math.radians(-20))
    assert servotools.step_target("wrist_roll", start, 10, sign=1, offset=0) > start
    port = SimPort([SimServo(46)])
    clock = Clock(port)
    result = servotools.step_test(Bus(port), 46, now=clock.now, wait=clock.wait)
    assert result["step_deg"] == 5


@pytest.mark.parametrize("why", [KeyboardInterrupt, OSError])
def test_on_that_is_broken_off_leaves_no_servo_soft(why):
    """The soft P of a start that Ctrl-C ended was read as the servo's own at the next, put back and called restored."""
    port = SimPort([SimServo(i, P_Coefficient=16 if i >= 40 else 32) for i in config.ALL_IDS.values()])

    def broken(seconds):
        raise why
    said = []
    assert cli.cmd_on(args("on", "--port", "x"), Bus(port), said.append, wait=broken) == 1 and "the stop" in said[-1]
    assert all(s.get("P_Coefficient") == (16 if i >= 40 else 32) for i, s in port.servos.items())
    for s in port.servos.values():
        s.set("P_Coefficient", servotools.LOW_P)                         # as one that lost its cable then
    assert cli.cmd_on(args("on", "--port", "x"), Bus(port), said.append, wait=port.step) == 0
    assert all(s.get("P_Coefficient") == (16 if i >= 40 else 32) for i, s in port.servos.items())


@pytest.mark.parametrize("was_on", [0, 1])
def test_a_step_test_that_is_broken_off_leaves_the_torque_as_it_was(was_on):
    port = duck([42], Torque_Enable=was_on)
    clock, n = Clock(port), [0]

    def wait(seconds):
        n[0] += 1
        if n[0] > 100:
            raise KeyboardInterrupt
        clock.wait(seconds)
    with pytest.raises(KeyboardInterrupt):
        servotools.step_test(Bus(port), 42, now=clock.now, wait=wait)
    assert port.servos[42].get("Torque_Enable") == was_on and (not was_on or port.servos[42].get("Goal_Position") == ft.CENTRE)


def test_a_bus_that_does_not_answer_is_told_and_no_traceback(monkeypatch):
    def none(port):
        raise OSError("could not open port x")
    monkeypatch.setattr(cli, "_bus", none)
    for command in (["status"], ["on"], ["off", "--supported"], ["step", "--id", "42"]):
        said = []
        assert getattr(cli, f"cmd_{command[0]}")(args(*command, "--port", "x"), say=said.append) == 1 and "could not open port x" in said[0], command


def test_off_is_said_only_of_servos_that_say_so():
    port = duck(config.ALL_IDS.values(), Torque_Enable=1)
    port.servos[42].mute = True
    said = []
    assert cli.cmd_off(args("off", "--port", "x", "--supported"), Bus(port), said.append) == 1
    assert "servo 42 did not say" in said[0] and len(said) == 1 and all(not s.get("Torque_Enable") for i, s in port.servos.items() if i != 42)


def test_a_step_test_whose_servo_went_silent_says_that_it_may_still_hold():
    port = duck([42], Torque_Enable=0)
    clock, said, n = Clock(port), [], [0]

    def wait(seconds):
        n[0] += 1
        port.servos[42].mute = n[0] > 150
        clock.wait(seconds)
    assert cli.cmd_step(args("step", "--port", "x", "--id", "42"), Bus(port), said.append, now=clock.now, wait=wait) == 1
    assert "it may still hold" in said[-1] and not any("filed" in line for line in said)


def test_whether_a_servo_holds_is_an_exit_code(tmp_path):
    """What stage.sh asks before the Pi goes off."""
    port, said = SimPort([SimServo(i) for i in config.ALL_IDS.values()]), []
    ask = lambda bus: cli.cmd_holds(args("holds", "--port", "x"), bus, said.append)      # noqa: E731
    assert ask(Bus(port)) == 0
    port.servos[21].set("Torque_Enable", 1)
    assert ask(Bus(port)) == 4 and said == ["these servos hold: 21"]
    for s in port.servos.values():
        s.mute = True                                                    # the stop is pressed
    assert ask(Bus(port)) == 0

    class Gone:
        def read_each(self, ids, name):
            raise RuntimeError("no board")
    assert ask(Gone()) == 0
