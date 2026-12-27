"""The typed commands' refusals that no test had run (found with a map of the lines that never ran): each names what is wrong and writes nothing."""

import io
import math

import pytest

from soduck import armprep, cli, config
from soduck.bus import Bus
from soduck.simbus import SimPort, SimServo


def args(*argv):
    return cli.parser().parse_args(list(argv))


def seven(volts=75, without=()):
    return SimPort([SimServo(i, Present_Voltage=volts) for i in config.ARM_IDS.values() if i not in without])


class NoHands:
    def ask(self, text):
        raise AssertionError("asked: " + text)


def before_and_after(port, act):
    """Everything the servos keep, as it stood, and what act says."""
    names = ("ID", "Goal_Position", "Torque_Enable", "Min_Position_Limit", "Max_Position_Limit", "Homing_Offset")
    kept, said = {i: [s.get(n) for n in names] for i, s in port.servos.items()}, []
    code = act(said.append)
    assert kept == {i: [s.get(n) for n in names] for i, s in port.servos.items()}
    return code, said


@pytest.mark.parametrize("volts, without, why", [(75, (43, 45), "arm servos not answering: [43, 45]"), (120, (), "above 8.8 V"), (50, (), "below 6.6 V")])
def test_offsets_starts_on_seven_servos_and_the_right_supply(tmp_path, volts, without, why):
    port, path = seven(volts, without), tmp_path / "duck_config.json"
    code, said = before_and_after(port, lambda say: cli.cmd_offsets(args("offsets", "--port", "x", "--config", str(path)), Bus(port), say, NoHands(), lambda s: None))
    assert code == 1 and why in said[-1], said
    assert not path.exists()


def test_a_settings_file_that_holds_no_settings_is_left_as_it_is(tmp_path):
    port, path = seven(), tmp_path / "duck_config.json"
    path.write_text("[1, 2]", encoding="utf-8")
    code, said = before_and_after(port, lambda say: cli.cmd_offsets(args("offsets", "--port", "x", "--config", str(path)), Bus(port), say, NoHands(), lambda s: None))
    assert code == 1 and "does not hold a settings object; nothing written" in said[-1], said
    assert path.read_text(encoding="utf-8") == "[1, 2]" and [p.name for p in tmp_path.iterdir()] == ["duck_config.json"]


def test_the_yaw_alone_needs_the_zeros_of_the_joints_that_pose_it(tmp_path):
    class Hands:
        def ask(self, text):
            return ""
    port, said = seven(), []
    path = tmp_path / "duck_config.json"
    code = cli.cmd_offsets(args("offsets", "--port", "x", "--config", str(path), "--joint", "shoulder_yaw"), Bus(port), said.append, Hands(), lambda s: port.step(0.02))
    assert code == 1 and "shoulder_yaw needs " in said[-1] and "'s zero first" in said[-1], said
    assert not path.exists()


def test_an_unknown_joint_is_refused_by_its_name(tmp_path):
    with pytest.raises(armprep.Refused, match="no arm joint .'elbow'."):
        armprep.offsets(Bus(seven()), tmp_path / "none.json", NoHands(), joints=["elbow"])


def test_limits_past_the_servos_turn_ask_for_the_horn():
    with pytest.raises(armprep.Refused, match="wrist_flex: its range runs past the servo's turn"):
        armprep.limit_steps("wrist_flex", 1, math.radians(150.0))


def test_a_servo_that_is_not_there_and_a_wrong_supply_end_dump_and_setup(tmp_path):
    port = SimPort([SimServo(1, Present_Voltage=120)])
    code, said = before_and_after(port, lambda say: cli.cmd_dump(args("dump", "--port", "x", "--id", "7", "--dir", str(tmp_path / "d")), Bus(port), say))
    assert code == 1 and said == ["servo 7 does not answer"]
    code, said = before_and_after(port, lambda say: cli.cmd_setup(args("setup", "--port", "x", "--id", "1", "--joint", "forearm_pitch", "--dir", str(tmp_path / "d"), "--write"), Bus(port), say))
    assert code == 1 and "setup refused: " in said[-1] and "above 8.8 V" in said[-1], said
    assert not (tmp_path / "d").exists()


def test_check_without_a_board_still_says_what_the_files_are_like(tmp_path):
    said = []
    code = cli.cmd_check(args("check", "--port", str(tmp_path / "no_board"), "--policy", str(tmp_path / "none.onnx")), say=said.append)
    assert code == 1 and said[-1] == f"servos: not checked, no board at {tmp_path / 'no_board'}"
    assert any("policy file" in line for line in said) and any("stored motions" in line for line in said)


def test_run_needs_the_stored_motions(tmp_path):
    said = []
    code = cli.cmd_run(args("run", "--sim", "--no-pad", "--motions", str(tmp_path / "none.json")), said.append, io.StringIO(""), max_cycles=1)
    assert code == 1 and "no stored motions at " in said[-1]


def test_the_simulated_run_with_stage_2s_fixture_has_the_arm_alone(tmp_path):
    said = []
    code = cli.cmd_run(args("run", "--sim", "--bench-study-fixture", "--no-pad", "--record", str(tmp_path / "r.jsonl")), said.append, io.StringIO("start\n"), max_cycles=60)
    assert code == 0 and "started in Arm at the hub" in said, said


def test_a_step_test_reads_the_saved_zeros_or_says_why_not(tmp_path):
    port, path = SimPort([SimServo(42, Present_Voltage=75)]), tmp_path / "duck_config.json"
    for text, why in ((None, "No such file"), ('{"arm_signs": {}}', "arm_"), ("{", "")):
        if text is not None:
            path.write_text(text, encoding="utf-8")
        code, said = before_and_after(port, lambda say: cli.cmd_step(args("step", "--port", "x", "--id", "42", "--config", str(path)), Bus(port), say, wait=lambda s: port.step(s)))
        assert code == 1 and why in said[-1], said
