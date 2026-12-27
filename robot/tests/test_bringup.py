"""Exercise live entry points with simulated devices only."""
import io
import json
import sys
from pathlib import Path
from unittest.mock import patch

import pytest

from soduck import cli, config, controller, library, feetech as ft


def calibration():
    return dict(arm_signs=dict(config.ARM_SIGNS, wrist_flex=-1),
                arm_offsets=dict(dict.fromkeys(config.ARM_IDS, 0.), wrist_flex=.1),
                joints_offsets=dict(dict.fromkeys(config.STUDY_LEGS, 0.), left_knee=.03),
                saturation=dict(max_time_s=.1, max_error_deg=dict.fromkeys(config.ARM, 3.)))


def launch(tmp_path, cfg, *options):
    from test_program import motions_file
    motions = motions_file(tmp_path)
    port, bus = cli.sim_bus(library.load(motions)[0])
    (tmp_path / "duck_config.json").write_text(json.dumps(cfg))
    args = cli.parser().parse_args(["run", "--port", str(tmp_path), "--no-pad", "--motions", str(motions), *options])
    with patch.object(cli, "HOME", tmp_path), patch.object(cli, "_bus", return_value=bus) as opened, \
            patch.object(controller, "Controller", wraps=controller.Controller) as created:
        rc = cli.cmd_run(args, lambda _: None, io.StringIO(""), max_cycles=1)
    return rc, opened, created, port


def test_standalone_calibration(tmp_path):
    rc, _, created, port = launch(tmp_path, calibration())
    assert rc == 0
    hw = created.call_args.args[0]
    hw.set_arm([0., 0., 0., 0., .2, 0.])
    assert port.servos[44].get("Goal_Position") == ft.rad_to_steps(-.1)
    assert hw.joints_offsets["left_knee"] == .03
    assert hw.saturation == calibration()["saturation"]


@pytest.mark.parametrize("bad", [
    {"arm_signs": {}}, {"arm_signs": dict(config.ARM_SIGNS, wrist_roll=True)},
    {"arm_offsets": dict.fromkeys(config.ARM_IDS, float("nan"))}, {"joints_offsets": {}},
    {"saturation": {}}, {"saturation": dict(calibration()["saturation"], max_time_s=-1)},
])
def test_invalid_calibration_before_serial(tmp_path, bad):
    rc, opened, _, _ = launch(tmp_path, calibration() | bad)
    assert rc == 1 and not opened.called


def test_bench_only_commands_seven_at_the_supported_hub():
    from soduck import arm, bench
    import numpy as np
    sets, _, data = library.load()
    stored = sets["study"]
    fixed = bench.arm_paths(stored, arm.load_arm())
    assert "02" in fixed.targets and "66" not in fixed.targets and "hub_to_park" not in fixed.library
    assert all(np.allclose(p.postures[:, :10], stored.hub[:10]) for p in fixed.library.values())
    port, bus = cli.sim_bus(sets)
    hw = bench.ArmOnly(bus, None, fixed.hub[:10])
    c = controller.Controller(hw, {"study": fixed}, say=lambda _: None, feet_tolerance=library.feet_tolerance(data))
    c.start_checks()
    assert not c.start_checks_ok  # legs are still on this bus
    for i in config.LEG_IDS.values():
        del port.servos[i]
    c.start_checks()
    assert c.start_checks_ok
    c.lines.append("start")
    c.cycle(now=0.)
    assert not c.powered  # the pad has not been installed
    with patch.object(bus, "sync_write", wraps=bus.sync_write) as writes:
        for name, angle in zip(config.ARM, fixed.hub[10:]):
            port.servos[config.ARM_IDS[name]].set("Present_Position", ft.rad_to_steps(angle))
        for i, line in enumerate(("start", "walk", "stance walking", "park", "shutdown", "go 02")):
            c.lines.append(line)
            assert not c.cycle(now=i+1).policy
            assert c.powered and c.machine.mode in ("arm", "moving")
        assert c.machine.mode == "moving"
        assert all(set(call.args[1]) <= set(config.ARM_IDS.values()) for call in writes.call_args_list)
        assert all(s.get("Torque_Enable") for s in port.servos.values())
        assert c.recorder.rows[-1]["fixture"] == "study" and c.recorder.rows[-1]["legs"] is None
        with pytest.raises(ValueError):
            hw.set_position("left_knee", .1)
    stored.hub[0] += .01
    with pytest.raises(ValueError):
        bench.arm_paths(stored, arm.load_arm())


# A park with a dead IMU goes on at the next press: the test after this one.
@pytest.mark.parametrize("fault, returning", [(f, r) for f in (22, 42, 46, "zero", "invalid", "missing") for r in (False, True)
                                              if isinstance(f, int) or not r])
def test_feedback_stops_unpark_and_park(tmp_path, fault, returning):
    from soduck.hwi import HWI
    from test_program import motions_file
    sets, rest, _ = library.load(motions_file(tmp_path))
    port, bus = cli.sim_bus(sets)
    bad = False

    def imu():
        if bad and fault == "missing":
            raise OSError("no reading")
        if bad and fault in ("zero", "invalid"):
            return [0.] * 6 if fault == "zero" else [float("nan")] * 6
        return [t * .01, .01, .01, 0., 0., 9.81]

    c = controller.Controller(HWI(bus=bus), sets, rest, imu=imu, say=lambda _: None)
    c.start_checks()
    c.lines.extend(["start", "unpark"])
    for t in range(300):
        if t > 2 and returning and c.machine.mode == "arm":
            c.lines.append("park")
        c.cycle(now=.02 * t)
        port.step(.02)
        if c.machine.mode == "moving" and c.machine.parking == returning and c.machine.player.t > .1:
            break
    else:
        pytest.fail("motion never started")
    bad = True
    if isinstance(fault, int):
        port.servos[fault].mute = True
    held, slips = [], 0
    for t in range(t+1, t+15):
        c.lines.append("park" if returning else "unpark")
        c.cycle(now=.02 * t)
        port.step(.02)
        if fault == "zero" and c.recorder.rows[-1]["feedback_fault"] is None:
            slips += 1                              # a slip of the wire is bridged, and no longer than this
            assert slips <= controller.ZERO_READS
            continue
        held.append(tuple(s.get("Goal_Position") for s in port.servos.values()))
        assert c.machine.mode == "arm" and not c.machine.parking
        assert c.recorder.rows[-1]["feedback_fault"]
    assert len(set(held)) == 1


@pytest.mark.parametrize("fault", ["zero", "missing"])
def test_a_dead_imu_stops_a_park_and_the_next_press_ends_it_on_the_pad(tmp_path, fault):
    from soduck.hwi import HWI
    from test_program import motions_file
    sets, rest, _ = library.load(motions_file(tmp_path))
    port, bus = cli.sim_bus(sets)
    bad, t = False, 0

    def imu():
        if bad and fault == "missing":
            raise OSError("no reading")
        return [0.] * 6 if bad else [.01 * (t % 7), .01, .01, 0., 0., 9.81]

    c = controller.Controller(HWI(bus=bus), sets, rest, imu=imu, say=lambda _: None)
    c.start_checks()

    def run(cycles, *lines):
        nonlocal t
        c.lines.extend(lines)
        for _ in range(cycles):
            t += 1
            step = c.cycle(now=.02 * t)
            port.step(.02)
        return step
    run(300, "start", "unpark")
    assert c.machine.mode == "arm"
    while c.machine.mode != "moving" or c.machine.player.t < .1:
        run(1, *(["park"] if not c.machine.parking else []))
    bad = True
    run(20)
    assert c.machine.mode == "arm" and not c.machine.parking         # the fault stops it
    run(5, "go")
    assert c.machine.mode == "arm"                                   # and starts nothing else
    run(20, "park")
    assert c.machine.mode == "moving"
    run(1, "stop")
    assert c.machine.mode == "arm" and not c.machine.parking         # B still ends it
    run(400, "park")
    assert c.machine.mode == "park"
    assert run(1, "shutdown").halt and not c.powered


def test_recording_captures_current_and_sag_without_reusing_silent_ids(tmp_path):
    from soduck.hwi import HWI
    from test_program import motions_file
    sets, rest, _ = library.load(motions_file(tmp_path))
    port, bus = cli.sim_bus(sets)
    port.servos[46].set("Present_Voltage", 65)
    port.servos[46].set("Present_Current", 63)
    hw = HWI(bus=bus)
    c = controller.Controller(hw, sets, rest, say=lambda _: None)
    with patch.object(bus, "sync_read", wraps=bus.sync_read) as reads:
        c.cycle(now=0.)
        assert reads.call_args.args[1:] == (56, 8)
        hw.record_electrical = True
        c.cycle(now=.02)
        assert reads.call_args.args[1:] == (56, 15) and reads.call_count == 2
    row = c.recorder.rows[-1]
    assert row["voltage"] == 7.4 and row["voltage_by_id"][46] == 6.5
    assert row["current_raw"][46] == 63 and row["t"] == .02
    port.servos[46].mute = True
    c.cycle(now=.04)
    c.recorder.save(tmp_path / "record.jsonl")
    row = json.loads((tmp_path / "record.jsonl").read_text().splitlines()[-1])
    c.recorder.save(tmp_path / "record.jsonl.gz")
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
    import latency
    assert latency.load(tmp_path / "record.jsonl.gz") == latency.load(tmp_path / "record.jsonl") and latency.load(tmp_path / "record.jsonl.gz")[-1] == row
    assert (tmp_path / "record.jsonl.gz").stat().st_size * 2 < (tmp_path / "record.jsonl").stat().st_size
    assert max(abs(a - b) for a, b in zip(row["present"], c.recorder.rows[-1]["present"])) < 1e-6
    assert row["missing"] == [46]
    assert "46" not in row["current_raw"] and "46" not in row["voltage_by_id"]


@pytest.mark.parametrize("flags, reads, expected_ms", [
    ({}, [2, 2], 19.61),
    ({"both_reads": False}, [2], 11.70),
    ({"electrical": True, "both_reads": False}, [15], 13.91),
])
def test_timing_model_uses_the_probed_read_pattern(tmp_path, flags, reads, expected_ms):
    import subprocess
    import sys
    from conftest import ROBOT

    probe = tmp_path / "probe.json"
    # The sweep always reads two bytes. Its slope includes 90 us of wire time and a 300 us gap.
    probe.write_text(json.dumps(dict(flags, sweep={"a_ms": 1.28, "b_us": 390})))
    command = [sys.executable, str(ROBOT.parent / "spikes/bus_timing/model.py"), "--from-probe", str(probe)]
    result = json.loads(subprocess.check_output(command + ["--json"]))
    assert result["params"]["reads"] == reads
    assert result["loops"][-1]["total_ms"] == pytest.approx(expected_ms)
    assert next(iter(result["variants_17"].values())) == pytest.approx(19.61)
    assert f"17 servos: total {expected_ms:.2f} ms" in subprocess.check_output(command, text=True)


@pytest.mark.parametrize("fault", ["servo", "imu"])
def test_park_feedback_stop_still_allows_shutdown(tmp_path, fault):
    from soduck.hwi import HWI
    from test_program import motions_file

    sets, rest, _ = library.load(motions_file(tmp_path))
    port, bus = cli.sim_bus(sets)
    said = []
    c = controller.Controller(HWI(bus=bus), sets, rest, say=said.append)
    c.start_checks()
    c.lines.append("start")
    c.cycle(now=0.)
    assert c.machine.mode == "park" and c.powered
    if fault == "servo":
        port.servos[42].mute = True
    else:
        c.imu = lambda: [0.] * 6
    c.lines.append("unpark")
    assert not c.cycle(now=.02).halt
    assert c.machine.mode == "park" and c.powered and c.feedback_fault
    said.clear()
    c.cycle(now=.03)
    assert not [text for text in said if "feedback stop" in text]    # told once, and again to a press that does nothing for it
    c.lines.append("unpark")
    c.cycle(now=.035)
    assert len([text for text in said if "feedback stop" in text]) == 1
    c.lines.append("shutdown")
    assert c.cycle(now=.04).halt
    assert not c.powered
    assert all(s.get("Torque_Enable") == 0 for i, s in port.servos.items() if not s.mute)


@pytest.mark.parametrize("disconnect", [True, False])
def test_link_loss_on_pad_keeps_terminal_shutdown(tmp_path, disconnect):
    from types import SimpleNamespace
    from soduck.gamepad import Sample
    from soduck.hwi import HWI
    from test_program import motions_file

    sets, rest, _ = library.load(motions_file(tmp_path))
    port, bus = cli.sim_bus(sets)
    pad = SimpleNamespace(latest=Sample(0., {}, {"A": True}, (0, 0)))
    c = controller.Controller(HWI(bus=bus), sets, rest, pad=pad, say=lambda _: None)
    c.start_checks()
    c.lines.append("start")
    c.cycle(now=0.)
    assert c.machine.mode == "park" and c.powered
    # A release arrived too late to count as a fresh acknowledgement.
    pad.latest = Sample(.02, {}, {"A": False}, (0, 0), connected=not disconnect)
    c.lines.append("unpark")
    assert not c.cycle(now=.4).halt
    assert c.link.lost and c.machine.mode == "park" and c.powered
    pad.latest = Sample(.42, {}, {"A": False}, (0, 0))
    assert not c.cycle(now=.42).halt
    assert c.link.lost  # fresh release alone cannot finish the old press
    c.lines.append("shutdown")
    assert c.cycle(now=.44).halt
    assert not c.powered and all(s.get("Torque_Enable") == 0 for s in port.servos.values())


def test_fall_record_matches_all_seven_limits():
    from pathlib import Path

    root = Path(__file__).resolve().parents[2]
    results = json.loads((root / "spikes/falls/falls.json").read_text())
    table = json.loads((root / "robot/soduck/data/torque_limits.json").read_text())
    joints = table["joints"] | {"gripper": table["gripper"]}
    assert set(joints) == set(config.ARM_IDS)
    limits = {n: row["torque_limit"] for n, row in joints.items()}
    assert set(results["torque_limits"]) == set(limits)
    # The arm of 2026-12-27 is 16 g heavier, and its yaw servo's limit 1.3 % higher (479) than in the falls that every part was judged with (473).
    assert all(abs(results["torque_limits"][n] / limits[n] - 1) <= 0.02 for n in limits), limits
    assert results["low_limit"] * 1000 == controller.FALL_TORQUE_LIMIT == 150
    assert results["fall_deg"] == controller.FALL_TILT_DEG == 35
    assert len(results["results"]) == 64
    assert all("error" not in case for case in results["results"].values())
    for contact in ("default", "stiffer"):
        assert results["summary"][contact]["hold_low"]["runs"] == 8


def test_fresh_centred_acknowledgement_after_gap(tmp_path):
    from types import SimpleNamespace
    from soduck.gamepad import Sample
    from soduck.hwi import HWI
    from test_program import motions_file

    sets, rest, _ = library.load(motions_file(tmp_path))
    _, bus = cli.sim_bus(sets)
    pad = SimpleNamespace(latest=Sample(0., {}, {"B": True}, (0, 0)))
    c = controller.Controller(HWI(bus=bus), sets, rest, pad=pad, say=lambda _: None)
    c.machine.mode = "park"
    c._gamepad(0.)
    pad.latest = Sample(1.5, {}, {"B": True}, (0, 0))
    intents, _, lost = c._gamepad(2.)
    assert lost and not intents  # a stale long press must not shut down
    for t, pressed in [(2.02, True), (2.04, False)]:
        pad.latest = Sample(t, {}, {"A": pressed}, (0, 0))
        intents, _, lost = c._gamepad(t)
        assert all(i.kind == "none" for i in intents) and lost == pressed
