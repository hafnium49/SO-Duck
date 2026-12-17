"""Exercise live entry points with simulated devices only."""
import io
import json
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
