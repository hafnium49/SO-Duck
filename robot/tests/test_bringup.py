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
