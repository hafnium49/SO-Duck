"""Bring-up checklist assumptions against the shipped program, without devices."""

import json
from pathlib import Path
import re

import pytest

from soduck import arm, bench, cli, config, controller, library, stage_arm, watches
from soduck.bus import Bus
from soduck.simbus import duck


ROOT = Path(__file__).resolve().parents[2]
CHECKLIST = (ROOT / "BRINGUP.md").read_text(encoding="utf-8")


def test_unpowered_servo_check_is_diagnostic_only(tmp_path):
    args = cli.parser().parse_args(["check", "--port", str(tmp_path), "--policy", str(tmp_path)])
    messages = []
    assert cli.cmd_check(args, bus=Bus(duck([])), say=messages.append) == 1
    line, = [s for s in messages if "not answering" in s]
    assert {int(i) for i in re.findall(r"\d+", line)} == set(config.ALL_IDS.values())
    assert "nonzero exit" in CHECKLIST


def test_stage_2_reference_loads():
    sets, _, data = library.load()
    assert data["source"]["simulation_only"]
    model = arm.load_arm()
    fixed = bench.arm_paths(sets["study"], model)
    loads = sorted((model.balance(*model.fk(m.postures[-1][10:], 0.))[1], name)
                   for name, m in fixed.library.items())
    assert len(loads) == 21
    for i in (0, len(loads) // 2, -1):
        torque, name = loads[i]
        assert f"{name.removeprefix('hub_to_')} ({torque:.3f} N m)" in CHECKLIST
    assert [f"hub_to_{t}" for t in stage_arm.LOAD_TARGETS] == [loads[i][1] for i in (0, len(loads) // 2, -1)], "the stage loads others than the page says"
    assert "hub_to_66" not in fixed.library
    assert "hub_to_66" in sets["study"].library


def test_predicted_limits_and_stage_order():
    assert re.findall(r"^## Stage (\d):", CHECKLIST, re.M) == list("123456")
    sat = json.loads((ROOT / "robot/soduck/data/saturation.json").read_text())
    degrees = [float(sat["joints"][n]["max_error_deg"]) for n in config.ARM]
    assert degrees == [12.5, 22, 15.5, 11, 9, 6]
    assert "12.5°, 22°, 15.5°, 11°, 9° and 6°" in CHECKLIST
    assert sat["max_time_s"] == .2 and watches.SaturationWatch({}).share == .95
    assert watches.TemperatureWatch({}).margin == 10
    battery = watches.BatteryThresholds()
    assert battery.cells * battery.critical == pytest.approx(6.6)
    assert controller.FALL_TORQUE_LIMIT == 150 and controller.FALL_TILT_DEG == 35
    sets, _, data = library.load()
    assert library.feet_tolerance(data) == {"walking": (10., 5.), "study": (2., 1.)}
    assert "hub_to_pickup" in sets["study"].library and "hub_to_pickup" not in sets["walking"].library


def test_stage_6_clip_identity():
    import numpy as np

    pickup = library.load()[0]["study"].library["hub_to_pickup"]
    shipped = np.column_stack((pickup.postures, pickup.jaw_path))

    def follows(path):
        clip = np.loadtxt(ROOT / path, delimiter=",", skiprows=1)[:, 1:18]
        # The search adds intermediate poses, then search and export round angles.
        index = -1
        for pose in clip:
            matches = np.flatnonzero(np.max(abs(shipped[index + 1:] - pose), axis=1) < 6e-6)
            if not len(matches):
                return False
            index += 1 + matches[0]
        return index == len(shipped) - 1

    assert follows("spikes/stored_motions/inputs/pickup_flip21.csv")
    assert not follows("hollow/pickup.csv")
    assert "21 mm" in CHECKLIST.split("## Stage 6:")[1].split("## ")[0]
