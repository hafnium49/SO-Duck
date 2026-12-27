"""Upstream's own Imu and FeetContacts, as stage 1 and the walk open them, on made-up chips: only the hardware libraries are stand-ins."""
import importlib.util
import json
import os
import sys
import threading
import time
import types
from pathlib import Path

import numpy as np
import pytest

from soduck import stage, stage_pi, walk

UPSTREAM = os.environ.get("SODUCK_UPSTREAM_RUNTIME")
pytestmark = pytest.mark.skipif(not UPSTREAM, reason="SODUCK_UPSTREAM_RUNTIME names no clone of upstream's runtime")
LEFT, RIGHT = 22, 27                    # upstream's pins of the two switches


class Chip:
    """The BNO055 behind adafruit's driver."""

    def __init__(self, bus):
        self.bus, self.reads, self.axis_remap = bus, 0, None

    def _reading(self, *values):
        self.reads += 1
        if self.bus.over:                    # its test has ended: under load the reading thread went on into the next ones, with this one's fault
            threading.Event().wait()
        if self.bus.fault is not None:
            raise self.bus.fault
        return values if self.bus.awake else (None, None, None)

    @property
    def gyro(self):
        return self._reading(0.1, 0.2, 0.001 * self.reads)

    @property
    def acceleration(self):
        return self._reading(*self.bus.up)

    def _read_register(self, register):
        return {0x39: 5, 0x3A: 0}[register]


@pytest.fixture
def board(monkeypatch, tmp_path):
    """The Pi's two libraries and its board. The reading thread never ends: at the end of the test it is laid to rest."""
    here = types.SimpleNamespace(fault=None, awake=True, opens=True, up=(1.0, 2.0, 9.8), pins={LEFT: 1, RIGHT: 1}, chips=[], over=False)

    def opened(_):
        if not here.opens:
            raise ValueError("No I2C device at address: 0x28")
        here.chips.append(Chip(here))
        return here.chips[-1]
    names = [f"AXIS_REMAP_{n}" for n in ("X", "Y", "Z", "POSITIVE", "NEGATIVE")] + ["NDOF_MODE", "CONFIG_MODE"]
    stubs = {"adafruit_bno055": types.SimpleNamespace(BNO055_I2C=opened, **{n: n for n in names}),
             "board": types.SimpleNamespace(SCL=0, SDA=1), "busio": types.SimpleNamespace(I2C=lambda *a: "i2c"),
             "RPi": types.SimpleNamespace(), "RPi.GPIO": types.SimpleNamespace(
                 BCM=0, IN=0, PUD_UP=0, LOW=0, setwarnings=lambda v: None, setmode=lambda v: None, setup=lambda *a, **k: None, input=here.pins.get)}
    stubs["RPi"].GPIO = stubs["RPi.GPIO"]
    if importlib.util.find_spec("onnxruntime") is None:             # upstream's package imports it with whatever is asked of it
        stubs["onnxruntime"] = types.SimpleNamespace()
    if importlib.util.find_spec("pygame") is None:                  # stage 1 opens the gamepad with the IMU, and nothing here asks it
        monkeypatch.setattr(stage_pi, "Pad", lambda: None)
    for name, module in stubs.items():
        monkeypatch.setitem(sys.modules, name, module)
    for name in [n for n in sys.modules if n.split(".")[0] == "mini_bdx_runtime"]:
        monkeypatch.delitem(sys.modules, name)
    monkeypatch.syspath_prepend(str(Path(UPSTREAM) / "mini_bdx_runtime"))
    monkeypatch.chdir(tmp_path)

    def breath(seconds):
        if here.over:
            threading.Event().wait()
        time.sleep(seconds)
    monkeypatch.setattr(walk, "sleep", breath)
    yield here
    here.over = True


def rig(tmp_path, **settings):
    config = tmp_path / "duck_config.json"
    config.write_text(json.dumps(settings), encoding="utf-8")
    return stage.Rig(record=tmp_path, config=config, scripts=tmp_path)


def seen(read, wanted, seconds=3.0):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if wanted(read()):
            return True
        time.sleep(0.005)
    return False


def test_stage_1_opens_upstreams_own_imu_and_foot_switches(board, tmp_path):
    r = rig(tmp_path, imu_upside_down=True)
    found = stage_pi.devices(r)
    assert seen(found["imu"], lambda v: v[2] > 0)
    assert found["imu"]() == pytest.approx([0.1, 0.2, found["imu"]()[2], 1.0, 2.0, 9.8], abs=0.1)
    assert found["status"]()[0] and stage_pi.devices(r) is found                       # opened once
    assert board.chips[0].axis_remap[4] == "AXIS_REMAP_NEGATIVE"                       # hung upside down, as the configuration says
    assert found["feet"]() == (False, False)
    board.pins[LEFT] = 0                                                               # a closed switch pulls its pin low
    assert found["feet"]() == (True, False)


def test_an_imu_that_does_not_open_is_a_stop_that_says_where_to_look(board, tmp_path):
    board.opens = False
    with pytest.raises(stage.Stop, match="do not open .ValueError: No I2C device") as told:
        stage_pi.devices(rig(tmp_path))
    assert "press the Pi's expansion board onto its header" in told.value.do


@pytest.mark.parametrize("fault", ["a wire off", "asleep"])
def test_an_imu_that_stops_answering_is_said_once_and_comes_back(board, tmp_path, capsys, fault):
    """Upstream's own thread tries again at once and prints each failure: two thousand lines a second, over the one that says to take hold."""
    read = stage_pi.devices(rig(tmp_path))["imu"]
    assert seen(read, lambda v: v[2] > 0)
    if fault == "asleep":
        board.awake = False
    else:
        board.fault = OSError(121, "Remote I/O error")
    time.sleep(0.1)
    read(), read()
    last, tried = read(), board.chips[0].reads
    time.sleep(0.4)
    assert np.array_equal(read(), last)                                 # what the IMU watch takes for frozen
    assert 5 <= board.chips[0].reads - tried <= 60                      # some twenty tries in 0.4 s, not two hundred
    said = [t for t in capsys.readouterr().out.splitlines() if t.startswith("[IMU]")]
    assert len(said) == 1 and ("started anew by itself" if fault == "asleep" else "Remote I/O error") in said[0]
    board.fault, board.awake = None, True
    assert seen(read, lambda v: v[2] > last[2])


def test_an_imu_whose_mode_is_misread_once_has_not_started_anew(board, tmp_path, capsys):
    read = stage_pi.devices(rig(tmp_path))["imu"]
    assert seen(read, lambda v: v[2] > 0)
    board.awake = False
    time.sleep(0.03)
    board.awake = True
    time.sleep(0.1)
    assert "started anew" not in capsys.readouterr().out


def test_the_walk_has_the_same_imu(board, monkeypatch):
    import test_walk
    monkeypatch.setitem(sys.modules, "rustypot", types.SimpleNamespace(feetech=test_walk.Hardware))
    for name, cls in (("onnx_infer", "OnnxInfer"), ("xbox_controller", "XBoxController"), ("eyes", "Eyes"), ("sounds", "Sounds"),
                      ("antennas", "Antennas"), ("projector", "Projector")):
        monkeypatch.setitem(sys.modules, f"mini_bdx_runtime.{name}", types.SimpleNamespace(**{cls: test_walk.Hardware}))
    from mini_bdx_runtime.raw_imu import Imu
    module = walk.load_upstream(Path(UPSTREAM) / "scripts")
    assert issubclass(module.Imu, Imu) and module.Imu.imu_worker is not Imu.imu_worker


def test_a_misread_that_no_robot_can_make_does_not_reach_the_policy(board, tmp_path):
    """On a Pi this chip's answers come garbled now and then, without an error (its clock stretching), and the policy acts on each."""
    found = stage_pi.devices(rig(tmp_path))
    read = found["imu"]
    assert seen(read, lambda v: v[2] > 0) and found["dropped"]() == 0
    board.up = (1.0, 2.0, -319.0)
    time.sleep(0.2)
    assert all(abs(read()[5]) < 40 for _ in range(20) if time.sleep(0.005) is None)
    assert found["dropped"]() > 3                                       # stage 1 counts them
    before = found["dropped"]()
    board.up = (-0.01, -0.01, -0.01)                                    # all bits 1: a robot without weight, for the policy
    time.sleep(0.2)
    assert all(read()[5] > 9 for _ in range(20) if time.sleep(0.005) is None) and found["dropped"]() > before + 3
    board.up = (1.0, 2.0, 9.7)
    assert seen(read, lambda v: v[5] == 9.7)
