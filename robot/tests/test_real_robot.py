"""The walking program whole, as on the Duck, by the real clock and on the real libraries: pyserial over a made-up cable, pygame with SDL's
virtual gamepad, onnxruntime with a small made-up policy, and upstream's own classes for the IMU, the soles and the policy. Only the servos
and the chips behind the IMU and the soles are made up."""

import ctypes
import json
import os
import pickle
import signal
import sys
import threading
import time
import types

import numpy as np
import pytest

pytest.importorskip("pty", reason="no pseudo-terminals here (Windows)")
pytest.importorskip("serial", reason="python -m pip install -r robot/requirements-test.txt")
pytest.importorskip("pygame", reason="pygame is not installed here; on the Duck it is")

from soduck import cli, config, library, walk  # noqa: E402

import tiny_policy  # noqa: E402
from test_bringup import calibration  # noqa: E402
from test_program import motions_file  # noqa: E402
from test_real_imu import LEFT, RIGHT, board  # noqa: E402, F401
from test_real_pad import plug, push, sdl  # noqa: E402, F401
from test_real_port import plugged  # noqa: E402, F401
from test_walk import OBS_SIZE, duck_config, live_upstream, needs_upstream, policy_files  # noqa: E402


@needs_upstream
@pytest.mark.parametrize("lost, told", [("the gamepad", "link lost"), ("the IMU", "IMU not working")])
def test_it_starts_walks_stops_for_a_loss_and_ends_by_ctrl_c(tmp_path, monkeypatch, sdl, plugged, board, capsys, lost, told):  # noqa: F811
    pytest.importorskip("onnxruntime", reason="onnxruntime is not installed here; on the Duck it is")
    upstream, motions = live_upstream(tmp_path, monkeypatch), motions_file(tmp_path)
    for name in ("raw_imu", "feet_contacts", "onnx_infer"):  # upstream's own, not the other tests' stand-ins
        monkeypatch.delitem(sys.modules, f"mini_bdx_runtime.{name}")
    (upstream / "scripts" / "imu_calib_data.pkl").write_bytes(pickle.dumps(dict.fromkeys(("offsets_accelerometer", "offsets_gyroscope", "offsets_magnetometer"), (1, 2, 3))))
    board.up, board.pins[LEFT], board.pins[RIGHT] = (0.0, 0.0, 9.81), 0, 0       # level, on both feet
    policy_files(tiny_policy.write(tmp_path / "policy.onnx", np.random.default_rng(2).normal(0, 0.2, (14, OBS_SIZE))))
    port, _ = cli.sim_bus(library.load(motions)[0], load=True)
    monkeypatch.setattr(walk, "I2C_DEVICE", str(motions))
    monkeypatch.setenv("HOME", str(tmp_path))                # no gamepad mapping of this PC's own
    plug(sdl)
    saved = calibration() | {"arm_signs": config.ARM_SIGNS, "arm_offsets": dict.fromkeys(config.ARM_IDS, 0.0)}
    del saved["joints_offsets"]
    typed, said, broke, looks = [], [], [], []
    walker = walk.upstream_rlwalk(upstream / "scripts")(
        str(tmp_path / "policy.onnx"), duck_config_path=str(duck_config(tmp_path / "duck_config.json", offsets=False, **saved)), serial_port=plugged(port).name,
        soduck={"motions": motions, "terminal": types.SimpleNamespace(pending=lambda: [typed.pop()] if typed else []), "say": said.append, "hours": str(tmp_path / "hours.json")})
    machine, once = walker.controller.machine, walker.once
    walker.once = lambda: looks.append(time.monotonic()) or once()

    def until(seen, what, seconds=20.0):
        end = time.monotonic() + seconds
        while not seen():
            assert time.monotonic() < end, (what, machine.mode, said[-12:])
            time.sleep(0.01)

    def press_a():
        for down in (1, 0):
            sdl.SDL_JoystickSetVirtualButton(ctypes.c_void_p(sdl.SDL_JoystickOpen(0)), 0, ctypes.c_uint8(down))
            time.sleep(0.12)

    def hands():
        try:
            until(lambda: len(looks) > 25, "the loop runs")
            for line, seen in (("start", lambda: walker.controller.powered), ("unpark", lambda: machine.mode == "arm"),
                               ("jaw open", lambda: (walker.hwi.jaw() or 0.0) > machine.jaw_open - 0.05), ("walk", lambda: machine.mode == "walk")):
                time.sleep(0.3)
                for _ in range(6):                               # on a crowded computer an answer comes late now and then, and the line is refused
                    typed.append(line)
                    end = time.monotonic() + 3.0
                    while not seen() and time.monotonic() < end:
                        time.sleep(0.01)
                    if seen():
                        break
                until(seen, line)
            time.sleep(0.5)
            press_a()
            until(lambda: not machine.paused, "A walks")
            push(sdl, -0.9)
            time.sleep(1.0)
            if lost == "the IMU":
                board.fault = OSError(121, "Remote I/O error")
            else:
                sdl.SDL_JoystickDetachVirtual(0)
            until(lambda: machine.paused, f"{lost} is lost", 1.0 if lost == "the gamepad" else 6.0)
            assert any(told in text for text in said)
            time.sleep(0.3)
        except BaseException as exc:
            broke.append(exc)
        os.kill(os.getpid(), signal.SIGINT)
    person = threading.Thread(target=hands, daemon=True)
    ctrl_c = signal.signal(signal.SIGINT, signal.default_int_handler)            # a suite in the background ignores it
    person.start()
    try:
        walker.run()
    finally:
        signal.signal(signal.SIGINT, ctrl_c)
        walker.controller.pad.stop()                                             # or it reads on under the tests that follow
    person.join(5)
    assert not broke, broke
    assert capsys.readouterr().out.count("[IMU]") == (lost == "the IMU")
    assert all(s.get("Torque_Enable") for s in port.servos.values())             # it ends in a stand, held
    assert 19.5 < 1000 * np.median(np.diff(looks)) < 22.0                        # ms: the loop keeps its time
    assert json.loads((tmp_path / "hours.json").read_text())
