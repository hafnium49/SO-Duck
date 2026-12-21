"""Mechanics checks for sliced mass and the exported carry posture."""
import json
import numpy as np
import pytest

import strength
import falls


def test_moment_fit():
    points = np.array([[0., 0., 0.], [2., 0., 0.], [0., 2., 0.], [0., 0., 2.]])
    grams = strength.fit_weight(points, np.ones(4), 10, [.4, .6, .8])
    np.testing.assert_allclose(grams, [1., 2., 3., 4.])
    with pytest.raises(ValueError):
        strength.fit_weight(points, np.ones(4), 1., [-1., 1., 1.])


def test_exported_carry_matches_hub(root):
    data = json.loads((root / "robot/soduck/data/motions.json").read_text())
    legs, arm = falls.carry_stance()
    np.testing.assert_allclose([legs[n] if n in legs else arm[n] for n in data["joints"]],
                               data["sets"]["walking"]["hub"])
    assert arm["gripper"] == data["jaw"]["open"] == .9
    assert not np.allclose(list(legs.values()), list(falls.UPSTREAM_INIT.values()))


def test_sliced_solver_receives_mount_settings(tmp_path, monkeypatch):
    import print_replay

    calls = []
    monkeypatch.setattr(print_replay.subprocess, "run", lambda cmd, **kw: calls.append((cmd, kw)))
    prints = {"neck_socket_mount": [77., [2., 0., 3.]]}
    print_replay.run_strength(tmp_path, prints, "mixed", 17, "paired")
    (cmd, options), = calls
    assert options == {"cwd": tmp_path, "check": True}
    assert json.loads((tmp_path / "sliced.json").read_text()) == prints
    assert cmd[1:] == ["hollow/strength.py", "--element", "0.75", "--sliced", "sliced.json",
                       "--wall", "1.35", "--infill", "0.17", "--carry", "--out", "fe.txt",
                       "--modifier", "paired"]


def test_no_invalid_gravity_target():
    points = np.array([[0., 0., 0.], [2., 0., 0.], [0., 2., 0.], [0., 0., 2.]])
    with pytest.raises(ValueError):
        strength.fit_weight(points, np.ones(4), 10, .25)
