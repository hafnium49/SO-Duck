"""Check slicer and mechanical assumptions against the print variation study."""
import numpy as np
import pytest

import print_replay as replay


@pytest.mark.parametrize("settings,forearm,wrist", [
    ("mixed", (15, 3, .42), (15, 3, .42)),
    ("caps2", (15, 2, .45), (15, 3, .40)),
    ("links41", (15, 3, .41), (15, 3, .41)),
    ("wrist12", (12, 3, .45), (12, 3, .40)),
    ("wrist15", (12, 3, .45), (15, 3, .40)),
    ("print", (6.5, 3, .45), (13, 3, .45)),
])
def test_mixed_slices_use_the_specified_width_and_fill(monkeypatch, settings, forearm, wrist):
    calls = []

    def fake(slicer, mesh, y_up, walls, fill, caps, width, boxes=()):
        calls.append((y_up, walls, fill, caps, width))
        return np.array([1., 2., 3. + len(boxes), 0.]), np.zeros(3)

    monkeypatch.setattr(replay.seat_slices, "slice_part", fake)
    replay.estimates("unused", settings, 17, None)
    twice = 1 + (settings == "print")  # the kept forearm once more without its solid zones, to see that they add plastic
    assert calls == [(True, 3, 17, 4, .45), *[(True, 2, *forearm)] * twice, (False, 2, *wrist)]


def test_forearm_can_pass_mass_but_fail_stiffness():
    assert replay.link_passes(replay.PARTS[1], 47.8, .417, .69, .257)
    assert replay.link_passes(replay.PARTS[1], 56.8, .3, .6, .257) and not replay.link_passes(replay.PARTS[1], 57.1, .3, .6, .257)
    assert not replay.link_passes(replay.PARTS[1], 46.25, .546, .908, .257)
    assert not replay.link_passes(replay.PARTS[1], 47.29, .42541, .705, .257)
    assert not replay.link_passes(replay.PARTS[1], 47., .41, .711, .257)
    assert not replay.link_passes(replay.PARTS[2], 26., .514, .37, .257)


def test_mount_strength_uses_three_standard_walls(tmp_path, monkeypatch):
    calls = []

    def run(command, *, cwd, check):
        assert check and cwd == tmp_path
        calls.append(command)

    monkeypatch.setattr(replay.subprocess, "run", run)
    for profile in replay.LINKS:
        replay.run_strength(tmp_path, {}, profile, 17, "band9")
    for command in calls:
        assert float(command[command.index("--wall") + 1]) == pytest.approx(1.35)
        assert float(command[command.index("--infill") + 1]) == pytest.approx(.17)
        assert command[command.index("--modifier") + 1] == "band9"


def test_replay_rejects_excess_link_compliance(tmp_path, monkeypatch):
    monkeypatch.setattr(replay, "prepare", lambda work, parts: {})
    monkeypatch.setattr(replay, "installed_targets", lambda data, over: True)
    monkeypatch.setattr(replay, "check_links", lambda work, parts, settings, **kwargs: False)
    monkeypatch.setattr(replay.subprocess, "run", lambda *args, **kwargs:
                        replay.subprocess.CompletedProcess([], 0, stderr=""))
    with pytest.raises(SystemExit, match="link stiffness"):
        replay.replay({}, link_settings="links41")


@pytest.mark.parametrize("axis", [0, 1])
def test_end_layers_and_perimeters_follow_the_print_axis(axis):
    inside = np.zeros((16, 16, 16), dtype=bool)
    inside[2:14, 2:14, 2:14] = True
    skin = replay.layer_skin(inside, 1 / 3, .9, axis, 2)
    assert not (skin & ~inside).any()
    face = np.moveaxis(skin, axis, 0)
    assert face[2, 8, 8] and not face[3, 8, 8]
    assert face[13, 8, 8] and not face[12, 8, 8]
    assert face[8, 4, 8] and not face[8, 5, 8]
    assert face[8, 8, 11] and not face[8, 8, 10]
