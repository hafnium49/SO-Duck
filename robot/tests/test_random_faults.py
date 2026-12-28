"""random_faults.py: a few of its stories with every run of the suite, and each of its rules seen to break. Many more: python robot/tests/random_faults.py."""

import numpy as np
import pytest

from soduck import config, controller
from soduck.modes import ModeMachine
from soduck.motions import Player

import random_faults
from random_faults import Broken, Modes, Story, Walks, try_seed


@pytest.mark.parametrize("seed", [17, 19, 64, 129])          # each broke a rule once
def test_a_story_of_the_whole_arm_program(seed):
    end, lines = try_seed(seed)
    assert end is not None, "\n".join(lines)


@pytest.mark.parametrize("kind, seed", [(random_faults.StoryPlugs, 4), (random_faults.WalksPlugs, 3)])
def test_a_story_with_a_loose_plug_in_a_servo_chain(kind, seed):
    end, lines = try_seed(seed, kind=kind)
    assert end is not None and any("the plug before servo" in line for line in lines), "\n".join(lines)


@pytest.mark.parametrize("first", [0, 391])
def test_ten_stories_of_the_modes(first):
    for seed in range(first, first + 10):
        end, lines = try_seed(seed, kind=Modes)
        assert end is not None, f"seed {seed}: " + "\n".join(lines)


# ------------------------------------------------------------------ the rules can break
def test_a_press_without_a_word_is_found(monkeypatch):
    monkeypatch.setattr(ModeMachine, "_answer", lambda *a: None)
    broke = [lines[0] for seed in range(8) for end, lines in [try_seed(seed, kind=Modes)] if end is None]
    assert any("no word, and nothing moved" in line for line in broke), broke


SEEDS = (902008, 903044, 903079, 903088, 903098)          # each found the arm that no stop held


@pytest.mark.parametrize("held", [True, False])
def test_an_arm_that_goes_on_after_a_stop_is_found(monkeypatch, held):
    def hold(player):                                    # as it was: resumed in the same cycle, the arm sped up under it
        if player.motion is not None and not player.paused:
            player.paused = True
            if player.rate > 0.0:
                player.slope = -player.rate / player._ramp_s()
    if not held:
        monkeypatch.setattr(Player, "hold", hold)
    broke = [lines[0] for seed in SEEDS for end, lines in [try_seed(seed, kind=Modes)] if end is None]
    assert (not broke) == held and (held or any("moves" in line for line in broke)), broke


def test_a_loose_plug_without_a_word_is_found(monkeypatch):
    tell = controller.Controller._tell
    monkeypatch.setattr(controller.Controller, "_tell", lambda c, text, *shake: None if text.startswith("servo ") else tell(c, text, *shake))
    end, lines = try_seed(1, kind=random_faults.StoryPlugs)
    assert end is None and "no word of servo 13" in lines[0], lines[0]


@pytest.mark.parametrize("asked", [True, False])
def test_an_arm_that_snaps_back_after_a_loose_plug_is_found(monkeypatch, asked):
    if not asked:
        monkeypatch.setattr(controller.Controller, "_ask_who_is_back", lambda c: None)
    end, lines = try_seed(5021, kind=random_faults.StoryPlugs)
    assert end is not None if asked else end is None and "jumped" in lines[0], "\n".join(lines)


def broken(act, seconds=2.0):
    story = Story(0)
    story.go(1.0)
    act(story)
    with pytest.raises(Broken) as why:
        story.go(seconds)
    return str(why.value)


def test_a_torque_that_goes_off_by_the_program_is_found():
    assert "lost their torque" in broken(lambda s: s.run.port.servos[random_faults.ARM_IDS[1]].set("Torque_Enable", 0))


def test_a_jump_is_found():
    def act(s):
        s.run.c.machine.hold = s.run.c.machine.hold + np.r_[np.zeros(11), np.radians(25), np.zeros(4)]
    assert "jumped" in broken(act)


def test_an_arm_that_goes_on_beside_a_limp_servo_is_found():
    def act(s):
        wrist = config.ARM_IDS["wrist_roll"]
        s.watch.excused.add(wrist)
        s.run.port.servos[wrist].let_go()
        s.go(3.5)
        s.run.c.machine.hold = s.run.c.machine.hold + np.r_[np.zeros(15), np.radians(8)]
    assert "goes on with no torque" in broken(act)


def test_a_flat_battery_that_nobody_hears_of_is_found():
    def act(s):
        s.run.c.battery.update = lambda t, volts: "critical"
        s.run.c.battery.level = "critical"
        s.run.c.next_flat = float("inf")
        s.run.c.machine.cycle = lambda intents, status, m=s.run.c.machine, cycle=s.run.c.machine.cycle: quiet(cycle(intents, status), m)

    def quiet(out, m):
        out.messages, m.mode, m.parking = [], "arm", False
        return out
    assert "no word of it" in broken(act, 40.0)


def test_a_story_of_the_walk_ends_with_a_park():
    end, lines = try_seed(2, kind=Walks)
    assert end == "park", "\n".join(lines)


def test_a_policy_that_has_the_legs_with_the_arm_off_its_carry_posture_is_found():
    story = Walks(0)
    story.press("A", 0.2)
    story.go(0.5)
    assert story.run.step.policy and story.run.c.machine.mode == "walk"
    m = story.run.c.machine
    m.hub = m.hub + np.r_[np.zeros(11), np.radians(6.5), np.zeros(4)]
    with pytest.raises(Broken, match="the policy has the legs with the arm 7 deg off its carry posture"):
        story.go(1.0)
