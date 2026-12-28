"""random_prepare.py: a few of its stories of each kind, and two of its rules broken on purpose."""

import pytest

from soduck import cli

import random_prepare as stories


@pytest.mark.parametrize("what", stories.HURT)
def test_prepare_says_what_to_do_and_finishes_when_started_again(what):
    for seed in range(4):
        came, broken = stories.tell(seed, what)
        assert broken is None, broken


def test_a_servo_that_goes_silent_as_it_gets_its_new_id_is_not_one_that_keeps_its_old_one():
    """The stop was pressed in that very moment, and the advice was for a servo that forgets its settings."""
    came, broken = stories.tell(700157)
    assert broken is None and came.startswith("the stop is pressed"), (came, broken)


@pytest.mark.parametrize("pressed", [1, 2])
def test_a_stop_that_is_still_pressed_does_not_send_them_through_one_by_one(tmp_path, pressed):
    story = stories.Story(1, tmp_path, "nothing")
    plug, tries = story.plug, []

    def pressed_at_first(servos):
        plug(servos)
        tries.extend([len(servos)] * bool(servos))           # and none while the stop is tried
        if servos and len(tries) == pressed:
            for s in servos:
                s.mute = True
    ask = story.ask

    def hand(text):
        if text.startswith(("The servo does not answer", "No servo answers")):
            story.port.servos.clear()
            plug(story.mine[6:] if pressed == 1 else story.mine[:6])
        return ask(text)
    story.plug, story.ask = pressed_at_first, hand
    assert story.tell() == "passed at once" and tries == [1, 6]


def test_the_stories_can_fail(monkeypatch):
    prepared = cli._prepared

    def dumb(work, say):
        return prepared(work, lambda text: say(text.split(chr(10))[0]))
    monkeypatch.setattr(cli, "_prepared", dumb)
    assert any("does not say what to do" in (stories.tell(s, "a plug comes loose")[1] or "") for s in range(6))
    monkeypatch.setattr(cli, "_prepared", prepared)
    monkeypatch.setattr(stories.Story, "label", lambda self, text: None)
    assert "bears the label None" in stories.tell(0, "nothing")[1]
