"""The gamepad's device layer on the real pygame, with SDL's own virtual gamepad in place of one of plastic: a pad that goes, comes back,
is swapped for another within one look, or lacks a control. Everywhere else in the suite the samples are made up."""

import ctypes
import os
import threading
import time
import types
from pathlib import Path

import pytest

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
pygame = pytest.importorskip("pygame", reason="pygame is not installed here; on the Duck it is")

from soduck import stage_pi  # noqa: E402
from soduck.drive import Drive  # noqa: E402
from soduck.gamepad import Device, identify  # noqa: E402

XBOX = (6, 12, 1)                                        # axes, buttons, hats


@pytest.fixture
def sdl():
    """SDL as pygame has loaded it, with no gamepad there at the start and none left at the end."""
    try:
        with open("/proc/self/maps", encoding="utf-8") as maps:
            path = next(line.split(maxsplit=5)[5].strip() for line in maps if "libSDL2-2" in line)
    except (OSError, StopIteration):
        pytest.skip("SDL is not to be found in this process")
    lib = ctypes.CDLL(path)
    lib.SDL_JoystickOpen.restype = ctypes.c_void_p
    pygame.init()
    pygame.joystick.init()
    yield lib
    while lib.SDL_NumJoysticks() > 0:
        lib.SDL_JoystickDetachVirtual(0)
    pygame.event.get()


def plug(sdl, controls=XBOX):
    assert sdl.SDL_JoystickAttachVirtual(1, *controls) >= 0


def push(sdl, value, axis=1):
    assert sdl.SDL_JoystickSetVirtualAxis(ctypes.c_void_p(sdl.SDL_JoystickOpen(0)), axis, ctypes.c_int16(round(value * 32767))) == 0


def waited(until):
    end = time.monotonic() + 10.0
    while not until():
        assert time.monotonic() < end
        time.sleep(0.02)


@pytest.fixture
def looked(sdl, monkeypatch):
    """seen(): the device's sample of a moment later. Its thread must live through all of it."""
    broke = []
    monkeypatch.setattr(threading, "excepthook", lambda args: broke.append(args.exc_value))
    device = Device()
    device.start()

    def seen():
        began = time.monotonic()                             # two looks later, however busy the computer is
        while not broke and not (device.latest is not None and device.latest.t > began + 0.12) and time.monotonic() < began + 10.0:
            time.sleep(0.02)
        assert not broke and device._thread.is_alive(), broke
        return device.latest
    yield seen
    device.stop()
    device._thread.join(5)


def test_a_pad_that_comes_goes_and_comes_back(sdl, looked):
    assert not looked().connected
    for value in (0.5, -0.25):
        plug(sdl)
        push(sdl, value)
        there = looked()
        assert there.connected and there.axes["left_y"] == pytest.approx(value, abs=0.001) and not there.buttons["A"]
        sdl.SDL_JoystickDetachVirtual(0)
        assert not looked().connected


@pytest.mark.parametrize("first", ["the new one is there first", "the old one goes first"])
def test_a_pad_that_comes_back_within_one_look_is_the_one_that_is_read(sdl, looked, first):
    """The old one would answer for ever, its sticks centred: the robot stands, and no button does anything."""
    plug(sdl)
    push(sdl, 0.5)
    assert looked().axes["left_y"] == pytest.approx(0.5, abs=0.001)
    if first == "the new one is there first":
        plug(sdl)
        sdl.SDL_JoystickDetachVirtual(0)
    else:
        sdl.SDL_JoystickDetachVirtual(0)
        plug(sdl)
    push(sdl, -0.7)
    seen = [looked() for _ in range(4)]                     # its going may be read a look later
    assert seen[-1].connected and seen[-1].axes["left_y"] == pytest.approx(-0.7, abs=0.001)


def test_a_tap_that_is_over_before_the_next_look_is_heard(sdl, monkeypatch):
    """B for thirty milliseconds, as one hits it in a fright: every second one was lost."""
    plug(sdl)
    device, seen, events, looks = Device(), [], pygame.event.get, []
    monkeypatch.setattr(Device, "latest", property(lambda self: None, lambda self, value: seen.append(value)), raising=False)

    def with_a_tap():
        looks.append(1)
        got = []
        if len(looks) % 4 == 0:
            own = ctypes.c_void_p(sdl.SDL_JoystickOpen(0))
            for down in (1, 0):                              # down and up again since the last look
                sdl.SDL_JoystickSetVirtualButton(own, 1, down)
                got += events()
        return got + events()
    monkeypatch.setattr(pygame.event, "get", with_a_tap)
    device.start()
    try:
        waited(lambda: len(seen) >= 18)
    finally:
        device.stop()
    b = [s.buttons["B"] for s in seen[4:16]]
    assert b.count(True) == 3 and not any(x and y for x, y in zip(b, b[1:]))        # each once, and let go after it


def test_another_pad_that_lacks_a_control_is_no_link_and_does_not_end_the_reading(sdl, looked):
    plug(sdl, (2, 4, 0))
    assert not looked().connected
    sdl.SDL_JoystickDetachVirtual(0)
    plug(sdl)
    assert looked().connected


def test_another_pad_than_the_one_learned_is_not_listened_to(sdl):
    """Its stick may count the other way: a pad taken up in the middle of a walk sent the robot back."""
    plug(sdl)
    push(sdl, 0.5)
    name = pygame.joystick.Joystick(0).get_name()
    for learned, heard in (("another", False), (name, True), (None, True)):
        device = Device(name=learned)
        device.start()
        try:
            waited(lambda: device.latest is not None and (device.latest.connected or device.stranger is not None))      # noqa: B023
            assert device.latest.connected is heard and device.stranger == (None if heard else name)
        finally:
            device.stop()


def test_a_pad_that_does_not_open_yet_is_no_link_and_does_not_end_the_reading(sdl, looked, monkeypatch):
    """Over Bluetooth it can be in the list before it opens."""
    opens, tries = pygame.joystick.Joystick, []

    def not_yet(index):
        tries.append(index)
        if len(tries) < 3:
            raise pygame.error("Unable to open /dev/input/event5")
        return opens(index)
    monkeypatch.setattr(pygame.joystick, "Joystick", not_yet)
    plug(sdl)
    assert any(looked().connected for _ in range(10)) and len(tries) >= 3     # a fourth where the last pad's going was read after it


@pytest.mark.parametrize("answer", [True, False, pygame.error("no haptics")], ids=["it buzzes", "it cannot", "its driver fails"])
def test_a_refusals_buzz_reaches_the_pad_once_and_never_ends_the_reading(sdl, monkeypatch, answer):
    opens, buzzed = pygame.joystick.Joystick, []

    class Real:                                              # the pad that is there, with a motor in it
        def __init__(self, index):
            self.pad = opens(index)

        def __getattr__(self, name):
            return getattr(self.pad, name)

        def rumble(self, low, high, ms):
            buzzed.append((low, high, ms))
            if isinstance(answer, Exception):
                raise answer
            return answer
    monkeypatch.setattr(pygame.joystick, "Joystick", Real)
    device = Device()
    device.start()
    try:
        plug(sdl)
        push(sdl, 0.5)
        waited(lambda: device.latest is not None and device.latest.connected)
        device.rumble()
        waited(lambda: buzzed)
        push(sdl, -0.5)
        waited(lambda: device.latest.axes.get("left_y", 0.0) < 0.0)
        assert buzzed == [(0.6, 0.6, 250)] and device.can_rumble is (answer is True) and device._thread.is_alive()
    finally:
        device.stop()
        device._thread.join(5)


def test_a_drive_that_is_closed_reads_the_pad_no_longer(sdl):
    """A stage makes one drive after the other. Each reader takes the news that a pad went from the others, whose old one then answers for ever."""
    drive, device = Drive(types.SimpleNamespace(clock=time.monotonic)), Device()
    drive.controller = types.SimpleNamespace(pad=device)
    device.start()
    waited(lambda: device.latest is not None)
    drive.close()
    assert not device._thread.is_alive()


def test_stage_1s_raw_pad_reads_the_one_that_is_there(sdl):
    pad = stage_pi.Pad()
    assert pad.read() is None
    plug(sdl)
    axes, buttons, hats = pad.read()
    assert (len(axes), len(buttons), len(hats)) == XBOX and not pad.rumble()
    sdl.SDL_JoystickDetachVirtual(0)
    plug(sdl)
    push(sdl, -0.7)
    pad.read()
    assert pad.read()[0][1] == pytest.approx(-0.7, abs=0.001)
    sdl.SDL_JoystickDetachVirtual(0)
    assert pad.read() is None


def test_identify_names_each_control_as_it_is_used(sdl, monkeypatch, capsys):
    """With it a mapping file is corrected. What the hand does comes in between two looks at the events."""
    identify(0.1)
    assert "no controller found" in capsys.readouterr().out
    plug(sdl)
    looks, events = [], pygame.event.get
    press = lambda control, *value: getattr(sdl, f"SDL_JoystickSetVirtual{control}")(ctypes.c_void_p(sdl.SDL_JoystickOpen(0)), *value)        # noqa: E731

    def with_a_hand():
        looks.append(1)
        if len(looks) == 3:
            push(sdl, 0.3, axis=0)                           # a stick that only rests a little off is not named
            push(sdl, -0.9, axis=3)
            press("Button", 7, 1)
            press("Hat", 0, 1)
        return events()
    monkeypatch.setattr(pygame.event, "get", with_a_hand)
    identify(2.0)                                           # half a second is too short on a busy computer
    out = capsys.readouterr().out
    assert "6 axes, 12 buttons, 1 hats" in out and "axis 3: -0.90" in out and "button 7" in out and "hat 0: (0, 1)" in out and "axis 0" not in out, out
