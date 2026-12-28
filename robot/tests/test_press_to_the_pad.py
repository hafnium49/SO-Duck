"""An arm that is paused as the battery turns critical, or a servo hot: what the program says of the next press is what that press does. The stored motions, no servos."""

import numpy as np
import pytest

from soduck import gamepad as gp
from soduck import library
from soduck.modes import HOT_NOTICE_S, ModeMachine, Status
from soduck.config import LOOP_HZ
from soduck.motions import Motion, Player
from test_control import run
from test_stage_robot import duck, take

SETS, RESTANCE, _ = library.load()
WHY = {"battery": {"battery": "critical"}, "hot": {"hot": True}}


class Arm:
    """At the hub of the walking stance; go(...) is some cycles, the first with the presses, and keeps what is said."""

    def __init__(self):
        self.m = ModeMachine(sets=dict(SETS), restance=dict(RESTANCE))
        self.st = Status(present=SETS["walking"].hub.copy(), jaw=0.0, stance="walking", feet_off_ground=False, jaw_open=False)
        self.said = []
        self.go("start")
        self.m.arm_mode, self.m.selected = "stored", self.m.targets.index("overhead")

    def go(self, *kinds, cycles=1):
        for k in range(cycles):
            self.said += run(self.m, self.st, [gp.Intent(kind) for kind in kinds] if k == 0 else ()).messages

    def out(self):
        return float(np.degrees(np.abs(self.st.present[10:] - self.m.hub[10:]).max()))

    def paused(self, pause, why):
        self.go("go", cycles=200)
        if "park" in pause:
            self.go("park", cycles=3)
        if "link" in pause:
            self.st.link_lost = True
            self.go(cycles=60)
            self.st.link_lost = False
        else:
            self.go("go", cycles=60)
        self.go(cycles=5)
        vars(self.st).update(WHY[why])
        self.go(cycles=50)
        assert self.m.mode == "moving" and self.m.player.at_rest and "goes to its pad" in self.said[-1]

    def to_the_pad(self):
        """How far out it has been on its way there."""
        most = self.out()
        for _ in range(3000):
            self.go()
            if self.m.after != "park" and self.m.mode != "park":
                most = max(most, self.out())
        assert self.m.mode == "park", self.said[-3:]
        return most


@pytest.mark.parametrize("why", ["battery", "hot"])
@pytest.mark.parametrize("better", [False, True])
@pytest.mark.parametrize("pause, press", [("park, link", "go"), ("park, link", "park"), ("link", "park"), ("A", "park"), ("A", "go"), ("link", "go")])
def test_the_press_that_is_asked_for_takes_the_arm_to_its_pad_and_never_out(pause, press, better, why):
    """In one cycle it was resumed and held again: it went on to the target with neither B nor a lost link to stop it. A reader found it."""
    arm = Arm()
    arm.paused(pause, why)
    was = arm.out()
    if better:                                           # it has cooled, or the battery reads more again
        arm.st.battery, arm.st.hot = "ok", False
        arm.go(cycles=200)
    arm.go(press)
    assert arm.to_the_pad() < was + 1.0


@pytest.mark.parametrize("ends", ["stop", "link"])
@pytest.mark.parametrize("pause, press", [("park, link", "go"), ("A", "park"), ("link", "park")])
def test_b_and_a_lost_link_stop_the_arm_after_that_press(pause, press, ends):
    arm = Arm()
    arm.paused(pause, "battery")
    arm.go(press, cycles=25)
    if ends == "stop":
        arm.go("stop")
    else:
        arm.st.link_lost = True
    arm.go(cycles=50)
    there = arm.st.present.copy()
    arm.go(cycles=50)
    assert np.allclose(arm.st.present, there, atol=1e-4)


@pytest.mark.parametrize("where", ["at the target", "turning back"])
def test_the_press_that_brings_the_link_back_gives_its_time_before_the_arm_parks(where):
    arm = Arm()
    arm.go("go", cycles=600 if where == "at the target" else 200)
    if where == "turning back":
        arm.st.battery = "critical"
        arm.go(cycles=3)
    arm.st.link_lost = True
    arm.go(cycles=30)
    arm.st.battery = "critical"
    arm.go(cycles=100)
    arm.st.link_lost, there = False, arm.st.present.copy()
    arm.go(cycles=round((HOT_NOTICE_S - 0.5) * LOOP_HZ))
    assert np.allclose(arm.st.present, there, atol=1e-4) and any("hands away from the arm, it parks in 5 s" in t for t in arm.said), arm.said[-3:]
    arm.to_the_pad()


def test_an_arm_that_has_said_that_it_parks_does_so_though_the_battery_reads_better():
    arm = Arm()
    arm.go("go", cycles=200)
    arm.st.battery = "critical"
    arm.go(cycles=3)
    assert "then it parks" in arm.said[-1]
    arm.st.battery = "ok"
    arm.to_the_pad()


def test_a_motion_resumed_and_held_in_one_cycle_stays_where_it_is():
    player = Player()
    player.start(Motion([np.zeros(16), np.full(16, 0.5)]), np.zeros(16))
    for _ in range(20):
        player.step()
    player.hold()
    while not player.at_rest:
        player.step()
    there = player.t
    player.resume()
    player.hold()
    for _ in range(50):
        player.step()
    assert player.t == there and player.at_rest


def test_no_pickup_begins_on_a_stand_that_the_wait_for_the_gamepad_has_changed(tmp_path, monkeypatch):
    """The gamepad slept while the cube was set; the stand had been looked at before it was woken."""
    from soduck import drive
    rig, _ = duck(tmp_path, 6)
    cube, began = rig.hands.answers["20 mm cube into its square"], []
    rig.hands.answers["20 mm cube into its square"] = lambda p: (cube(p), setattr(rig, "pad_gone", True))[0]

    def woken(r):
        r.pad_gone = False
        r.body.presses.append(("A", {}, 0.1))
    rig.on_say["The gamepad's link is lost"] = woken
    rig.hands.answers["Hands clear of the arm and the cube"] = lambda p: (began.append("asked"), setattr(rig.body, "feet", (True, False)))[0]
    cycle = drive.Drive.cycle

    def seen(self):
        row = cycle(self)
        if self.machine.mode == "moving" and "pickup" in str(self.machine.player.motion.name):
            began.append("pickup")
        return row
    monkeypatch.setattr(drive.Drive, "cycle", seen)
    assert take(rig, 6, "down", "pickups") == 1 and began == ["asked"], rig.said[-3:]
