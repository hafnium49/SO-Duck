"""What one turn of the loop costs, and what must not interrupt it: the robot's computer is about ten times slower than a PC."""

import cProfile
import gc
import pstats
import shutil
import time
import tracemalloc
from types import SimpleNamespace

import numpy as np
import pytest

from soduck import arm as armlib
from soduck import cli, config, controller, library, settle, stage, stage_pi, stage_robot, watches
from soduck import feetech as ft
from soduck.hwi import HWI

import random_faults


def loops_ms():
    """A fixed piece of plain Python, so that a slow or busy computer counts for nothing."""
    def once():
        t, x = time.process_time(), 0
        for i in range(20000):
            x += i & 3
        return 1e3 * (time.process_time() - t)
    return min(once() for _ in range(20))


def test_one_turn_of_the_program_stays_cheap():
    """1.0 to 1.3 of these pieces when it was written, and 2.3 to 3 before that day: seventeen calls of np.cross took a third. Another computer has its own share:
    1.6 there for that same program, and 1.8 for the one of 2026-12-28. The fifth of the turns that nothing else held up, so that a busy one counts for less."""
    pieces = lambda: float(np.quantile(stage_pi.turn_ms(8.0), 0.2)) / loops_ms()  # noqa: E731
    assert any(pieces() < 2.4 for _ in range(4)), "every turn of the loop has become dearer: PYTHONPATH=robot python robot/tests/test_speed.py says where"


def test_one_step_of_free_control_stays_cheap():
    """Counted, not timed, so that a busy computer counts for nothing: 462 calls when it was written, and 1,107 before, when it took half as long again."""
    def calls(steps):
        profile = cProfile.Profile()
        profile.runcall(stage_pi.guard_ms, steps)
        return pstats.Stats(profile).total_calls

    stage_pi.guard_ms(1)
    assert (calls(400) - calls(100)) / 300 < 600, "free control's step has become dearer, and stage 1 may leave it off on the Pi"


def test_a_motion_made_in_mid_loop_is_timed_at_once():
    """The way back, and what is left after a rest: 14 ms on a cloud computer once, a tenth of a second and more on the Pi, and 1 ms now."""
    longest = max(library.load()[0]["study"].library.values(), key=lambda m: m.duration)
    profile = cProfile.Profile()
    back = profile.runcall(longest.reversed)
    calls = pstats.Stats(profile).total_calls
    assert back.duration == longest.duration and calls < 40 * len(back.durations) * 2 + 400, calls
    for k, (a, b, T) in enumerate(zip(back._stops[:-1], back._stops[1:], back.durations)):
        t = np.linspace(-0.05, T + 0.05, 40)
        assert np.array_equal(back._run_through(a, b, T, t), [back._run_at(a, b, T, x) for x in t]), k


def test_no_turn_of_the_loop_asks_the_bus_more_than_a_few_questions():
    """Once a second eight servos were asked one by one whether they still have torque: 45 ms at the Pi's pace, in one turn of 20 (2026-12-27)."""
    _, bus = cli.sim_bus({"study": library.load()[0]["study"]})
    asked, port = [], bus.port
    hwi = HWI(bus=bus)
    c = controller.Controller(hwi, *library.load()[:2], say=lambda text: None)
    c.start_checks()
    hub = library.load()[0]["study"].hub
    for i, steps in [(config.LEG_IDS[n], ft.rad_to_steps(a)) for n, a in zip(config.STUDY_LEGS, hub)] + [(config.ARM_IDS[n], hwi._arm_steps(n, a)) for n, a in zip(config.ARM, hub[10:])]:
        port.servos[i].true_position = steps
        port.servos[i].set("Present_Position", int(steps))
    c.lines.append("start")
    write = port.write
    port.write = lambda data: (asked.__setitem__(-1, asked[-1] + 1), write(data))[1]
    for k in range(400):
        asked.append(0)
        c.cycle(now=k * config.LOOP_S)
        port.step(config.LOOP_S)
    assert c.machine.mode == "arm" and c.powered
    later = asked[200:]
    assert max(later) <= 5 and later.count(max(later)) >= 3, sorted(later)[-8:]         # the state, the goals, and once a second the torque


def test_no_search_for_memory_interrupts_the_loop():
    seen = []

    class Rig:
        record = None
        say = staticmethod(lambda text: None)

    with controller.steady():
        assert not gc.isenabled()
        with controller.steady():
            pass
        assert not gc.isenabled()                        # the outer one's end, not the inner one's
    assert gc.isenabled()
    with pytest.raises(ZeroDivisionError), controller.steady():
        1 / 0
    assert gc.isenabled()
    # a stage's command and the standalone run; the walking script's own is in test_walk.py
    for module, name, begin in ((stage, "Progress", lambda: stage.run(1, (), Rig())), (cli, "_run", cli.cmd_run)):
        def noted(*args, **more):
            seen.append(gc.isenabled())
            raise ZeroDivisionError
        with pytest.MonkeyPatch.context() as patch, pytest.raises(ZeroDivisionError):
            patch.setattr(module, name, noted)
            begin()
    assert seen == [False, False] and gc.isenabled()


def test_the_loop_makes_no_memory_that_only_the_search_would_free():
    """Or a robot that is on for an hour would run out of it."""
    left, cycle = [], controller.Controller.cycle

    class Counted(random_faults.Walks):
        pass

    turns = [0]

    def counted(self, *args, **more):
        step = cycle(self, *args, **more)
        turns[0] += 1
        if turns[0] in (200, 900):
            left.append(gc.collect())
        return step

    with controller.steady(), pytest.MonkeyPatch.context() as patch:
        patch.setattr(controller.Controller, "cycle", counted)
        random_faults.try_seed(700, kind=Counted)
    assert len(left) == 2 and left[1] < 50


def test_the_telemetry_takes_no_more_than_stage_1_sets_aside_for_it():
    run = random_faults.Walks.begin()
    rows, n = run.c.recorder.rows, 300
    tracemalloc.start()
    try:
        before, first = tracemalloc.get_traced_memory()[0], len(rows)
        run.go(seconds=n * 0.02)
        taken = (tracemalloc.get_traced_memory()[0] - before) / (len(rows) - first) * rows.maxlen / 1e6
    finally:
        tracemalloc.stop()
    assert 5 < taken < stage_pi.TELEMETRY_MB, taken


def test_the_delays_are_worked_out_in_the_memory_of_one_recording(tmp_path):
    """Stage 3 files about 117 of them, a gigabyte together once they are read, and the Pi has 0.5."""
    run = random_faults.Walks.begin()
    run.go("arm", seconds=3.0)
    run.c.recorder.save(tmp_path / "one.gz")
    peaks = {}
    for n in (2, 12):
        rig = SimpleNamespace(folder=tmp_path / str(n), say=lambda text: None, file=lambda name, data: None)
        rig.folder.mkdir()
        for k in range(n):
            shutil.copy(tmp_path / "one.gz", rig.folder / f"study_{k:02d}.jsonl.gz")
        tracemalloc.start()
        try:
            stage_robot.delays(rig, SimpleNamespace(check=lambda *a, **k: None, note=lambda *a: None, reading=lambda *a, **k: None))
            peaks[n] = tracemalloc.get_traced_memory()[1] / 1e6
        finally:
            tracemalloc.stop()
    assert peaks[12] < 1.3 * peaks[2], peaks


def test_the_soles_are_kept_for_the_same_legs_only():
    arm, rng = armlib.load_arm(), np.random.default_rng(1)
    postures = [rng.uniform(-0.5, 0.5, 10) for _ in range(3 * armlib.KEPT)]
    fresh = [np.array(armlib.sole_frames(armlib.load_arm(), q)) for q in postures[:20]]
    for _ in range(2):
        for q, want in zip(postures, fresh):
            assert np.array_equal(np.array(armlib.sole_frames(arm, q)), want)
    assert len(arm.kept_soles) == armlib.KEPT
    changed = postures[0].copy()
    before = np.array(armlib.sole_frames(arm, changed))
    changed[3] += 0.1                                    # the same array, written to since
    assert not np.array_equal(np.array(armlib.sole_frames(arm, changed)), before)
    with pytest.raises(ValueError):
        armlib.sole_frames(arm, changed)[0][0, 0] = 1.0


def test_gravity_is_the_sum_over_what_each_joint_carries():
    """Written out against the definition: each body beyond the joint, its weight at its centre of mass, about the joint's axis."""
    from soduck import guard
    arm, rng = armlib.load_arm(), np.random.default_rng(2)
    for _ in range(20):
        q, jaw, payload = rng.uniform(-1.5, 1.5, 6), rng.uniform(0, 1), rng.choice([0.0, 0.1])
        up = rng.normal(size=3)
        arm.up = up / np.linalg.norm(up)
        Rs, ps = arm.fk(q, jaw)
        for k, got in enumerate(settle.gravity(arm, q, jaw, payload)):
            carried = [(arm.m[b], Rs[b] @ arm.c[b] + ps[b]) for b in range(k, 7)] + [(payload, ps[7])]
            want = sum(np.cross(at - ps[k], -guard.G * m * arm.up) for m, at in carried) @ Rs[k][:, 2]
            assert got == pytest.approx(want, abs=1e-12)


def test_cross_and_turned():
    rng = np.random.default_rng(3)
    for _ in range(20):
        a, b, v = rng.normal(size=(3, 3))
        assert np.allclose(watches.cross(a, b), np.cross(a, b), atol=1e-14)
        assert np.array_equal(watches.turned(v, a, a), v)
        if a @ b > -0.9 * np.linalg.norm(a) * np.linalg.norm(b):
            n = watches.turned(a, a, b)
            assert np.allclose(n / np.linalg.norm(n), b / np.linalg.norm(b))


if __name__ == "__main__":
    profile = cProfile.Profile()
    profile.runcall(stage_pi.turn_ms, 20.0)
    pstats.Stats(profile).sort_stats("cumulative").print_stats(45)
