"""The walking trials of DESIGN 7.7, for one policy file. Simulation only.

    python spikes/walking/trials.py <Open_Duck_Playground at b9be205> <policy.onnx> [--contract FILE]
           [--only score,carry,stop,...] [--jobs N] [--out FILE.json]

Rerun it whenever hollow/robot.xml, spikes/handoff/handoff.json or the policy changes: it reads all
three at the start and records their checksums. About half an hour on four cores.
report.py turns the results into the tables of REPORT.md.

A trial: the robot stands STAND_S under the policy, gets a command for some seconds, and is watched
WATCH_S after the command is let go. A fall is the trunk tilted more than 60 degrees or its base
lower than 70 mm (sim.py).

Families:
  score   three arm postures, three floors, standing, a 20 s walk and four stops.
  carry   the carry posture on fourteen slightly different robots, and arm moves while walking.
  stop    the ten leg angles after a stop, for each kind of command, floor, gait and moment of letting go.
  command every direction, single and combined, both gaits, on the slightly different robots.
  sensor  delays, noise, the accelerometer's offset, a dead and a frozen IMU.
  body    soft arm joints, a flexing mount, a low battery, badly set leg zeros, a push on the arm, the arm parked.
  arm_off the carry posture 5 degrees off at one arm joint at a time.
  load    a mass at the tool point that the program does not know of.
  imu     what the program can do when the IMU dies while walking.
  pause   what it can do when the walk is paused or the gamepad's link is lost while walking.
  react   what it does now in all three cases, on the four robots with every fault at once.
  zeros   legs whose ankles read wrong by up to 6 deg, with how far the soles then read off level.
  servo   a leg's servo that goes silent while walking: a stop, or slow steps on.
  servo_end  the same to the end: a stop, or steps for 3 or 10 s and then the stop.
"""

import argparse
import hashlib
import json
import math
import sys
from dataclasses import asdict
from functools import cache
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sim  # noqa: E402
from sim import DT, REPO, Robot, replace  # noqa: E402
from soduck import config  # noqa: E402
from soduck import policy as policylib  # noqa: E402
from soduck.arm import LegGyro, floor_off, soles_off  # noqa: E402
from soduck.controller import SILENT_S, StillWatch  # noqa: E402
from soduck.modes import HOLD_AFTER_S, STEP_ON  # noqa: E402
from soduck.motions import MAX_ACCEL, MAX_SPEED  # noqa: E402

STAND_S, WATCH_S = 2.0, 6.0
X, Y, YAW = 0.15, 0.2, 1.0                     # the gamepad's full sticks (upstream's ranges)
NOTICE_S = 0.1                                 # a frozen IMU counts as dead after this long while walking (robot/soduck/watches.py)
FAST = 1.3                                     # LB's gait
NORMAL = 1.0                                   # the gait without LB: what the policy's clearance names (cleared_gait), or --gait while one is being looked for
FLOORS = (0.5, 0.6, 0.7)
CARRY = "fold_waypoint"                        # the proposed carry posture (spikes/handoff)

TOOL = (-0.0079, -0.0002, -0.0981)      # m: the tool point in the gripper's frame (hollow/robot.xml, gripperframe)
COMMANDS, MIXED = {}, {}


def set_limits(x=X, y=Y, yaw=YAW):
    """The full sticks' commands. Narrower ones are tried when a policy falls at the gamepad's own."""
    global X, Y, YAW
    X, Y, YAW = x, y, yaw
    COMMANDS.update({"forward": (X, 0, 0), "backward": (-X, 0, 0), "left": (0, Y, 0), "right": (0, -Y, 0),
                     "turn left": (0, 0, YAW), "turn right": (0, 0, -YAW)})
    MIXED.update({"forward, left": (X, Y, 0), "forward, right": (X, -Y, 0), "backward, left": (-X, Y, 0), "backward, right": (-X, -Y, 0),
                  "forward, turn left": (X, 0, YAW), "forward, turn right": (X, 0, -YAW),
                  "backward, turn left": (-X, 0, YAW), "backward, turn right": (-X, 0, -YAW),
                  "left, turn left": (0, Y, YAW), "left, turn right": (0, Y, -YAW), "right, turn left": (0, -Y, YAW), "right, turn right": (0, -Y, -YAW),
                  "all, left": (X, Y, YAW), "all, right": (-X, -Y, -YAW)})


set_limits()


@cache
def cleared_gait(policy):
    """The gait at which the program walks this policy: what its clearance in the repository says, and upstream's without one."""
    known = policylib.CLEARED / f"{policylib.digest(policy)}.json"
    return float(json.loads(known.read_text(encoding="utf-8")).get("gait", 1.0)) if known.exists() else 1.0


def set_gait(gait):
    global NORMAL
    NORMAL = gait


SOFT_ARM = 16 * 0.661                          # N m/rad: the program's P 16 at Rhoban's BAM stiffness (robot/soduck/simbus.py)
MOUNT = 1 / math.radians(0.259)                # N m/rad: the mount's seat (hollow/README.md)
# Robots a little off the nominal one: floors, masses, and the delay any real loop has.
ROBOTS = {
    "nominal": Robot(), "floor 0.5": Robot(friction=0.5), "floor 0.7": Robot(friction=0.7),
    "no equipment": Robot(equipment=False),
    "trunk 10 % lighter": Robot(mass_scale=(("trunk_assembly", 0.9),)), "trunk 10 % heavier": Robot(mass_scale=(("trunk_assembly", 1.1),)),
    "trunk 100 g more at the back": Robot(extra=(("trunk_assembly", 0.1, (-0.10, 0, 0.0)),)),
    "arm 10 % lighter": Robot(mass_scale=(("arm", 0.9),)), "arm 10 % heavier": Robot(mass_scale=(("arm", 1.1),)),
    "goals one step late": Robot(action_delay=1),
}
# Every fault at a plausible size at once: what the first robot could be like.
WORST = {f"all together {n}": Robot(action_delay=1, imu_delay=1, joint_delay=1, noise=1.0, arm_kp=SOFT_ARM, mount_flex=MOUNT, leg_voltage=0.95, accel_bias=0.0,
                                    leg_offset_deg=(("left_ankle", a), ("right_ankle", b)), friction=f, seed=n)
         for n, (a, b, f) in enumerate(((1, 1, 0.6), (-1, -1, 0.6), (1, -1, 0.5), (-1, 1, 0.7)), 1)}
ROBOTS |= WORST


def begun_at(start):
    """stand_s of a walk's start-th try: each begins two cycles in fifteen of a stride on (upstream's stride is 27 cycles)."""
    return STAND_S + DT * (7 * start % 27)


class ArmMove:
    """A move of the arm at the program's own speed and acceleration limits, straight in joint angles."""

    def __init__(self, start, end):
        self.start, self.end = np.asarray(start, float), np.asarray(end, float)
        length = float(np.abs(self.end - self.start).max())
        ramp = MAX_SPEED ** 2 / MAX_ACCEL
        if length >= ramp:
            self.ta, self.total = MAX_SPEED / MAX_ACCEL, length / MAX_SPEED + MAX_SPEED / MAX_ACCEL
        else:
            self.ta = math.sqrt(length / MAX_ACCEL)
            self.total = 2 * self.ta
        self.length = max(length, 1e-9)

    def at(self, t):
        t = min(max(t, 0.0), self.total)
        v, ta = MAX_ACCEL * self.ta, self.ta
        s = MAX_ACCEL * t * t / 2 if t < ta else v * (t - ta / 2) if t < self.total - ta else self.length - MAX_ACCEL * (self.total - t) ** 2 / 2
        return self.start + (self.end - self.start) * min(s / self.length, 1.0)


_ONCE = {}


def once(spec):
    """The policy session, contract and guard, made once in each worker."""
    if spec not in _ONCE:
        from soduck.arm import load_arm
        _ONCE[spec] = (sim.session(spec[1]), policylib.load(spec[1], spec[2]), load_arm())
    return _ONCE[spec]


def so_duck(spec, robot, posture, jaw, session, contract, guard):
    return sim.Sim(spec[0], robot, posture, jaw), sim.Walker(session, contract, guard)


def trial(job):
    """One trial. job: spec, robot, arm (posture name or six angles), command, walk_s and the options below."""
    spec, robot = job["spec"], job["robot"]
    session, contract, guard = once(spec)
    posture = sim.carry(job["arm"]) if isinstance(job["arm"], str) else np.asarray(job["arm"])
    jaw = 0.0 if job["arm"] == "park" else sim.JAW_OPEN
    r, w = job.get("duck", so_duck)(spec, robot, posture, jaw, session, contract, guard)
    command, gait = np.array(job.get("command", (0, 0, 0)), float), job["gait"] if "gait" in job else cleared_gait(job["spec"][1])
    walk_s, watch = job.get("walk_s", 0.0), job.get("watch_s", WATCH_S)
    stand_s = job.get("stand_s", STAND_S)        # with another one the walk begins at another moment of the stride
    begin, end = round(stand_s / DT), round((stand_s + walk_s) / DT)
    total = end + round(watch / DT)
    move = job.get("move")                       # (from, to, start_s): an arm move that starts start_s into the walk
    mover = ArmMove(sim.carry(move[0]), sim.carry(move[1])) if move else None
    push = job.get("push")                       # (newtons, direction deg, at_s): 0.1 s at the wrist
    fault, reaction = job.get("fault"), job.get("reaction")   # ("zero" or "frozen", at_s), what the program does about it
    fault_step = None if fault is None else begin + round(fault[1] / DT)
    held = None
    tilt, clearance, arm_error, at_limit, leg_limit, headings, moving = 0.0, math.inf, 0.0, 0, np.zeros(10), [], 0
    late, frozen, standing, still, last = [], None, [], StillWatch(), sim.HOME[sim.LEG]
    stood, soles = [], {}                        # the legs as read in the last half second before the walk, and what the soles read then
    start = None
    leg_gyro = LegGyro(guard)
    silent, stuck = job.get("silent"), None      # (leg joint, at_s): its servo answers nothing more and holds its last goal
    joint = None if silent is None else [sim.JOINTS[k] for k in sim.LEG].index(silent[0])
    silent_step = None if silent is None else begin + round(silent[1] / DT)
    for i in range(total):
        if r.fell():
            return soles | dict(fell=True, t_s=round(i * DT, 2), direction=r.fall_direction(),
                        phase="stand" if i < begin else "walk" if i < end else "after")
        if i == begin:
            start = (r.d.qpos[:2].copy(), r.heading())
            if job.get("soles"):                 # without the 1.3 that is added for the policy alone
                up = np.mean(standing, axis=0)[3:] - (robot.accel_bias, 0, 0)
                legs = np.mean(stood, axis=0)
                soles = dict(soles_deg=[round(v, 1) for v in soles_off(guard, legs, up)], floor_deg=[round(v, 1) for v in floor_off(guard, legs, up)])
        reading = r.read()
        if begin - 25 <= i < begin:
            standing.append(reading[0])
            stood.append(reading[1])
        dead = fault_step is not None and i >= fault_step
        if dead:
            if frozen is None:
                frozen = np.zeros(6) if fault[0] == "zero" else reading[0].copy()
            reading = (frozen, *reading[1:])
        mute = silent_step is not None and i >= silent_step
        if mute:                                     # the policy goes on with that servo's last reading, as upstream's get_obs is given it
            stuck = (reading[1][joint], last[joint]) if stuck is None else stuck
            legs, speeds = reading[1].copy(), reading[2].copy()
            legs[joint], speeds[joint] = stuck[0], 0.0
            reading = (reading[0], legs, speeds, *reading[3:])
        paused = job.get("pause")                    # (what the program does, at_s): "hold" the legs at once, or "stop" first
        if paused and i * DT - stand_s >= paused[1]:
            since, reaction = i * DT - stand_s - paused[1], paused[0]
        else:
            since = None
        # What the program notices: all zeros at once, a frozen reading after `notice_s` (watches.ImuWatch), and what it does then.
        if since is None:
            since = (i - fault_step) * DT - (0.0 if fault[0] == "zero" else job.get("notice_s", NOTICE_S)) if dead else -1.0
            since = (i - silent_step) * DT - SILENT_S if mute else since
        told = command if begin <= i < end else np.zeros(3)
        if since >= 0 and reaction is not None:
            told = np.zeros(3)
            steps_s = 0.0 if not reaction.startswith("step on") else float(reaction[8:-2] or "inf")          # "step on", or "step on 3 s" and then a stop
            if since < steps_s:
                told = np.array(STEP_ON[:3])
            since_stop = since - steps_s
            if reaction == "stop, told how the legs turn":  # what the program does: the gyro worked out from the legs, gravity as it stood
                turn = leg_gyro.rate(reading[1], reading[4], DT)
                reading = (np.r_[turn, np.mean(standing, axis=0)[3:]], *reading[1:])
            elif reaction.startswith("stop, told"):          # the policy is told something better than the dead reading
                reading = (np.zeros(6) if reaction == "stop, told zeros" else np.r_[0, 0, 0, np.mean(standing, axis=0)[3:]], *reading[1:])
        # The legs are held as the program does it (modes._policy_off): at the last goals, once they stand still as read,
        # or after HOLD_AFTER_S.
        stopping = since >= 0 and reaction is not None and since_stop >= 0
        stands = still.update(i * DT, reading[1], stopping)
        if stopping and (reaction == "hold" or stands or since_stop > HOLD_AFTER_S):
            if held is None:
                held, held_s = last, since
        if held is None:
            last = w.step(reading, told, gait if i >= begin or gait != FAST else job.get("normal", NORMAL))    # LB is pressed with the stick
        if stuck is not None:
            last = np.where(np.arange(10) == joint, stuck[1], last)
        r.write_legs(last)
        if mover is not None:
            t = i * DT - stand_s - move[2]
            goal = mover.at(t)
            r.write_arm(goal)
            if 0 <= t <= mover.total:
                moving += 1
                at_limit += r.servo_share()[1].max() > 0.999
                arm_error = max(arm_error, float(np.abs(r.true_arm()[:6] - goal).max()))
        if push is not None:
            wrist = r.m.body("wrist_flex_linkage").id
            now = push[2] <= i * DT - stand_s < push[2] + 0.1
            a = r.heading() + math.radians(push[1])
            r.d.xfrc_applied[wrist, :3] = push[0] * np.array([math.cos(a), math.sin(a), 0]) if now else 0
        r.advance()
        headings.append(r.heading())
        if i >= begin:
            tilt = max(tilt, r.tilt_deg())
            leg_limit += r.servo_share()[0] > 0.999
        if i % 5 == 0 and job.get("clearance"):
            clearance = min(clearance, body_clearance(guard, r))
        if i >= total - 50:
            late.append((r.true_legs(), np.abs(r.d.qvel[r.leg_v]).max(), r.d.ctrl[r.leg_act].copy(), r.tilt_deg()))
    if start is None:
        start = (r.d.qpos[:2].copy(), headings[-1])
    h = np.unwrap(headings)
    out = soles | dict(fell=False, tilt_deg=round(tilt, 1), leg_limit_share=round(float(leg_limit.max()) / max(total - begin, 1), 4))
    if walk_s:
        d = r.d.qpos[:2] - start[0]
        c, s = math.cos(start[1]), math.sin(start[1])
        out |= dict(moved_m=[round(float(d[0] * c + d[1] * s), 3), round(float(-d[0] * s + d[1] * c), 3)],
                    turned_deg=round(math.degrees(h[-1] - h[begin]), 1))
    if late:
        legs = np.array([x[0] for x in late])
        out |= dict(legs=[round(float(v), 5) for v in legs.mean(0)], leg_sway=round(float(np.ptp(legs, axis=0).max()), 5),
                    leg_speed=round(float(max(x[1] for x in late)), 3), goals=[round(float(v), 5) for v in late[-1][2]],
                    end_tilt_deg=round(late[-1][3], 2))
    if held is not None:
        out["held_after_s"] = round(held_s, 2)
    if job.get("clearance"):
        out["clearance_mm"] = round(1000 * clearance, 1)
    if mover is not None:
        out |= dict(move_s=round(mover.total, 2), at_limit_s=round(at_limit * DT, 2), at_limit_share=round(at_limit / max(moving, 1), 3),
                    arm_error_deg=round(math.degrees(arm_error), 2))
    return out


def body_clearance(guard, r):
    """The guard's lower bound on the arm's distance to the body and the moving legs, m."""
    legs, arm = r.true_legs(), r.true_arm()
    guard.set_stance(legs)
    Rs, ps = guard.fk(arm[:6], arm[6])
    return guard.check(arm[:6], arm[6], Rs, ps, details=True)[2]["obstacle"]


# ------------------------------------------------------------------ the families
def score():
    for arm in (CARRY, "park", "overhead"):
        for f in FLOORS:
            robot = Robot(friction=f)
            yield f"{arm}, floor {f}, stand 10 s", dict(robot=robot, arm=arm, walk_s=0, watch_s=8.0)
            yield f"{arm}, floor {f}, walk 20 s", dict(robot=robot, arm=arm, command=(X, 0, 0), walk_s=20, watch_s=0)
            for s in (0.5, 1, 2, 5):
                yield f"{arm}, floor {f}, stop after {s} s", dict(robot=robot, arm=arm, command=(X, 0, 0), walk_s=s)


def carry():
    for name, robot in ROBOTS.items():
        yield f"{name}, stand 10 s", dict(robot=robot, arm=CARRY, walk_s=0, watch_s=8.0, clearance=True)
        yield f"{name}, walk 20 s", dict(robot=robot, arm=CARRY, command=(X, 0, 0), walk_s=20, watch_s=0, clearance=True)
        for s in (0.5, 1, 2, 5):
            yield f"{name}, stop after {s} s", dict(robot=robot, arm=CARRY, command=(X, 0, 0), walk_s=s)
    for kp, servo in ((None, "stiff"), (SOFT_ARM, "soft")):
        for a, b in ((CARRY, "overhead"), ("overhead", CARRY), (CARRY, "park"), ("park", CARRY)):
            for f in FLOORS:
                for walking in (True, False):
                    yield (f"move {a} to {b}, {servo} arm, floor {f}, {'walking' if walking else 'standing'}",
                           dict(robot=Robot(friction=f, arm_kp=kp), arm=a, command=(X if walking else 0, 0, 0), walk_s=10, move=(a, b, 2.0)))


def stop():
    kinds = {"none": (0, 0, 0)} | COMMANDS | {k: MIXED[k] for k in ("forward, left", "backward, right", "forward, turn left", "forward, turn right")}
    for kind, command in kinds.items():
        for f in FLOORS:
            for gait in (NORMAL, FAST):
                for s in ((5.0,) if kind == "none" else (1.0, 3.0, 3.14, 3.28, 3.42)):     # letting go at four moments of the gait
                    yield f"{kind}, floor {f}, gait {gait}, {s} s", dict(robot=Robot(friction=f), arm=CARRY, command=command, gait=gait, walk_s=s)


def command():
    for name, robot in ROBOTS.items():
        for gait in (NORMAL, FAST):
            for kind, c in (COMMANDS | MIXED).items():
                yield f"{kind}, gait {gait}, {name}", dict(robot=robot, arm=CARRY, command=c, gait=gait, walk_s=8, watch_s=4)


def sensor():
    robots = {f"goals {n} steps late": Robot(action_delay=n) for n in (1, 2, 3)}
    robots |= {f"IMU {n} steps late": Robot(imu_delay=n) for n in (1, 2, 3, 5)}
    robots |= {f"joints {n} steps late": Robot(joint_delay=n) for n in (1, 2, 3)}
    robots |= {f"goals {a}, IMU and joints {b} steps late": Robot(action_delay=a, imu_delay=b, joint_delay=b)
               for a, b in ((1, 1), (1, 2), (2, 1), (0, 3), (2, 2), (1, 3))}
    robots |= {
               "noise": Robot(noise=1.0), "noise, twice": Robot(noise=2.0),
               "accelerometer without its 1.3": Robot(accel_bias=0.0), "accelerometer 1.3 the other way": Robot(accel_bias=-1.3),
               "accelerometer 2.6": Robot(accel_bias=2.6)}
    for name, robot in robots.items():
        for kind, c in COMMANDS.items():
            yield f"{name}, {kind}", dict(robot=robot, arm=CARRY, command=c, walk_s=8, watch_s=4)
    for what in ("zero", "frozen"):
        for when, at in (("while standing", -0.5), ("while walking", 3.0)):
            for f in FLOORS:
                for kind, c in ({"none": (0, 0, 0)} | COMMANDS).items():
                    yield f"IMU {what} {when}, floor {f}, {kind}", dict(robot=Robot(friction=f), arm=CARRY, command=c, walk_s=8, watch_s=4, fault=(what, at))


def body():
    robots = {"soft arm joints": Robot(arm_kp=SOFT_ARM), "arm joints half as stiff again": Robot(arm_kp=SOFT_ARM / 2),
              "mount flexing": Robot(mount_flex=MOUNT), "mount flexing three times as far": Robot(mount_flex=MOUNT / 3),
              "soft arm on a flexing mount": Robot(arm_kp=SOFT_ARM, mount_flex=MOUNT / 3)}
    robots |= {f"battery at {v} V": Robot(leg_voltage=v / 7.4) for v in (6.6, 6.2, 5.8, 5.4)}
    for deg in (3, -3, 6, -6):
        for joint in ("ankle", "hip_pitch"):
            mirror = 1 if joint == "ankle" else -1          # the right hip pitch turns the other way
            robots[f"both {joint} zeros {deg:+d} deg"] = Robot(leg_offset_deg=((f"left_{joint}", deg), (f"right_{joint}", mirror * deg)))
    for name, robot in robots.items():
        for kind, c in COMMANDS.items():
            yield f"{name}, {kind}", dict(robot=robot, arm=CARRY, command=c, walk_s=8, watch_s=4)
    for newtons in (2, 4, 6):
        for a in range(0, 360, 45):
            for walking in (True, False):
                yield (f"push {newtons} N at {a} deg, {'walking' if walking else 'standing'}",
                       dict(robot=Robot(), arm=CARRY, command=(X if walking else 0, 0, 0), walk_s=8, watch_s=4, push=(newtons, a, 3.0)))
    for f in FLOORS:
        for kind, c in COMMANDS.items():
            yield f"arm parked, floor {f}, {kind}", dict(robot=Robot(friction=f), arm="park", command=c, walk_s=8, watch_s=4)


def arm_off():
    fold = sim.carry(CARRY)
    for k, joint in enumerate(config.ARM):
        for deg in (5, -5):
            arm = fold.copy()
            arm[k] += math.radians(deg)
            for kind, c in COMMANDS.items():
                yield f"{joint} {deg:+d} deg, {kind}", dict(robot=Robot(), arm=arm.tolist(), command=c, walk_s=8, watch_s=4)


def load():
    for grams in (20, 50, 100):
        for f in FLOORS:
            for kind, c in COMMANDS.items():
                yield (f"{grams} g in the gripper, floor {f}, {kind}",
                       dict(robot=Robot(friction=f, extra=(("gripper", grams / 1000, TOOL),)), arm=CARRY, command=c, walk_s=8, watch_s=4))


def imu():
    for what in ("zero", "frozen"):
        for reaction in ("hold", "stop", "stop, told zeros", "stop, told standing", "stop, told how the legs turn"):
            if what == "zero" and reaction == "stop, told zeros":
                continue                                    # the same as "stop"
            for notice in (NOTICE_S,) if what == "zero" else (NOTICE_S, 0.5):
                for f in FLOORS:
                    for gait in (NORMAL, FAST):
                        for kind, c in COMMANDS.items():
                            for at in (3.0, 3.14, 3.28, 3.42):
                                yield (f"{what}, noticed {notice} s, {reaction}; floor {f}, gait {gait}, {kind}, {at} s",
                                       dict(robot=Robot(friction=f), arm=CARRY, command=c, gait=gait, walk_s=10, watch_s=1, fault=(what, at),
                                            reaction=reaction, notice_s=notice))


def pause():
    for how in ("hold", "stop"):
        for f in FLOORS:
            for gait in (NORMAL, FAST):
                for kind, c in (COMMANDS | MIXED).items():
                    for at in (3.0, 3.14, 3.28, 3.42):
                        yield f"{how}; floor {f}, gait {gait}, {kind}, {at} s", dict(robot=Robot(friction=f), arm=CARRY, command=c, gait=gait, walk_s=8, watch_s=1, pause=(how, at))


def react():
    for name, robot in WORST.items():
        for gait in (NORMAL, FAST):
            for kind, c in COMMANDS.items():
                for at in (3.0, 3.14, 3.28, 3.42):
                    trial_of = dict(robot=robot, arm=CARRY, command=c, gait=gait, walk_s=8, watch_s=1)
                    yield f"pause; {name}, gait {gait}, {kind}, {at} s", trial_of | dict(pause=("stop", at))
                    for what in ("zero", "frozen"):
                        yield f"IMU {what}; {name}, gait {gait}, {kind}, {at} s", trial_of | dict(fault=(what, at), reaction="stop, told how the legs turn")


def servo():
    """A leg's servo goes silent in stride and holds its last goal, at twelve moments of the stride, watched for ten seconds more."""
    for name, robot in ({"nominal": Robot()} | WORST).items():
        for n, joint in enumerate(sim.JOINTS[k] for k in sim.LEG):
            for k in range(12):
                kind, c = list(COMMANDS.items())[(k + n) % len(COMMANDS)]
                at = 4.0 + k * 0.045 + 0.54 * (k % 3)
                for reaction in ("stop", "step on"):
                    yield (f"{joint}, {reaction}; {name}, {kind}, {at:.3f} s",
                           dict(robot=robot, arm=CARRY, command=c, walk_s=at + 1, watch_s=9, silent=(joint, at), reaction=reaction))


def servo_end():
    """The same moments to the end, 16 s after the servo goes: a stop at once, or the steps that a stage and the operator get and then the stop."""
    for name, job in servo():
        if ", stop;" in name:
            for reaction, walk_s, watch_s in (("stop", 1, 15), ("step on 3 s", 12, 4), ("step on 10 s", 12, 4)):
                yield name.replace(", stop;", f", {reaction};"), dict(job, reaction=reaction, walk_s=job["silent"][1] + walk_s, watch_s=watch_s)


def zeros():
    """Ankles that read wrong, both or one, and how far each sole reads off level while it stands."""
    for name, robot in ({"nominal": Robot()} | WORST).items():
        for which, degrees in (("both ankles", (-6, -5, -4, -3, 3, 4, 5, 6)), ("the left ankle", (-6, -5, -4, 4, 5, 6))):
            for deg in degrees:
                offset = dict(robot.leg_offset_deg)
                for joint in ("left_ankle", "right_ankle")[:2 if which == "both ankles" else 1]:
                    offset[joint] = offset.get(joint, 0) + deg
                for kind, c in COMMANDS.items():
                    yield f"{which} {deg:+d} deg; {name}, {kind}", dict(robot=replace(robot, leg_offset_deg=tuple(offset.items())), arm=CARRY, command=c, walk_s=8, watch_s=4, soles=True)


FAMILIES = dict(score=score, carry=carry, stop=stop, command=command, sensor=sensor, body=body, arm_off=arm_off, load=load, imu=imu, pause=pause, react=react, servo=servo, servo_end=servo_end, zeros=zeros)


def run(spec, families, jobs):
    todo = [(f, name, dict(gait=NORMAL) | job | dict(spec=spec)) for f in families for name, job in FAMILIES[f]()]
    out = {f: {} for f in families}
    with Pool(jobs) as pool:
        for (f, name, _), result in zip(todo, pool.imap(trial, [t[2] for t in todo], chunksize=4)):
            out[f][name] = result
    return out


def additions_digest():
    """Of the cables' and electronics' masses alone: handoff.json also records what they were checked against."""
    additions = json.loads(sim.HANDOFF.read_text(encoding="utf-8"))["additions"]
    return hashlib.sha256(json.dumps(additions, sort_keys=True).encode()).hexdigest()


def walked_legs(job):
    """The leg angles, five times a second, of a walk with the arm parked: for spikes/handoff/as_built.py --walk."""
    spec, robot, command, gait = job
    session, contract, guard = once(spec)
    r = sim.Sim(spec[0], robot, sim.carry("park"), 0.0)
    w, rows = sim.Walker(session, contract, guard), []
    for i in range(round((STAND_S + 10) / DT)):
        t = i * DT - STAND_S
        r.write_legs(w.step(r.read(), np.array(command if 0 <= t < 7 else (0, 0, 0), float), gait))
        r.advance()
        if i % 10 == 0 and t > -1:
            rows.append(r.true_legs())
    return rows


def write_legs(spec, path, jobs):
    todo = [(spec, robot, c, gait) for robot in (Robot(), WORST["all together 3"]) for gait in (NORMAL, FAST) for c in (COMMANDS | MIXED).values()]
    with Pool(jobs) as pool:
        rows = np.concatenate(pool.map(walked_legs, todo))
    names = ",".join(config.STUDY_LEGS)
    path.write_text(names + "\n" + "".join(",".join(f"{v:.3f}" for v in row) + "\n" for row in rows), encoding="utf-8")
    print(f"{len(rows)} leg postures of {len(todo)} walks: {path}")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("playground", type=Path)
    p.add_argument("policy", type=Path)
    p.add_argument("--contract", type=Path)
    p.add_argument("--only", default=",".join(FAMILIES))
    p.add_argument("--limits", type=lambda v: [float(x) for x in v.split(",")], default=[X, Y, YAW],
                   help="x,y,yaw: the largest commands tried, m/s and rad/s (default: the gamepad's)")
    p.add_argument("--gait", type=float, help="how fast the steps come without LB, times upstream's (default: what the policy's clearance says)")
    p.add_argument("--jobs", type=int, default=4)
    p.add_argument("--out", type=Path)
    p.add_argument("--legs", type=Path, help="write the leg angles of walks with the arm parked to this CSV, and nothing else")
    args = p.parse_args()
    set_limits(*args.limits)
    set_gait(cleared_gait(args.policy) if args.gait is None else args.gait)
    families = args.only.split(",")
    unknown = set(families) - set(FAMILIES)
    if unknown:
        p.error(f"unknown families {sorted(unknown)}; known: {', '.join(FAMILIES)}")
    try:
        contract = policylib.load(args.policy, args.contract)
    except policylib.Refused as exc:
        p.error(str(exc))
    spec = (str(args.playground.resolve()), str(args.policy.resolve()), None if args.contract is None else str(args.contract.resolve()))
    if args.legs:
        write_legs(spec, args.legs, args.jobs)
        return
    whole = sim.Sim(spec[0])
    result = dict(policy_sha256=contract.policy_sha256, contract_sha256=contract.file_sha256,
                  model_sha256=policylib.digest(sim.MODEL), additions_sha256=additions_digest(), mass_kg=round(whole.mass, 4), posture=CARRY, limits=args.limits, gait=NORMAL,
                  robots=json.loads(json.dumps({k: asdict(v) for k, v in ROBOTS.items()})))
    if args.out and args.out.exists():              # a family run alone joins the others, if they are of the same inputs
        before = json.loads(args.out.read_text(encoding="utf-8"))
        if all(before.get(k) == result[k] for k in ("policy_sha256", "contract_sha256", "model_sha256", "additions_sha256", "limits", "gait", "robots")):
            result = before | result
    result |= run(spec, families, args.jobs)
    for f in families:
        rows = result[f]
        falls = [k for k, v in rows.items() if v["fell"]]
        print(f"{f}: {len(rows)} trials, {len(falls)} falls")
    if args.out:
        args.out.write_text(json.dumps(result, separators=(",", ":")) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
