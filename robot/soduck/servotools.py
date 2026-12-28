"""The servo tools for seventeen servos: status, on, off and the step test (BUILD_PLAN section 5, Tools; section 11).

Counterparts of upstream's scripts at c1876c5, which address the fourteen servos of the Duck as it
was, head included, and so cannot run on the converted robot:

- check_voltage.py -> status: one sync read of all seventeen (position, speed, load, voltage,
  temperature), then each servo's offset, position limits, gains, torque limit, temperature limit,
  return delay and torque state, and whether any old head ID still answers. It writes nothing.
- turn_on.py -> on: torque on without moving. Upstream's turn_on drives the legs to their initial
  posture at low stiffness; here each servo's goal is first set to where it is, the stiffness is
  lowered, torque goes on, and after a second each servo's own P is put back. Going to a posture
  is the program's work, with its paths and checks.
- turn_off.py -> off: torque off. The arm falls and a standing robot folds when it happens, so off
  refuses unless told the robot is supported (on its stand, the arm on its pad or held).
- record_data.py -> step: the step test of BRINGUP.md's stage 2, for one arm servo on the follower
  arm's own board. Upstream's script steps servo 1 at fixed gains through another library; this
  one steps the servo given, by a few degrees within the joint's range whichever its direction,
  records position, speed, load and current as fast as the bus allows, steps it back, and files the
  record with its rise time, overshoot and error.

Gains written by on go in with the servo's lock on: they act at once and are not saved
through a power cycle (the Waveshare memory table; soduck.simbus models it).
"""

import json
import math
import time
from pathlib import Path

import numpy as np

from . import config
from . import feetech as ft
from .bus import BusError

GROUPS = {"legs": tuple(config.LEG_IDS.values()), "arm": tuple(config.ARM_IDS.values()),
          "all": tuple(config.ALL_IDS.values())}
NAMES = {i: n for n, i in config.ALL_IDS.items()}
STATUS_REGISTERS = ("Torque_Enable", "Homing_Offset", "Min_Position_Limit", "Max_Position_Limit", "P_Coefficient",
                    "D_Coefficient", "Torque_Limit", "Max_Temperature_Limit", "Return_Delay_Time")
LOW_P = 2                            # as upstream's turn_on and the controller's start
LOW_P_S = 1.0
STEP_MAX_DEG = 15.0                  # the largest step test
BUS_LOW_V, BUS_CRITICAL_V = 7.0, 6.6   # WIRING.md's thresholds at the bus


def deg(steps):
    return math.degrees(ft.steps_to_rad(steps))


# ------------------------------------------------------------------ status
def status(bus, ids=GROUPS["all"]):
    """(rows, summary). Reads only."""
    state, missing, errors = bus.read_twice(ids)
    rows = []
    for i in ids:
        row = {"id": i, "joint": NAMES.get(i, "?"), "answered": i in state}
        if i in state:
            s = state[i]
            row |= {"position_deg": round(deg(s["position"]), 2), "voltage": s["voltage"], "temperature": s["temperature"],
                    "load": s["load"], "error": errors.get(i, 0)}
            try:
                row |= bus.read_registers(i, STATUS_REGISTERS)
            except Exception as exc:                       # a servo that answered the sync read but not a register read
                row["register_error"] = str(exc)
        rows.append(row)
    volts = [r["voltage"] for r in rows if r["answered"]]
    old = [i for i in config.OLD_HEAD_IDS if bus.ping(i)]
    summary = {"answered": len(state), "missing": list(missing), "old_head_ids": old,
               "voltage": None if not volts else {"median": float(np.median(volts)), "min": min(volts), "max": max(volts)}}
    if volts:
        v = summary["voltage"]["median"]
        summary["voltage"]["level"] = "critical" if v < BUS_CRITICAL_V else "low" if v < BUS_LOW_V else "ok"
    return rows, summary


def status_lines(rows, summary):
    out = []
    for r in rows:
        if not r["answered"]:
            out.append(f"{r['id']:3d} {r['joint']:16s} does not answer")
            continue
        on = {1: "on", 0: "off"}.get(r.get("Torque_Enable"), "?")
        out.append(f"{r['id']:3d} {r['joint']:16s} {r['position_deg']:8.2f} deg  {r['voltage']:4.1f} V  {r['temperature']:3d} C  "
                   f"load {r['load']:5d}  torque {on:3s}  offset {r.get('Homing_Offset', '?')}  "
                   f"limits {r.get('Min_Position_Limit', '?')}-{r.get('Max_Position_Limit', '?')}  "
                   f"P {r.get('P_Coefficient', '?')} D {r.get('D_Coefficient', '?')}  torque limit {r.get('Torque_Limit', '?')}  "
                   f"temperature limit {r.get('Max_Temperature_Limit', '?')}  return delay {r.get('Return_Delay_Time', '?')}"
                   + (f"  status error {r['error']}" if (r.get("error") or 0) & ~(1 << 4) else ""))        # bit 4 is "torque on" by some tables
    v = summary["voltage"]
    out.append(f"{summary['answered']} of {len(rows)} answer" + (f"; missing {summary['missing']}" if summary["missing"] else ""))
    if v:
        out.append(f"bus voltage: median {v['median']:.1f} V (lowest {v['min']:.1f}, highest {v['max']:.1f}): {v['level']}"
                   f" (low below {BUS_LOW_V} V, critical below {BUS_CRITICAL_V} V)")
    out.append("old head IDs: " + (f"ANSWER {summary['old_head_ids']}" if summary["old_head_ids"] else "none answers"))
    return out


# ------------------------------------------------------------------ on and off
def turn_on(bus, ids, wait=time.sleep):
    """Torque on where each servo is: goal = present, low P, torque on, then each servo's own P back."""
    state, missing, _ = bus.read_twice(ids)
    if missing:
        raise RuntimeError(f"servos not answering: {missing}; nothing switched on")
    own_p = {i: bus.read_register(i, "P_Coefficient") for i in ids}
    for i, p in own_p.items():
        if p <= LOW_P:                       # left so by a start that was broken off: no servo here has so little of its own
            own_p[i] = (config.NEW_LEG_SERVO if i in config.LEG_IDS.values() else config.ARM_GAINS)["P_Coefficient"]
    for _ in range(2):                               # no answer comes
        bus.sync_write("Lock", {i: 1 for i in ids})  # or the low P is saved
    try:
        for _ in range(2):                           # soft before the goal: on the real servo a goal alone may switch the torque on
            bus.sync_write("P_Coefficient", {i: LOW_P for i in ids})
            bus.sync_write("Goal_Position", {i: state[i]["position"] for i in ids})
        bus.sync_write("Torque_Enable", {i: 1 for i in ids})
        wait(LOW_P_S)
    finally:
        bus.sync_write("P_Coefficient", own_p)
    # a write to all is never answered: each is asked whether it holds, before a hand lets go of it
    for i in ids:
        for name, want in (("P_Coefficient", own_p[i]), ("Torque_Enable", 1)):
            if bus.read_register(i, name) != want:
                bus.write_register(i, name, want)
                if bus.read_register(i, name) != want:
                    raise RuntimeError(f"servo {i} does not take its {name}: it may not hold")
    return own_p


def turn_off(bus, ids, supported=False):
    """Torque off. Refused unless the robot is said to be supported."""
    if not supported:
        raise RuntimeError("torque off drops the arm and folds a standing robot: with the robot on its stand and the "
                           "arm on its pad or held, give --supported")
    sure_off(bus, ids)


def sure_off(bus, ids):
    """Torque off, and each is asked: a write to all is never answered."""
    try:
        bus.sync_write("Torque_Enable", {i: 0 for i in ids})
    except (BusError, OSError):
        pass
    still = []
    for i in ids:
        try:
            if bus.read_register(i, "Torque_Enable"):
                bus.write_register(i, "Torque_Enable", 0)
                if bus.read_register(i, "Torque_Enable"):
                    still.append(i)
        except (BusError, OSError):
            still.append(i)
    if still:
        raise RuntimeError(f"servo {', '.join(map(str, still))} did not say that its torque is off: it may still hold. Press the stop")


# ------------------------------------------------------------------ the step test
def step_target(joint, start_steps, step_deg, *, sign=None, offset=0.0):
    """Check the outbound and return segment in model space, including servo rounding."""
    if not math.isfinite(step_deg) or abs(step_deg) > STEP_MAX_DEG:
        raise ValueError(f"a step test is at most {STEP_MAX_DEG} degrees")
    if sign not in (None, -1, 1) or not math.isfinite(offset):
        raise ValueError("invalid step calibration")
    if joint == config.JAW:
        low, high = map(math.radians, config.JAW_RANGE_DEG)
    else:
        low, high = config.arm_limits_rad()[joint]
    start = ft.steps_to_rad(start_steps)
    goal = ft.rad_to_steps(start + math.radians(step_deg))
    if not 0 <= goal < ft.STEPS_PER_TURN or goal == start_steps:
        raise ValueError("step outside servo travel or smaller than one count")
    for direction in (-1, 1) if sign is None else (sign,):
        a, b = sorted(direction * (angle - offset) for angle in (start, ft.steps_to_rad(goal)))
        if a < low or b > high:
            raise ValueError(f"{joint}: step outside the range in one direction "
                             f"({math.degrees(low):.1f} to {math.degrees(high):.1f}); start nearer the middle")
        if joint == "wrist_roll":
            left, right = map(math.radians, config.WRIST_ROLL_GAP_DEG)
            if a <= right and b >= left:
                raise ValueError("wrist_roll: step crosses the interference band")
    return goal


def record(bus, servo_id, seconds, now, wait, period_s, goal):
    samples = []
    end = now() + seconds
    while now() < end:
        t = now()
        state, missing, _ = bus.read_state([servo_id])
        if servo_id in state:
            s = state[servo_id]
            try:
                current = bus.read_register(servo_id, "Present_Current") & 0x7FFF        # the top bit is its direction
            except Exception:
                current = None
            samples.append({"t": t, "goal": goal, "position": s["position"], "speed": s["speed"], "load": s["load"],
                            "current": current, "voltage": s["voltage"], "temperature": s["temperature"]})
        wait(period_s)
    return samples


def summarise(samples, start, goal):
    """Rise time (10 to 90 %), overshoot, final error and the largest load of one step, from its samples."""
    if not samples:
        return {}
    t0 = samples[0]["t"]
    t = np.array([s["t"] - t0 for s in samples])
    pos = np.array([s["position"] for s in samples], float)
    span = goal - start
    if span == 0:
        return {}
    frac = (pos - start) / span
    rise = None
    above10 = np.nonzero(frac >= 0.1)[0]
    above90 = np.nonzero(frac >= 0.9)[0]
    if len(above10) and len(above90):
        rise = float(t[above90[0]] - t[above10[0]])
    tail = pos[t >= t[-1] - 0.2] if t[-1] > 0.2 else pos[-3:]
    return {"rise_s": rise, "overshoot_pct": float(max(0.0, (frac.max() - 1) * 100)),
            "final_error_deg": float((np.mean(tail) - goal) * 360 / ft.STEPS_PER_TURN),
            "largest_load": int(max(abs(s["load"]) for s in samples)), "samples": len(samples)}


def step_test(bus, servo_id, step_deg=None, hold_s=1.0, now=time.monotonic, wait=time.sleep, period_s=0.0,
              calibration=None):
    """Step one arm servo by step_deg and back. Returns the record. Torque is left as it was found."""
    joint = NAMES.get(servo_id)
    if joint not in config.ARM_IDS:
        raise ValueError(f"servo {servo_id} is not an arm servo (40 to 46): the step test is for the arm on the bench")
    state, missing, _ = bus.read_twice([servo_id])
    if missing:
        raise RuntimeError(f"servo {servo_id} does not answer")
    problem = config.supply_problem([state[servo_id]["voltage"]])
    if problem:
        raise RuntimeError(f"no step test: {problem}")
    start = state[servo_id]["position"]
    if step_deg is None:
        step_deg = 5.0 if joint == config.JAW else 10.0
    sign = calibration["arm_signs"][joint] if calibration else None
    offset = calibration["arm_offsets"][joint] if calibration else 0.
    goal = step_target(joint, start, step_deg, sign=sign, offset=offset)
    if not math.isfinite(hold_s) or hold_s <= 0:
        raise ValueError("hold time must be positive and finite")
    was_on = bus.read_register(servo_id, "Torque_Enable")
    gains = bus.read_registers(servo_id, ("P_Coefficient", "D_Coefficient", "I_Coefficient", "Torque_Limit"))
    bus.sync_write("Goal_Position", {servo_id: start})
    try:
        bus.sync_write("Torque_Enable", {servo_id: 1})
        wait(0.5)
        before = record(bus, servo_id, 0.2, now, wait, period_s, start)
        bus.sync_write("Goal_Position", {servo_id: goal})
        out = record(bus, servo_id, hold_s, now, wait, period_s, goal)
        bus.sync_write("Goal_Position", {servo_id: start})
        back = record(bus, servo_id, hold_s, now, wait, period_s, start)
    finally:                                     # also after Ctrl-C or a lost answer
        if was_on:
            bus.sync_write("Goal_Position", {servo_id: start})
        else:
            sure_off(bus, [servo_id])
    return {"id": servo_id, "joint": joint, "step_deg": step_deg, "sign": sign, "offset_rad": offset, "start": start, "goal": goal, "gains": gains,
            "torque_was_on": bool(was_on), "out": summarise(out, start, goal), "back": summarise(back, goal, start),
            "samples": before + out + back}


def file_record(directory, servo_id, data, what="step"):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    path, n = directory / f"servo_{servo_id}_{what}_{stamp}.json", 1
    while path.exists():
        path, n = directory / f"servo_{servo_id}_{what}_{stamp}_{n}.json", n + 1
    path.write_text(json.dumps(data, indent=1) + "\n", encoding="utf-8")
    return path
