"""The saturation stop's figures, predicted for each arm servo from a model of the servo (BRINGUP.md, stage 2:
"the figures for the saturation stop ... with how a real servo's load reading compares with the simulation's
torque limit").

What a servo reads. Present_Load (address 60) is the duty cycle of the voltage driving the motor, in 0.1 %, and
Torque_Limit (address 48) caps that output, in the same unit (Waveshare's ST servo memory table; Feetech's
SMS/STS table). So the program's saturation watch compares the reading with the servo's own Torque_Limit
directly, with no conversion. A torque becomes a duty through the motor:

    duty = (|torque| + friction) * R / (kt * V)  +  kt * speed / V

with Rhoban's BAM m6 identification of the 7.4 V STS3215 (kt, R and the friction terms, the same figures as
spikes/accuracy/budget.py). Two consequences:

- At rest, a real servo reads about 0.56 of what the simulated bus (soduck/simbus.py) and torque_limits.json
  call the same torque, since those count in shares of the datasheet's stall torque, 1.91 N m. The datasheet's
  stall is lower than the motor model's full duty gives.
- Moving uses duty for the back-EMF: about 9 % at the program's 30 deg/s at 7.4 V. A servo whose Torque_Limit
  is low therefore saturates while moving well before it would holding.

What it predicts. For every stored posture (torque_limits.postures: the study's 85 covered targets, the pickup,
park, overhead and fold clips), each arm joint's gravity torque empty and with the payload, held and moving at
the program's MAX_SPEED with MAX_ACCEL, at the nominal 7.4 V and at the 6.6 V stop. From these:

- each servo's largest predicted reading against its Torque_Limit (torque_limits.json): the margin the
  saturation watch has. A stored motion that would reach 95 % of the limit (the watch's share) is listed;
- each joint's largest predicted position error: the sag of a P controller of gain P under that duty, and the
  lag of the target over the loop's delay. The provisional stop is that error times MARGIN, at least FLOOR_DEG.

The program uses the provisional figures until stage 2 measures them (soduck/controller.py). Then they are
written into ~/duck_config.json as "saturation" and take precedence.

    python robot/tools/saturation.py            # writes robot/soduck/data/saturation.json
    python robot/tools/saturation.py --check    # writes nothing: the motions the program plays, against that file

The figures come from the study's postures, not from the motions searched since (soduck/data/motions.json).
--check goes over those: on every posture of every stored motion, with the payload, each servo moving at the
program's speed has to stay below the watch's share of its Torque_Limit and inside its error stop.
"""

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

ROBOT = Path(__file__).resolve().parents[1]
REPO = ROBOT.parent
sys.path[:0] = [str(ROBOT), str(ROBOT / "tools")]
from soduck import arm as armlib  # noqa: E402
from soduck import config, library  # noqa: E402
from soduck.motions import MAX_ACCEL, MAX_SPEED  # noqa: E402
from torque_limits import STALL_NM, postures, static_torques  # noqa: E402

# Rhoban BAM, STS3215 at 7.4 V, model m6 (the values of spikes/accuracy/budget.py)
KT = 1.2753202369175398              # N m per A at the output, and V s per rad of back-EMF
R = 2.753421214375944                # ohm
ERROR_GAIN = 0.166 * 1.1616979929275297   # duty per rad of error per unit of firmware P
ARMATURE = 0.021564290129722483      # kg m^2 at the output
FRICTION_BASE = 0.0533134815909817 + 4.257322248151969e-05
FRICTION_LOAD = 0.24355483356616028 + 0.1422905635963302 + 0.044912012282132555 + 0.00012448975632695385
FRICTION_QUAD = 0.00340408727365082 + 0.007594943296670792
FRICTION_VISCOUS = 0.028160537042911545
V_NOMINAL, V_STOP = 7.4, 6.6         # the pack's nominal and the bus's critical stop (WIRING.md)
P = config.ARM_GAINS["P_Coefficient"]
DELAY_S = 2 * config.LOOP_S          # ASSUMED until tools/latency.py measures it on the robot
SHARE = 0.95                         # the saturation watch's "at the limit" (soduck/watches.py)
MARGIN = 1.5                         # ASSUMED
FLOOR_DEG = 3.0                      # ASSUMED: the dead band, backlash and offset error alone reach about 1 deg
LIMITS = REPO / "robot" / "soduck" / "data" / "torque_limits.json"
OUT = ROBOT / "soduck" / "data" / "saturation.json"


def friction(torque, speed=0.0):
    t = abs(torque)
    return FRICTION_BASE + FRICTION_LOAD * t + FRICTION_QUAD * t * t + FRICTION_VISCOUS * abs(speed)


def duty(torque, speed, volts):
    """The duty cycle (0..1) a servo needs to give `torque` (N m) against friction at `speed` (rad/s)."""
    return (abs(torque) + friction(torque, speed)) * R / (KT * volts) + KT * abs(speed) / volts


def sim_share(torque):
    """What the simulated bus and torque_limits.json call the same torque: a share of the datasheet's stall."""
    return abs(torque) / STALL_NM


def error(duty_needed, speed):
    """Position error (rad) of the firmware's P controller giving that duty, plus the target's lead over the delay."""
    return duty_needed / (P * ERROR_GAIN) + abs(speed) * DELAY_S


def inertias(arm, q, payload):
    """Each arm joint's inertia about its axis (kg m^2): the links beyond it as point masses, the payload, the armature."""
    arm.set_stance(q[:10])
    Rs, ps = arm.fk(q[10:], 0.0)
    centres = np.einsum("nij,nj->ni", Rs[:7], arm.c) + ps[:7]
    out = np.empty(6)
    for k in range(6):
        axis = Rs[k][:, 2]
        def r2(points):
            d = points - ps[k]
            return np.sum(d * d, axis=-1) - (d @ axis) ** 2
        out[k] = ARMATURE + arm.m[k:] @ r2(centres[k:]) + payload * r2(ps[7])
    return out


def predict(arm, rows):
    """{joint: figures} over the postures, with the payload (the larger case) and empty."""
    limits = json.loads(LIMITS.read_text(encoding="utf-8"))["joints"]
    torques, accel_torques = [], []
    for _, q in rows:
        torques.append(np.abs(static_torques(arm, q, arm.payload)))
        accel_torques.append(inertias(arm, q, arm.payload) * MAX_ACCEL)
    torques, accel_torques = np.array(torques), np.array(accel_torques)
    out = {}
    for k, joint in enumerate(config.ARM):
        limit = limits[joint]["torque_limit"] / 1000
        hold = np.array([duty(t, 0.0, V_STOP) for t in torques[:, k]])
        move = np.array([duty(t + a, MAX_SPEED, V_STOP) for t, a in zip(torques[:, k], accel_torques[:, k])])
        move_nominal = np.array([duty(t + a, MAX_SPEED, V_NOMINAL) for t, a in zip(torques[:, k], accel_torques[:, k])])
        worst = int(move.argmax())
        err_hold = max(error(d, 0.0) for d in hold)
        err_move = max(error(d, MAX_SPEED) for d in move)
        stop = max(FLOOR_DEG, math.ceil(2 * math.degrees(err_move) * MARGIN) / 2)
        speed_at_limit = (limit * V_STOP - (torques[worst, k] + friction(torques[worst, k])) * R / KT) / KT
        out[joint] = {
            "torque_limit": limits[joint]["torque_limit"],
            "worst_posture": rows[worst][0],
            "gravity_Nm": round(float(torques[worst, k]), 4),
            "acceleration_Nm": round(float(accel_torques[worst, k]), 4),
            "reading_held_7v4": round(1000 * duty(torques[worst, k], 0.0, V_NOMINAL)),
            "reading_moving_7v4": round(1000 * float(move_nominal[worst])),
            "reading_held_6v6": round(1000 * float(hold.max())),
            "reading_moving_6v6": round(1000 * float(move[worst])),
            "sim_reading": round(1000 * sim_share(torques[worst, k])),
            "headroom_moving_6v6": round(1000 * (limit - float(move[worst]))),
            "postures_at_watch_share": [rows[i][0] for i in np.nonzero(move >= SHARE * limit)[0]],
            "fastest_at_limit_rad_s": round(float(speed_at_limit), 2),
            "error_held_deg": round(math.degrees(err_hold), 2),
            "error_moving_deg": round(math.degrees(err_move), 2),
            "max_error_deg": stop,
        }
    return out


def stored_motions(path=library.MOTIONS, every=10):
    """(name, sixteen joints) of every `every`th posture of each stored motion, and its last."""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    groups = [(f"{stance}, {name}", m) for stance, entry in data["sets"].items() for name, m in entry["motions"].items()]
    groups += list(data["restance"].items())
    out = []
    for name, m in groups:
        rows = m["postures"]
        out += [(f"{name}, row {k}", np.array(rows[k])) for k in sorted({*range(0, len(rows), every), len(rows) - 1})]
    return out


def check(arm, rows, figures=None):
    """(the joints' figures over the rows, what is over a limit). The stops are the file's, not the rows' own."""
    figures = figures or json.loads(OUT.read_text(encoding="utf-8"))["joints"]
    found, over = predict(arm, rows), []
    for joint, j in found.items():
        if j["postures_at_watch_share"]:
            over.append(f"{joint}: {len(j['postures_at_watch_share'])} postures at {SHARE:.0%} of its torque limit, "
                        f"{j['worst_posture']} the worst")
        if not j["error_moving_deg"] < figures[joint]["max_error_deg"]:
            over.append(f"{joint}: predicted error {j['error_moving_deg']} deg, its stop is {figures[joint]['max_error_deg']}")
    return found, over


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--check", action="store_true", help="check the program's stored motions against the file")
    args = parser.parse_args()
    arm = armlib.load_arm()
    if args.check:
        rows = stored_motions(every=1)
        figures = json.loads(OUT.read_text(encoding="utf-8"))["joints"]
        found, over = check(arm, rows, figures)
        print(f"{len(rows)} postures of {library.MOTIONS.name}, payload {arm.payload * 1000:.0f} g, at 6.6 V and full speed")
        for joint, j in found.items():
            print(f"{joint:15s} reads {j['reading_moving_6v6']:4d} of {j['torque_limit']:4d}; error {j['error_moving_deg']:5.2f} of "
                  f"{figures[joint]['max_error_deg']:4.1f} deg; {j['worst_posture']}")
        if over:
            raise SystemExit("over a limit:\n  " + "\n  ".join(over))
        print("PASS: no stored motion reaches a torque limit or an error stop in the servo model")
        return
    rows = postures(arm)
    joints = predict(arm, rows)
    print(f"{len(rows)} stored postures, payload {arm.payload * 1000:.0f} g, P {P}, moving at {math.degrees(MAX_SPEED):.0f} deg/s "
          f"with {math.degrees(MAX_ACCEL):.0f} deg/s^2, delay {DELAY_S * 1000:.0f} ms")
    print("readings in 0.1 % duty (Present_Load); the limit is each servo's Torque_Limit in the same unit")
    print(f"{'joint':15s} {'limit':>5s} {'held 7.4':>8s} {'moving 7.4':>10s} {'moving 6.6':>10s} {'sim':>5s} "
          f"{'headroom':>8s} {'err held':>8s} {'err moving':>10s} {'stop':>5s}  worst posture")
    for joint, j in joints.items():
        print(f"{joint:15s} {j['torque_limit']:5d} {j['reading_held_7v4']:8d} {j['reading_moving_7v4']:10d} "
              f"{j['reading_moving_6v6']:10d} {j['sim_reading']:5d} {j['headroom_moving_6v6']:8d} "
              f"{j['error_held_deg']:7.2f}° {j['error_moving_deg']:9.2f}° {j['max_error_deg']:4.1f}°  {j['worst_posture']}"
              + (f"  AT THE WATCH'S SHARE: {len(j['postures_at_watch_share'])} postures" if j["postures_at_watch_share"] else ""))
    data = {"source": "robot/tools/saturation.py: BAM m6 servo model over the stored postures; provisional until stage 2 "
                      "(BRINGUP.md) measures each figure",
            "reading_unit": "0.1 % duty, as Present_Load and Torque_Limit",
            "real_reading_per_sim_reading_at_rest_7v4": round(STALL_NM * R / (KT * V_NOMINAL), 3),
            "volts": {"nominal": V_NOMINAL, "stop": V_STOP}, "p_gain": P,
            "max_speed_deg_s": round(math.degrees(MAX_SPEED), 1), "max_accel_deg_s2": round(math.degrees(MAX_ACCEL), 1),
            "delay_s": DELAY_S, "margin": MARGIN, "floor_deg": FLOOR_DEG, "postures": len(rows),
            "max_time_s": 0.2, "joints": joints}
    OUT.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8", newline="\n")
    print(f"written: {OUT.relative_to(REPO).as_posix()}")


if __name__ == "__main__":
    main()
