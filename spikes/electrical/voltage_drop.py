"""Voltage drop along the servo chain to the gripper servo, with the arm at its worst stored posture.

    python spikes/electrical/voltage_drop.py

Run from the repository root; no third-party package. Hop lengths of the arm come from
spikes/cables/cables.json for the leg's feed, and are the cables that are bought (WIRING.md)
for the arm's own lead. The currents are each arm servo's at target 66 with the 100 g
payload, the heaviest covered posture (arm_current.txt), and the gripper servo squeezing at
Torque_Limit 500, or only holding the weight's thread, as stage 3 measures it. The other lengths and every resistance are assumptions, so the drop is given
over a range of them. Writes voltage_drop.txt.

Each hop is a three-wire cable with a plug at each end: its power path is two wires and four
contacts, R = 2 r_wire L + 4 r_contact. Each hop carries the current of every servo beyond it.
The arm's own lead starts at the lever connectors in the servos' supply, not at the board: 0.1 m
of 18 AWG, a lever connector at each end, then the 26 AWG cable to the yaw servo and its one plug.
The leg servos' own current on the leg hops is left out: it adds to the drop on those hops,
and is measured (WIRING.md).
"""

import json
from pathlib import Path

ROOT = Path.cwd()
HERE = Path(__file__).resolve().parent
KT, R_MOTOR, V, IDLE = 8 * 0.0980665, 2.5, 7.4, 0.006
# Target 66 with 100 g, N m (arm_current.txt): yaw, pitch, elbow, forearm roll, wrist flex, wrist roll.
TORQUE = (0.453, 1.147, 0.583, 0.059, 0.229, 0.002)
GRIP_MOTOR_A = 1.25  # Torque_Limit 500 of 1000: half the 2.5 A stall current
R_WIRE = {"26 AWG": 0.134, "24 AWG": 0.084}  # ohm per metre of one conductor
R_CONTACT = (0.005, 0.010, 0.020)  # ohm per contact
TRUNK_M = 0.30  # yaw servo to the end of the leg chain or to the board, assumed
LEG_HOPS_M = (0.15,) * 5  # the left leg's five hops, assumed
BOUGHT_M = (0.15, 0.20, 0.15, 0.15, 0.15, 0.15)  # the arm's hops as bought
R_18, TAIL_M, R_LEVER = 0.021, 0.10, 0.001  # 18 AWG from the lever connectors, ohm per metre and m; a lever contact, assumed


def currents(basis, grip=GRIP_MOTOR_A):
    motor = [t / KT for t in TORQUE] + [grip]
    if basis == "motor":
        return [i + IDLE for i in motor]
    return [i * i * R_MOTOR / V + IDLE for i in motor]  # supply current holding still, sign-magnitude PWM


def main():
    hops = [h["order_mm"] / 1000 for h in json.loads((ROOT / "spikes" / "cables" / "cables.json").read_text())["hops"]]
    lines = [f"Arm hops (m): {', '.join(f'{h:.2f}' for h in hops)}; yaw servo to the chain or board {TRUNK_M} m; left leg hops {LEG_HOPS_M[0]} m each (assumed).",
             "Drop at the gripper servo (V), with the arm at target 66 holding 100 g and the gripper squeezing at its limit, or not squeezing:",
             f"{'feed':38s} {'currents':28s} " + " ".join(f"{w} {1000 * c:.0f} mOhm".rjust(16) for w in R_WIRE for c in R_CONTACT)]
    cable = lambda r_wire, r_c, L: 2 * r_wire * L + 4 * r_c                                              # noqa: E731
    own = lambda r_wire, r_c: 2 * (R_18 * TAIL_M + 2 * R_LEVER + r_wire * TRUNK_M + r_c)                  # noqa: E731
    leg = lambda r_wire, r_c: sum(cable(r_wire, r_c, L) for L in LEG_HOPS_M + (TRUNK_M,))                 # noqa: E731
    for feed, upstream, arm, grip in (("through the left leg's chain", leg, hops, GRIP_MOTOR_A), ("on its own lead", own, BOUGHT_M, GRIP_MOTOR_A),
                                      ("on its own lead, no squeeze", own, BOUGHT_M, 0.0)):
        for basis, label in (("motor", "motor current (upper bound)"), ("supply", "supply current, holding still")):
            I = currents(basis, grip)  # servos 40 .. 46
            row = []
            for r_wire in R_WIRE.values():
                for r_c in R_CONTACT:
                    drop = upstream(r_wire, r_c) * sum(I)  # everything upstream of servo 40 carries the whole arm
                    drop += sum(cable(r_wire, r_c, L) * sum(I[k + 1:]) for k, L in enumerate(arm))  # hop k feeds servos k+1 ..
                    row.append(drop)
            lines.append(f"{feed:38s} {label:28s} " + " ".join(f"{d:16.2f}" for d in row))
        lines.append(f"{'':38s} (arm total: motor {sum(currents('motor', grip)):.2f} A, supply {sum(currents('supply', grip)):.2f} A)")
    text = "\n".join(lines) + "\n"
    print(text, end="")
    (HERE / "voltage_drop.txt").write_text(text)


if __name__ == "__main__":
    main()
