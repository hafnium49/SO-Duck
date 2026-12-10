"""Voltage drop along the servo chain to the gripper servo, with the arm at its worst stored posture.

    python spikes/electrical/voltage_drop.py

Run from the repository root; no third-party package. Hop lengths of the arm come from
spikes/cables/cables.json. The currents are each arm servo's at target 66 with the 100 g
payload, the heaviest covered posture (arm_current.txt), and the gripper servo squeezing at
Torque_Limit 500. The other lengths and every resistance are assumptions, so the drop is given
over a range of them. Writes voltage_drop.txt.

Each hop is a three-wire cable with a plug at each end: its power path is two wires and four
contacts, R = 2 r_wire L + 4 r_contact. Each hop carries the current of every servo beyond it.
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


def currents(basis):
    motor = [t / KT for t in TORQUE] + [GRIP_MOTOR_A]
    if basis == "motor":
        return [i + IDLE for i in motor]
    return [i * i * R_MOTOR / V + IDLE for i in motor]  # supply current holding still, sign-magnitude PWM


def main():
    hops = [h["order_mm"] / 1000 for h in json.loads((ROOT / "spikes" / "cables" / "cables.json").read_text())["hops"]]
    lines = [f"Arm hops (m): {', '.join(f'{h:.2f}' for h in hops)}; yaw servo to the chain or board {TRUNK_M} m; left leg hops {LEG_HOPS_M[0]} m each (assumed).",
             "Drop at the gripper servo (V), with the arm at target 66 holding 100 g and the gripper squeezing:",
             f"{'feed':38s} {'currents':28s} " + " ".join(f"{w} {1000 * c:.0f} mOhm".rjust(16) for w in R_WIRE for c in R_CONTACT)]
    for feed, upstream in (("through the left leg's chain", LEG_HOPS_M + (TRUNK_M,)), ("from the board, on its own lead", (TRUNK_M,))):
        for basis, label in (("motor", "motor current (upper bound)"), ("supply", "supply current, holding still")):
            I = currents(basis)  # servos 40 .. 46
            total = sum(I)
            row = []
            for r_wire in R_WIRE.values():
                for r_c in R_CONTACT:
                    hop_r = lambda L: 2 * r_wire * L + 4 * r_c
                    drop = sum(hop_r(L) * total for L in upstream)  # everything upstream of servo 40 carries the whole arm
                    drop += sum(hop_r(L) * sum(I[k + 1:]) for k, L in enumerate(hops))  # hop k feeds servos k+1 ..
                    row.append(drop)
            lines.append(f"{feed:38s} {label:28s} " + " ".join(f"{d:16.2f}" for d in row))
        lines.append(f"{'':38s} {'(arm total: motor ' + format(sum(currents('motor')), '.2f') + ' A, supply ' + format(sum(currents('supply')), '.2f') + ' A)':28s}")
    text = "\n".join(lines) + "\n"
    print(text, end="")
    (HERE / "voltage_drop.txt").write_text(text)


if __name__ == "__main__":
    main()
