"""Holding current of the arm's six servos over the covered targets (DESIGN 7.3 power budget).

Run from the repository root (Linux, with collision/bvh.so or python-fcl):
    python spikes/electrical/arm_current.py

Static gravity torques come from hollow/loads.py's arm_torques, at each covered target's own
legs, empty and with the study's payload. Current at each servo's motor is torque / Kt, with
Kt = 8 kg.cm/A, the Feetech STS3215 specification's figure at 7.4 V. That is an upper bound on
what the battery supplies at standstill: the servo's H-bridge drives the motor with a duty d,
so the supply carries d times the motor current, and holding still needs d = I R / V, which gives
I^2 R / V from the supply (R = 2.5 ohm, the same specification). Both are reported.
"""
import sys
from pathlib import Path

import numpy as np

ROOT = Path.cwd()
sys.path.insert(0, str(ROOT / "spikes" / "accuracy"))
import common  # noqa: E402  (model copy, collision library)

import loads  # noqa: E402
import params  # noqa: E402
import postures  # noqa: E402

KT = 8 * 0.0980665          # N m per A at the output, STS3215 specification A/0, 7.4 V
R, V = 2.5, 7.4             # ohm, volt, same specification
IDLE = 0.006                # A, the specification's idle current
JOINTS = ("shoulder yaw", "shoulder pitch", "elbow", "forearm roll", "wrist flex", "wrist roll")

robot = common.robot()
q, _ = postures.read_targets()
covered = [t for t in range(96) if t not in postures.UNREACHED + postures.OVER_LIMIT]
pickup = postures.read_pickup()[:, :16]
print(f"{len(covered)} covered targets and the {len(pickup)} frames of the pickup; Kt {KT:.3f} N m/A, R {R} ohm, {V} V, idle {1000 * IDLE:.0f} mA a servo")
for name, rows, labels in (("covered targets", q[covered], [f"target {t}" for t in covered]),
                           ("pickup frames", pickup, [f"frame {i}" for i in range(len(pickup))])):
    for label, payload in (("empty", 0.0), (f"with {1000 * params.PAYLOAD_KG:.0f} g", params.PAYLOAD_KG)):
        T = loads.arm_torques(robot, rows, payload)                # (n, 6) N m
        motor = T / KT + IDLE                                       # A per servo
        supply = (T / KT) ** 2 * R / V + IDLE
        total, total_supply = motor.sum(axis=1), supply.sum(axis=1)
        k = int(total.argmax())
        print(f"{name}, {label}:")
        print("  worst torque per joint (N m): " + ", ".join(f"{j} {v:.3f}" for j, v in zip(JOINTS, T.max(axis=0))))
        print("  worst motor current per joint (A): " + ", ".join(f"{j} {v:.2f}" for j, v in zip(JOINTS, motor.max(axis=0))))
        print(f"  six servos together, motor current: worst {total.max():.2f} A at {labels[k]}, median {np.median(total):.2f} A")
        print(f"  six servos together, from the supply at standstill: worst {total_supply.max():.2f} A, median {np.median(total_supply):.2f} A")
        print(f"  at {labels[k]}: " + ", ".join(f"{j} {t:.3f} N m" for j, t in zip(JOINTS, T[k])))
