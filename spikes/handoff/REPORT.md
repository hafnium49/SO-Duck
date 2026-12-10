# Hand-off to the walking model, and the carry postures

BUILD_PLAN section 4 asks two things here:
- hand the weights, the cables, the Pi and the kept parts to the owner's walking repository, so that its policy is checked against the robot as it will be built;
- choose carry postures *(decision 3)* and check them against the legs over a walking motion.

This spike does the part that belongs to this repository. Simulation only, 2026-12-08.

## What is handed over

[`handoff.json`](handoff.json) lists every mass that `hollow/robot.xml` does not have. Each is a point mass in a named body of the model, with its position in that body's frame (mm) and where its figure comes from. The model file is identified by its SHA-256, so a change to it shows. In all, 72.1 g:

| What | Where | Grams | Source |
| --- | --- | --- | --- |
| Six servo cables, half of each at each plug | the arm bodies at each end | 8.8 on the arm, 0.8 on the mount | computed lengths ([cables](../cables/REPORT.md)); 6 g a metre and 0.4 g a plug, assumed |
| Cable from the yaw servo into the trunk | the mount, at the yaw servo's plug | 1.5 | assumed |
| Pi Zero 2 W, expansion board, regulator, speaker and amplifier, LEDs, their wires | the trunk, at the provisional place (x −78, y 1, z −11 mm) | 61 | assumed; place provisional ([WIRING.md](../../WIRING.md)) |

Nothing is weighed ([OWNER_TASKS.md](../../OWNER_TASKS.md#taken-off-on-2026-12-10)). The SO-Duck walking training scales every body's mass by 0.9 to 1.1, the arm's included, and adds −0.05 to +0.1 kg to the trunk, which covers prints made with the guide's settings many times over. When a figure above changes, the walking repository runs its checks again (section 11).

## The stored postures with all of it

[`as_built.py`](as_built.py) puts all 72.1 g into the guard's balance and load functions, which match the study's to 1e-7 mm and 1e-13 N·m. It rechecks every stored posture at its own legs: the 91 passing targets and the 81 pickup frames.

- **None is lost.** The support margin changes by at most −1.84 mm, and the shoulder torque by at most +14 mN·m.
- **The headroom is small**, as the smallest of the margin above 5 mm (mm) and the torque below its limit (mN·m):
  - target 75: 0.6;
  - target 65: 2.2;
  - target 90: 3.2;
  - target 54: 4.5.
- Heavier cables would cost targets 65 and 90 first ([cables](../cables/REPORT.md)). A heavier Pi group further back would cost target 75 first ([pi_place](../electrical/pi_place.txt)).

## Carry postures *(decision 3)*

The rule is BUILD_PLAN's:
- carry only in postures, and move between them only with moves and at speeds, that the policy file in use has passed in the walking simulation;
- check the posture against the legs over a walking motion, because the study's checks hold the legs fixed.

This repository cannot see which postures the walking repository's tests passed, so it offers the stored single postures as candidates. It checks the part it can: clearance to the legs while they move.

With no recorded walk yet, the legs are swept wider than any walk: each leg over its model ranges, five values a joint, with the other leg at the reference stance (6250 leg postures). In Walk the jaw stays open *(decision 3)* by an amount the decision does not fix, so the jaw is swept too, from closed to fully open (0, 30, 60, 90 and 98°), and each figure is the worst. The figures are the guard's bounds, which lie below the true distance.

| Candidate | Legs | Body | At the reference stance |
| --- | --- | --- | --- |
| `fold_waypoint` | 55.2 mm | 15.0 mm | margin 15.8 mm; shoulder 24 % of its limit; centre of mass 255 mm up |
| `overhead` | 63.4 mm | 15.0 mm | margin 42.5 mm; shoulder 49 %; 266 mm up |
| `park` | −10.2 mm | −29.5 mm | margin 5.3 mm; shoulder 60 %; 224 mm up |

- **`fold_waypoint` is the proposed carry posture.** It clears the legs by 55 mm over the whole sweep, loads the shoulder least, and keeps its centre of mass lowest of the two that clear.
- **`overhead`** also clears the legs, but loads the shoulder twice as much, and its centre of mass is the highest, which leaves the walking policy less room.
- **`park`** rests on the pad, so contact with the pad is intended.
  - Its bound against the legs is negative somewhere in the wide sweep: the guard cannot prove it clear of a leg at the ends of the leg ranges. A recorded walk settles that: run `as_built.py --walk walk.csv` with the walk recorded before the conversion.
  - With the jaw open it is worse, which the next section measures. Until both are settled, park is for standing still.
- Which of these the policy file has passed, at what speed of change, is for the walking repository to answer. The answer is recorded here, not assumed.

## The jaw at park

The study checks every stored posture and path with the jaw closed; only the pickup carries its own jaw angle. The guard's bounds above cannot say whether the open jaw touches anything, because its body shapes overshoot the meshes by up to 29 mm. So [`jaw_open.py`](jaw_open.py) ([output](jaw_open.txt)) measures the exact meshes at the reference stance, with the jaw from closed to fully open.

- **At park, the jaw must stay closed.**
  - Closed, the gripper rests on the pad and clears everything else by 3.9 mm.
  - Opened by anything from 5° to 75°, the jaw runs into the shoulder mount, and at 75° into the yaw link too. Only past 90° is it clear again.
  - So the jaw cannot open while parked, and it must be closed before the arm comes down onto the pad.
- **`fold_waypoint` and `overhead` are clear at every opening.** The nearest part of the body is 178 mm away, and the nearest link of the arm 9.6 mm.
- **What this asks of the program.** The program on the open program PR sends the jaw it last had with every step. After Walk that is `jaw_open`, 0.9 rad (52°), so parking from Walk would bring the open jaw down onto the mount. Its fix:
  - the jaw closes when parking starts, before the park path;
  - it stays closed in Park, where the triggers do nothing;
  - it stays closed on the way back to the hub.
- **What this asks of the next search of the stored postures** (BUILD_PLAN section 4):
  - each stored path is checked with the jaw at the angle the program will hold on it;
  - each target is checked over the range the operator may open the jaw to there;
  - the exported motions carry that jaw angle, so the program plays what was checked.

## Files

| File | What |
| --- | --- |
| `as_built.py` | Builds `handoff.json`, rechecks the stored postures, checks the carry candidates with the jaw swept |
| `handoff.json` | The masses to add to the walking model |
| `handoff.txt` | The script's output |
| `jaw_open.py` → `jaw_open.txt` | Exact mesh distances with the jaw opened at park and the carry candidates (Linux, with the study's collision library, about 3 GB) |
