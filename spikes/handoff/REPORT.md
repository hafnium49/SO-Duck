# Hand-off to the walking model, and the carry postures

BUILD_PLAN section 4 asks two things here:
- hand the weights, the cables, the Pi and the kept parts to the owner's walking repository, so that its policy is checked against the robot as it will be built;
- choose carry postures *(decision 3)* and check them against the legs over a walking motion.

This spike does the part that belongs to this repository. Simulation only. Equipment replay updated on 2026-12-17, and again on 2026-12-23, on 2026-12-25, on 2026-12-26 and on 2026-12-27, each time with the new printed parts, the last time with the stronger forearm link and the trunk's two brackets.

## What is handed over

[`handoff.json`](handoff.json) lists every mass that `hollow/robot.xml` does not have. Each is a point mass in a named body of the model, with its position in that body's frame (mm) and where its figure comes from. The model file is identified by its SHA-256, so a change to it shows. In all, 117.1 g:

| What | Where | Grams | Source |
| --- | --- | --- | --- |
| Six servo cables, half of each at each plug | the arm bodies at each end | 8.8 on the arm, 0.8 on the mount | computed lengths ([cables](../cables/REPORT.md)); 6 g a metre and 0.4 g a plug, assumed |
| Cable from the yaw servo into the trunk | the mount, at the yaw servo's plug | 1.5 | assumed |
| Pi Zero 2 W, expansion board, speaker, amplifier and wire allowance | trunk (−78, 1, −11) mm | 46 | assumed |
| Regulator | trunk (22, 31, −11) mm | 10 | assumed |
| Eye and projector LEDs with holders | trunk (22, −31, −11) mm | 5 | assumed |
| The stop's and the arm lead's connectors, with their wires | trunk, within 40 mm fore and aft of the neck socket | 45 | [estimated](../electrical/extra_mass.txt) |

These are provisional group centres of mass. Package outlines, wire routes, cells and board occupancy are unknown. The [conversion check](../../OWNER_TASKS.md#4-convert-the-body) remains open. A different arrangement requires a fresh support replay and walking review.

## Static support with the equipment

The first export failed the 5 mm requirement with all 61 g of electronics in the rear pocket: study park fell to 4.768 mm. The [export of 2026-12-23](../stored_motions/REPORT.md) has a new walking hub, steadier postures for 54 far reaches and an added 45 g of connectors near the neck. A bounded least-squares fit raised the support where a case fell short, and the search's mesh, sole, load and joint checks passed on every exported posture. During study park the shoulder yaw advances by up to 5° toward the same pad posture, and the legs lean the trunk forward under the arm, by 7° at the hips: with 5 mm the robot tipped over on legs that give way.

| Minimum unloaded support in mm | Stored rows and jaw ranges | Playback rounded to servo steps |
| --- | ---: | ---: |
| Bare model | 12.079 | 11.946 |
| Six inter-servo leads | 11.624 | 11.490 |
| Six leads and supply lead | 11.590 | 11.456 |
| 117.1 g, all electronics at rear; connectors 40 mm behind the neck socket | 11.058 | 10.768 |
| 117.1 g, all electronics at rear; connectors 40 mm ahead of the neck socket | 12.594 | 12.305 |
| 117.1 g, only regulator forward; connectors 40 mm behind the neck socket | 11.479 | 11.190 |
| 117.1 g, only regulator forward; connectors 40 mm ahead of the neck socket | 13.016 | 12.727 |
| 117.1 g, only lights forward; connectors 40 mm behind the neck socket | 11.274 | 10.984 |
| 117.1 g, only lights forward; connectors 40 mm ahead of the neck socket | 12.811 | 12.521 |
| 117.1 g, both forward; connectors 40 mm behind the neck socket | 11.695 | 11.406 |
| 117.1 g, both forward; connectors 40 mm ahead of the neck socket | 13.232 | 12.943 |

Target 92 at the study's stance sets most of them and target 27 the others, and the least is 10.768 mm. Until target 75 was [left out](../stored_motions/REPORT.md) on 2026-12-26 it set them, with 7.6 mm. At fixed masses and posture the distance to each edge varies linearly with each position, and the cases are the ends of the ranges tried for the regulator, the lights and the connectors.

The support check does not depend on moving the regulator or lights forward. The walking model still uses the provisional positions in the equipment table.

### Reproduce the check

From the repository root run `python robot/tools/export_motions.py`, then `python spikes/handoff/as_built.py`, then `python spikes/handoff/check_paths.py`. The second one prints the wide sweep of the legs instead of the walks in `handoff.txt`: those need `--walk` and the private trace. The last command runs in the robot workflow. It checks the XML, guard and export hashes and regenerates the eleven mass cases in memory to compare with the program's table.

- The first pass covers 29,640 stored rows of all paths, and the pickup return with its own jaw angle.
- The second pass covers 88,480 samples at the 20 ms program interval, rounded to 4,096 steps per turn assuming zero calibration offsets.
- Both passes include the allowed jaw intervals at hubs and reach endpoints. Each signed edge distance has the form `a + b cos(jaw) + c sin(jaw)`. The check takes both endpoints and any interior minimum.
- When the program substitutes the measured leg angles into a park path it checks all eleven models at those angles before starting. If any sample falls below 12 mm it refuses, and goes to the hub first where the feet allow it. The nominal path is used when the start is already within the program's joint tolerance.

These are unloaded static calculations at sampled positions. They exclude lifted transfers, the walking policy, payload, dynamic balance, actual foot contact, tracking error and motion between samples. The historical search and the guard for free control retain their original mass assumptions.

The separate study CSV check covers 91 passing targets and 81 pickup frames. Targets 65 and 83 go about 1 % over the shoulder's limit ([why](../../hollow/README.md#shoulder-load-and-coverage)); no other is lost. Support margin changes by at most −1.18 mm and shoulder torque by at most +14 mN·m. See [the replay output](handoff.txt).

## Carry postures *(decision 3)*

The rule is BUILD_PLAN's:
- carry only in postures, and move between them only with moves and at speeds, that the policy file in use has passed in the walking simulation;
- check the posture against the legs over a walking motion, because the study's checks hold the legs fixed.

The stored single postures are the candidates. Their clearance to the moving legs is checked here in two ways, and the [walking trials](../walking/REPORT.md) say in which of them the policy stays up.

First the legs are swept wider than any walk: each leg over its model ranges, five values a joint, with the other leg at the reference stance (6250 leg postures). In Walk the jaw stays open *(decision 3)* by an amount the decision does not fix, so the jaw is swept too, from closed to fully open (0, 30, 60, 90 and 98°), and each figure is the worst. The figures are the guard's bounds, which lie below the true distance.

| Candidate | Legs | Body | At the reference stance |
| --- | --- | --- | --- |
| `fold_waypoint` | 55.2 mm | 15.0 mm | margin 17.2 mm; shoulder 23 % of its limit; centre of mass 254 mm up |
| `overhead` | 63.4 mm | 15.0 mm | margin 42.8 mm; shoulder 49 %; 265 mm up |
| `park` | −10.2 mm | −31.1 mm | margin 7.0 mm; shoulder 60 %; 224 mm up |

Then the legs of a walk: 4,320 leg postures of 80 simulated walks and stops of the first walk's policy with the arm parked, the jaw closed at park and swept elsewhere. The trace is raw output of the owner's private policy, so it is not in this repository. With that policy file, [`trials.py --legs`](../walking/trials.py) writes it again, and `as_built.py --walk` reads it.

| Candidate | Legs, over the walks |
| --- | --- |
| `fold_waypoint` | 77.0 mm |
| `overhead` | 77.0 mm |
| `park` | 74.8 mm |

- **`fold_waypoint` is the carry posture.** The first walk's policy did not fall in it. It clears the legs by 55 mm over the whole sweep, loads the shoulder least, and keeps its centre of mass lowest of the two that clear.
- **`overhead`** also clears the legs, but loads the shoulder twice as much, and its centre of mass is the highest, which leaves the walking policy less room.
- **`park`** rests on the pad, so contact with the pad is intended.
  - Its bound against the legs is negative somewhere in the wide sweep, at the ends of the leg ranges, which no walk comes near. Over the walks it clears them by 75.0 mm. `as_built.py --walk` is run again with stage 5's telemetry.
  - With the jaw open it touches the mount, which the next section measures, so in Walk the arm is not parked.
- Which of these the policy passed, and at what speed of change, is in the [walking report](../walking/REPORT.md).

## The jaw at park

The study checks every stored posture and path with the jaw closed; only the pickup carries its own jaw angle. The guard's bounds above cannot say whether the open jaw touches anything, because its body shapes overshoot the meshes by up to 29 mm. So [`jaw_open.py`](jaw_open.py) ([output](jaw_open.txt)) measures the exact meshes at the reference stance, with the jaw from closed to fully open.

- **At park, the jaw must stay closed.**
  - Closed, the gripper rests on the pad and clears everything else by 3.9 mm.
  - At 5° it is 0.4 mm from the mount (2.2 mm with the mount of 2026-12-23).
  - Opened by anything from 10° to 75°, the jaw runs into the shoulder mount, and at 75° into the yaw link too. Only past 90° is it clear again.
  - So the jaw cannot open while parked, and it must be closed before the arm comes down onto the pad.
- **`fold_waypoint` and `overhead` are clear at every opening.** The nearest part of the body is 176 mm away, and the nearest link of the arm 9.6 mm.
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
| `check_locations.py` | Distance from the two provisional front mass centres to mesh surfaces over outbound samples with the hollow dependencies and stock meshes. No fit claim. |
| `check_paths.py` | Checks stored rows, jaw intervals and simulated playback |
| [`park_masses.json`](../../robot/soduck/data/park_masses.json) | Eleven mass cases generated by `as_built.py` for parking |
| `handoff.json` | The masses to add to the walking model |
| `handoff.txt` | The script's output, with the walks' legs (`--walk`). Without them it gives the wider sweep of the first table |
| `jaw_open.py` → `jaw_open.txt` | Exact mesh distances with the jaw opened at park and the carry candidates (Linux, with the study's collision library, about 3 GB) |
