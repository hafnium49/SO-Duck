# Spike: an accuracy budget for the tool point

**Parts of 2026-12-27.** Compliance, budget and sweep were run again with the [stronger forearm link](../../hollow/LINK_STRENGTH.md), the heavier shoulder part and the mount with its four new pilot holes. In the zero pose the tool moves 3.55, 0.44 and 0.37 mm for the mount, the forearm and the wrist link, so the forearm gives a third less, and the links' flex at target 66 falls to 0.59 mm. Its weight makes the joints sag a little more: at the pickup 85.6 mm worst case and 33.8 mm root-sum-square, corrected 30.3 and 14.6 mm; at target 66 120.1 and 50.1 mm, corrected 42.7 and 21.3 mm. The 21 mm back-off still covers the corrected x term of 19.8 mm. [`budget.txt`](budget.txt) has this run.

**Parts of 2026-12-25.** Compliance, budget and sweep were run again with the three parts as they are printed now, with the [original's structure](../../hollow/README.md#the-originals-structure-carried-over). In the zero pose the tool moves 3.51, 0.63 and 0.37 mm for the mount, the forearm and the wrist link (4.74, 0.61 and 0.40 mm before), and the mount's flex at the pickup is 1.21 mm (1.76 mm). The mount is the 91.2 g one, shaped for falls ([STRENGTH.md](../../hollow/STRENGTH.md)). The budget barely moves: at the pickup 84.5 mm worst case and 33.3 mm root-sum-square, corrected 30.3 and 14.6 mm; at target 66 119.2 and 49.6 mm, corrected 42.7 and 21.3 mm. The 21 mm back-off still covered the corrected x term of 19.8 mm.

**Parts of 2026-12-23.** Compliance, budget and sweep were run again with the mount, the forearm and the wrist link of that day, and with their end layers counted apart ([study](../../hollow/LINK_STIFFNESS.md)). The mount's flex at the pickup goes from 1.35 to 1.76 mm. In the zero pose the tool moves 4.74, 0.61 and 0.40 mm for the mount, the forearm and the wrist link. For the mount that was 3.47 mm: 0.4 mm of the rise is the new mount with its lighter infill, and 0.9 mm the more cautious model. The budget barely moves: at the pickup 85.2 mm worst case and 33.4 mm root-sum-square, corrected 30.6 and 14.6 mm; at target 66 120.3 and 49.8 mm, corrected 43.1 and 21.3 mm. The 21 mm back-off still covers the corrected x term of 20.0 mm. The text and tables below give the run of 2026-12-15.

**Revised mount, 2026-12-15.** The mount was made stronger for falls ([STRENGTH.md](../../hollow/STRENGTH.md), #64): three walls instead of two, a block behind the servo's tail and larger fillets, 75.1 g instead of 60.4 g. Its compliance was solved again, and the budget with its sweep run again; the other two parts' entries came out the same to 1e-6 and are kept as they were. In the zero-pose check the mount's contribution to tool motion fell from 4.80 to 3.47 mm. In the budget the mount's flex at the pickup fell from 1.90 to 1.35 mm and at target 66 from 2.62 to 1.87 mm; the heavier mount moves the legs' sag by less than 0.12 mm. The uncorrected sums fell by 0.4 mm at the pickup and 0.9 mm at target 66, the corrected sums by 0.3 and 0.4 mm. The figures below are the rerun's. The stored 21 mm pickup was checked again with the new mount (`pickup.py --propose --flip --clearance 21 --tag _flip21`): the same crouch passes on all 91 frames, `pickup_proposed_flip21.csv` came out byte for byte the same, and its support margin is at least 27.4 mm. With the smaller budget, the descent offset by the corrected worst case in every corner now just stays above the floor (0.04 mm; 0.14 mm below it before), which nothing above relies on. The budget's own x term is now 19.9 mm, which by itself would round to 20.5 mm; the stored clip keeps 21 mm. The logs `pickup_flip.txt` and `pickup_near.txt` are from the earlier runs.

**Revised parts, 2026-12-14.** The [compliance matrix](compliance.json), its timing log `compliance.txt` and the budget with its sweep were run again with the three printed parts as they now are: the [tapered wrist](../../hollow/README.md#stiffness) (#59), the forearm plates carried to the roll seat (#61) and the mount with its corners rounded ([STRENGTH.md](../../hollow/STRENGTH.md), #62). In the zero-pose check the mount's contribution to tool motion fell from 4.86 to 4.80 mm, the forearm's from 0.71 to 0.69 mm and the wrist's from 0.43 to 0.29 mm. In the budget the mount's flex fell by up to 0.06 mm and the links' by up to 0.10 mm, and no sum moved by more than 0.1 mm, so the answers below stand. The proposed pickup of item 4 was searched again with the revised parts: the same crouch passes on all 91 frames, `pickup_proposed_flip21.csv` came out byte for byte the same, and its figures moved by less than 0.03 mm. The other pickup files are from the earlier parts.

DESIGN 7.6 asks for an accuracy budget: how far from its stored target the tool point lands on a real robot, for the pickup and the worst covered target, and what the gripper's opening forgives. It also asks for the pickup clip to approach the cube with clearance instead of lowering the fixed jaw past it with under 0.05 mm. Simulation only, 2026-12-07 to 09. No SO-Duck has been built.

## Answer

1. **Holding the stored joint targets, the tool misses by too much to pick up the cube.** At the pickup the worst case is 84.9 mm and the root-sum-square 33.4 mm (empty). At the worst covered target, 66, the figures are 119.7 mm and 49.8 mm. The gripper's pads forgive about 10 mm sideways.
2. **Reading the joints back fixes most of it.** In the corrected budget the program reads every joint once the posture has settled and re-solves the arm for what it reads, which removes sag, the friction band and the dead band. Flex is fed forward from the FEM, leaving half. What remains at the pickup is 30.3 mm worst case and 14.6 mm root-sum-square. Per axis, worst case, that is x 19.9, y 22.2, z 8.4 mm. At target 66 it is 42.8 and 21.3 mm.
3. **The rest is the feet, backlash and offsets.** No reading corrects these three. With the feet placed to 1 mm and 0.5°, and no backlash between the encoder and the tool, the corrected pickup comes to 9.3 mm worst case and 4.2 mm root-sum-square.
4. **A pickup with clearance exists, backed off by the budget's own x term, 21 mm.** The fixed jaw takes the far face and backs off 21 mm away from the robot. The tool descends with the jaw open 60°, steps onto the grasp at the bottom 4.5 mm higher than stored, closes and lifts. One crouch of the legs passes every check on all 91 frames. The support margin is at least 27.4 mm, the lowest jaw point is 6.8 mm, and the leg gaps are 0.95 and 1.88 mm. A 10 mm back-off has one passing crouch too (support margin 30.4 mm, leg gaps 1.05 and 1.55 mm; searched with the mount before 2026-12-15 and not since).
5. **With the fixed jaw on the near face, no back-off has a path.** At 21 mm and at 10 mm, none of the 12 ranges has a crouch that passes along the whole path.
6. **The 21 mm pickup covers the corrected budget in x, not in y or z.** At the bottom it forgives +x 60, −x 21.0, ±y 9.8, down 8.6 and up 6.4 mm. At its crouch the corrected worst case is x 18.3, y 24.6 and z 9.3 mm, so x is covered both ways; the 10 mm pickup covered only +x. Against the root-sum-square (x 8.7, y 13.5, z 5.0 mm) it covers x and z but not y.

So the pickup is not reliable as a stored motion with the robot set down by hand to 5 mm and 3° on the template. The ways to close the gap are below. The design takes items 1 and 2, and the 21 mm clip as the stored pickup ([OWNER_TASKS.md](../../OWNER_TASKS.md#decisions-that-wait-on-no-one)).

## The budget

`budget.py`, nominal settings. Each pair is empty / with 50 g. "Sum" adds every term at its worst sign; the corrected sum is item 2 above. The tool point is the study's.

| Term | Pickup (frame 30) | Target 66 |
| --- | --- | --- |
| Solver residual of the stored posture | 0.00 mm, 0.00° | 0.01 mm, 0.00° |
| Mount flex | 1.35 / 1.48 mm | 1.87 / 2.19 mm |
| Printed links' flex | 0.15 / 0.17 mm | 0.52 / 0.70 mm |
| Arm joint sag (P 16) | 23.55 / 26.20 mm | 37.25 / 45.22 mm |
| Leg joint sag | 9.88 / 10.72 mm | 9.37 / 11.58 mm |
| Arm gear friction band | 14.76 / 15.94 mm | 22.43 / 26.18 mm |
| Leg gear friction band | 5.59 / 5.96 mm | 6.66 / 7.55 mm |
| Arm dead band (1 step) | 1.37 mm | 1.49 mm |
| Leg dead band | 0.77 mm | 1.27 mm |
| Arm backlash (0.5°) | 7.80 mm | 8.50 mm |
| Leg backlash | 4.36 mm | 7.24 mm |
| Arm offset error (2 steps) | 2.74 mm | 2.99 mm |
| Leg offset error | 1.53 mm | 2.55 mm |
| Foot placement (5 mm, 3°) | 11.03 mm | 17.56 mm |
| **Sum, worst case, empty** | **84.9 mm** | **119.7 mm** |
| Sum, root-sum-square, empty | 33.4 mm | 49.8 mm |
| **Corrected, worst case, empty** | **30.3 mm** | **42.8 mm** |
| Corrected, root-sum-square, empty | 14.6 mm | 21.3 mm |

Angles for each term are in `budget.txt`. The loaded corrected figures are within 0.4 mm of the empty ones.

**Sensitivity of the corrected pickup** (worst case / root-sum-square, mm; `--sweep`, all in `budget.txt`):

| Change from nominal | Corrected pickup |
| --- | --- |
| Nominal | 30.3 / 14.6 |
| Feet placed exactly | 19.3 / 9.6 |
| Feet within 1 mm and 0.5° | 21.5 / 9.9 |
| No backlash (encoder at the output) | 18.2 / 11.6 |
| **Feet within 1 mm and 0.5°, no backlash** | **9.3 / 4.2** |
| Backlash 1.0° | 42.5 / 21.3 |
| Offsets of 4 steps / 8 steps | 34.6 / 15.6; 43.2 / 19.0 |
| 100 g in the gripper | 30.3 / 14.6 |

The uncorrected sum depends strongly on the servo model: 84.9 mm with BAM's m6 identification, 91.7 mm with m1, and 143.1 mm with the datasheet's softer figures. P 32 on the arm brings it to 65.7 mm. The corrected sum is the same for all of them, because reading back removes sag.

Feet: moved as one body the placement term is 11.0 mm at the pickup. Each sole moved on its own within 5 mm and 3° forces the legs to bend to close the chain, and gives 89 mm. Placing within 1 mm and 0.5° brings that to 12.2 mm. So the template must hold the two soles as one: a single plate with both outlines, not two marks.

### The zeros set by hand

Added 2026-12-27, by hand calculation on the same model. The table's "Arm offset error" takes each arm zero as good to two servo steps, 0.18°. By hand, with a gauge that is good to 0.2°, it is nearer half a degree, and that is what stage 2's second look asks for. One degree off moves the tool at the pickup by 6.6 mm (forearm pitch), 3.3 (shoulder yaw), 2.8 (wrist flex), 2.0 (shoulder pitch), 1.2 (forearm roll) and 0.1 mm (wrist roll). The yaw is measured against the stand's sheet, on which the trunk is placed by a ruler: 1 mm to a side is half a degree of yaw, so that one is good to 1.5°, and the roll, whose line is the shelf's, to 1°. With half a degree for the others that is 12 mm at the worst and 6 mm root-sum-square, in place of 2.74 mm at the worst: the corrected pickup then comes to about 40 mm worst case and 16 mm root-sum-square, not 30.3 and 14.6. The program takes out one part by itself: held servos give one to two degrees under the arm's weight, and a forearm set upright over a shoulder that gives would carry that in its own zero.

## What the gripper forgives (`pickup.py`)

The cube is the 20 mm cube of the viewer's pickup clip, on the floor, turned −2.8°.

- **The stored clip** reaches the bottom with the fixed jaw 0.04 mm from the near face: +x 0.04, −x 20.9, ±y 60, down 4.1 mm. That is the problem DESIGN 7.6 named.
- **The pads.** Half of each pad stays on the cube for a sideways error of up to 9.8 mm and an upward error of up to 10.9 mm.
- **The floor.** At the stored grasp height the lowest jaw point is 2.3 mm above the floor. Raising the grasp by 4.5 mm gives about 6.6 mm both ways.

**The proposed clip** descends with the jaw open 60°, the moving jaw then clear of the far face, and the tool backed off along the closing axis. At the bottom it steps forward onto the grasp, closes and lifts 30 mm. A search over crouches of the legs, in up to twelve ranges of hip yaw with and without a hip roll limit, looks for one in which every frame passes the study's checks. It stops at the first that passes. The checks are joint limits with the 2° reserve, support margin, soles, floor, the leg gaps (`postures.fixed_legs`) and the mesh pairs, with the repository's collision library (`collision/bvh.so`, built in WSL).

| Back-off | Fixed jaw on | Crouches that pass at the bottom | Along the whole path |
| --- | --- | --- | --- |
| 21 mm (the budget's x) | near face | 3 to 20 per range | none in all 12 ranges |
| **21 mm** | **far face** | 17 to 27 | **one**, in the sixth range (hip yaw −20 to 22°) |
| 10 mm | near face | 4 to 20 | none in all 12 ranges |
| 10 mm | far face | 16 to 27 | one, in the sixth range (hip yaw −20 to 22°) |

The first 21 mm run was stopped by the machine's memory, not by the search; its log is kept as it ended (`pickup.txt`). Both 21 mm searches were run again to the end on 2026-12-09, one at a time (`pickup_near.txt`, `pickup_flip.txt`). The passing pickups are in `pickup_proposed_flip21.csv` and `pickup_proposed_flip10.csv` (91 frames each, 16 joints and the jaw), with `pickup_flip21.json` and `pickup_flip10.json`. Along the 21 mm one:

- the tool point follows the planned path within 3e-12 mm;
- the jaw stays within its range (3.3° to 60°);
- the fixed jaw clears the cube by at least 21.0 mm on the way down;
- the lowest jaw point is 6.8 mm above the floor;
- the support margin is at least 27.4 mm.

At the bottom it forgives +x 60, −x 21.0, ±y 60 for the descent but ±9.8 mm for the grip (half pad), 30° of yaw, down 8.6 and up 6.4 mm. The 10 mm one differs in −x (10.0 mm), its clearance on the way down (10.0 mm) and its support margin (30.4 mm).

## What it means for the design

The accuracy budget of DESIGN 7.6 now exists, and the clip is changed to approach with clearance, so both points are met. The pickup still needs one more step before it can be expected to work. Each of these closes part of the gap, cheapest first:

1. **A floor template with locating stops for both soles in one plate**, and the cube's place marked on it. Within 1 mm and 0.5° the corrected budget drops from 30.3 to 21.5 mm.
2. **Find out at stage 2 whether the encoder sees backlash.** If the servo's magnetic encoder reads the output shaft, a read-back already includes the backlash. No source used here states where it sits. If it does, the correction removes backlash and, with item 1, the corrected pickup is 9.3 mm worst case and 4.2 mm root-sum-square. Per axis the worst case is x 6.5, y 6.0 and z 3.2 mm. That is inside what the grip forgives on every axis: 21.0 mm in −x (10.0 with the 10 mm clip), 9.8 sideways and 6.4 up. The step test of stage 2 measures this.
3. **A funnel for the cube**: two printed guides on the template that centre it sideways. They would cover the y axis, the largest remaining term.
4. Sensing, such as a camera, is outside this design.

**Recommendation:** items 1 and 2 first, because they cost nothing in the program and settle the largest terms. Item 3 if stage 6 shows sideways misses. The stored pickup clip in the viewer and the study is replaced by the 21 mm far-face clip, which covers the worst case in x where the 10 mm clip does not; it is the default since 2026-12-10, and the owner may change it, since it moves the stored motion ([OWNER_TASKS.md](../../OWNER_TASKS.md#decisions-that-wait-on-no-one)).

**Since 2026-12-23** the program reads the joints and solves the pickup again ([robot/README.md](../../robot/README.md#the-pickups-correction)). Item 2 is left open: stage 2 checks for looseness by hand and does not tell where the encoder sits, so stage 6's five pickups show whether the whole budget holds. The arm's zeros are set by hand on marks, to 0.1° to 0.5° by estimate, coarser than the 2 steps (0.18°) assumed above. Half a degree at one shoulder joint moves the tool by about 3 mm.

## Limits

- Servo stiffness, friction and dead band are Rhoban's BAM identification of the 7.4 V STS3215 (model m6), not a measurement of these servos. The servo-model rows show how much that matters before correction; after correction it does not.
- Flex is the FEM of `hollow/stiffness.py` (compliance.json; the zero-pose check matches `stiffness.csv`). Feed-forward is assumed to leave half of it.
- Backlash 0.5° is Waveshare's upper figure. Offsets of 2 steps assume the stage-2 procedure.
- The closed leg chain is linearised for the bounded terms, and the worst foot case is re-solved exactly.
- One passing crouch at each back-off is a narrow result. A small change in the model, such as cable weight or a different template position, may remove it. The path is checked again when the model changes.

## Files

| File | What |
| --- | --- |
| `common.py` | Paths, a copy of the model with the stock meshes (written into `model/`, not committed), the collision library or its python-fcl stand-in |
| `compliance.py` → `compliance.json`, `compliance.txt` | Seat compliance of the three custom parts from the FEM |
| `budget.py` → `budget.json`, `budget.txt`, `targets_budget.csv`, `sweep.json` | The budget, per target and with the sensitivity sweep |
| `pickup.py` → `pickup.json`, `pickup.txt`, `pickup_*.txt`, `pickup_flip21.json`, `pickup_proposed_flip21.csv`, `pickup_flip10.json`, `pickup_proposed_flip10.csv` | Forgiveness of the stored clip, and the proposed clip with its crouch search |

Run from the repository root on Linux (or with python-fcl elsewhere): `python spikes/accuracy/compliance.py`, then `budget.py --sweep`, then `pickup.py --propose --flip --tag _flip21` (with no `--clearance` it backs off by the budget's x, 21 mm; about 2.6 GB and 9 minutes) and `pickup.py --propose --flip --clearance 10 --tag _flip10`.

## Sources

- Rhoban BAM: `bam/params/feetech_sts3215_7_4V`, model m6 (kt 1.275, R 2.753 Ω, error gain ratio 1.162) and its friction parameters; `bam/feetech/actuator.py` for the duty law.
- Feetech STS3215 specification A/0 (translated, Core Electronics): 19.5 kg·cm stall at 7.4 V.
- Waveshare ST3215 wiki and ST memory table: backlash ≤ 0.5°, dead zones at addresses 26 and 27 default to one step.
