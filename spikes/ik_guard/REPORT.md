# Spike: the guard for free arm control

BUILD_PLAN decision 2 gives the gamepad a free mode: the sticks move the gripper in space, and a guard on the Pi refuses any step that would hit the body, the legs, the floor or the arm itself, tip the robot, or overload the shoulder. Section 4 asks for that guard, checked against the study's model and timed. This spike builds it and the jog solver with NumPy alone, so they can run on the Pi. Simulation only, 2026-12-07 to 09.

## Answer

1. **The kinematics and the balance match the study exactly** (`kinematics.txt`).
   - Over 1000 random postures, the tool point matches MuJoCo to 1e-12 mm and every arm body's frame to 1e-12 mm. The Jacobian matches `mj_jacSite` to 2e-15.
   - The support margin matches `hollow/postures.py` and `legs.Stance.margin` to 1e-7 mm, and the shoulder torque matches MuJoCo to 3e-14 N·m.
   - The load verdict agrees on 300 of 300 postures.
2. **The jog solver does what free control needs** (`solver.txt`).
   - From the zero pose it moves the tool 100 mm forward, 55 mm to each side, 79 mm down and ±50° in roll. It moves 23 mm up, where the arm is near straight and nearly singular. Off the commanded line it stays within 0.9 mm.
   - From target 2 it climbs 295 mm with no step refused.
   - At a joint limit it holds the joint exactly at the limit for 50 steps while the other joints carry on: the tool covers 101 of 102 mm.
   - It stops the wrist roll at −113.0°, the edge of the band the guard refuses.
3. **The guard is conservative wherever it was compared with exact mesh distances.** That covers the 91 stored postures, every pair of arm bodies at each, and the postures where the solver demo stopped. Its bound was never above the exact distance.
4. **It accepts 35 of the 91 stored postures that pass the study** (`stored.txt`), and refuses 56, some for more than one reason. Until the forearm of 2026-12-25 it accepted 36: the capsules round its deeper fork come out up to 0.2 mm thicker, and target 24 is now refused as well. This is the guard of free control. The stored motions do not go through it, and all still pass their [exact check](../stored_motions/REPORT.md). The forearm's capsules keep their axes (`fit_guard.AXES_MM`):
   - 49 for the arm against itself;
   - 6 for the shoulder load, which are the study's own `OVER_LIMIT` targets;
   - 3 for the body or legs;
   - 1 for the wrist roll band.

   **Most of the self-refusals are the postures themselves, not the guard's shapes** (`stored_exact.txt`). The study checks the arm against itself for intersection only, with no clearance. The guard asks for 5 mm. In the exact meshes:
   - at 16 stored postures the gripper is within 5 mm of the forearm, and at target 35 they touch (0.0 mm). It was 27 with the parts of 2026-12-23, whose forearm had square corners;
   - at 6 the jaw is within 5 mm of the forearm, and at 1 the wrist flex link is (11 and 6 before).

   Where the capsules are to blame, their bound falls short of the exact distance by 15 mm at the median and 22 mm at worst.
5. **A design finding for the stored postures.** A gap of 0 to 2 mm between the gripper and the forearm does not survive a joint error of a degree or two at a lever of about 100 mm. The accuracy spike measures errors much larger than that. The next search of the stored postures (BUILD_PLAN section 4, both stances) should require clearance between the arm's own links. It should be the guard's 5 mm, unless the accuracy budget gives a smaller figure for errors between neighbouring joints.
6. **Tighter capsules did not help.**
   - The forearm, gripper and jaw were refitted with 8 capsules each instead of 4 (`refit_caps.py`, `fit_8caps.txt`, `stored_8caps.txt`; on the parts of 2026-12-23). The forearm's worst overshoot fell from 35.3 to 24.4 mm and the jaw's from 15.5 to 9.8 mm, but the guard then accepted 31 stored postures instead of 36. The greedy split leaves capsules that bulge where the folded gripper meets the forearm.
   - The 4-capsule fit is kept.
   - A guard that accepts the stored postures with clearance would need an exact table over the three wrist joints for forearm against gripper. At 2° that is about 2.2 million entries (4.5 MB) and an hour of distance queries. It is not done here.
7. **Timing.** On this PC (Intel i7-1265U, under WSL, NumPy 2.5.5, one thread) one full cycle of solver step and guard takes 0.59 ms at the median and 2.4 ms at the 99th percentile, 3 % and 12 % of the 20 ms budget at 50 Hz.
   - **The Pi Zero 2 W has not been timed.** `bench_pi.py` is one file, with NumPy only. It runs on the Pi at [stage 1](../../BRINGUP.md#stage-1-the-pi-in-the-body). It also checks itself: 40 postures computed on the PC must give the same tool pose and the same verdicts there.
8. **Random postures against exact meshes: no false accept** (`check_guard.py`, `guard_check.txt`; in CI since 2026-12-09, `.github/workflows/hollow.yml`, about 4 minutes). The six arm joints were drawn uniformly inside the guard's limits and the jaw over −8° to 98°, with the legs at the reference stance, and the guard's verdict compared with python-fcl on the model's triangles.
   - **5000 random postures.** In 760 the meshes touch: 714 arm against itself, 59 against body or legs, none against the floor.
     - At the guard's 5 mm clearance it accepts 3832 on geometry, none of them closer than 5 mm in the exact meshes. The nearest accepted posture is 6.68 mm clear.
     - At 0 mm clearance it accepts 3959, again with no posture touching; the nearest is 3.48 mm clear.
     - It refuses 277 of the 4109 postures that are at least 5 mm clear (6.7 %): 248 on the arm against itself, where the capsules are loose, and 34 on the body or legs.
     - With the wrist-roll band, the support margin and the shoulder load as well, the whole guard accepts 2523 (50.5 %).
     - Neighbours across one joint, which the guard leaves to the joint limits, touch in 56 postures, all of them wrist roll link against gripper inside the wrist-roll band the guard refuses.
   - **1000 boundary postures**, found by bisection just on the accepting side of the guard's 5 mm boundary, where a false accept would be: none touches, and the nearest is 5.30 mm clear.
   - It ran with one worker, in eight parts that each load the model once (about 3 GB) and are then combined (`--parts`, `--part`, `--report`). The checking took 36 s for the random postures and 6 s for the boundary ones.

## How the guard works

`armguard.py`, NumPy only. Its numbers come from `guard_data.json`, which `fit_guard.py` and `near_pairs.py` write offline from `hollow/robot.xml` and its meshes.

- **Shapes** (`fit.txt`).
  - Each arm body is enclosed by 4 capsules. The trunk, the mount, the yaw servo's case, the pad and each leg link are enclosed by a 26-sided polytope: a box with every edge and corner bevelled, each face pushed out to the outermost vertex.
  - Every triangle is checked to lie inside its shape. The largest overshoot, from a shape's surface to its mesh, is 33.3 mm, on the forearm.
- **Arm against itself.**
  - Bodies three or more joints apart: capsule against capsule, which is exact for the capsules.
  - Bodies two joints apart, which always sit close: exact mesh distances tabulated every 1° over the two joints between them, less how far the bodies can move within half a step (`near_pairs.py`, `near.txt`). Three of the five pairs are never closer than 7 mm anywhere within the limits, so they are not checked at run time.
  - Neighbours across one joint are left to the joint limits, as in the study.
- **Arm against body and legs.** Capsule against polytope, as the largest separation along any face normal: a lower bound on the distance.
- **Motion within a step.** Each capsule is grown by how far any of its points can move during the step, so a step that passes cannot pass through anything on the way.
- **Balance and load.** The support margin is at least 5 mm, and the shoulder torque is within the stock SO-101's 0.864 N·m empty and 1.267 N·m with 100 g, as the study checks them.
- **Limits.** The joint ranges keep their 2° reserve, and the wrist roll band is refused.
- **Legs held.** The guard is set up once from the leg angles when the legs are taken over (1.0 ms on this PC). Every step after that assumes they do not move.

## Faults found and fixed on the way

- **Merge order.** `fit_guard.py` rewrites `guard_data.json` from scratch, so running it after `near_pairs.py` drops the exact tables. Then every step from the zero pose was refused. The order is fit, then `near_pairs.py`, which reuses its cached tables (`near_tables.json`) and takes seconds. It happened again on 2026-12-25: the check passed, because a guard that refuses nearly everything accepts no collision, and only the program's walks in the simulation showed it. So `check_guard.py --check` now also fails when the tables are missing, and when they were measured on another forearm or wrist link; for those `near_pairs.py` measures them again (three minutes on four cores).
- **Tests that tested nothing.** The solver demo and the timing script first started from covered target 0. The guard refuses target 0 (its jaw is 10.8 mm from the forearm, the bound −5.1 mm), so every step was refused, and the limit tests showed nothing. Both now start from the first stored posture the guard accepts.
- **The timing script's data.** `make_bench.py` wrote its test vectors as JSON, and Python does not know `false`. They are now written with `repr`.
- **Like for like.** The demo compared the guard's smallest bound with the smallest exact distance over all pairs of arm bodies, including the three pairs proved never closer than 7 mm. It now compares the pairs the guard checks.

## Files

| File | What |
| --- | --- |
| `armguard.py` | The guard, the kinematics and the jog solver, NumPy only |
| `common.py`, `make_assets.py` | Paths; the model copy with stock meshes, written into `assets/` and not committed |
| `fit_guard.py` → `guard_data.json`, `fit.txt` | Capsules and polytopes fitted to the meshes |
| `near_pairs.py` → `near_tables.json`, `near.txt` | Exact distance tables for bodies two joints apart; merged into `guard_data.json` |
| `refit_caps.py` → `fit_8caps.txt` | Refits some bodies' capsules from a cache of the arm's triangles (the 8-capsule test; not kept) |
| `check_kinematics.py` → `kinematics.txt` | Against MuJoCo and the study's code |
| `stored_check.py` → `stored.txt`, `stored_8caps.txt` | The stored postures against the guard |
| `stored_exact.py` → `stored_exact.txt` | Exact distances between arm bodies at the stored postures, against the guard's bounds |
| `solver_demo.py` → `solver.txt` | The solver at the zero pose, from a stored posture, at a limit, at the band, near the body |
| `make_bench.py` → `bench_pi.py` | The standalone timing script for the Pi |
| `check_guard.py` → `guard_check.txt` | Random and boundary postures against exact meshes, in parts (`--parts 8 --part K`, then `--report`). `--check` is CI's form: the same 6000 postures, nothing written, and a failure if the guard accepts any posture closer than the clearance asked of it |

Order on a PC, from the repository root: `make_assets.py`, `fit_guard.py`, `near_pairs.py`, then the checks. `refit_caps.py --cache` writes the triangle cache `stored_exact.py` needs (into `assets/`). On the Pi: `python3 bench_pi.py`.
