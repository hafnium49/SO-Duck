# Spike: mount access, body shell order and the cable passage

Written 2026-12-07 for packages 7.1 and 7.2 of [DESIGN.md](../../DESIGN.md). **Nothing has been built.** Shell, drivers, cable route and free space were run again on 2026-12-23 with the mount whose saddle reaches back over the trunk, and on 2026-12-26 with the 91.2 g mount, whose holder closes round the servo; the two runs agree to 1.2 mm. At the height of the roof the gaps are now 35 mm in front, 14 mm behind and 5 mm at the sides. The driver figures are the same, and the front cable route the same to 0.01 mm. The rear way still passes a ball of 8.25 mm radius into the body, so it stays the fallback for the arm's cable. The text below gives the figures of the mount before. Every result here comes from the repository's CAD and MuJoCo model, from geometry computed on them, or from public pages. No part was tested on a robot.

## The question

`DESIGN.md` packages 7.1 (body shell) and 7.2 (cable routing), and `BUILD_PLAN.md` section 4 ("Cable route" and "Order of shell, mount and arm"), ask four things:

1. Can the mount, with its shoulder yaw servo, pass through the opening of the body shell? With the arm built on it? What gap is left? Can the shell come off with the arm fitted?
2. Can a straight driver reach each of the four M2 × 10 neck screws? Check the shell on and off, the standing legs, and the arm in its zero pose and in `ASSEMBLY_DEG`.
3. Where can the servo bus cable pass from the yaw servo's plugs into the trunk?
4. Over the yaw range, where are the yaw servo's plugs, and does a cable leaving them clear the turning parts?

## The answer

1. **Shell.** The mount with its servo, and also with the arm built on it, can be lowered straight down through the opening of `body_middle_top`. The gaps are 5.0 mm at the sides, 10.5 mm in front and 36.0 mm behind. As first drawn, the shell could not be lowered over a fitted mount: the mount was 0.30 mm too wide on its left side. Since the holder wall's trim (2026-12-11, below) it passes with 1.0 mm a side. With the arm fitted, the shell cannot come off at all, because the shoulder stage is 55.1 mm wide and the opening is 50.0 mm.
2. **Screws.** The two front screws can be driven only with `body_middle_top` off, or lifted by at least 11.5 mm. The two rear screws cannot be driven at all while the hip yaw servos are in the trunk, with the shell on or off. Without the hip yaw servos the rear screws are clear. The arm, in both poses, and the standing legs never block a driver.
3. **Cable.** There is no gap beside the plug (0.1 to 0.2 mm). The best way in is in front of the mount's upright: down from the plug, forward along the upright's sloped top, over its front edge, and straight down through the roof opening and past the front of `trunk_top` into the body. The path is 111 mm long with two 66° bends of radius 5 mm. It needs no cut, so no material is removed from the mount.
4. **Plugs.** The plugs stay fixed behind the yaw axis, because the yaw servo does not turn. A cable leaving them downward stays at least 2.28 mm from the turning stage at every yaw angle. The repository's plug spaces overlap `Rotation_Pitch_SO101` by 0.4 to 0.9 mm within ±100°, and by 1.6 to 1.8 mm at the build limits. The stock SO-101 has the same overlap, so only a look at a real SO-101 can settle it.

## Method

- **Model.** `hollow/robot.xml` is loaded with MuJoCo 3.17. The stock arm meshes are written by `build_parts.write_stock()` into `spikes/mount_access/build/stock/`. A copy of the model with rewritten mesh paths goes to `build/robot.xml`. The repository's model is not changed. All lengths are in mm, in the frame of the body `trunk_assembly`. The mount's CAD is drawn in that frame.
- **Collision library.** `collision/bvh.so` builds only on Linux. `common.stub_collision()` sets `screen.collision_api = lambda: FakeLib()` so that `hollow/model.py` can load. Only the kinematics and meshes are used. No mass or collision result comes from the stub.
- **Postures.**
  - Legs: the study's standing posture, `pose_test.REF`.
  - Arm: its zero pose and `ASSEMBLY_DEG = (0, 48, -59, 0, 14, 8, 12)`.
  - For the cable: every stored clip from `postures.clip_rows()` (targets, pickup, fold, overhead, park, assembly) and a grid of 100 hip angles (yaw ±30°, roll ±25°, pitch -70° to 30°).
- **Shell (`shell.py`).**
  - The opening is a horizontal section of `body_middle_top`.
  - Footprints are unions of horizontal sections, made with shapely.
  - Three straight vertical moves are swept in 0.5 mm steps, with python-fcl clearance at each step:
    - A: the mount lowered into a shell already in place;
    - B: the shell lowered over a fitted mount;
    - C: the shell lifted off a fitted mount (the reverse of B).
  - The stage's footprint is computed at every 2° of yaw.
- **Drivers (`drivers.py`).**
  - Each screw axis comes from `params.NECK_SCREWS_MM`. The head seats on the wall's outer face at |y| = 22.63 mm.
  - The tool is modelled as three fcl cylinders along the axis, pointing away from the plug:
    - an assumed M2 pan head, 4.0 mm across and 1.6 mm tall;
    - a 3 mm shaft, 100 mm long;
    - a 25 mm handle, 100 mm long.
  - Each one is tested against every mesh. For any part that collides, the first contact is found along the axis.
- **Plugs (`plugs.py`).**
  - Each plug's space is the repository's own box, `stock.SERVO_CONNECTORS`: 5 × 9 × 12 mm under the yaw servo, entered from below.
  - The stage is turned about the yaw axis in 1° steps from -108° to 108° (`hollow/robot.xml` range ±1.885 rad).
  - At each step the overlap volume is computed with manifold3d, and its depth from the overlap's bounds.
  - The servo-to-`Rotation_Pitch` placement is compared with `collision/inputs/so101.xml`.
- **Free space (`voxels.py`).**
  - Every mesh is marked on a 1 mm grid. Everything outside the shell's outer box is also marked below z 108, so a path into the body must use a shell opening.
  - A distance transform and connected components give the largest ball that can travel from below the plugs into the trunk's interior. This is done for any route, and for each side of the upright.
- **Route (`route.py`).**
  - The route is a polyline with arcs at its corners.
  - The cable is a 3.6 mm round tube, which encloses a flat 3.6 × 1.2 mm cable in any orientation.
  - The tube is checked with fcl against every fixed part, the stage over its whole yaw range, and the arm and legs in every stored posture and in the hip grid.

## Results

All numbers in this section are computed from the CAD. Sourced values are listed under "Sources".

### 1. The body shell (`shell.txt`, `shell.png`)

The table is of 2026-12-27, with the stronger neck mount and the two brackets round its foot.

| Item | Value |
|---|---|
| Opening in `body_middle_top` | x -74.0 to 26.0, y ±25.0 mm (100.0 × 50.0 mm), square corners |
| Roof round it | top z 107.9, underside z 104.9 |
| Mount where it passes the roof | x -60.1 to -9.3, y ±20.0 |
| Gaps to the opening | front 35.3, back 13.9, left 5.0, right 5.0 mm |
| Open area round the mount | 31.1 of 50.0 cm² |
| A: mount with servo lowered into a fitted shell | passes; nearest `body_middle_top` 5.00 mm, nearest `trunk_top` 0.07 mm (the socket fit) and the trunk's brackets 0.05 mm |
| A, with the arm built (zero or assembly pose) | passes; the arm's lowest point, z 130.8, never comes below the shell's top (107.9) |
| Widest point of the mount above the roof | y ±24.00 since the trim; before it, y +25.30 on the left |
| Yaw servo above the roof | 12.5 mm inside the opening's edge |
| B/C: shell over a fitted mount | passes since the trim, 1.00 mm at the closest, 71 mm above the shell's seat; before it **blocked**, 0.30 mm too wide on the left |
| B/C with the arm | **blocked** by six arm parts; the first touch is `shoulder_pitch_link`, 23.0 mm above the shell's seat |
| Stage footprint at yaw 0 | x -11.2 to 51.6, y -26.3 to 28.8 (55.1 mm wide) |
| Stage beyond the opening | at least 25.5 mm at its best yaw (-90°), 25.6 mm at yaw 0 |

The 0.30 mm came from the left wall of the yaw servo's holder in the `shoulder_mount` mesh, at y 25.3. On 2026-12-11 that wall was trimmed to y 24.0, which is where the right side already is (`SHELL_PASS_HALF_MM` in `hollow/cad/parts.py`). Only the outer rounding of the wall is cut, 63.8 mm³ of it, at x -31.0 to -19.8 and z 156.1 to 166.6; at least 6.5 mm of wall stay outside the servo, and no hole or seat is touched. `shell.py` run again leaves 1.0 mm on each side. That 1.0 mm is a computed fit for a straight vertical move only. Tilted moves were not checked.

### 2. The four screws (`drivers.txt`, `drivers.csv`, `drivers.png`, `drivers_raised.txt`, `drivers_no_hip_servo.txt`)

Distances are measured along the screw axis, outward from the wall's outer face.

| Screw | Axis (x, y, z) | Shell on | Shell off | What blocks |
|---|---|---|---|---|
| rear right | (-9.25, -13.45, 57.27) | no | no | hip yaw servo case: it touches the head 0.35 mm from the wall face and lies across the axis 2.37 mm out. The shell also blocks the shaft at 29.33 mm. |
| rear left | (-9.25, 13.45, 61.02) | no | no | the same |
| front right | (11.25, -13.45, 57.27) | no | **yes** | `body_middle_top` blocks the shaft at 29.33 mm. The line is clear with the shell lifted by 8.0 mm or more. |
| front left | (11.25, 13.45, 61.02) | no | **yes** | `body_middle_top` blocks the shaft at 29.33 mm. The line is clear with the shell lifted by 11.5 mm or more. |

- The rest of the shell, the mount and its servo, the standing legs, and the arm in its zero pose and in `ASSEMBLY_DEG` are clear of all four driver lines.
- Without the hip yaw servos (only `trunk_top`, `trunk_bottom` and the roll bearing in place), both rear lines are clear. The shell must still be off, or raised as for the front pair (checked on 2026-12-09, below).
- The rear result does not depend on the assumed head. With no head at all, the servo still sits 2.37 mm from the wall face, on the axis.
- The front result does not depend on the head either, because the shaft is what meets the shell.
- The front screws can be driven with the arm built. So screw access alone does not force the mount to go on before the arm. The shell does force it (see "What the design should do next").

### 2b. The way out for the legs and the hip yaw servos (`leg_out.txt`)

Added 2026-12-27 (`leg_out.py`, on upstream's CAD, not tried on the Duck). The pages had said that a leg comes out downward with its hip yaw servo. It cannot: `roll_motor_bottom` has a stub in the roll bearing of `trunk_bottom`, and the servo above it has no room to rise. The way that is free: the leg's fork off the hip roll servo's two horns, outward; the two screws between that servo and `roll_motor_bottom`; the upper servo's four screws; then both servos straight to the front, out of the pocket of `trunk_top`. The mount stays 4.5 mm clear of that way or more. The servo's two plugs have to be out, for the slot above them is closed in front, and the hip straight ahead: from 3° on it catches in `roll_motor_bottom`. The left side plate of the bare neck stands in the way by 0.6 mm. CONVERSION.md step 4 says it.

### 3. The cable way into the trunk (`voxels.txt`, `route.txt`, `route.csv`, `sections.png`)

**Candidates**

| Candidate | Result |
|---|---|
| Gap beside the plug, inside the socket | none: 0.2, 0.2 and 0.1 mm (the plug fills the socket, as the earlier `passage.py` found) |
| Roof opening, in front of the upright | largest ball radius 3.25 mm from the plugs into the interior |
| Roof opening, behind the upright | 3.25 mm |
| Roof opening, beside the upright (left or right) | 1.25 mm |
| Channel through the plug or the upright | not needed |

The narrowest place on both the front and the rear way is at the plugs' exit, under the stage. From above the roof into the interior, the ball radius is 9.25 mm in front and 10.75 mm behind. The grid is 1 mm, so these radii are low by up to about 1 mm.

**Chosen route: in front of the upright** (right plug, y = -4.4; the left plug's route at y = 4.6 is the same)

| Point | (x, y, z) mm |
|---|---|
| Plug's lower end | (-13.0, -4.4, 128.9) |
| Down to | (-13.0, -4.4, 122.9) |
| Bend 1: 66°, R 5 mm, then forward along the upright's sloped top, 5 mm off it | |
| Bend 2: 66°, R 5 mm, centred on the upright's front top edge (15.5, 105.0) | (20.5, -4.4, 108.3) |
| Straight down, through the roof opening and past the front of `trunk_top` (x 16.4), to | (20.5, -4.4, 38.0) |

- Length from the plug's end to z 38: 111 mm.
- Material removed from the mount: 0 mm³. There is no channel, so `stiffness.py`, the weight functions and `test_neck_mount.py` were not rerun. The mount is unchanged.

**Clearances of the 3.6 mm round cable**

| Against | Nearest |
|---|---|
| `trunk_top`, `trunk_bottom` | 2.34 mm |
| `shoulder_mount` (the mount) | 3.19 mm |
| `body_middle_top` | 3.70 mm (in the roof, the cable's surface is 3.7 mm from the opening's front edge) |
| `shoulder_yaw_case` | 9.11 mm |
| `body_front` | 13.70 mm |
| Turning stage, yaw -108° to 108° in 2° steps | 2.32 mm (`shoulder_pitch_link` at -108°); left plug's route 2.28 mm at +108° |
| Arm, every stored clip | 2.55 mm or more (targets clip, frame 6); 3.32 mm in the assembly pose |
| Legs, every stored clip | 25.08 mm or more |
| Legs, 100-point hip grid | 25.10 mm |

`sections.png` shows the route at y = -4.4 (side view), x = 20.5 and x = -13 (front views), and z = 106.4 (roof), z = 64 (socket) and z = 125 (under the plugs).

### 4. The yaw servo's plugs (`plugs.txt`, `plugs.csv`, `plugs.png`)

- **Where they are.** The yaw servo is fixed in the mount, so its plugs do not move. Only the stage turns.

  | Plug | x | y | z | Distance from the yaw axis |
  |---|---|---|---|---|
  | right | -15.5 to -10.5 | -8.9 to 0.1 | 128.9 to 140.9 | 11.5 to 18.8 mm, behind it |
  | left | -15.5 to -10.5 | 0.1 to 9.1 | 128.9 to 140.9 | 11.5 to 18.8 mm, behind it |

- **Heights.** The yaw servo's underside is at z 138.9. The stage's lowest point is at z 130.8. The plugs end at z 128.9, which is 1.9 mm below the stage.
- **Overlap with the plug spaces.** The idler-side round end of `Rotation_Pitch_SO101` sweeps across the plug boxes at every angle:

  | Yaw | Depth of the overlap |
  |---|---|
  | within ±100° | 0.40 to 0.91 mm |
  | build limits, -105° / +104.5° (`hollow/BUILD.md`) | 1.76 / 1.63 mm |
  | model range, ±108° | 2.36 / 2.43 mm |

  The overlap gets deeper than the round end alone (0.94 mm) beyond ±101°.
- **Other stage parts.** They stay at least 46.2 mm from the plug spaces.
- **Same as the stock arm.** The servo-to-`Rotation_Pitch` placement matches the stock `collision/inputs/so101.xml` to 0.01 mm and 0.01°. The overlap is therefore inherited from the stock SO-101 geometry and the repository's plug box. It does not come from the SO-Duck's changes.
- **A cable leaving downward** passes under the stage. The route in section 3 keeps at least 2.28 mm from every turning part over -108° to 108°.

## How to run it again

From the repository root, in Git Bash, with the environment of `crosswise/requirements.txt` plus trimesh, python-fcl, manifold3d, shapely and matplotlib (`$PY` is that environment's python):

```sh
$PY -W ignore spikes/mount_access/shell.py   > spikes/mount_access/shell.txt     # also shell.png
$PY -W ignore spikes/mount_access/drivers.py > spikes/mount_access/drivers.txt   # also drivers.csv, drivers.png
$PY -W ignore spikes/mount_access/drivers.py --raised        > spikes/mount_access/drivers_raised.txt
$PY -W ignore spikes/mount_access/drivers.py --no-hip-servos > spikes/mount_access/drivers_no_hip_servo.txt
$PY -W ignore spikes/mount_access/plugs.py   > spikes/mount_access/plugs.txt     # also plugs.csv, plugs.png
$PY -W ignore spikes/mount_access/voxels.py --again > spikes/mount_access/voxels.txt  # --again rebuilds build/free.npz
$PY -W ignore spikes/mount_access/route.py   > spikes/mount_access/route.txt     # also route.csv; --quick skips the postures
$PY -W ignore spikes/mount_access/sections.py                                    # sections.png
```

- `common.py` holds the shared helpers. On first use it writes `build/stock/*.stl` and `build/robot.xml`.
- `-W ignore` hides a trimesh deprecation warning.

## Assumed, estimated or not verified

**Sources** (read on 2026-12-07)

- Open Duck Mini v2 assembly guide, <https://github.com/apirrone/Open_Duck_Mini/blob/v2/docs/assembly_guide.md>. It says:
  - `body_middle_top` is mounted together with `body_front` and the battery pack;
  - `body_middle_top` can be attached during the head step, so the head need not be taken apart later.
- LCSC part C48375 (BOOMELE 5264-3Y), <https://www.lcsc.com/product-detail/C48375.html>: "CONN HOUSING 3POS 2.5mm SINGLE ROW Mini-SPOX(5264)". The page gives no housing dimensions.
- Waveshare's 5264-3PIN servo cable page, <https://www.waveshare.com/sr-cable-5264-3pin.htm>, seen only as a search-result title: "5264-3PIN Servo Cable … Compatible With ST / SC / CF Series Servos". The page itself refused the fetch (HTTP 403). This is weak evidence that the STS3215 takes a 5264-type 3-pin plug. It does not name the STS3215.
- Feetech STS3215 datasheet PDFs: the fetches returned binary content that could not be read. Nothing from them is used.

**Assumptions**

| Assumption | Value used | How the result depends on it |
|---|---|---|
| Plug housing size | fits the repository's 5 × 9 × 12 mm box (`stock.SERVO_CONNECTORS`); no source found for the 5264 housing | Question 4 is only as good as this box. |
| Cable | flat 3-wire, about 3.6 × 1.2 mm, modelled as a 3.6 mm round tube; not found in a source | Along the route, a round cable of about 6.5 mm (voxel bottleneck) to 8 mm (3.6 + 2 × 2.28 mm of measured clearance) would still clear the modelled parts. |
| Bend radius | 5 mm; no source | In this layout the vertical run sits at x = 15.5 + R. The cable reaches the opening's front edge at R ≈ 8.7 mm. Larger bends need the route moved or the opening checked again. |
| M2 head | ISO 7045 pan head, 4.0 × 1.6 mm, from the standard's usual size and not read from a supplier | No screw result depends on it (see section 2). |

**Not verified**

- **Shell moves.** Only straight vertical moves were checked. A tilted shell might touch the trimmed mount, or might not: lower it straight.
- **Lifting the shell.** The 8.0 / 11.5 mm lift for the front screws was checked only against the driver lines, the mount and the arm. It was not checked against the shell's own fixings, `body_front`, the battery pack, or anything else in the body.
- **The body's contents.** The model holds no battery, boards, Raspberry Pi or cables. The upstream guide mounts the battery pack with `body_middle_top` and `body_front`. Whether the space in front of `trunk_top` and `trunk_bottom` (x ≈ 18 to 23, z 38 to 105) is empty on a real Duck is not known.
- **The real plug against `Rotation_Pitch`.** It cannot be settled from the CAD. The build's first hand sweep settles it, with both cables plugged in (`hollow/BUILD.md`, the checklist's item 9).
- **Fitting the mount before the hip yaw servos.** For the rear screws this order would be needed. They do go in with the mount fitted: from the front, 4.5 mm clear of it (2b).
- **The rest of the cable.** The route stops at z 38. Its run to the servo board, its fixing points and its length budget are not designed. The cable will stay on the drawn path only if it is fixed along the upright. Lying on the slope moves it away from the stage, not toward it.
- **The bus-out hop.** The yaw servo's second plug carries the bus to the shoulder pitch servo on the turning stage. That cable must cross the yaw joint, and it is not designed (package 7.2).
- **The collision library** was stubbed (see Method). `resolve.passes` and other bvh-based checks were not run.

## What the design should do next

The spike's advice of 2026-12-07, kept as written. What is still open is in the [roadmap](../../ROADMAP.md).

1. **Settle the assembly order.** With the CAD as it is, the steps are:
   - shell off;
   - mount, with the yaw servo, into the socket;
   - front screws;
   - shell over the mount, which needed the holder's left wall trimmed from y 25.3 to 24.0 (1.3 mm), done on 2026-12-11;
   - then the arm.

   The shell cannot pass over the built arm, so the arm comes last.

   There is an alternative that needs no change, if the front screws alone are enough:
   - shell on;
   - mount lowered through the opening, with or without the arm;
   - shell lifted by 12 mm, front screws driven, shell lowered.

   Removal is the reverse. Choosing it would need a look at whether the shell can lift 12 mm in place; the build list took the trim instead, which needs no look ([BUILD_PLAN.md](../../BUILD_PLAN.md) section 4).
2. **Deal with the rear screws.** They can be driven only before the hip yaw servos are fitted. On an existing Duck that means taking the hip yaw servos out. Options:
   - fit the mount first;
   - move the rear pair forward to about x ≥ -6.9 mm, which clears the hip yaw servo's front end at x -8.9 by the head's radius (not checked), then rerun `drivers.py`;
   - run `stiffness.py` and `test_neck_mount.py` with two screws to see whether the front pair is enough.
3. **Cable: use the front route.** No cut in the mount is needed. Add fixing points on the upright's sloped top and front face. If the conversion finds the front of the body blocked once the shell is off, the cable takes the rear gap ([CONVERSION.md](../../CONVERSION.md) step 1). The rear gap (14 mm since 2026-12-25, ball radius up to 8.25 mm into the body) is the fallback.
4. **Plugs.** Either limit shoulder yaw to ±100°, which keeps the plug-box overlap to the 0.4 to 0.9 mm it has everywhere else, or let the build's first hand sweep show whether the real plugs touch at the yaw ends, and limit it only then ([OWNER_TASKS.md](../../OWNER_TASKS.md#only-if-something-is-found)).
5. **Design the bus-out hop** across the yaw joint, with enough slack for the yaw range that is kept.

## Checked by the main session (2026-12-07)

- **The rear screws, independently of `drivers.py`.** Rays cast with MuJoCo's `mj_ray` along each screw axis from 0.1 mm outside the wall face, at the centre and 1.5 mm off it in four directions, against the model's mesh surfaces:
  - the rear right and rear left axes first meet an STS3215 case 0.71 to 2.28 mm out;
  - the front axes first meet `body_middle_top` at 29.27 mm.

  Those case geoms sit on the trunk at y = ±35.0 mm and z 63.5 mm. The hip yaw joints are at y = ±35.0 mm and z 45.9 mm, so the cases are the hip yaw servos, not a leftover of the removed neck servo.
- *Checked on 2026-12-09:* **the rear screws with the shell raised.** `drivers.py --raised` now takes the rear pair too, with the hip yaw servos out. Their driver lines clear `body_middle_top` raised by 8.0 mm (right) and 11.5 mm (left), the same as the front pair ([`drivers_raised.txt`](drivers_raised.txt)). So the 12 mm lift that lets the arm be built on the bench serves all four screws, with the legs out.
- **Upstream's order agrees.** Its assembly guide at `b23317a` (`docs/assembly_guide.md`, "Assemble the trunk") fits the middle motor while the trunk is assembled. It says "Don't mount the servo to the trunk yet" of the hip yaw servo until the hips are assembled. So on a built Duck the neck servo's rear screws are reached only with the hip yaw servos out. That applies to taking the neck servo out (`hollow/BUILD.md` step 1) as much as to fitting the mount.
