# Hollow neck mount and arm links

Three printed parts put a six-axis SO-101 arm on the neck socket of an Open Duck Mini V2. They are drawn in CadQuery from the public SO-101 solids and have print files in [`parts/`](parts/). They are not yet printed. [BUILD.md](BUILD.md) lists the parts and screws and gives the printing and assembly steps.

[Download the offline assembly viewer](./viewer.html) and open it locally. Select a part to see it alone or cut open.

| Part | What it is | Print files |
| --- | --- | --- |
| Neck socket mount, 93.6 g, printed with three walls | A plug fills the Duck's neck socket and takes its four screws. Behind it a saddle lies on the solid block of the trunk and hooks down behind it, to carry a fall. A shaped hollow upright leans back to the whole SO-101 base motor holder, which holds the shoulder yaw servo with four screws. The servo slides in from behind. | [STL](parts/neck_socket_mount.stl) · [STEP](parts/neck_socket_mount.step) |
| Elbow-to-forearm-roll link, 56.9 g | The SO-101 under arm's fork: its two round ends sit on the elbow servo, two thick hollow arms run outside the upper arm, a web joins them, and the full SO-101 seat holds the forearm roll servo. Solid inside in small places, 7 g in all, so that walking does not tire it within minutes ([LINK_STRENGTH.md](LINK_STRENGTH.md)). | [STL](parts/elbow_to_forearm_roll.stl) · [STEP](parts/elbow_to_forearm_roll.step) |
| Forearm-roll-to-wrist link, 27.2 g | One round end of the SO-101 under arm sits on the roll servo's horn. A shaped hollow arm with one rounded hole flares into the SO-101 wrist flex seat. | [STL](parts/forearm_roll_to_wrist.stl) · [STEP](parts/forearm_roll_to_wrist.step) |
| The trunk's two brackets, 7.0 g each, solid | One a side of the mount, under the Duck's roof: from the saddle's flat side to the screws of the hip yaw servo below. They carry the arm's load round the neck socket, which cannot bear it ([TRUNK_BRACKETS.md](TRUNK_BRACKETS.md)). | [left](parts/trunk_bracket_left.stl), [right](parts/trunk_bracket_right.stl) · [STEP left](parts/trunk_bracket_left.step), [right](parts/trunk_bracket_right.step) |

**One stock part of the arm is printed anew with them,** the same shape but solid in its neck, for the same reason: the shoulder part `Rotation_Pitch_SO101`, 38.5 g ([STL](parts/Rotation_Pitch_SO101.stl) · [STEP](parts/Rotation_Pitch_SO101.step)).

They all, with the parking pad and their print settings, are in two PrusaSlicer projects, one plate each: [`parts/print_project.3mf`](parts/print_project.3mf), and [`parts/print_second.3mf`](parts/print_second.3mf) with the shoulder part and the spares. Masses are estimates from the wall and infill model, held to what the slicer lays down (see [BUILD.md](BUILD.md)). The files use millimetres in the frame of the model body that carries the part. [`robot.xml`](robot.xml) is the model built from them.

## The original's structure, carried over

Until 2026-12-25 the parts reused the SO-101's servo seats and round ends, but joined them with plates and blocks of their own. A comparison with the originals found six structures that had been lost, and the fork itself, which had thin arms round a large square hole. All are now drawn from the originals ([`cad/parts.py`](cad/parts.py)). **In one place the original's shape does not fit and the nearest one stands there: the fork's opening next to the elbow.**

| Structure of the original | Before | Now |
| --- | --- | --- |
| **Fork of the under arm:** two hollow arms, 16.2 mm deep 30 mm from the elbow, and a small triangular opening | Plates 5.2 and 5.4 mm deep there, round a square opening | Two hollow arms, 16.0 and 16.1 mm deep there. The opening stays square up to 46 mm from the elbow (below) |
| **Web that joins the two arms** | None | A web 8.5 mm thick, right behind the opening, with a rounded hole behind it over the servo's plugs |
| **Rounded shape** | Flat slabs with steps | Bends of 8 mm to 30 mm along the arms, and edges rounded at 1.7 mm to 2 mm, as the original's |
| **Cable clip on the outside of one arm** | Cut off | The original's own clip, moved out with the arm's face |
| **Arm between the wrist's two ends** | A straight block with gussets | A hollow arm that leaves the round end at its width, flares into the seat, has rounded edges and one rounded hole |
| **Four screws in the yaw servo,** two from each side | Two, from below | Four: two from above and two from below |
| **Whole base holder,** with its high ears and rear wall | Rear cut off, a new upright drawn in its place | The whole holder, and an upright with rounded bends and edges, like the originals' bodies |

**What could not be carried over as it is:**

- **The triangle.** The original's arms close to a point 41 mm from the elbow. The stock arm's elbow never folds far enough to reach it. This arm's elbow turns 95° either way, and over that range the upper arm fills the whole square between the arms, out to 45 mm from the axis, on both sides. 67 of the 91 reached targets need that space. So the arms get their depth outward and the web stands right behind the swing. Only a smaller elbow range would allow the triangle, and it would give up those targets.
- **The holder's rear wall** has an opening. The bridge that carries the two upper screws closes the way in from above, so the servo slides in from behind, before its horn is fitted. The slot in that wall for the base's electronics cover is filled, because the Duck has no such cover.
- **The holder's sides** stay trimmed at 24 mm from the middle, up to 1.3 mm on the left, so that the Duck's shell passes over them.

## What changed before that, and why

The first hollow design had only open review meshes, which cannot be printed, and its arm loaded the shoulder pitch servo with up to 1.17 N m empty and 1.63 N m with 100 g in the gripper. The stock SO-101 arm, which uses the same servo, never asks more than 0.864 N m empty and 1.267 N m with 100 g of it.

- **Printable solids.** [`cad/parts.py`](cad/parts.py) draws each part as one closed solid with walls of 1.6 mm or more over 99 % of its surface. Where a part holds a servo or sits on a horn it reuses the SO-101 feature that does the same in the stock arm.
- **Sections like the stock parts.** The printed parts first joined the SO-101 ends with 3 mm plates and open channels. They were light, and under the same moment their servo seats turned 3 to 18 times as far as those of the stock links. The joining sections then became blocks and thicker plates, and on 2026-12-25 the shapes above. All are printed with walls and infill like the stock parts. Behind the yaw servo the mount's body spreads into a collar beside the walls of the stock holder, as the body of a stock link runs into its holder at full width. See [Stiffness](#stiffness).
- **A shorter arm.** The forearm is 40 mm shorter. The wrist flex axis sits 40 mm closer to the roll axis and 12 mm further back along it. [`cad/lengths.py`](cad/lengths.py) chose the smallest shortening that kept enough targets within the load limit.
- **Full stock servo seats.** Each link holds its servo in the stock SO-101 seat: the end of the under arm and the wrist motor holder, printed as one band, with all four screws.
- **Reuse rule for identical servos.** Keep the original STEP donor geometry at the servo interface (seating faces, screw passages and locating features), and change joint placement by moving the donor relative to its original servo frame. Both arm links use the same under-arm end and wrist holder donor pair. The neck uses the whole stock base holder with its four screw places; the upright, the collar, the shelf under the servo and the opening behind it are Duck-specific. Alter bridges and support outside the mating features, not the servo fit. For geometry changes, verify the final fused part as well as the donor: check the servo insertion path, screw and driver and cable access, and clearance through the existing joint range. A shared donor is not a physical fit or stiffness claim.
- **Weighed like the stock parts.** Every printed part is weighed as printed: 0.9 mm of solid wall on each surface (1.35 mm on the mount, which has three walls) and infill inside. For the custom parts the rule is set to the mass that the slicer gives with their [print profile](BUILD.md#printing), and their centres of mass to the slicer's. With two walls and 15 % infill that rule gives the six stock SO-101 bodies the plastic masses that the SO-101 model gives them, within 4 g each. The custom parts were first weighed as solid plastic, about twice as heavy per cm³ as the stock parts they are compared with. The SO-101 model does not say that its masses were weighed, so taking them as printed masses is an inference.
- **The neck servo leaves.** The mount's plug sits where the Duck's neck servo sat and uses that servo's four screws.

The review meshes of the first design are still in [`review-meshes/`](review-meshes/) and `meshes/` for comparison. The earlier reconstruction in [`model.py`](model.py) uses those meshes. The print study also keeps copies of the pre-taper wrist STEP and STL in `review-meshes/`. The current print files are in [`parts/`](parts/).

## Stiffness

The [neck and wrist print review](NECK_WRIST_REVIEW.md) shows the printed sections, locates flex in both parts and compares the straight and tapered wrists, on the parts before 2026-12-23.

[`stiffness.py`](stiffness.py) clamps each part where it is fastened and loads it where it holds its servo. The table gives how far a moment of 1 N m turns the servo seat, about the axis where that is most. For the printed parts it also gives how far the tool point moves when the weight of everything the part carries pulls along the worst of the three axes, with 100 g in the gripper and the arm in its zero pose. The figures are in [`stiffness.csv`](stiffness.csv).

| Part | Estimated print mass | Seat rotation per N m | Tool point under the carried weight |
| --- | ---: | ---: | ---: |
| `Under_arm_SO101` with `Motor_holder_SO101_Wrist`, stock | 48.6 g | 0.195° | |
| `Upper_arm_SO101`, stock | 48.3 g | 0.242° | |
| `Wrist_Roll_Pitch_SO101`, stock | 23.1 g | 0.257° | |
| `neck_socket_mount` | 93.6 g | 0.247° | 3.55 mm |
| `elbow_to_forearm_roll` | 56.9 g | 0.265° | 0.45 mm |
| `forearm_roll_to_wrist` | 27.2 g | 0.276° | 0.37 mm |

**The seats of the printed parts turn 1.0 to 1.1 times as far as the seat of the most flexible stock link.** Since 2026-12-23 the table counts the perimeters and the solid end layers of the three printed parts apart, as they are printed. That is the more cautious of two models: for the two links, the plastic where the slicer lays it comes out between them on 1 mm cubes ([study](LINK_STIFFNESS.md)). The stock links keep a skin of one thickness, since their print settings are not known, so the comparison is hard on the printed parts. The table also takes all plastic within 2 mm of a servo, and the whole depth of a round end, as joined to it. Held and loaded only where plastic touches metal, the forearm link turns 0.332° per N m and moves 0.59 mm, the wrist link 0.311° and 0.42 mm (`stiffness.py --contact`): 13 to 25 % more turning, so read the table for comparing parts. The paragraphs below were written with the earlier model, in which the skin of a printed part is as thick on every face as its walls.

The thin sections they replace weighed 31.3 g, 38.5 g and 24.6 g. The same calculation gave them 4.52°, 2.04° and 0.80° per N m, and 38.7 mm, 3.0 mm and 0.8 mm at the tool point.

**Until 2026-12-25** the wrist bridge flared at 45° on both sides and at the back under the servo seat. The straight bridge stayed 22.5 × 28 mm with four 6.2 mm driver bores. The arm that replaced it is as stiff at 1 g less ([above](#the-originals-structure-carried-over)). Compared with the straight transition on `a0ac58c`, the same calculation gives 0.223° per N m in place of 0.331° and 0.29 mm of tool movement in place of 0.43 mm. At the same slicing settings (0.45 mm lines, two perimeters, four solid top and bottom layers and 15 % gyroid), estimated part mass rises from 30.02 g to 30.28 g. That gives about 47 % more rotational stiffness per gram, calculated as 1 / (rotation per unit moment × part mass). See [the build guide](BUILD.md) for printing and cable weight. These are estimates of elastic movement. No printed part has been tested for strength or fatigue.

The forearm stays more flexible than the stock links because of where it sits. The mount did too until its shape for falls ([STRENGTH.md](STRENGTH.md)), which also took a quarter off its rotation (0.333° before). The forearm's fork has the depth of the original's arms, but its web stands further from the elbow, behind the upper arm's swing, and its arms bend outward round that swing. The mount still turns as far as the most flexible stock link, though it is far heavier: it carries the whole arm on an upright that has to fit the neck socket and the opening of the trunk's cover, and it can hold the stock holder only from behind: the holder is a horseshoe round the servo, open at the back, and the shoulder stage turns over it, under it and in front of it.

The collar came from comparing the mount with the stock links. The body of a stock link runs into its servo holder at full width. The mount's holder hung forward from a neck 13 mm thick and met it only at the ends of its two walls, and the seat turned 0.489° per N m. The collar joins the walls to the body over the whole height between the stage's arms. It adds 0.9 g and brings the seat to 0.386° (0.385° after the 1.3 mm trim of 2026-12-11, 0.370° after the corners were rounded on 2026-12-14, and 0.259° with three walls from 2026-12-15). Two changes to the upright were tried before it and dropped: 4.6 g more depth took 0.02° off, and a closed cavity inside it saved 0.3 g and took 0.02° off.

### Forearm section review

The parts reuse the features that mate with SO-101 hardware. The material connecting them is custom. The volume estimates below come from intersecting each STEP solid at `a0ac58c` with its placed donor features in [parts.py](cad/parts.py). The wrist cheek and seat account for about 72 % of the wrist link volume, the elbow roots and roll seat for 45 % of the forearm, and the base holder for 10 % of the neck mount. These are fractions of CAD volume before slicing. The neck socket keeps its existing section; the wrist bridge's taper is described above.

![Sections of the forearm showing the added material at the seat and the bevel on the upper plate](forearm-sections.svg)

This section is the record of the plate-built link, which was replaced on 2026-12-25: do not hold a print against it ([study](LINK_STIFFNESS.md)). The comparison is against the custom link at `a0ac58c`. The deep parts of both plates used to end 17.2 mm before the roll servo seat. They now run to the seat at 8.2 and 16 mm depth. A 10 mm, 45° bevel on the upper plate saves weight along the free edge. The horn faces, four screw passages, servo fit and joint positions stay the same. The gap between the plates still clears the folded gripper at target 91 and leaves room for the connectors.

For the same applied moment, rotational stiffness per gram varies as the reciprocal of seat rotation times mass. The model gives **8.6 % more rotational stiffness per gram** from `(0.451 × 48.0) / (0.417 × 47.8)`. Tool deflection falls from 0.71 to 0.69 mm. The stock under arm with its holder is still about twice as stiff per gram in this model. The calculation cannot establish layer adhesion, strength at failure or fatigue life.

The seat load in [stiffness.py](stiffness.py) acts on all free mesh nodes inside the servo box. A geometry change also changes that set of nodes. As a cross-check, the same load and rotation fit were applied only to the 12,559 seat nodes shared by both meshes on the 1 mm grid. Worst-axis rotation went from 0.467 to 0.427° per N m, a 9.8 % gain per gram using unrounded values. Both comparisons favor the bevel and extended plates.

### Print and cable sensitivity

This is the record of the parts before 2026-12-23. The profile now chosen and its replays are in [PRINT_REPLAY.md](PRINT_REPLAY.md#the-chosen-profile).

PrusaSlicer 2.9.2 estimates 50.64 g for the previous forearm and 50.63 g for this one with 0.45 mm extrusion widths and four solid layers each side. Treat those as the same weight. Each STL was oriented as in [BUILD.md](BUILD.md) with a 0.4 mm nozzle, 0.2 mm layers including the first, two perimeters, 15 % gyroid infill and 1.24 g/cm³ PLA. The table excludes support and bed adhesion material. Solid layer counts specify both top and bottom, with minimum thickness overrides off.

| Extrusion width / solid layers | Mount | Forearm | Wrist | Targets without cables | With 9.6 g of cables | Least margin with cables |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 0.45 mm / 4 | 61.83 g | 50.63 g | 30.28 g | 85 | 83 | 4.62 mm |
| 0.42 mm / 3 | 57.86 g | 47.22 g | 27.74 g | 85 | 85 | 5.11 mm |

The wrist masses are the tapered wrist's slices from the [neck and wrist review](NECK_WRIST_REVIEW.md#filament-and-balance). The tapered wrist was not sliced at 0.45 mm with three solid layers, so that profile is left out here; with the straight wrist it kept 85 targets without cables and 83 with them.

This sensitivity check uses the 85 covered target postures, the mass change at each part's solid centroid and [half of each cable at each plug](../spikes/cables/cables.json). It checks the unloaded balance margin and static shoulder torque both empty and with 100 g. The heavier profile takes target 65 over the shoulder limit and target 90 below the 5 mm support margin. Even the lighter profile leaves only 0.11 mm of modeled balance margin above the limit. These slices are of the mount with two perimeters, before 2026-12-15; it now prints with three. With the model's 14.5 g for the third wall added to each slice (the new corners add 0.2 g more, which moves these margins by less than 0.01 mm), the lighter profile keeps the 85 targets with cables at 5.26 mm, and the heavier profile still keeps 83 (4.73 mm); the mount had not been sliced again then. These are slicer and model comparisons only. No physical print has been tested.

## Shoulder load and coverage

The load is the gravity torque on the shoulder pitch servo in a held posture. The limit is the worst that the stock SO-101 arm asks of the same servo over its whole joint range: **0.864 N m empty and 1.267 N m with 100 g** at the tool point. [`loads.py`](loads.py) searches that worst case and computes both.

| 96 planted-feet targets | Forward | Broad | Total |
| --- | ---: | ---: | ---: |
| Reached with every check passed | 64/64 | 27/32 | 91/96 |
| Of those, within the load limit | 58/64 | 27/32 | 85/96 |

**85 of the 96 targets are reached within the load limit.** The worst of the 85 asks 0.859 N m empty and 1.157 N m with 100 g. For each target [`targets.csv`](targets.csv) holds a passing posture (its `pass` and margin columns are those of the day the posture was found, and [`postures.py`](postures.py) judges it with today's weights), the one with the lowest loaded shoulder torque that the search found. For targets 2, 6, 34, 54, 66, 70, 82 and 90 it holds instead the posture that tolerates the most extra plastic in the printed parts. On 2026-12-27 nine targets got new postures. In the old ones of 35, 51, 52, 68 and 83 the gripper, folded back, touched the thicker forearm link; 60 had lost its support margin; and 34, 54 and 75 had little of it left.

**The count holds until the two links together weigh about 3 g more** than the model gives them, however the extra is split between them, or the mount about 39 g more. The links hang from the shoulder servo: 3 g more in the wrist link alone takes target 65 out of the load limit, and 3 g more in the forearm link alone takes target 65 out of the load limit. The mount sits below the servo and only shifts the balance; target 75 loses its margin first. Spread over the three parts as a heavier print spreads it, the count holds until they weigh about 6 g more than the 178 g the model gives them: target 65 then leaves the load limit, and at about 7 g target 83 does too. All of these are estimates from two weighings.

**With all cables and electronics aboard, 82 of the 85 pass,** also with each part 1 g off. Targets 65 and 83 then ask about 1 % more of the shoulder servo than the stock SO-101 ever does, and target 66 stands just at that limit. Until 2026-12-27, with a forearm link 9 g lighter, every one of the 85 passed, but that link would have cracked within minutes of walking ([LINK_STRENGTH.md](LINK_STRENGTH.md)). Of the three only 66 is among the [stored motions](../spikes/stored_motions/REPORT.md): there it is at the limit at the study's stance and about 1 % over it at the walking stance. The limit is a yardstick, the stock arm's worst case, and less than half of the 1.91 N m at which the servo stalls at 7.4 V, so the program goes on offering it. By the three other weighing rules that fit the stock masses, 83 to 85 pass without cables.

Six targets are reached but stay over the limit:

| Target | Empty | With 100 g |
| ---: | ---: | ---: |
| 5 | 0.955 N m | 1.335 N m |
| 18 | 0.926 N m | 1.260 N m |
| 21 | 0.895 N m | 1.245 N m |
| 50 | 0.932 N m | 1.300 N m |
| 53 | 0.932 N m | 1.280 N m |
| 60 | 0.949 N m | 1.310 N m |

Five targets have no passing posture. Their rows in `targets.csv` hold a posture of an earlier design that no longer passes.

- **Target 74.** The shorter arm does not reach it inside the joint ranges.
- **Targets 64 and 89.** Every posture that reaches them lacks the 5 mm support margin or goes below the floor.
- **Target 93.** No posture with the support margin keeps the gap between the legs and the trunk.
- **Target 78.** Hundreds of postures have the margin and the gap. In each one two parts of the robot intersect.

The first hollow design reached 93 targets without a load limit. This one gives up two targets to reach and six to the limit.

## Other postures

- **Pickup.** One crouch holds for the whole clip while the tool goes down a vertical line over a 20 mm cube, closes and lifts 30 mm. The support margin stays at 32.92 mm or more.
- **Overhead.** The tool point reaches **800 mm** above the floor on the centre line, 200 mm ahead of the trunk. That is the highest whole millimetre at which a posture passes at the reference stance.
- **Parked.** The fixed fingertip rests 0.08 mm into the roof pad and the moving jaw stays 3.28 mm above it. The parked robot is 520 mm tall.
- **Fold.** 229 frames lead from overhead to parked through one waypoint, at most half a degree per joint and frame. The support margin stays above 5.6 mm. The pad is touched only in the last frame.

The overhead, parked and waypoint postures are in [`overhead.csv`](overhead.csv), [`park.csv`](park.csv) and [`fold_waypoint.csv`](fold_waypoint.csv), the pickup in [`pickup.csv`](pickup.csv).

**The floor template.** The stored postures assume the soles exactly where the study put them, so the operator sets the robot down on a full-size template: [`template/floor_template.svg`](template/floor_template.svg), for A3 paper.
- It shows both soles' outlines with their anchors, and the cube's square for the pickup.
- It is ordered as a print at 100 % with the [purchase list](../WIRING.md#purchase-list). Check at stage 4, before its first use, that both 100 mm bars measure 100.0 mm.
- To draw it by hand instead, use the coordinates in [`template/floor_template.txt`](template/floor_template.txt).
- [`template/floor_template.py`](template/floor_template.py) writes both from the study's own leg kinematics and sole mesh, and [`tests/`](tests/) checks that they are current: feet 184 mm apart, turned out 10° each.

## The model

[`cad/build_parts.py`](cad/build_parts.py) writes the print files and `robot.xml`.

- **Joints.** The frames of the first design with the chosen lengths applied ([`cad/params.py`](cad/params.py)).
- **Joint ranges.** Shoulder yaw ±108°, shoulder pitch −81° to 100°, elbow ±95°, forearm roll ±155°, wrist flex ±95°, wrist roll −143° to 162°. The three joints next to a printed part stay inside the sweep that its part test covers. Inside these ranges some stock meshes still cross near the ends; such postures are refused one by one. See the mesh pairs under Checks.
- **Meshes.** The three parts from `parts/`. The stock SO-101 links and the servos from the SO-101 solids, placed by a fit to the first design's display meshes within 0.11 mm. They are written to `parts/stock/` by `build_parts.py --stock` and are not committed.
- **Masses.** Each printed part as printed (`params.part_grams`, PLA at 1.24 g/cm³), with its centre where the slicer's plastic has it (`params.part_centre_mm`); 55 g per servo; and the SO-101 link inertials. The two brackets count into the trunk. The robot comes to 2.215 kg. Screws, horns, wiring and any payload are not counted.
- **Trunk.** The meshes of the six-part model with the original roof and without the neck servo. Its mass and centre of mass are the Duck's with that servo's 55 g taken out.

## Checks

The "Hollow parts inspection" job runs these on each pull request.

```sh
python -m pip install -r crosswise/requirements.txt
python scripts/restore_assets.py
python collision/build_bvh.py
python hollow/cad/build_parts.py --stock
python hollow/cad/build_parts.py --check
OPENBLAS_NUM_THREADS=1 python -m pytest hollow/tests -q
python hollow/inspect_viewer.py --screen --legs --replay
OPENBLAS_NUM_THREADS=1 python hollow/postures.py
python hollow/stiffness.py --check
```

These need PrusaSlicer or more time and are run by hand after a change to a part or its settings: `print_project.py --slice`, `print_replay.py --settings print --verify`, `strength.py`, `fine_strength.py`, `walk_strength.py`, `saddle_loads.py`, `link_strength.py`, `trunk_brackets.py` and `path_stiffness.py`.

[`tests/`](tests/) checks the parts in CAD.

- **Each part.** One valid closed solid, walls of at least 1.6 mm over 99 % of the surface, and a fit on a 180 mm bed.
- **Servos.** The two links' servos sit in their seats without touching the band. The yaw servo sits in the mount no deeper than in the stock holder, 0.45 mm in the servo mesh. Each servo can be slid in along a straight line, the yaw servo from behind and without its horn. The printed part leaves both of its plugs open. All four screw passages of each seat are open, with a wall under each screw head, and the seat stops the servo in every direction but out along its long axis.
- **The original's structure.** Both arms of the forearm's fork are as deep as the stock under arm's 30 mm from the elbow, to 0.5 mm. The web joins them, with the hole behind it, and the cable clip stands on its arm. The wrist link is a shaped arm with one hole. The mount keeps the stock holder's rear wall and ears but for the servo's way in.
- **Horns.** Each round end touches the face of its horn. A 2.9 mm bore is open at each of its four horn screws. In the wrist link a 6 mm bore above each leads the screw's head and the driver down to the stock recess, and a head of 5.3 mm passes all the way to its shoulder.
- **Neck.** The four recorded neck screws are holes in the trunk mesh, and the plug has a pilot hole at each. The mount touches no trunk mesh, and its saddle and hook stay within 0.25 mm of the block behind the socket. The two screws from below and the two from above meet holes in the servo mesh, and a straight driver reaches each.
- **Moving clearance.** Each part keeps 1.5 mm to the parts that move against it: the mount over ±108° of yaw, the forearm link over ±95° of the elbow, the wrist link over ±155° of roll. Only the 13 mm around each horn is left out.
- **Build.** The [print mesh check](PRINT_MESHES.md) compares the drawing, STEP and STL surfaces in both directions with a sampled 0.05 mm limit. The model's masses are the parts as printed, the print rule reproduces the stock SO-101 masses, and the zero pose has no intersection.

[`postures.py`](postures.py) replays the CSV postures on the model with the checks of the [six-part replay](../coverage/README.md). It fails unless exactly targets 64, 74, 78, 89 and 93 fail and exactly targets 5, 18, 21, 50, 53 and 60 are over the load limit.

- **Targets.** Joint ranges with a 2° reserve, tool within 1.5 mm and 1°, soles within 0.2 mm and 0.15°, support margin of at least 5 mm, nothing below the floor, a gap of 0.3 mm from each hip link and 1 mm from each thigh, shin and foot to the trunk, no mesh intersection, and all of that again at ten jaw openings up to 20°. The 91 passing endpoints are within 0.558 mm and 0.309° of their targets. The smallest support margin is 5.31 mm at target 60, and 5.94 mm at target 90 among the 85. The smallest gaps are 0.30 mm at a hip link and 1.01 mm at a thigh. The arm asks for no gap to itself: at target 83, which the program does not play, the gripper passes the forearm link's outer face by 0.02 mm, and elsewhere by 0.6 mm or more.
- **Clips.** The pickup, overhead, fold and parked postures with the same checks at fixed legs.
- **Viewer.** The transforms stored in the viewer equal the model's in every frame of every clip.
- **Mesh pairs.** Every pair of meshes on the two sides of a joint is tested, and touching counts as a hit, with these exceptions. A servo and the link on its horn touch at the horn: those five pairs are tested without the 13 mm round the joint axis. The stock gripper on its stock wrist link touches all round its joint and gets a test that ignores touching faces. Two pairs inside the stock gripper are not tested: its servo against its body, and its body against the moving jaw.

`python hollow/postures.py --search` searches every target whose row fails or is over the limit. `--search-tolerant 83 90` takes, for the named targets, the posture that tolerates the most extra plastic. `--search-pickup` searches the pickup crouch, `--make-clips` the overhead and parked postures and the fold. [`viewer_build.py`](viewer_build.py) puts the parts and all clips into the viewer; it needs shapely.

[`stiffness.py`](stiffness.py) `--check` computes the stiffness table again and fails if a figure differs from `stiffness.csv` by more than 2 %. It needs pyamg. [`tests/`](tests/) checks that the table is of the committed parts and that its solver bends a plain bar as beam theory says.

[`inspect_viewer.py`](inspect_viewer.py) works from the viewer alone. Without options it needs only NumPy. Its meshes are rounded to 0.1 mm, so it names a touch within that and lets it go; `postures.py` tests the exact ones.

- **Files.** Frame counts, triangle indices, and each part mesh holding the same triangles as its print file on the viewer's 0.1 mm grid. It fails if either jaw overlaps the cube in the pickup clip.
- **Mesh screen.** `--screen` intersects the display meshes of every pair of separately moving bodies in 404 stored frames. The five targets without a passing posture are left out. It fails if a printed part meets a body other than the servo it sits on, or if any other pair intersects in some frames only.
- **Legs.** `--legs` fails if a leg link intersects the trunk in any endpoint, pickup frame or folding frame.
- **Targets and margin.** `--replay` compares the stored tool poses and soles with the targets and anchors and computes the support margin with the masses of `robot.xml`.

## Limits

- **Not printed.** No part has been printed, fitted on a servo or loaded. Hole sizes, the spring of the round ends over the elbow servo and the screw lengths in BUILD.md come from the CAD alone.
- **Weight of the printed parts.** The masses, and with them the load and the count, assume the three parts come out at 178 g together. That is what PrusaSlicer 2.7.2 gives for the project file with PLA of 1.24 g/cm³. The stock parts they are compared with are weighed by a rule fitted to the masses in the SO-101 model, which other rules fit as well. Printed heavier, the parts load the shoulder more and shift the balance: the count holds until the two links together weigh about 3 g more, or the mount about 39 g more, and no further. Walls of 1.05 mm on every part cost three targets. The heavier setting that the guides warn about is one for every part, by the bare rule of walls and infill and without the solid zones. With three walls (1.35 mm) and 20 % infill the robot is 31 g heavier, the stored postures keep 74 targets within the limit instead of 85, and targets 25, 82, 84, 86 and 90 lose their 5 mm support margin. [`tests/`](tests/) replays all of this. The parts are not weighed: a link heavier than the margin shows at stage 2 as a reach that stops on its position error ([OWNER_TASKS.md](../OWNER_TASKS.md#taken-off-on-2026-12-10)).
- **Strength is computed.** [STRENGTH.md](STRENGTH.md) checks the mount's stress in simulation: it holds in use with margin and against a full-torque push, and in an ordinary fall. In simulation the mount keeps a factor of at least 1.14 in all 213 ordinary falls from standing, onto a floor that gives 5 to 23 mm. In 30 of 215 harder falls, onto one that gives 2 to 13 mm, it goes under 1, and nothing is claimed for wood or tile. In the falls of the study the four neck screws stay within their computed allowance because [the saddle](SOCKET_LOADS.md) takes the load, and the yaw servo's four screws may not. No part has been printed or tested.
- **Stiffness is computed.** The figures under Stiffness come from a coarse finite-element model of the plastic alone. It leaves out the servos, horns, screws and the play of the gears. It makes thin walls up to 30 % too stiff, so the thin-walled stock links look stiffer in it than they are. Nothing has been bent or measured.
- **Servo seats.** Each seat of the two links is the stock under-arm end and the stock wrist motor holder fused into one closed band. The stock holder overlaps the servo by up to 0.40 mm in the model and can flex as a separate clip; the band cannot. So it is opened there to 0.15 mm clear, and in the model the servo slides all the way in without touching. The printer's own tolerance is not in the model. If the servo does not slide in, ease the band with a file.
- **Static loads only.** The limit compares gravity torque in held postures. Motion, friction, grip force and heat are left out, and so are the other five arm servos. The largest gravity torque elsewhere is 0.708 N m at the elbow with 100 g (0.670 N m before target 75 got its steadier posture); its servo is limited to 1.42 N m.
- **Stock meshes that cross.** Three pairs of stock meshes cross inside the joint ranges: the shoulder yaw servo and the shoulder stage beyond −105° and +104.5° of yaw, the shoulder pitch servo and the upper arm beyond 98.75° of pitch, and the gripper and the wrist link between −117.5° and −115° of wrist roll. The crossings are under 1 mm deep at the first two. No stored posture lies in any of them. The stock arm has the same parts in the same places, so they may be artefacts of the meshes. That is not known.
- **Yaw servo plugs.** The shoulder stage turns under the yaw servo, across the space its two plugs need, as in the stock arm's base. The [mount spike](../spikes/mount_access/REPORT.md) worked out how the cable leaves (simulation, 2026-12-08): the plugs do not turn, a cable leaving them downward stays at least 2.28 mm from the turning stage at every yaw angle, and it goes into the trunk in front of the mount's upright and down through the roof opening, 111 mm, with no cut. The plug spaces overlap the stock shoulder stage by up to 1.8 mm, as on the stock SO-101, so only a look at a real arm settles whether a plug fits there.
- **Pickup approach.** From frame 16 of the pickup clip the fixed jaw lowers along one cube face with less than 0.05 mm of clearance. A physical approach needs clearance on that side.
- **Joint angles.** 51 of the 96 endpoints hold at least one arm joint at the largest or smallest angle stored for it, 42 of them the elbow at ±93°.
- **Cables.** Each seat leaves both plugs of its servo open. The [cable spike](../spikes/cables/REPORT.md) gives each of the six hops a length, a route and its ties, and checks that their weight at 26 AWG leaves every stored posture passing (simulation, 2026-12-08). It does not check that a cable clears every part over the whole range of its joints: stage 2 of bring-up sweeps each joint with the cables fitted.
- **Motion between the endpoints.** Checked in simulation. Every stored motion has a path from the hub checked at most 0.5° apart at every joint: 58 targets at the study's stance and 57 at the walking stance, 28,934 postures in all ([stored motions](../spikes/stored_motions/REPORT.md)). Of the 96 targets, 78 have a posture and a path at each stance; the rest of those, 20 and 21, tip the robot over on legs that give way. The fold from overhead to park is replayed at the same step by `hollow/postures.py` and `hollow/tests/test_clips.py`, and free control is checked step by step by the [guard](../spikes/ik_guard/REPORT.md) on the Pi. A motion other than these is checked nowhere.
- **The walking policy with the arm on the robot.** Tried in simulation only ([ready-to-build](../spikes/ready-to-build/README.md), 2026-12-07): with the arm parked the official policy does not walk ahead and falls backward when the IMU reads zero, with the arm overhead it falls, and with the arm's weight over the old head position it walks 1.74 m in 20 s, against 1.91 m for the stock Duck. Since 2026-12-23 the first walk has a policy of the owner's that did not fall at the carry posture ([walking report](../spikes/walking/REPORT.md)). The same trials ran again on the parts of 2026-12-25, which are 2.8 g heavier in all. None fell once sideways walking was held to 0.15 m/s and turning to 0.8 rad/s, nor in the same trials on the parts of 2026-12-27.
- **Not checked anywhere:** hardware of any kind.
