# Building the hollow arm

**The printed parts are not yet printed:** the three of the arm, the trunk's two brackets and the shoulder part. Every fit in this guide comes from the CAD and the checks in [`tests/`](tests/). Nothing here has been confirmed on a printer or on the robot. Try a servo in both links' seats before assembling anything.

**Do not wire or power an arm from this guide alone.** [BRINGUP.md](../BRINGUP.md) gives the order and the stop rules: the arm is first powered on the robot on its stand, from its own 7.5 V supply with the Duck switched off (stage 2). Three things this guide once left open now have answers in [BUILD_PLAN.md](../BUILD_PLAN.md):
- **The servo IDs are 40 to 46** (below). They are clear of the legs' 10 to 24 and of the head's 30 to 33, which the Duck's program still names.
- **The Raspberry Pi** leaves the head for the pocket behind the hips. That place is provisional ([WIRING.md](../WIRING.md)) until the Pi is tried there at the conversion's step 3.
- **The arm's cable** enters the trunk in front of the mount's upright, down through the roof opening, with no cut in the mount ([mount spike](../spikes/mount_access/REPORT.md)). It is the arm's own lead ([WIRING.md](../WIRING.md#the-arms-lead)), already in place since the conversion.

## Parts and fasteners

### Printed parts

| File in [`parts/`](parts/) | Mass, printed as below | Size |
| --- | ---: | --- |
| `neck_socket_mount` | 93.6 g | 82 × 48 × 128 mm |
| `elbow_to_forearm_roll` | 56.9 g | 120 × 82 × 87 mm |
| `forearm_roll_to_wrist` | 27.2 g | 36 × 56 × 72 mm |
| `trunk_bracket_left`, `trunk_bracket_right` | 7.0 g each | 35 × 30 × 14 mm |
| `Rotation_Pitch_SO101`, the SO-101's own shoulder part, solid in its neck | 38.5 g | 60 × 46 × 84 mm |

Two project files hold them, each laid out on a 180 mm bed with their settings ([Printing](#printing)): [`parts/print_project.3mf`](parts/print_project.3mf) the first plate, and [`parts/print_second.3mf`](parts/print_second.3mf) the shoulder part with the spares. Each part also has a STEP and an STL file in millimetres. The [fabrication review](FABRICATION.md) records the export checks and their limits.

**The two brackets go onto the Duck's own trunk,** one a side of the mount, under the roof. Its neck socket held a head. An arm that rocks with every step would crack it within minutes of walking, by the same calculation that gives the mount its hours. The brackets lead the arm's load past the socket into the hip yaw servos below ([TRUNK_BRACKETS.md](TRUNK_BRACKETS.md)). No walk without them.

The parking pad on the roof is the one of the earlier designs, [`crosswise/park_pad.stl`](../crosswise/park_pad.stl). It is needed only to park the gripper.

### Stock SO-101 parts

Print these from [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100), follower arm, or take them from a follower kit. **All but the first.** The follower's own `Rotation_Pitch_SO101` is hollow in its neck, and walking would crack it within minutes ([LINK_STRENGTH.md](LINK_STRENGTH.md)). It is printed anew, the same shape, from the second plate, and the follower's one is kept with the unused parts.

| SO-101 file | Where it goes |
| --- | --- |
| `Rotation_Pitch_SO101`, **printed anew** | On the shoulder yaw servo. Carries the shoulder pitch servo. |
| `Motor_holder_SO101_Base` | Closes `Rotation_Pitch_SO101` around the shoulder pitch servo. |
| `Upper_arm_SO101` | Shoulder pitch to elbow. Carries the elbow servo. |
| `Wrist_Roll_Pitch_SO101` | On the wrist flex servo. Carries the wrist roll servo. |
| `Wrist_Roll_Follower_SO101` | The gripper body with the fixed jaw. Carries the gripper servo. |
| `Moving_Jaw_SO101` | The moving jaw. |

Not printed separately: `Base_SO101`, `Base_motor_holder_SO101`, `Under_arm_SO101`, `Motor_holder_SO101_Wrist` and the mounting plate. The three printed parts take their place: the mount includes `Base_motor_holder_SO101`, and each link includes the seat of `Under_arm_SO101` with `Motor_holder_SO101_Wrist`.

### Servos

Seven Feetech STS3215, each with its horn. A follower kit holds six, so one more is needed. The Duck's neck servo leaves the robot: the mount fills its socket.

| Joint | The servo sits in | Its horn drives |
| --- | --- | --- |
| Shoulder yaw | `neck_socket_mount` | `Rotation_Pitch_SO101` |
| Shoulder pitch | `Rotation_Pitch_SO101` | `Upper_arm_SO101` |
| Elbow | `Upper_arm_SO101` | `elbow_to_forearm_roll` |
| Forearm roll | `elbow_to_forearm_roll` | `forearm_roll_to_wrist` |
| Wrist flex | `forearm_roll_to_wrist` | `Wrist_Roll_Pitch_SO101` |
| Wrist roll | `Wrist_Roll_Pitch_SO101` | `Wrist_Roll_Follower_SO101` |
| Gripper | `Wrist_Roll_Follower_SO101` | `Moving_Jaw_SO101` |

### Screws for the printed parts

Sizes follow the holes. Lengths are worked out from the wall each screw passes through and have not been tried. All M2 screws are thread-forming, since each goes into plastic.

| Screws | Where | Traced to |
| --- | --- | --- |
| 4 × M2 × 10, thread-forming | Through the two side walls of the Duck's neck socket into the tabs of the mount's plug. Two per wall. | The four 2.4 mm holes of `trunk_top`, which held the neck servo. The wall is 6.5 mm, of which 3.5 mm lie under the screw's head, in a 3 mm deep recess. The tip of an M2 × 10 therefore reaches 9.6 mm from the middle, and the 1.8 mm pilot holes go to 8.6 mm. The plug has both rows of holes on both sides; use the two that line up with each wall. |
| 4 × M2 × 12 | Down through the trunk's two brackets, the holes next to the mount, through the trunk's top plate into the hip yaw servos: two a side. | The four holes of `trunk_top` over each hip yaw servo. 4.2 mm of bracket under the head and 4.8 mm more down to the servo, so 3.0 mm of the screw go into it, as with the servo's own screws. Those are too short here and are kept with the head. |
| 4 × M2 × 10 | The same, the outer holes: two a side. | 2.4 mm of bracket under the head; 2.8 mm of the screw go into the servo. |
| 4 × M2 × 12 | From the side through the brackets into the mount's saddle: two a side. | The mount's four 1.8 mm pilot holes at x −46.5 and −37.5, z 94.5 mm. 7.0 mm of bracket under the head and 4.9 mm in the mount. The holes in the bracket are 2.3 mm wide, so that it can slide up to the mount. |
| 2 × M2 × 8 | From below through the shelf of the mount into the back of the shoulder yaw servo. | The servo's two holes near its tail, 20.3 mm behind its centre and 10.3 mm either side, which the stock arm uses too. 4.9 mm of plastic under each head on its outer half and 3 mm to 0.9 mm on its inner half, where the disc on the servo's back passes, and 3.0 mm of the screw go into the servo. Under each hole a 4.5 mm bore runs down through the upright and the saddle for the driver. The driver's shaft has to be at least 60 mm long and no thicker than 4 mm. |
| 2 × M2 × 6 | From above through the rear of the mount's holder into the shoulder yaw servo's horn face. | The servo's two holes behind its horn, 16.6 mm behind its centre and 10.3 mm either side, as in the stock base holder. 2.9 mm of plastic under each head, and 3.0 mm of the screw go into the servo. A 4.5 mm bore over each takes the head and the driver. |
| 4 × M2 × 6 | Through the seat of `elbow_to_forearm_roll` into the forearm roll servo, two on each wide face. | The stock passages: two of the SO-101 under arm, 2 mm of wall then a 4 mm recess for the head, and two of the wrist motor holder. |
| 4 × M2 × 6 | Through the seat of `forearm_roll_to_wrist` into the wrist flex servo, two on each wide face. | The same stock passages. |
| 8 × M3 × 6 | `elbow_to_forearm_roll` onto the elbow servo: four into the horn, four into the idler on the opposite face. | The 3.0 mm holes with 5.4 mm recesses in the two round ends of the SO-101 under arm, centred on the joint axis. |
| 4 × M3 × 6 | `forearm_roll_to_wrist` onto the horn of the forearm roll servo. | The same holes of the same round end. Above each, a 6.2 mm bore runs through the seat and the arm down to the recess; the screw's head and the driver pass through it. |

The heads of the M3 screws sit in the stock recesses, 5.4 mm wide, as in the stock arm. Use the M3 × 6 of the SO-101 kit or screws with heads no wider; a head of 5.5 mm does not go in.

Every horn also takes its centre screw, as supplied with the servo. Every other joint is a stock SO-101 joint. Fasten those as the SO-101 assembly guide says.

Each of the two seats is the stock SO-101 seat: the end of the under arm and the wrist motor holder, printed as one band, with all four of the servo's screws.

## Printing

Material: **plain PLA,** in a dark colour if there is a choice: a crack or a white line shows on it. No silk, matte, foaming or fibre-filled kind, and a spool that is fresh or was dried, for a popping nozzle or strings between the parts mean damp plastic. How well the layers hold on to each other decides how long the parts last, and no weight shows it: the nozzle at the upper end of the maker's range, no draught, and slow outer walls, which the files bring along: 45 mm/s, and 25 round the screw holes. There are two plates, each a project file for a 180 mm bed:

| Plate | Holds | PLA with supports | With the files' outer walls and the slicer's own slow speeds |
| --- | --- | ---: | ---: |
| [`parts/print_project.3mf`](parts/print_project.3mf) | The mount, the forearm link, the wrist link, the trunk's two brackets and the parking pad | 271 g | 21 and a half hours |
| [`parts/print_second.3mf`](parts/print_second.3mf) | The shoulder part `Rotation_Pitch_SO101`, and the spares: a second mount with its two brackets and a second forearm link | 286 g | 22 and a half hours |

**After a `git pull`,** for an older `print_project.3mf` had the same name and other parts: with `print_second.3mf` beside it, it is the right one. **Open each in PrusaSlicer 2.7 or later, choose your printer with a 0.4 mm nozzle and a PLA profile, and slice.** Nothing else has to be set but the nozzle's temperature (above), with a first layer of 0.2 mm as in Prusa's own profiles. **Before you print, the slicer has to show about 271 g and 286 g. About 245 g or 250 g means that the solid zones are gone, and walking would crack those parts within minutes: do not print.** Close the project without saving and open it with File, Open Project, not by adding it to another plate or as plain shapes; in the list of objects each part but the pad has pieces named *solid zone* under it. If the figure stays low, it is another slicer or an older one (below). Only on a 180 mm bed the skirt has to be off (0 loops), because the supports reach the bed's edges. **The arm is built with the first plate and the shoulder part of the second,** so both are printed before the assembly's step 4. The spares are there because walking and falls use these parts up ([maintenance](../MAINTENANCE.md#inspection)). A fast printer's profile needs less time, and the outer walls stay slow in it.

**Wash the bed with dish soap and watch the first layer to its end:** the shoulder part and the wrist link stand on little, and a part that lifts can take the others with it. **If one part fails,** cancel that one alone, if the printer can, and keep the sound ones. Then open the same file, delete the others and print it again as it lies, without turning it. The plate's figure no longer holds then: see in the list of objects that what is left still has its pieces named *solid zone* where the whole plate had them. Each part's weight without supports is in the table below. On a printer that has not yet done long prints this is also a way to begin: one part at a time.

Each part carries its own walls, end layers, infill, line width, layer height, supports and brim, and three of them their solid zones. They also carry the settings that a printer's profile would change without a word, such as how the infill is anchored; without them the parts come out several grams lighter. The files name no printer or filament. [`print_project.py`](print_project.py) writes them from [`cad/params.py`](cad/params.py). Its `--slice` option slices them, once over PrusaSlicer's defaults and once over a common printer profile, and compares each part with the mass and the centre that the model uses. They agree within 0.5 g: the same part comes out up to 0.6 g apart from place to place on the bed, because the infill lies fixed there.

These are the settings in them. All use a 0.4 mm nozzle, 0.2 mm layers, 0.45 mm lines and gyroid infill, the solid brackets rectilinear:

| Part | Walls | Solid layers at each end | Infill | Up on the bed | Sliced mass |
| --- | ---: | ---: | ---: | --- | ---: |
| `neck_socket_mount` | 3 | 4 | 12 % | +y | 93.6 g |
| `elbow_to_forearm_roll` | 2 | 3 | 6.5 % | +y | 56.9 g |
| `forearm_roll_to_wrist` | 2 | 3 | 13 % | +x | 27.2 g |
| `trunk_bracket_left` | 3 | 4 | 100 % | +x | 7.0 g |
| `trunk_bracket_right` | 3 | 4 | 100 % | +x | 7.0 g |
| `Rotation_Pitch_SO101` | 2 | 3 | 15 % | +y | 38.5 g |

The parking pad prints with two walls and 15 % infill, its flat side down. The mount also has fourteen pairs of solid zones, because a fall pulls its layers apart there and a walk's shaking tires them ([STRENGTH.md](STRENGTH.md)). In millimetres in the part's own frame, each once at +y and once at −y:

| | x | y | z |
| --- | --- | --- | --- |
| Zone 1: beside the servo's tail and the shelf | −44 to −24 | 7 to 25 | 139 to 153 |
| Zone 2: under the lower corners of the opening behind the servo, in front | −46 to −24 | 11 to 21 | 136 to 146 |
| Zone 3: the same corners at their rear end | −68 to −59 | 11 to 20 | 137 to 146 |
| Zone 4: where the bracket under the shelf leaves the upright | −31 to −20 | 11 to 20 | 123 to 134 |
| Zone 5: the plug's rear corners, and where the body leaves the socket behind them | −13 to −4 | 11 to 21 | 58 to 92 |
| Zone 6: the hook behind the trunk's block and its root | −68 to −54 | 0 to 18 | 78 to 92 |
| Zone 7: the saddle's underside | −39 to −12 | 6 to 20 | 77 to 91 |
| Zone 8: the front ends of the holder's walls | 3 to 15 | 5 to 25 | 148 to 173 |
| Zone 9: the holder's upper edge at the collar | −38 to −20 | 11 to 25 | 168 to 173 |
| Zone 10: the plug's front corners, from below the front neck screws to above the socket's edge | 4 to 15.5 | 13 to 21 | 55 to 86 |
| Zone 11: the rear corners between the holder's walls and its roof | −66 to −58 | 10 to 16 | 172 to 178 |
| Zone 12: the edges between the walls and the roof, forward of there | −58 to −20 | 11 to 14.5 | 173 to 176 |
| Zone 13: the upper corners of the window in the rear wall | −66 to −60 | 2 to 8 | 177 to 182 |
| Zone 14: round the screws of the trunk's two brackets | −50 to −34 | 8 to 17.5 | 90 to 99 |

**The shoulder part and the forearm link are solid inside in places too,** for the same two reasons ([LINK_STRENGTH.md](LINK_STRENGTH.md)). Without these zones walking tires both within minutes. `Rotation_Pitch_SO101` has two boxes, in millimetres in its own frame: x 0 to 28, y −13 to 13, z −2 to 10.5, and x 17 to 26, y −13 to 13, z 10 to 18.5. The forearm link has 390 small boxes, 7 g in all, at the places where its plastic works hardest ([`cad/forearm_zones.csv`](cad/forearm_zones.csv)). Nobody draws those by hand: they are one volume in the project files.

**Another slicer or a printing service** needs the project files, for the zones are in them. Without the zones or with fewer walls a simulated fall cracks the mount, and a walk the other two.

For a printer that PrusaSlicer has no profile for, such as Bambu Lab's: Bambu Studio is [said to open such a file without its settings](https://preslice.co/docs/converting/prusa-to-bambu/), and OrcaSlicer, which comes from it, probably does the same. Neither was tried with these files. The parts lie where they should, and by their published code both take the solid zones as modifiers, so nobody has to draw them. **Look at that first:** in the list of objects the mount has to have parts named *solid zone* and *no support* below it, and no boxes stand out of it on the bed. If it is one lump, stop: it would be printed with its screw passages filled. On a printer that keeps its front left corner free, as Bambu's do, move all parts together away from it. What is left to set:

1. Each part: its row of the table above, line width 0.45 mm for every kind of line, layers of 0.2 mm, the infill's anchors as long as the slicer allows, and no arc or other special mode for bridges.
2. All the modifiers named *solid zone*, picked together: 100 % infill, rectilinear.
3. Every part but the pad: supports on, 0.2 mm away from the part, their first layer hardly wider than the rest, none inside the volumes named *no support*. The mount: a brim of 5 mm.
4. The slicer's own weight for each part against the table: within 2 g without supports, or something was missed. A forearm link of about 50 g, or a shoulder part of about 32 g, has lost its solid zones.

The settings differ from the SO-101 guide's, which gives 15 % infill and no wall count. The model weighs each printed part with a simple rule of walls and infill, fitted to what PrusaSlicer 2.7.2 lays down ([`cad/params.py`](cad/params.py)). Turning a part on the bed changes its sliced mass by up to 0.6 g.

The model gives the three parts 178 g together, the two brackets 14 g and the shoulder part 38.5 g, 7.0 g of it for its solid zones. They are not weighed ([OWNER_TASKS.md](../OWNER_TASKS.md#taken-off-on-2026-12-10)): the model treats the three masses separately. The count of 85 targets holds until the two links together weigh about 3 g more than the table, or the mount about 39 g more. The links count most because they hang from the shoulder servo: extra plastic in them loads it and shifts the balance, and 3 g more in the wrist link alone already takes target 65 out of the load limit. The mount sits below the servo and only shifts the balance. **With all cables and electronics aboard targets 65 and 83 are over the limit already, by about 1 %, target 66 stands just at it, and the other 82 pass,** also with each part 1 g off ([the replays](PRINT_REPLAY.md#the-chosen-profile)). That is the price of a forearm link that does not tire within minutes; of the three only 66 is among the stored motions, where it goes up to 1 % over. Heavier settings on all three parts load the shoulder servo more and shift the balance: with three walls (1.35 mm) and 20 % infill the robot is 31 g heavier, the stored postures keep 74 targets within the limit instead of 85, and targets 25, 82, 84, 86 and 90 lose their 5 mm support margin. That is by the bare rule of walls and infill, without the solid zones. A slicer lays down somewhat more.

The upright of the mount, the two arms of the forearm link's fork and the arm of the wrist link are thick sections: they print as walls round infill, like the stock parts. Do not thin them in the slicer, and do not print them solid beyond their zones. The stock ends keep their own walls of 1.6 mm or more. The thinnest places are at the shoulder yaw servo's two lower screws, 0.9 mm under a quarter of each head, at the two rear neck screws, 1.05 mm from the pilot hole to the end of the plug, and the edges where the two driver bores leave the mount.

The orientations below put the layers along the direction in which each part bends. The overhang areas come from `python hollow/cad/build_parts.py --orientations`, which lists all six ways to lay each part down. "Up" names the axis of the part's file that points away from the bed.

| Part | Orientation | Supports |
| --- | --- | --- |
| `neck_socket_mount` | +y up, on its side, 48 mm tall | 72.4 cm² of overhang. The collar behind the servo is the widest place and lies on the bed. The upright, the saddle and the plug are narrower, so their lower side hangs 2 mm to 8 mm above the bed; the rest is inside the holder. The project gives it a brim: 14.7 cm² touch the bed. |
| `elbow_to_forearm_roll` | +y up, the back of the servo seat on the bed, 82 mm tall | 24.6 cm² of overhang: under the two arms and the web, inside the seat and under the round ends. |
| `Rotation_Pitch_SO101` | +y up, 46 mm tall | 21.7 cm² of overhang, 2.6 cm² on the bed: on its side, so that no walk pulls its layers apart across the neck. |
| `trunk_bracket_left`, `trunk_bracket_right` | +x up, standing on their rear ends, 35 mm tall | Next to none. Only so the arm's pull runs along the layers: laid flat, a bracket lasts a tenth to a third as long. |
| `forearm_roll_to_wrist` | +x up, the rim of the servo seat on the bed, 36 mm tall | 18.0 cm² of overhang, under the arm, the seat and the round end. 6.0 cm² touch the bed. |

The mount would need less support on its front (−x up, 33.7 cm² of overhang), but then the layers lie across the leaning upright, which carries the whole arm. The project keeps supports out of the long screw passages. If a shred is left in a hole that a screw passes through, a 2 mm or 3 mm drill turned by hand clears it. **Never a drill in the small holes that a screw bites into,** in the mount's plug and at the sides of its saddle: they are 1.8 mm wide for M2 screws that cut their own thread, and a 2 mm drill leaves them nothing. There a needle picks the shred out.

**The supports come out in small pieces,** with pliers, never by levering against an arm of the fork or the bar over the mount's rear opening; glasses on. Inside the mount's holder the wall on the robot's left lay on them: scrape it smooth before a servo is tried. The two brackets stood on their rear ends, where the first layer is squeezed out a little: a stroke of the flat file along that edge, until they lie on a table without rocking.

## Assembly

The [blueprint](../blueprint/README.md) shows the whole robot taken apart, with these parts, servos and screws in their places.

**When each step comes.** Step 2 is done on the bench, after the servos' preparation. Step 1 is step 4 of the [conversion](../CONVERSION.md), and step 3 its steps 8 and 9: stop there. Steps 4 to 9 build the arm on the table, at any time after the preparation; if the seventh servo came without a horn, step 7 waits for the neck servo's, which is free once the head is off. Steps 10 and 11 wait until stage 1 of [bring-up](../BRINGUP.md) has passed: only then the arm goes onto the Duck, in one piece, everything switched off. On its stand the Duck is held by its weight, two strips of tape and a cord, and a driver at the elbow would push it sideways.

Every servo has its ID and stands at its middle position, 2048, before it goes into a part: `bash robot/stage.sh prepare` has done both ([BRINGUP.md](../BRINGUP.md#the-arm-prepared-off-the-robot)). From then on no shaft is turned by hand until its horn is on. A horn goes on where the [indexing check](#indexing-the-horns) says, then its centre screw. **Five of the seven servos get a second horn, the idler, on the back:** the yaw, the shoulder pitch, the elbow, the wrist flex and the gripper servo, all but the two that roll. It takes no centre screw, and nothing holds it but a finger until the next part's screws do, so it goes on just before the servo goes into its part. The follower has exactly five of them. The IDs run from the trunk outward, as the robot's program and [BUILD_PLAN.md](../BUILD_PLAN.md) section 8 have them:

| ID | Joint |
| ---: | --- |
| 40 | Shoulder yaw |
| 41 | Shoulder pitch |
| 42 | Elbow |
| 43 | Forearm roll |
| 44 | Wrist flex |
| 45 | Wrist roll |
| 46 | Gripper |

### Cables

The bus runs in the same order, from the trunk to the gripper. Each of the three printed parts leaves both plugs of its servo open. The lengths come from the model ([cables spike](../spikes/cables/REPORT.md)). No cable has been fitted yet.

| Hop | Crosses | Length to order |
| --- | --- | ---: |
| 40 → 41 | Shoulder yaw | 140 mm |
| 41 → 42 | Shoulder pitch | 160 mm |
| 42 → 43 | Elbow | 150 mm |
| 43 → 44 | Forearm roll | 150 mm |
| 44 → 45 | Wrist flex | 80 mm |
| 45 → 46 | Wrist roll | 120 mm |

- **What the lengths cover.** Each covers its joint at every angle, plus 30 mm for passing beside the horn and for the bends at the plugs. The 42 → 43 and 43 → 44 hops cross the new forearm roll stage and need cables of their own. These are the least lengths. The [parts list](../WIRING.md#purchase-list) has them as sold, in 26 AWG: 15 cm for all but the second, which takes 20 cm. What is over goes into the loop. Substituting a longer or heavier cable changes the balance model.
- **Route.** Each cable leaves its plug downward, out of the idler-side cover, and runs along its link to the joint. It crosses beside the horn, on the side away from the next link's swing, so the joint pinches it at neither end of its range. The fold at the shortest distance is taken up as a loop beside the joint.
- **When.** The next part covers some plugs, so both cables of a servo go in before it. A forgotten one costs eight screws. Room for a plug behind it is measured on the model:

  | Servo | Its cables | In it before |
  | --- | --- | --- |
  | 41, shoulder pitch | 40 → 41 and 41 → 42 | `Upper_arm_SO101` goes on its horn (step 4) |
  | 42, elbow | 41 → 42 and 42 → 43 | the forearm goes on (step 6) |
  | 43, forearm roll | 42 → 43 and 43 → 44 | at any time: both plugs stay free |
  | 44, wrist flex | 43 → 44 and 44 → 45 | `Wrist_Roll_Pitch_SO101` goes on (step 9) |
  | 45, wrist roll | 44 → 45 and 45 → 46 | it is screwed into its seat (step 9) |
  | 46, gripper | 45 → 46 | step 9 is done |
  | 40, shoulder yaw | the loose end of 40 → 41 | the arm goes on (step 10). Its other plug stays empty: stage 2's cable goes there, and the arm's lead at stage 3 |

- **Fixing.** A cable tie, two joined end to end where one does not go round, holds each cable to its link 20 mm from the plug, so it bends in the free length over the joint and never at a plug. The 42 → 43 one also goes into the clip on the lower arm of the forearm link's fork, after step 6.
- **Into the trunk.** The lead from the yaw servo's free plug goes in front of the mount's upright and down through the roof opening, 111 mm from the plug to the opening. From there it goes to the servos' supply on its own, about 300 mm in all, not through a leg chain ([WIRING.md](../WIRING.md#the-arms-lead)). It is laid at the conversion.
- **Weight.** The six weigh 9.6 g at an assumed 6 g a metre and 0.4 g a plug. Over 6.5 g a metre, target 66 is at risk, so they are bought at 26 AWG, about 5 g a metre. One of the six is the follower's own, and if it is thicker it adds 0.3 g ([WIRING.md](../WIRING.md)).

**On every screw into a servo or a horn, as it goes in:** one small drop of the plastic-safe [thread-locker](../MAINTENANCE.md#thread-locker), mostly a superglue (window open, glasses on, no drop on a screw above your face; in the eye, rinse with water and see an eye doctor at once; stuck skin comes apart in warm soapy water, never by pulling). It sets within a minute or so and also where it runs out, so turn the screw home in one go and keep it off the shaft; and a paint line across its head once it is tight. The heads of steps 2 and 7 sit deep in their bores, where no line can be drawn, and cannot be reached again without taking the arm apart: take care with the drop there. None on the screws into printed plastic: the four M2 × 10 of the neck and the four M2 × 12 that go sideways through the brackets into the mount. The M2 screws form their own thread in the servo's plastic case, as the servo's own ones do ([source](https://protojoint.ai/templates/sts3215-servo-bracket/)): start each by hand and straight, and stop if it binds.

**The follower arm is taken apart for its parts.** Keep all its screws, horns and cables: the stock joints below use them.

1. **Trunk.** Take out the Duck's neck servo with its two horns. Keep its four screws only if they are thread-forming M2 × 10. Each hip yaw servo stands in a pocket of the trunk, held by four screws from above, which are too short for the brackets of step 3: they are kept with the head. The neck servo's two rear screws are reached only with the hip yaw servos out of the trunk: in the model, each hip yaw servo's case stands 0.7 to 2.3 mm from the socket wall on those screws' axes. Take each leg out first and then its hip, as [step 4 of the conversion](../CONVERSION.md#steps) says. The hip goes back in step 3, together with its bracket.
2. **Mount and shoulder yaw servo.** With the mount on the bench, **the servo's horn off, the idler on its back and both its cables unplugged**, slide the servo in through the opening in the holder's rear wall, output shaft up and foremost, until it stands in the horseshoe with its tail on the shelf. Through the rear wall the way is 0.5 mm wider than the servo below and 0.4 mm above. In the neck, a tight place 10 mm long that the servo is in for the last 29 mm of its way, it is 0.1 mm wider on each face, because the four screws pull the servo onto the plastic there. If the servo stops in the rear wall, file that opening freely. **If it stops in the neck, never force it, and never file the shelf under it.** Look in from behind, as the servo goes in: the wall on your left lay on supports. Scrape it smooth and try again. If that wall is smooth and the servo still stops, the print has closed the 0.1 mm: file the ceiling of the holder's neck (not the Duck's roof) with a flat file, a few strokes at a time, and stop as soon as the servo goes in by hand, so that the two upper screws still pull it onto plastic. Then fasten it with four screws, as in the stock arm: first two M2 × 8 from below, through the two bores that open in the saddle's underside, then two M2 × 6 from above through the holder's rear. The lower two are turned firm: they pull the servo down onto the shelf. **Turn the upper two only until their heads touch, then no further.** The opening is 0.2 mm higher than the servo, and drawing that shut would load the bridge as a fall does and could crack it ([computed](fine_strength.py)). The driver reaches the lower two only while the mount is off the robot. With the paint marker draw a thin line across each upper corner of the rear opening, from the bar over it onto the wall beside it: a crack there, which [walking may bring](../MAINTENANCE.md#inspection), breaks the line. Press the bar once beside each corner, a fingernail across it, to know how a whole one feels. Last, put the horn on the servo's shaft, with the servo still at 2048, turned so that its four holes make a square in line with the mount, two in front of the shaft and two behind, as near as the teeth allow. Then its centre screw, **and a dot of paint on the horn's rim at the very front**: its holes look the same every quarter turn, and the shaft can turn before step 10. Its cables come at step 10. **Then a strip of tape across the idler onto the servo's case, until step 10:** it faces down, nothing else holds it, and from the conversion on it would fall into the body.
3. **Mount onto the trunk.** Push the mount straight down: the plug goes into the neck socket, and the saddle behind it onto the block of the trunk, its hook behind the block's rear face. In CAD the hook's two ribs clear that face by 0.07 mm. If the hook does not pass, take a little off the two ribs with a file. The plug's two raised pads, one on each side, slide into the recesses of the socket's side walls with 0.2 mm to spare; if one rubs, file it. The mount is down when the saddle lies on the block; if it still does not, see [the owner's list](../OWNER_TASKS.md#only-if-something-is-found). The saddle carries the arm in a fall; the screws only keep the mount in place ([SOCKET_LOADS.md](SOCKET_LOADS.md)). Fasten it through the socket walls with four M2 × 10. The front pair needs the body shell off, or lifted by at least 11.5 mm. The rear pair needs the hip yaw servos out (step 1), and the shell off or lifted by the same 11.5 mm. This is done during the conversion, with the shell off ([CONVERSION.md](../CONVERSION.md) step 8). The shell then goes straight down over the fitted mount, 1.0 mm clear a side since the holder wall's trim; it cannot pass the built arm at all, so the arm goes on after it ([spike](../spikes/mount_access/REPORT.md)).

   **Then the legs and the trunk's two brackets, before the shell.** First both hips, each with its bracket, then both legs. The bracket belongs where its upright stands against the mount's flat side and its open bores look up and outward:
   0. The trunk stands upright on its lower part, `trunk_bottom`, and on a tube under its rear, close behind `trunk_bottom` and in the middle: a strip of thin card 70 mm wide, rolled until it is 35 mm across and stands by itself, and taped. No book or box: behind that place the balance sensor (IMU) hangs lower than the plate and would carry the trunk, and beside it a driver goes past for the two small screws below. Tape holds the cables outward and the bracket down.
   1. The tape off the upper servo's back horn, a finger on the horn until it is under the plate. Slide the hip, its two servos one on the other, from the front into its place, no plug in the upper one and the lower one pointing straight ahead, into `roll_motor_bottom`, which waits in its bearing with its two ears to the rear. The upper servo stands on the floor of its pocket: nothing has to be held up. Two of the servo's own small screws at the back of the lower servo hold it to `roll_motor_bottom`. Now the upper one's two plugs go in from above, through the slot in the plate, and their cables run forward: the cable to the lower servo, and the one from the servo board, **which on one side, either one, is the cut one with the arm's signal** ([the arm's lead](../WIRING.md#the-arms-lead)). The bracket reaches round the plugs and is open on the outside. Hold the cables up and outward, set the bracket down on the plate with the plugs in its gap, and lay the cables forward again over its low front arm: no cable goes under it. Four screws go down through bracket and plate into the servo: M2 × 12 in the two holes beside the mount, M2 × 10 in the two outer ones, so lay the two packs well apart: a 10 in a hole beside the mount feels tight too, and holds by a millimetre. They go in dry this time, without thread-locker. The holes have a thread already, from the Duck's own screws. Start each screw so: turn it **backward,** lightly, until it drops into that thread. Only then turn it forward, until its head touches, and then a quarter turn back, so that the bracket can still slide.
   2. The mount's holder stands over the two inner screws. Lean the driver outward by 7 to 10°; the bores are wide enough for it. At the front one hold the servo's cables aside.
   3. Press the mount down with one hand, so that its saddle lies on the trunk's block, and drive two M2 × 12 sideways through the bracket into the mount, until the bracket lies against it. At the front one hold the hip servo's cables forward.
   4. Now the four from above, one after the other: out, a drop of thread-locker, home in one go, a paint line. Seen from behind, the bracket lies flat on the plate and flat on the mount.
   5. The legs last, the robot on its other side on the towel. The tape off the hip roll servo's back horn, the fork from outside over the two horns, **the paint line of its front horn in one with the fork's**: it fits four ways, and on another one the leg's zero is 90° off. Turn the horn for it, not the leg. Four screws in front and four behind, each with a drop of thread-locker, and the leg's cable into that servo.

   The mount then stands on the trunk and no longer hangs in the socket. The gaps matter: with the saddle 0.17 mm clear of the block, the trunk tires twice as fast.
4. **Shoulder and upper arm.** Both cables of the shoulder pitch servo, 15 and 20 cm, go in before `Upper_arm_SO101` covers their plugs ([which goes where](#cables)). First, on the bare new `Rotation_Pitch_SO101`, a thin line with the paint marker from side to side across the flat top of its upper round end, just in front of the four screw wells: walking cracks it there first, and a crack breaks the line ([maintenance](../MAINTENANCE.md#inspection)). Then build the new `Rotation_Pitch_SO101` from the second plate, not the follower's own, with the shoulder pitch servo, which is tried in it first like the others, `Motor_holder_SO101_Base`, `Upper_arm_SO101` and the elbow servo as in [the SO-101 guide](https://huggingface.co/docs/lerobot/so101), sections Joint 2 and Joint 3, on the table. **Which way round:** the elbow servo's shaft end looks away from the side where `Rotation_Pitch_SO101` is open for the yaw servo. The other way the upper arm goes on nearly as easily, and the elbow then lies behind the shoulder's axis instead of 28 mm in front of it. Its sections on setting the motors' IDs and on calibrating are left out: `prepare` has done the first, with IDs of the SO-Duck's own, and stage 2 does the second. Push `Upper_arm_SO101` onto the pitch servo along its own length: its two ends open by about 2 mm in all to pass the horn's hub.
5. **Forearm roll servo.** First, on the bare link, a thin line with the paint marker across the short front wall of its round end on the horn's side, between the fork's two arms, from side to side, and two more like it across the inner side of the lower arm, 2 and 4 cm further on. Walking cracks the link there first, along the arm, and a crack breaks the lines ([maintenance](../MAINTENANCE.md#inspection)). Slide it into the seat of `elbow_to_forearm_roll` tail first, horn away from the elbow. The seat is the stock one closed into a band. The stock parts overlap the servo by up to 0.40 mm where they close round its tail; both links are opened by that much, so in the model the servo slides all the way in without touching. If it does not on the print, ease the band with a file; do not force the servo. Fasten it with four M2 × 6, two from the elbow side and two from the horn side. Tighten the two on the side of the elbow servo's horn first: there the plastic lies on the servo. The model leaves 0.15 to 0.2 mm of air under the two on the idler's side, so turn those only until their heads sit.
6. **Elbow.** Both cables of the elbow servo are in. Push the two round ends of `elbow_to_forearm_roll` over the horn and the idler of the elbow servo, straight along the part's own length, the forearm in line with the upper arm. **Which way round:** the fork's arm with the cable clip lies on the idler's side, and the forearm then stands 26 mm off the elbow's axis toward the robot's rear. The screws fit the other way round too. They open by about 2 mm in all, a light pull with the fingers. Never from the side, along the slots in the round ends: that opens them by up to 5 mm, near where PLA cracks. Fasten four M3 × 6 on each side.
7. **Wrist link.** Before the wrist flex servo goes in, put the round end of `forearm_roll_to_wrist` on the horn of the forearm roll servo. **It fits four ways round, and one is right:** the open mouth of its seat looks to the robot's rear, the side to which the forearm stands off the elbow's axis, for the gripper points that way. Wrong, it shows only at step 9, with the wrist servo over these screws. Lower each of the four M3 × 6 on the tip of the driver down its bore, from above the seat, and tighten it. The driver's shaft has to be at least 70 mm long and at most 5 mm thick. The purchase list has the one for its low screws, and its thin cross No. 1 is for the kit's own. The bore is 6.2 mm wide and ends in the stock recess, 5.4 mm wide, where the head seats.
8. **Wrist flex servo.** Its idler on its back and its horn on (the guide's Joint 4, which the next step leaves out). **The horn comes on the side of the elbow servo's horn,** the side without the cable clip: the other way round the servo stops against the seat by a millimetre, and no file is wanted there. Slide it into the seat tail first, with the same care as in step 5, and fasten it with four M2 × 6, two on each face. Here the two farther from the round end come first, and the two nearer to it only until their heads sit.
9. **Wrist and gripper.** Both cables of the wrist flex servo go in before `Wrist_Roll_Pitch_SO101` goes on, both of the wrist roll servo before it is screwed into its seat. Build `Wrist_Roll_Pitch_SO101`, the wrist roll servo, `Wrist_Roll_Follower_SO101`, the gripper servo and `Moving_Jaw_SO101` as in [the SO-101 guide](https://huggingface.co/docs/lerobot/so101), sections Joint 5 and Gripper, the follower's, and push `Wrist_Roll_Pitch_SO101` along its own length onto the horn and idler of the wrist flex servo. Its ends open by about 2.5 mm in all.
10. **The arm onto the Duck.** The Duck is switched off, on its stand, the stand clamped at both back corners. Stage 1 ran without the blocks: put both under the feet now, each sole in its outline, and then press the belly onto both strips of tape. **The parking pad next** (step 11), while the roof is free; let its glue set before the arm goes on. After a repair it is there already. The stand's [cord](../spikes/stand/REPORT.md#a-cord-holds-it-down) goes on before the arm, round the foot of the mount and beside the pad: it takes both hands, and it stays on while the arm is there.
    - The [indexing checks](#indexing-the-horns) were done on the table, each as its part went on (checklist, item 8). Once a hand has turned a joint they say nothing more.
    - Plug the loose end of the 40 → 41 cable into one of the yaw servo's two sockets, from below.
    - **The dot on the yaw servo's horn looks to the front;** if not, turn the horn there first. The tape off the idler below, and a finger on it from behind until the arm's round end has it.
    - Hold the arm upright, the gripper to the rear, and push `Rotation_Pitch_SO101` over the yaw servo from the front to the rear, straight and slowly. Its ends open by about 1 mm, and with its solid neck that takes a firm push, a third more than the kit's own part. Do not lever it on or twist it: by the cautious model of a print it is close to its limit there. Look at the foot of its lower round end afterwards; if a layer has opened, print it again.
    - Before any screw: put the plug of the arm's lead into the servo's other socket, from below, and pull it straight down and out again. Stages 2 and 3 change the plug there with the arm on. In the model it passes the edge of `Rotation_Pitch_SO101`'s lower round end with nothing to spare. If it does not pass, take the arm off again and file up to 1 mm off that edge.
    - Four M3 × 6 of the kit go down into the horn. One hand holds the arm behind the screw; if it is in the driver's way, tip the upper arm 45° forward at the shoulder, the gripper still to the rear. **Do not turn the arm round the yaw axis before two of the screws are in:** the holes fit a quarter turn off as well.
    - Four more of the kit's, with a cross, for the ratchet does not turn the bought ones, go up into the yaw servo's idler, in the gap between the arm and the shell's roof, where an ordinary screwdriver does not fit: the tool may stand at most 25 mm high from the screw's head, as the flat ratchet of the [purchase list](../WIRING.md#purchase-list) does. Turn the arm to bring each screw to the front, where the gap is widest.
    - Until stage 2 nothing holds the arm. After the sweep by hand (checklist, item 9) lay it back with the gripper on the pad, the jaw closed, and never leave it standing.
11. **Parking pad,** glued during step 10, before the cord and the arm: on the flat top of the roof, its centre 105 mm behind the middle of the yaw servo's horn and 23 mm to the robot's left of it. Nothing touches it for as long as the glue's tube says.

### Print and fit checklist

Tick each line before the next step. It follows [BUILD_PLAN.md](../BUILD_PLAN.md) sections 3 and 6 and the stage 2 rows of [BRINGUP.md](../BRINGUP.md).

1. **The print.** Under a lamp no shifted layer, no gap between two lines, no corner that has lifted: above all at the upper corners of the mount's rear opening, the inner corners of the fork and the neck of the shoulder part. A part with one of these is printed again. Both plates, in the orientations above ([OWNER_TASKS.md](../OWNER_TASKS.md#3-print-and-buy)). Sliced from the project files, with their settings unchanged. They are not weighed (above).
2. **The seats, before any assembly.** Slide a servo into the seat of each link and of the shoulder part, and the yaw servo, without its horn and cables, all the way into the mount (step 2). Pass the four M3 × 6 down the wrist link's bores on the driver. Ease a tight seat with a file and never force the servo. If a seat cracks, or still does not take the servo, stop: the builder opens it in CAD, and both links, or the mount, or the shoulder part, are printed again ([OWNER_TASKS.md](../OWNER_TASKS.md#only-if-something-is-found)).
3. **Holes.** The screw holes are clear of support, or cleared [as above](#printing), glasses on: a needle in the small ones, a 2 mm or 3 mm drill by hand in those that a screw passes through.
4. **Seats.** Each servo slides into its seat without force: into the mount from behind, output shaft foremost (step 2), into the links tail first (steps 5 and 8).
5. **Servos.** Each servo is at its ID from the table and at 2048 before it goes into a part.
6. **The mount on the trunk.** The plug enters the neck socket, the saddle lies on the block, and the four M2 × 10 find their holes. Both brackets lie flat on the plate and against the mount, all six screws of each home, and no cable is caught under them (step 3). The shell goes straight down over it (step 3).
7. **Cables.** They are the ones on the parts list, 15 and 20 cm, fixed 20 mm from each plug, and looped beside each joint.
8. **Indexing.** Each horn passes the indexing checks below: on the table as it is fitted, before a hand turns a joint. On the Duck nothing shows them until stage 2, whose command finds a horn that sits a tooth off.
9. **Joint limits and the first sweep.** The stand's cord on, and one hand on the trunk, for the arm is a lever that lifts the Duck off its stand. With the other move each joint slowly through its range and back to zero before the next, with the cables fitted and nothing powered. The servos' own limits are written at stage 2, by its command, once the zeros are known. Stop at any pull on a plug, any pinch, or any contact between parts. In degrees from the zero pose: shoulder yaw −105 to 104, shoulder pitch −81 to 98, elbow −87 to 95, forearm roll −155 to 155, wrist flex −56 to 95, wrist roll −114 to 162, jaw −11 (its tips touch) to 98. Two of these end before their joint does, because the rest of the arm is at zero: 1 or 2° further the bent elbow brings the gripper onto the mount, and the bent wrist brings its bracket onto the forearm link. At shoulder yaw's two ends, watch the yaw servo's two plugs against `Rotation_Pitch_SO101`: if they touch, tell the builder, who limits shoulder yaw to ±100° ([OWNER_TASKS.md](../OWNER_TASKS.md#only-if-something-is-found)). The powered sweep is stage 2's.

### Indexing the horns

The output shaft has 25 teeth, so a horn can sit 14.4° off. The trunk's origin, which the checks below measure from, lies on the shoulder yaw axis, within 1 mm, and 108 mm below the flat top of the roof. With all seven servos at 2048 the arm must stand in its zero pose:

- the upper arm and the forearm stand upright above the mount, the elbow 344 mm above the trunk's origin and the forearm roll axis vertical,
- the wrist and the gripper lie level and point to the rear, the tool point 166 mm behind the trunk's origin and 502 mm above it, on the centre line,
- the jaws are not quite closed: they stand 16 mm apart at their tips, so that the 20 mm cube just does not go between them.

Fit each part as close to that pose as the teeth allow, then check it. On the table that is each part against the one before: the upper arm straight up from `Rotation_Pitch_SO101`, the forearm in line with it, the gripper at a right angle to the forearm and pointing to the side where `Rotation_Pitch_SO101` is open for the yaw servo. One tooth, 14°, is plain to the eye there. The table gives how far the named point is from its place when that joint alone is one tooth off. It comes from `python hollow/horn_check.py`.

| Joint | Check with all servos at 2048 | One tooth off moves it |
| --- | --- | ---: |
| Shoulder yaw | The tool point is on the centre line of the trunk. | 42 mm |
| Shoulder pitch | The tool point is 502 mm above the trunk's origin. | 84 mm |
| Elbow | The forearm roll axis is vertical; the tool point is 166 mm behind the origin. | 69 mm |
| Forearm roll | The gripper points straight to the rear, the tool point on the centre line. | 50 mm |
| Wrist flex | The gripper is level. | 40 mm |
| Wrist roll | After the gripper's check in the next row, which a moved jaw spoils: open the jaw by 90°, and it must hang straight down. The gripper's flat top then leans 2.8°, higher on the robot's right. | 26 mm |
| Gripper | The jaws stand 16 mm apart at their tips. Shut, tip on tip, they are 11° further. | 21 mm |

Work from the trunk outward. An error at an earlier joint moves every later check.

The servos' angle limits are written by stage 2's command, once it knows each joint's zero and direction. Until then they are the ones for the hand sweep. They come from `RANGES_DEG` in [`cad/params.py`](cad/params.py), but keep shoulder yaw between −105° and +104.5° and shoulder pitch below 98.75°: beyond those the stock meshes cross (see Limits in the [README](README.md)). No stored posture needs more. The angles count from the zero pose above, all servos at 2048, with the model's signs: positive shoulder yaw turns the arm counter-clockwise seen from above, positive shoulder pitch tips the upper arm forward, and positive wrist roll turns the gripper clockwise seen from its tip. A servo may count the other way. Check the direction of each joint before writing a limit that is not symmetric, or the limit lands on the wrong side. The hand sweep stays in the connected clear range from zero, so it ends earlier at one side of the elbow and of the wrist flex. Wrist roll must stay strictly above −115°. The meshes cross between −117.5° and −115°.

## Changing the mount

For a mount that has walked its hours, that is cracked, or that shows a white line where [the maintenance page](../MAINTENANCE.md#inspection) looks. **The shoulder part goes with it,** and has its two hours too. **The forearm link is changed when the program names it,** after four hours of walking: walking tires them as well ([below](#changing-the-forearm-link-and-the-shoulder-part)). Written from the steps above and the [conversion](../CONVERSION.md); like them, nobody has done it yet. It needs a second mount with its own pair of brackets ([printing](../OWNER_TASKS.md#3-print-and-buy)) **and a new shoulder part: the first one of the second plate went into the arm, so there is one in the drawer only if that plate was printed again.** From the packs already bought come four new M2 × 10 and four new M2 × 12. Every screw into a servo or a horn gets its drop of thread-locker and its paint line again.

**Plan two or three days for it.** After the change stages 1 to 5 come again, nearly three hours of the program's own time ([how long each takes](../BRINGUP.md#how-a-stage-is-run)), with a charge between stages 3 and 4, and stage 4 wants the play mat out.

1. **The new mount first, on the bench,** and the new shoulder part with its pitch servo in the same way. Clear its holes, and slide a servo without a horn all the way in, one of those freed from the head: a seat that is too tight is eased now and not with the robot open. The robot is opened only when it is ready.
2. **Off come** the arm, the cells and the shell, as in [Inside the body](../MAINTENANCE.md#inside-the-body), steps 1 and 2, `body_middle_bottom` included. A picture of the open body, before a plug is pulled, shows later where each leg's cable goes. The two foot switches look alike: see that the conversion's tape is still on the one plug and beside its place on the board, or put it there now. **Then at the Pi, `body_middle_bottom` held close under the trunk, for its USB cable is 15 cm long: unplug the USB, the IMU wire by wire, the regulator's feed and both foot switches,** and cut the ties that hold their slack to the trunk, but no wire. The foot switches' wires go out with the legs: a leg pulled out with its switch still plugged in tears the wire.
3. **The brackets off, the legs and then the hips out,** as in [step 4 of the conversion](../CONVERSION.md#steps): the leg off its hip, the two small screws at the back, the two screws from the bracket into the mount, then the four from above, which hold the servo as well, the bracket off, both plugs out of the hip yaw servo, and the hip out to the front. The mount's rear screws are reached only this way.
4. **The old mount out:** the tie cut that holds the stop's pigtail to its foot, its four M2 × 10, then straight up, the servo still in it. Look into the neck socket with a lamp, at its two front corners low down, where the floor meets the side walls: a line or a white seam there is a crack. Look at the trunk's top plate round the holes of the brackets too. If the trunk is cracked itself, stop there: it is a part of `trunk_top`, the Duck's own ([only if something is found](../OWNER_TASKS.md#only-if-something-is-found)).
5. **The servo across.** The horn's centre screw out. Before the horn comes off, a line with the paint marker across the shaft's end and the horn: it goes back on line to line, for a tooth off is 14°, and then stage 2 sends the arm off again. How far the shaft turns meanwhile does not matter, for before step 10 of the assembly the horn is turned until its dot looks to the front. The horn off, the two M2 × 6 above and the two M2 × 8 below out, the servo out backward. Then step 2 of the [assembly](#assembly) with the new mount, its four screws into the thread that they cut before: turn each one backward until it drops into it, and only then forward. Everything as there, but the horn by its line and not by 2048. (A new servo has no such line: it is [prepared](../MAINTENANCE.md#changing-a-servo) first, and its horn goes on at 2048, as step 2 says.)
6. **Back together:** step 3 of the assembly with four new M2 × 10, four new M2 × 12 and the new brackets, whose eight screws into the servos are the old ones, each with a new drop of thread-locker, then [step 9 of the conversion](../CONVERSION.md#steps): all four groups plugged in at the Pi again and tied anew, the pigtail tied to the new mount's foot, `body_middle_bottom`, the minutes of power before the roof (its points 3 and 4, up to the Pi switched off: `stage.sh off` says nothing of the plugs any more, stage 1 finds them; the USB plug at the Pi stays in, for stage 1 has switched the seller's program off). **Then its point 6:** the switch off, the cells out and taped, the stop's lead unplugged; there is no old servo and no USB plug to see to. **Only now the roof** and the rest of the shell, and its point 8: the stop's lead in, the stop pressed, the cells in, the tail and the front closed, and the charge. Its point 5, the neck's old servo on the arm's lead, is only for a lead that was touched.
7. **Record it,** with the Duck's power switch on and the stop pressed, for the hours are kept on the Duck. The old mount on the bench: bend the bar over its rear opening hard by hand at both corners. If it is whole, type `bash robot/stage.sh changed mount` on the PC, and the new one may walk for two hours again; if it cracks there, `changed mount 1`, for one. A mount that cracked while the robot walked: `changed mount 1` too. If it was changed for a fall, `changed mount` alone. A new forearm link or shoulder part is typed too: `changed forearm`, `changed shoulder`. **Then the second plate is printed again,** a day of printing, so that the next pair is at hand: it is due after two hours of walking.
8. **Then stage 1 again,** the arm still off, because the foot switches were unplugged. The arm back on (step 10 of the assembly), and stages 2 and 3, for the shoulder yaw's zero is a new one and the legs were out. After that stage 4 and those that follow it.

## Changing the forearm link and the shoulder part

Best on the table, while the arm is off for the [mount](#changing-the-mount). A forearm link that a fall has cracked can be changed by steps 1, 2, 5 and 6 alone, **the arm off first** as in [Inside the body](../MAINTENANCE.md#inside-the-body), step 1, with the shell left on: at the stand a driver at the elbow would push the Duck over. Nobody has done this yet either.

1. **The old forearm link out.** No horn comes off its shaft for this: the links are screwed to the horns' faces, so every zero stays. Both cables out of the forearm roll servo, the one whose plugs are never covered; their other ends stay in. The 42 → 43 one out of the clip on the link's lower arm too, and the ties that hold either to this link cut. **Now the forearm in line with the upper arm, and from here on nobody turns the elbow servo's horn:** the new link fits it four ways, and in line is the right one. Eight M3 × 6 at the elbow, a finger on the idler, and the link comes off the upper arm; a strip of tape across the idler, which only sits there. Turn the wrist 90° to the side: two of the next screws lie under its servo. Four M2 × 6, and the forearm roll servo slides out of its seat the way it went in, shaft end first, away from the side to which the gripper points at zero, with the wrist and the gripper still on its horn.
2. **The new one in.** Try the servo in its seat first, as in step 5 of the [assembly](#assembly), and ease the seat if it is tight. Then steps 5 and 6 of it, the idler's tape off just before the link goes on: the screws into the servo back into the thread they cut before, turned backward until they drop into it and only then forward; the drop of thread-locker and the paint lines anew, the three on the link itself too, drawn before it goes on (step 5). Last the 42 → 43 cable goes into the new link's clip, both cables back into the forearm roll servo, and a new tie holds each to the link 20 mm from its plug.
3. **The shoulder part,** when the program names it: the paint line of step 4 of the assembly on the new one first. Then the upper arm upright, straight up from the old part, and the shoulder pitch servo's horn is not turned from here on. Cut the ties that hold its two cables to the old part, and leave the plugs: the upper arm covers them. Eight M3 × 6 at the shoulder pitch, a finger on the idler, and the upper arm with all beyond it comes off; lay it close by, for the cable to the elbow still holds it. Tape across the idler. Now both cables out of the pitch servo. `Motor_holder_SO101_Base` and the pitch servo's screws out, the servo into the new part, tried first and never forced, and back together as in step 4 of the assembly. Its two cables go in again before the upper arm goes on, with new ties.
4. **The old parts tell more than the calculation.** Bend the old link's two fork arms apart by hand, hard, and look at the corners between them and the servo's holder. If it cracks there, say so to the builder.
5. **Record it,** the Duck on, the stop pressed (with a new mount at the mount's step 7, once the body is closed): `bash robot/stage.sh changed forearm`, or `changed shoulder`, each for the part that went in, and the second plate printed again. A change before its hours counts too.
6. **With a new mount the arm stays off:** the mount's own steps 7 and 8 come now. If only a link or the shoulder part was changed, the arm goes back on: step 10 of the [assembly](#assembly); stage 2 finds a horn that is a tooth off; then stages 2 and 3, for the shoulder yaw's zero is a new one, and those that follow them.
