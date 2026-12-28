# Strength of the neck socket mount

Computed on 2026-12-26 and 27 for the mount as it is now printed ([settings](BUILD.md#printing)), in simulation. **No mount has been printed**, and nothing here has been tried on a part. [`fine_strength.py`](fine_strength.py) judges the falls ([output](fine_strength.txt)). [`strength.py`](strength.py) computes the other loads: [`strength_075.txt`](strength_075.txt) is its output with 0.75 mm cubes, [`strength.txt`](strength.txt) with 1 mm cubes, and [`strength_layers.txt`](strength_layers.txt) with 0.75 mm cubes and the solid end layers counted apart from the walls, which is the more cautious model of the print.

## The answer

**The 93.6 g mount holds an ordinary fall in simulation, with little to spare in the worst ones.** In all 213 default falls from standing, in twelve directions and with pushes of about 25 N, its factor stays at 1.14 or more. In half of them it is above 2.40. The target is 1.

**It holds 185 of 215 harder falls, about 6 in 7.** With the contacts half as soft, 30 of 215 falls go under 1, and the lowest factor is 0.59.

**The mount before it holds less, judged the same way.** With the 80.4 g mount 24 of 215 default falls and 173 of 214 harder ones go under 1, and the lowest factors are 0.61 and 0.40. That was a run of its own on 2026-12-26, whose output is not kept: that mount is not in this repository any more.

**Nothing is claimed for a floor of wood or tile.** The simulated robot sinks 5 to 23 mm into the floor in the default falls and 2 to 13 mm in the harder ones, as on a mat. With the contacts halved once more it still sinks 1 to 7 mm, and 189 of 216 falls go under 1. The simulated mount is rigid, which makes those loads somewhat too high, but a real hard floor gives less than any of these. So a fall onto one may crack the mount, and it is looked at after any fall ([MAINTENANCE.md](../MAINTENANCE.md)). Falls while walking are [judged below](#walking-tires-it) and are no harder. Falls in which the arm strikes the body first and falls down a step are not among these.

| Falls | The robot sinks into the floor by | Falls judged | Lowest factor | One in ten is under | Half are under | Under 1 | Stretch of the worst screw hole |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Falls parked or reaching, default contacts | 5 to 23 mm | 141 | 1.14 | 1.67 | 2.75 | 0 | 1.15 mm |
| Falls from the walking posture, default contacts | 5 to 23 mm | 72 | 1.37 | 1.97 | 2.40 | 0 | 0.89 mm |
| Falls parked or reaching, stiffer contacts | 2 to 13 mm | 143 | 0.59 | 0.93 | 1.46 | 24 | 1.98 mm |
| Falls from the walking posture, stiffer contacts | 2 to 13 mm | 72 | 0.85 | 1.04 | 1.30 | 6 | 1.67 mm |
| Falls parked or reaching, contacts half as soft again | 1 to 7 mm | 144 | 0.27 | 0.46 | 0.73 | 117 | over 10 mm |
| Falls from the walking posture, contacts half as soft again | 1 to 7 mm | 72 | 0.00 | 0.49 | 0.63 | 72 | over 10 mm |

A stretch of over 10 mm means that the screws have given way and hold nothing any more, and a factor of 0.00 that the mount comes loose. Four more of the 648 runs end propped on the arm, tilted by 56° to 60°. They are not counted as falls and are left out. Each of these falls is judged by itself, at its own weakest places, above the foot and at the foot with the saddle's gaps as drawn, and the lower of the two factors counts. The pushes are 5 % weaker, as in [`spikes/falls`](../spikes/falls/REPORT.md), and 5 % stronger, because how a fall goes hangs on small things: a slightly stronger push can turn the robot over another edge. The cubes are 0.3 mm above the foot and 0.375 mm at the foot, in the more cautious model of the print. One fall's loads move by about a quarter for no physical reason, so the counts say more than any single factor.

The four directions of `spikes/falls` were judged on several meshes, with their loads taken together:

| Falls of [`spikes/falls`](../spikes/falls/REPORT.md) | Above the saddle, uniform wall | Above the saddle, cautious model | Foot, cautious model | Foot, gaps 0.15 mm wider |
| --- | ---: | ---: | ---: | ---: |
| Falls parked or reaching, default contacts | 1.81 / 1.65 | 1.71 / 1.54 / 1.50 | 1.73 / 1.71 | 1.72 / 1.69 |
| Falls from the walking posture, default contacts | 2.10 / 2.05 | 1.94 / 1.88 / 1.82 | 2.52 / 2.57 | 2.52 / 2.58 |
| Falls parked or reaching, stiffer contacts | 1.30 / 1.17 | 1.15 / 1.08 / 0.95 | 1.09 / 1.12 | 1.10 / 1.13 |
| Falls from the walking posture, stiffer contacts | 1.33 / 1.28 | 1.23 / 1.18 / 1.15 | 1.62 / 1.67 | 1.61 / 1.67 |

The figures of a cell are on 0.5 mm and 0.375 mm cubes, and the third on 0.3 mm. A factor is the strength divided by the stress, averaged over the plastic within 0.45 mm of a point near the surface; below 1 a crack can start there. The foot is judged with the socket and the [saddle](SOCKET_LOADS.md) in contact, away from the skin of the hook's two ribs, which is meant to press flat a little, and from 2 mm round each neck screw, whose holes the [screw study](SOCKET_LOADS.md#how-far-the-screw-holes-stretch) judges.

### Why the figure used to fall with every finer mesh

Until this day the falls were judged by the single most stressed cube, and every finer mesh gave a lower factor: 1.39, then 1.16 for the 80.4 g mount. **The sharp inside corners are the cause.** In a linear model the stress at such a corner has no limit, so the cube beside it reads more the smaller it is, and the figure never settles. A real crack does not start on a point: the stress has to reach the strength over a length that belongs to the material (the theory of critical distances, [sources](#sources)). Averaged over a ball of that order the figure moves less, though it still goes down with the mesh. Above the foot, on 0.5, 0.375 and 0.3 mm cubes, it reads 1.15, 1.08 and 0.95 in the harder falls parked or reaching, where a single cube goes from 0.75 to 0.61 to 0.43. Above the foot no step to a finer mesh changes it by more than 13 %. At the foot the only step, to 0.375 mm, changes it by up to 4 %.

**At the weakest place the figure has settled.** The lowest factor above the foot in the default falls is read at an inner corner of the servo's opening, at x −30 mm, |y| 13 mm, z 143 mm. A cube of 12 mm round it was cut out of the mount and put on finer cubes than the whole mount fits into 15 GB of memory with. On 0.3, 0.2, 0.15 and 0.12 mm cubes it reads 1.16, 1.15, 1.17 and 1.16 in the worst default fall, and 0.59, 0.59, 0.60 and 0.59 in the worst harder one. A second calculation, with its own program and a mesh that follows the shape (0.25 and 0.16 mm there), read 1.12 and 1.15 over the 215 default falls. The corner is solid plastic already, and only another shape would make it stronger. Other places were not looked at this way, so the margin counts more than the second digit.

## Walking tires it

**The shaking of a walk uses up the mount's design life within hours, not years.** Walking was simulated for this at full stick, in all six directions, with the arm at the carry posture (`fold_waypoint`), where the program walks. At every landing of a foot the arm rocks sideways, and the force and the moment on the mount were kept every 2 ms. [`mount_loads.py`](../spikes/walking/mount_loads.py) makes those loads. The robot of these walks is that of 2026-12-27, with the stronger [forearm link and shoulder part](LINK_STRENGTH.md) and the trunk's [two brackets](TRUNK_BRACKETS.md) aboard, and its steps come 1.1 times as quick as upstream's, [for the sake of these hours](../spikes/walking/REPORT.md#why-the-steps-are-quicker). Each walk is begun at eight moments of the stride, since one alone gives the hours to a factor of two only. The loads come from the owner's private walking policy, so they are not in this repository; what they do to the mount is here, from [`walk_strength.py`](walk_strength.py) ([output](walk_strength.txt)). The hours are for the most tired place, by the same stress averaged within 0.45 mm as in the falls, on 0.375 mm cubes in the more cautious model. Each step of a foot, 0.25 s, is one cycle and counts by the largest stress in it, and the steps' shares of the life are added up (Miner's sum): Full stick is what the program holds it to since 2026-12-28: 0.12 m/s ahead and back, 0.15 m/s sideways and 0.8 rad/s of turning. At 0.15 m/s ahead and back, a day before, the three rows had 42, 3.8 and 0.76 hours.

| Simulated robot | Hours, ten pairs of solid zones | Hours, thirteen pairs, on the parts and at the steps of before | As printed now, at today's steps and speeds |
| --- | ---: | ---: | ---: |
| As designed, the mount taken as rigid | 19 | 43 | 51 |
| As designed, with the mount's own give | 0.97 | 2.2 | 5.8 |
| The worst of four with every fault at once, with the mount's own give | 0.24 | 0.53 | 0.96 |

- **These are design hours, not a time to breaking,** and good to about a factor of two. The curve is one that nine in ten samples or more outlast. From here on finer cubes, down to 0.15 mm, move the hours by less than a tenth. A second calculation, with its own program and mesh, finds the same places and the same gain but about 15 % more stress there: on the walks of before 20, 1.0 and 0.25 hours where this one has 43, 2.2 and 0.53, so about half. Counting every swing of the arm in place of one cycle a step (rainflow, by the largest stress of each) gives as much wear or up to a quarter less, so the ringing between two steps adds nothing. Printed PLA in fatigue averages the stress over a longer length than the 0.45 mm used here: 0.7 mm would give 1.7 times the hours. That a stress across the layers tires them as it does along them, scaled by the strengths, is an assumption that one laboratory's tests agree with or are kinder than. Printed PLA with its layers square to the pull lasted 10,000 to 30,000 cycles at 10 MPa ([2023](https://www.sciencedirect.com/science/article/pii/S0142112323000750)), where the curve for half of all samples, scaled so, gives 10,000, and in their [later tests](https://pmc.ncbi.nlm.nih.gov/articles/PMC11313685/) it held an amplitude of 48.6 N^-0.148 MPa for N cycles from 60,000 up. With that, half of all mounts would have lasted some 30 to 110 hours as designed on the walks of before, and 2 to 23 on the worst robot. They were shaken a hundred times faster than a walk, about zero, and give no spread, so the cautious curve stays. With it a stress 10 % too low makes the hours 1.8 times too many.
- **The program never walks with the arm parked,** and its tests hold it to that. The worst robot would then use up the design life in about 13 minutes ([output](walk_variants.txt)).
- **Where:** the rear upper corners of the holder come first (x −65 mm, |y| 12 mm, z 175 mm in the trunk frame), then the upper corners of the window in the rear wall (x −64 mm, |y| 4 mm, z 179 mm). They were infill behind three walls. Now they are solid, at 0.2 g. Only another shape would give clearly more, about twice as many hours by a first estimate.
- **Half of all mounts would last some 15 times longer** by the same tests: 630 hours, 84 and 16 in the last column's three rows. The other three robots with every fault stand at 1.1, 1.6 and 1.7 design hours. The one command that tires the mount most, walked alone, uses the most sensitive robot's up in 0.31 hours, or 19 minutes.
- **So the mount is looked at early,** at these corners, before each walk, after a new mount's first three minutes, after every five and at the walk's end. The first crack runs between two layers and is closed at rest, so it is pressed for and not only looked for: with the bar over the opening cut through beside a corner, its end steps by 0.15 mm under 10 N, where a whole one moves by a thousandth of a millimetre. A cut bar still holds the arm: the opening's front corners then take over, with some 18 minutes of design life of their own on the worst robot (computed for the walks of before, on the same cubes with a slit in the bar; that script is not kept here). So a look every five minutes comes in time, although two lives in the outputs are hardly longer: 6.6 minutes for a mount that gives half as much on the worst command, and 5.3 for the worst screw hole, by its rough figure. **After two hours the mount is changed whatever the look says,** since the 5.8 hours of the robot as designed are good to a factor of two only. A mount that is whole by then does not give the next one longer: four in five are, even on the worst robot. On the worst robot two hours are more than its design life: by the two curves some two in ten such mounts have a crack by then, against one in twenty-five on the robot as designed, so there the looks are what counts. The walking program counts the time and asks for the look ([maintenance](../MAINTENANCE.md#inspection)).

**The foot lasts longer than the holder, one and a half to six times, but the neck screws' holes may wear first** ([output](walk_foot.txt), `walk_strength.py --foot`). The contacts of the foot with the socket and the block were solved for the largest loads of every step:

| Simulated robot | The foot's plastic, design hours | The worst neck screw's hole, by hand | Half of those holes | Largest shear on a screw |
| --- | ---: | ---: | ---: | ---: |
| As designed, the mount taken as rigid | 77 | 1.1 | 19 | 110 N |
| As designed, with the mount's own give | 21 | 0.4 | 7.2 | 151 N |
| The worst of four with every fault at once, with the mount's own give | 3.9 | 0.088 | 1.7 | 151 N |

- **The holes' hours are a rough figure, on the low side.** They take the hand calculation behind the screws' [allowance](#the-other-loads), 1.05 mm of plastic that tears out behind a hole, and the same fatigue curve. Friction and the screws' preload are left out, and they would carry most of the steps. On three of the four robots with every fault, and just so on the one whose mount gives way, a screw reaches the allowance, 151 N, where the model lets it yield. Its hole then stretches by up to 1.1 mm, as much as the 1.05 mm of plastic behind the rear holes, so that edge can tear in a walk. For those robots the hours may be too long. The hook and the saddle still hold the mount.
- **A worn hole gives play and not a break.** The saddle, the hook and the socket still hold the mount ([how](SOCKET_LOADS.md)) as long as the four screws are in, but it knocks in the socket at every step. So the look at the mount ends with a hand: the holder is rocked gently, and it may give like a spring but not knock. If it does, the four neck screws are looked at, the two rear ones too.

**A fall from a walk is mostly no harder than one from standing.** The falls that this program does not prevent, after a leg servo that goes silent or an IMU that dies in a walk, were followed to the ground at twelve moments of the stride. On the default contacts 262 of them stay at 1.78 or more, against 1.54 for 24 falls from standing on the same cubes. On the stiffer contacts 3 of 262 go under 1, the lowest 0.98, against 1.08 from standing.

**The hours hang most on how softly a foot lands and on how much the mount gives.** The robot whose mount gives way walked again with one thing changed at a time ([output](walk_variants.txt)):

| What is changed | A foot sinks into the floor by up to | Design hours | Half last |
| --- | ---: | ---: | ---: |
| Nothing: it gives by 0.259° per N m and lands with a time constant of 0.02 s | 3.0 mm | 5.8 | 84 |
| Landing with 0.005 s, four times as hard | 0.8 mm | 11 | 140 |
| Landing with 0.01 s | 1.4 mm | 4.7 | 67 |
| Landing with 0.03 s | 4.3 mm | 20 | 270 |
| Landing with 0.04 s, twice as soft | 5.4 mm | 130 | 1500 |
| The mount gives half as much | 2.9 mm | 0.5 | 8.7 |
| The mount gives twice as much | 2.9 mm | 51 | 630 |
| The mount damps 2 % in place of 5 % | 2.9 mm | 4.6 | 67 |
| The mount damps 10 % | 2.8 mm | 6.7 | 97 |
| The arm's servos a third softer | 2.7 mm | 6 | 86 |
| The stick 0.8 over in place of full | 3.0 mm | 7.8 | 110 |

- **On a bare hard floor take the rows up to 0.02 s,** 4.7 to 11 hours. In those a foot sinks by 0.8 to 3.0 mm as it lands, sole and floor together, and a printed sole on a hard floor gives no more than that. Nobody has measured it.
- **The long lives need 4 to 6 mm of give under every step.** A sole that soft is another sole, and with it another walking policy. A mat that soft makes the walk itself less sure ([foam mats](../spikes/walking/REPORT.md#on-foam-mats)). So neither is planned.
- **A mount that gives half as much would last a twelfth as long,** and its worst command alone would use it up in 7 minutes. Yet a rigid one lasts as long as one that gives twice as much. The likely reason, not tried by itself, is that the arm then rocks on its mount in step with the landings. So a stiffer mount is no cure by itself. The printed mount's give is computed and not measured, and it moves these hours in both directions. This is why a new mount's first look comes after three minutes.

**How quick the steps come matters too.** Design hours on today's parts, the same walks at three rates of the steps, each begun at eight moments of the stride. The table further up has 2.2 and 0.53 for the steps of before: one start each, on lighter parts.

| Simulated robot | Upstream's steps | 1.1 times as quick, as it walks now | 1.2 times as quick |
| --- | ---: | ---: | ---: |
| The mount gives way | 3.2 | 5.8 | 9 |
| All together 1 | 0.58 | 1.1 | 1.4 |
| All together 2 | 2 | 1.7 | 2 |
| All together 3 | 0.45 | 0.96 | 1.1 |
| All together 4 | 1.4 | 1.6 | 3.2 |

1.2 times would give more hours still, but the worst robots fall more often there ([the count](../spikes/walking/REPORT.md#why-the-steps-are-quicker)).

## The other loads

By the most stressed single cube, on 0.75 mm cubes, with the plug held fast:

| Load | Stress at the worst place (99.9th pct) | Factor along the layers | Factor across the layers | Across, end layers counted apart |
| --- | --- | ---: | ---: | ---: |
| Gravity, worst reached posture, 100 g in the gripper | 2.9 MPa (1.8) | 15.23 | 8.60 | 7.80 |
| The same × 2, for motion | 5.9 MPa (3.6) | 7.62 | 4.30 | 3.90 |
| Gravity and a stalled push at the tool, at the program's torque limits | 16.3 MPa (8.9) | 3.12 | 2.38 | 2.15 |
| Falls parked or reaching, default contacts | 28.3 MPa (16.7) | 1.80 | 1.41 | 1.37 |
| Falls from the walking posture, default contacts | 18.3 MPa (10.6) | 2.72 | 1.64 | 1.53 |
| Falls parked or reaching, stiffer contacts | 32.2 MPa (22.7) | 1.20 | 0.81 | 0.74 |
| Falls from the walking posture, stiffer contacts | 38.9 MPa (23.1) | 1.31 | 1.04 | 0.97 |

- **The falls in this table are lower than above** because they are read at one cube, beside a corner. They are kept to compare with the earlier mounts.
- **Held still**, the mount carries at most 1.2 MPa. That is low enough that slow creep of PLA should not matter at room temperature (see sources).
- **Walking** shakes the arm at its carry posture, and [that tires the mount](#walking-tires-it). By this table's own measure, a bounce of ±2.6 g at every step, on top of the arm's weight, would reach the fatigue design stress for two million cycles.
- **The neck screws** are judged with the [saddle](SOCKET_LOADS.md). The screw table in the output files leaves it out and puts the whole load on the screws alone.
- **The yaw servo's four screws,** two from above and two from below. The table in the output files lets each pair hold the servo alone. The lower pair would then see 111 N in use, 285 N in a stalled push and 496 N in a default fall, against a computed strength of 615 N, of which the allowance is half. The upper pair would see 118, 263 and 461 N, against 540 N. So either pair alone would come through a default fall, though past its allowance. In a harder fall neither would (1261 N and 1121 N). In the part the two pairs share the load, and the holder's walls take much of it, which the bound leaves out. A fall can still pull these screws, so they are looked at after one.
- **After a hard fall** the first places a crack would show are the rear upper edge of the holder (x −65 mm, z 175 mm in the trunk frame), the corners of the servo's opening beside its four screws (x −30 mm, z 143 mm, and x −34 mm, z 174 mm), the plug round the front neck screws (x 10 mm, z 63 mm) and the sides of the upright where the saddle leaves it (x −20 mm, z 86 mm). The same falls put several times the stall torque through the arm servos' gears, so a fall is a risk to the whole arm.

## What was changed on 2026-12-25

First the mount took over [the structure of the SO-101's own base](README.md#the-originals-structure-carried-over): all four of the yaw servo's screws, the whole holder with its rear wall, and an upright shaped like the originals' bodies. That was the 80.4 g mount. Then it was made stronger for falls. The original structures stayed:

- **The upright stands 6 mm deeper** at the neck, its front at x −30 mm in place of −36 mm, and the bracket under the servo's tail runs out onto its slope.
- **The holder's walls are backed.** A lining fills the 1.8 mm beside the servo, and a web under each wall carries it into the collar.
- **The way in for the servo has round corners,** in the rear wall's window as well. The sharp ones were the weakest places above the foot.
- **The saddle is thicker and wider.** Its underside is rounded at 9 mm and 8 mm where it leaves the plug and where it runs over the block. The hook is 7 mm thick in place of 5.5 mm, with a rounded root and two ribs of 8 mm, and the saddle is 34 mm wide.
- **Two pads on the plug** fill recesses of the socket's side walls, so that a sideways fall presses on plastic there and not only on the screws.
- **Fourteen pairs of solid zones** ([BUILD.md](BUILD.md#printing)) stand where the falls pull the layers hardest and where walking tires them first, in place of five. The tenth to the thirteenth came on 2026-12-26. The tenth is in the plug's front corners, where the two pads begin at a sharp step and only the skin tied them to the plug. Of the ten weakest ordinary falls there the lowest factor went from 1.25 to 3.21. The sliced corners print full. The other three are at the [holder's upper edges](#walking-tires-it). The fourteenth, a day later, is round the screws of the trunk's [two brackets](TRUNK_BRACKETS.md).
- **The servo lies on the plastic.** In the 80.4 g mount the way in was cut 0.25 mm to 0.45 mm clear of the servo's faces at its four screws, and further beside them, so the screws would have pulled it against air. Now the lower two pull it onto the shelf, the bridge above it leaves at most 0.2 mm, and a test measures both round every screw.
- **The print settings stay:** three walls, four end layers, 12 % infill. The mount is 10.8 g heavier than the 80.4 g one, and the robot keeps every balance check ([replay](PRINT_REPLAY.md)).

**What was tried and dropped:** a 95.1 g version was no stronger where it counts and cost target 60 with the Pi's own weight. A 12 mm radius under the saddle came within 0.04 mm of the trunk.

## What was changed on 2026-12-23

The mount before had a factor of 0.72 across the layers in a default fall and 0.36 in a stiffer one, and its screws were far over their allowance.

- **A saddle** behind the socket lies on the solid block of the trunk and hooks down behind it. It takes the load off the neck screws ([SOCKET_LOADS.md](SOCKET_LOADS.md)).
- **The upright widens slowly.** The step above the socket walls became a flare from 31.8 mm to 48 mm over the whole height. The layers lie square to that step, and a fall pulled them apart there.
- **The fillets behind the servo** run down to the block behind its tail.
- **Four pairs of solid zones** sat where the layers were still pulled hardest: beside the servo's tail, at the back of the socket's upper edge, at the front ends of the holder's walls and at the holder's upper edge. They are modifier volumes in the [print project](BUILD.md#printing), so nobody has to set them.
- **Four solid layers at each end** and 12 % infill, with the three walls as before. A lighter infill of 8 % was tried and dropped: in a quick trial the default fall factor fell to about 0.76.

## How it was computed

- **The falls.** [`fine_strength.py`](fine_strength.py) solves the mount on 0.5 mm, 0.375 mm and 0.3 mm cubes with its own solver in C ([`fine_solver.c`](fine_solver.c)), checked against the study's. The mesh, the wall, the infill, the zones, the loads and the strengths are those below. Then the stress is averaged over the plastic in a ball round points near the surface and compared with the strength. The length of the material is (K / strength)² / π, or 0.6 mm, with K 1.18 MPa√m between the layers, from the weakest bond between PLA layers that was found measured ([sources](#sources)); along the layers PLA is tougher and the length would be longer. The published method reads the stress half that length ahead of a corner. The ball's radius is three quarters of the length, 0.45 mm, because with that it reads the same or a little more beside a crack ([test](tests/test_fine_strength.py)). Only balls that are at least 30 % plastic are judged. A flat face fills a ball by half and a square outer edge by a quarter, and an emptier ball would be a single cube again. Two parts are judged, each with the loads that belong to it: above z 92 mm the plug is held fast; below z 118 mm the socket and the saddle press on the mount and the screws yield at their allowance, as in [`saddle_loads.py`](saddle_loads.py), and there a squeeze across the layers does not count as pulling them apart.
- **Mesh of `strength.py`.** As [`stiffness.py`](stiffness.py): cubes of 1 mm or 0.75 mm, each averaged from 27 cells, a 1.35 mm wall of solid PLA (3000 MPa; three walls of 0.45 mm, `params.part_wall_mm`), 12 % infill inside and the solid zones of `params.MOUNT_ZONES_MM`, clamped below z 70 mm where the plug sits in the socket. The saddle's contact is left out here, so the plug takes the whole load; [`saddle_loads.py`](saddle_loads.py) judges the lower part with the saddle in contact. It is loaded through the plastic within 2 mm of the yaw servo's box. Stress is read in the wall cubes above the plug, at each cube's centre, as solid PLA strained as the cube is.
- **The cautious model.** `--layers` counts the 1.35 mm perimeters and the 0.8 mm of solid end layers apart, as [the stiffness study](LINK_STIFFNESS.md) does. The thicknesses are then not whole cells, and some cubes at the inner edge of a wall hold a sliver of it. Such a cube strains as the infill in it does, so cubes with less than a tenth of wall are not read. The factor of a single cube depends on that choice. Reading every cube (`--sliver 0`) the default falls give [1.26](strength_layers_all.txt), against 1.37 with the choice above. Leaving out those with less than a third of wall (`--sliver 0.3333`) they give [1.37](strength_layers_third.txt) again. But that also drops cubes at the outer surface that are solid and lie only partly inside the part, so it is no better estimate. In the stiffer falls the three choices give 0.56, 0.74 and 0.91.
- **Layers.** The mount prints on its side ([BUILD.md](BUILD.md#printing)), so its layers are planes of constant y. Across them, the normal stress σyy and the shear on those planes are combined against 27.0 MPa and 27.0/√3 MPa; along them, von Mises against 50.8 MPa.
- **Gravity.** Everything the mount carries in [`robot.xml`](robot.xml) (582 g), the yaw servo, and 100 g at the gripper, in every reached posture of `targets.csv`, `pickup.csv`, the fold path, park and overhead, with the trunk tilted as each posture has it (up to 58.5°).
- **Stalled push.** At each target, 3000 directions of push at the tool, each as strong as the joint torque limits in `robot/soduck/data/torque_limits.json` allow (1.91 N m at 100 %) and at most the robot's weight; the 30 with the largest moment at the seat.
- **Falls.** [`spikes/falls/falls.py`](../spikes/falls/falls.py) rerun as it stands with the robot as now modelled (48 falls, 16 of them from the walking posture), recording the force and moment the trunk puts into the mount at every step. The [full history check](FALL_HISTORY.md) takes the convex hull of the six load components to find peak stresses. Screw loads use every sample.
- **Screws.** Each screw bound puts the whole load on the screws, as a bolt group, and none on the plug bearing in the socket. The capacities are half of: an M2 thread formed 4.9 mm deep sheared across the layers; the 1.05 mm of plastic behind the rear neck holes torn out along the layers; an M2 head punching across the layers through the plastic under it, which the servo's way in leaves 2.9 mm thick at the yaw servo's upper screws and 3.3 mm at its lower ones, each the mean round the head's edge.
- **Weight.** The mount's mass and centre are those of the sliced print project, and the support margin of every stored motion and target is replayed with them ([replay](PRINT_REPLAY.md#the-chosen-profile)).

```sh
python hollow/fine_strength.py     # about two hours, with 15 GB of memory to itself
python hollow/strength.py
python hollow/strength.py --element 0.75 --carry --out hollow/strength_075.txt
python hollow/strength.py --element 0.75 --carry --layers --out hollow/strength_layers.txt
python hollow/strength.py --element 0.75 --carry --layers --sliver 0 --out hollow/strength_layers_all.txt
python hollow/strength.py --element 0.75 --carry --layers --sliver 0.3333 --out hollow/strength_layers_third.txt
python hollow/saddle_loads.py
```

## Sources

- Critical distances: Taylor, "The theory of critical distances", Engineering Fracture Mechanics 75 (2008) 1696–1705; on printed PLA pulled along its layers: Ahmed and Susmel, "Static assessment of plain/notched polylactide (PLA) 3D-printed with different infill levels", Fatigue & Fracture of Engineering Materials & Structures 42 (2019) 883–904, right to about 20 % with a toughness of 3.7 MPa√m along the layers.
- Toughness between PLA layers: Bolat and Eker, Frontiers in Materials 13 (2026), [doi 10.3389/fmats.2026.2049073](https://doi.org/10.3389/fmats.2026.2049073), 1.18 ± 0.32 MPa√m by compact tension and 1.73 ± 0.17 by bending, on PLA+ parts of 50 % infill. A test study with double cantilever beams, International Journal of Advanced Manufacturing Technology (2023), [doi 10.1007/s00170-023-12223-1](https://doi.org/10.1007/s00170-023-12223-1), gives 0.74 to 3.9 kJ/m², or 1.6 MPa√m and more at 3000 MPa.
- Strength of printed PLA: Prusa Research, Prusament PLA technical data sheet: tensile yield 50.8 MPa along the layers (XY), 27.0 MPa across them (Z).
- Fatigue: Ezeh and Susmel, "Fatigue strength of additively manufactured polylactide (PLA): effect of raster angle and non-zero mean stresses", International Journal of Fatigue 126 (2019) 319–326. Their design curve goes by the largest stress of a cycle, which takes the mean in: 0.1 of the tensile strength (42.6 MPa) at two million cycles, with an inverse slope of 5.5, and more than nine in ten samples outlast it. On notched samples: Ezeh and Susmel, "On the notch fatigue strength of additively manufactured polylactide (PLA)", International Journal of Fatigue 136 (2020) 105583, where critical distances hold with a length of 16.4 N^−0.242 mm for N cycles. Across the layers it is scaled here by the ratio of the yield strengths, an assumption.
- Creep: Waseem et al., Polymers 12 (2020) 2962, printed PLA held at 15 MPa ruptured within 1.2 to 2.3 hours at room temperature; Doğan, Strojniški vestnik 68 (2022) 451–460, ruptures at 60 °C even at 10 MPa. The mount's 1.2 MPa held load is less than a tenth of the first. The mount sits beside the yaw servo; PLA softens from about 55 °C.

## Limits

- **The averaged factor is an estimate, not a proof.** The method was right to about 20 % on printed PLA pulled along its layers. No test of it across the layers was found, and across them is where most of these factors are lowest. The length rests on the weakest bond that was found measured, on parts of half infill, by a test whose authors call the values conditional. Other tests give 1.6 MPa√m and more, a longer length and a higher factor. The theory wants a part much thicker than the length, and the wall here is 1.35 mm. The ball is this study's own form of the method. Beside a crack it reads what the published one reads, or up to 3 % more stress, on the cubes that the falls all round are judged on. A harder fall's factor lies inside these uncertainties.
- **How the servo is held sets the stress close round its screws.** In the figures above its load is spread over all plastic within 2 mm of its box. A real servo presses on the shelf and hangs on its four screws where it pulls away. So the falls were run once more with the servo as a rigid box clamped at its four screws and nowhere else, which is the other extreme (cautious model, 0.5 mm cubes). More than 4 mm from the screws the lowest factors are 2.20 in the default falls and 1.15 in the harder ones. At the screws they are 1.03 and 0.75: if the screws had to carry a hard fall alone, the plastic under them could crack. The lining and the shelf take part of that load in the part.
- **Overtightened screws are not a fall's only danger.** The servo's opening is 0.2 mm higher than the servo. Drawing that shut would pull 295 N on each upper screw, with a factor of 0.57 in the plastic before any load. So the upper two are turned only until their heads touch ([BUILD.md](BUILD.md#assembly) step 2).
- The mesh treats the printed wall as solid PLA and the infill as a uniform softer core. Layer bonding and voids are not modelled, and the corner radii are those of the model; a printed fillet on its side is stepped by the layers. A slicer lays three perimeters as three lines; the model takes them as one 1.35 mm wall on every surface.
- The accuracy budget of [`spikes/accuracy`](../spikes/accuracy/REPORT.md) was run again on 2026-12-25 with this mount (see that report).
- Strength figures are the data sheet's, for one filament and its test prints; others differ.
- The motion factor of 2 is assumed, not measured.
- The falls are the spike's, from standing, in twelve directions, three stances and three stiffnesses of the contact. How hard a real fall is depends on the floor. A fall while walking, down a step, or onto the arm's own body is not among them.

# Record: the mount before 2026-12-23

The sections below describe the 75.1 g mount with three walls and 15 % infill, and the steps that led to it. Their figures are of that mount.

### The answer then

**The 75.1 g mount has a simulated strength factor across the layers of 1.33 under a stalled push and 0.72 in a fall with default contacts on the fine mesh.** A factor of 0.72 means the model predicts local yielding. The coarser mesh gives 1.03 for the same fall case. The [print profile comparison](MOUNT_PROFILES.md) uses the revised motions from #74. The earlier [weight limit](#why-not-1) applied to the original paths. The most stressed place in a fall is where the collar's floor meets the back of the upright, on either side of the servo's tail (x −37.4 mm, y ±20 mm, z 145 mm in the trunk frame).

| Load | Stress at the worst place (99.9th pct) | Factor along the layers | Factor across the layers |
| --- | --- | --- | --- |
| Gravity, worst reached posture, 100 g in the gripper | 5.0 MPa (3.1) | 8.1 | 4.8 |
| The same × 2, for motion | 9.9 MPa (6.2) | 4.1 | 2.4 |
| Gravity and a stalled push at the tool, at the program's torque limits | 26.8 MPa (13.4) | 1.88 | 1.33 |
| Falls of [`spikes/falls`](../spikes/falls/REPORT.md), default contacts | 53.5 MPa (28.1) | 0.95 | 0.72 |
| Falls, stiffer contacts | 74.3 MPa (36.8) | 0.50 | 0.36 |

A factor is the strength divided by the stress at the most stressed cube of the mesh; below 1, the plastic yields there. These are with 0.75 mm cubes, the more cautious mesh; with 1 mm cubes the falls with the default contacts give 1.03 across the layers ([below](#before-and-after)).

- **Held still**, the mount carries at most 1.6 MPa (the parked arm, empty or with 100 g). That is low enough that slow creep of PLA should not matter at room temperature (see sources).
- **Walking** shakes the parked arm. A bounce of ±2.3 g at every step would reach the fatigue design limit across the layers for two million cycles; ±2.7 g along them (±1.5 g and ±2.0 g before 2026-12-15).
- **Away from the corners** the mount is lightly loaded. In the worst posture 99.9 % of the wall stays below 3.1 MPa. As a cross-check, a beam calculation of six cross-sections of the upright (z 76 to 120 mm, done by hand for this record, not in the script, on the mount of 2026-12-13 with two walls) gave 0.7 to 1.4 MPa where the mesh's highest wall stress in the same slices was 1.6 to 2.4 MPa: the mesh is the more cautious of the two.
- **The screws** stand the arm in use. With the whole load on the screws alone, the neck screws see at most 88 N of shear and the shelf screws 109 N of pull, against capacities of 151 N and 270 N (half of what each is computed to carry). A full-torque push takes the same bound just past those capacities (239 N and 283 N), though under the full computed strengths (302 N and 540 N), and falls take it well past (461 N and 511 N with the default contacts, 652 N and 1236 N with the stiffer ones). Three walls do not change these: the screws' loads come from the robot, and their capacities from the plastic round each screw, which the change leaves as it was. In the real part the plug also bears on the socket's walls, which the bound leaves out, so the screws are the place to look after a hard push or a fall.

The same falls put 3 to 6 times the stall torque through the arm servos' gears with the default contacts, so a fall is a risk to the whole arm, not only the mount. After a fall, the back of the collar beside the servo's tail and the roots of the holder's walls are the first places a crack in the mount would show.

## The change of 2026-12-15

Rounding the corners on 2026-12-14 left a fall at 0.53 on the finer mesh, with the peak at the roots of the holder's walls. Four changes were made, each checked by the same script ([`cad/parts.py`](cad/parts.py), [`cad/params.py`](cad/params.py)):

- **The collar fills behind each holder wall** right up to the wall's inside face (14.3 mm from the middle instead of 17.6 mm), so the wall's root is backed over its whole thickness.
- **The neck behind the servo is rounded at 6 mm** where it meets the collar's inside faces (3 mm before), which leaves 1.2 mm to the servo's tail.
- **Three more inside corners are rounded or filled:** a block behind the servo's tail fills from the shelf up to the collar (1.3 mm thick, as much as the servo's 0.7 mm clearance allows); the corners where the shelf's sides meet the upright's front face are rounded at 3 mm; and the step where the upright widens above the socket is rounded at 4 mm.
- **The mount is printed with three walls (1.35 mm)** instead of two, at the same 15 % infill. The two links keep two walls.

The geometry alone added 0.2 g and took the fall from 0.53 to 0.54: it moved the peak rather than lowering it. The third wall added 14.5 g and took the fall to 0.72, and the full-torque push from 1.01 to 1.33. The block behind the tail was checked with three walls by leaving it out: the fall stayed at 0.74 in that comparison and the push fell from 1.34 to 1.26, so the block stays.

The mount weighs 75.1 g as printed (60.4 g before), and the robot 2.168 kg in the model (2.153 kg). The seat turns 0.259° per N m instead of 0.370°, and the tool moves 3.47 mm instead of 4.80 mm in the stiffness check ([README](README.md#stiffness)). The servo still fits, every moving clearance holds (`tests/test_neck_mount.py`), the targets keep all 85 covered postures with the smallest support margin 5.87 mm at target 75, and all 41,319 postures of the stored motions replay within their checks.

## Why not 1

The weight comparisons below describe the paths used for this strength study. The [later support replay](../spikes/handoff/REPORT.md) changes six motions at the same 75.1 g mount weight. It does not qualify a heavier mount or change the strength results.

In the original comparison, adding plastic at the mount’s centre moved the robot’s centre of mass backwards. The original walking motion to target 83 was closest to its limit. At 75.1 g it ended with a support margin of 5.01 mm, against the 5 mm minimum. At about 76 g it fell below the minimum, although the 85 targets alone would tolerate about 30 g.

What was tried, with 0.75 mm cubes and the falls with the default contacts (factor across the layers, the lower one):

| Mount | Mass | Fall | Push | Why it was not kept |
| --- | --- | --- | --- | --- |
| Rounded corners, 2026-12-14 | 60.4 g | 0.53 | 1.01 | |
| The geometry above, two walls | 60.6 g | 0.54 | 1.03 | the peak moved, the factor stayed |
| The same, three walls (as kept) | 75.1 g | 0.72 | 1.33 | |
| Three walls, 17 % infill | 78.3 g | 0.77 | | target 83's walking motion ends at 4.99 mm |
| Holder walls clad on their outsides, two walls | 91.9 g | 0.99 | | the forearm touched the cladding in one stored motion, and four stored postures lost their margin |
| A strip of cladding below the forearm's path | 77.3 g | 0.78 | | the peak moved to the strip's end |
| Solid infill in the most stressed places, two walls | 76.1 g | 0.79 | 1.46 | over the weight, and solid zones need slicer modifiers |
| The whole collar and neck solid, two walls | 106.6 g | 1.03 | 1.91 | far over the weight |

The solid collar shows where the remaining limit sits: with the whole of it solid, the peak is still the block behind the servo's tail, which the servo's tail leaves 1.3 mm thick. Every other place reached 1 at 76 g with solid infill.

Three things would close the gap; none was done here:

- **Increase support margin.** The revised motions now do this. The following estimates use the original path. Each tenth of a millimetre of margin there frees about 15 g at the mount's centre, so a margin of 5.2 mm would allow the solid zones of the table (they end the motion at 4.90 mm), which took every place but the block past 1.
- **Reshape the place behind the servo's tail**, for instance by letting the shelf carry the servo a little further forward, so the block there can be thicker than 1.3 mm.
- **Soften the falls themselves.** The factor is set by how hard the trunk lands; a bumper on the trunk's back corners, or a fall that the walking program turns into a sit, would lower the load on everything at once. A stronger filament or better layer bonding would also raise the strength across the layers, which every fall case is limited by.

A drop test of a printed mount on the owner's robot is the only way to know how a real fall compares; it is a recommendation, not a step of this work.

## Before and after

The lower of the two factors, along or across the layers (across in every case below):

| Load | 1 mm cubes, 2026-12-14 | 1 mm cubes, now | 0.75 mm cubes, 2026-12-14 | 0.75 mm cubes, now |
| --- | --- | --- | --- | --- |
| Gravity × 2 | 2.8 | 3.87 | 2.11 | 2.39 |
| Gravity and a stalled push | 1.25 | 1.58 | 1.01 | 1.33 |
| Falls, default contacts | 0.78 | 1.03 | 0.53 | 0.72 |
| Falls, stiffer contacts | 0.29 | 0.37 | 0.27 | 0.36 |

The two meshes no longer peak at the same place. On the 0.75 mm mesh the loads peak at the back of the collar beside the servo's tail, and the falls with stiffer contacts at the root of a holder wall; on the 1 mm mesh every load peaks at [-26.5, 16.5, 123.5], where the bracket's front face stands about 0.8 mm proud of the sloped upright, just below the lower end of the shelf-corner fillet (z 124). That edge may be a meshing effect of the coarser cubes rather than a weak place, and it has not been rounded. A finer mesh resolves the small corners better, so the 0.75 mm figures are the ones to plan by; the 1 mm figures are the ones the rest of the repository's checks use, and they put the fall just above 1. The 2026-12-13 mount with sharp corners gave 0.37 for a fall on the finer mesh.

## Cables and the stored walking motions

The original strength study replayed the stored motions without the cables on the arm, by the rule that cables join the model only above 6.5 g per metre ([`spikes/cables`](../spikes/cables/cables.json) gives 6 g per metre, 9.6 g on the arm). With that 9.6 g split between the plugs, three walking motions already ended under the 5 mm support margin with the 60.4 g mount: to target 83 at 4.38 mm, to 94 at 4.48 mm and to 37 at 4.81 mm. With the 75.1 g mount the original closed-jaw paths reached minima of 4.29, 4.49 and 4.69 mm. The 85 targets themselves keep their margin with the cables: 5.26 mm with the lighter slicer profile of [BUILD.md](BUILD.md#printing). The [revised export](../spikes/handoff/REPORT.md) gives closed-jaw minima of 6.36, 6.16 and 6.37 mm on those three paths with the six leads.
