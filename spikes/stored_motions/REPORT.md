# Stored motions for both stances: results of the search

Written 2026-12-10 for package 7.6 of [DESIGN.md](../../DESIGN.md), and again on 2026-12-23 for the stance in which the first walk's policy stops. **Simulation only. No SO-Duck has been built**, and nothing here was tried on a robot. The numbers come from [search.txt](search.txt), the printout of the programs in this folder, and from `stored.json`. The [README](README.md) says what the search does and how to run it again. The search of 2026-12-10, from upstream's standing posture, is in this file's history.

## The answer

| | Study's stance | Walking stance |
|---|---|---|
| Feet | 184 mm apart, each turned out 10° | as the policy leaves them, 185 mm apart, the toes turned in by 25° in all |
| Hub's support margin, bare | 16.9 mm | 25.6 mm |
| Targets with a posture and a checked path | 78 of 96 | 78 of 96 |
| Of them the robot stays on its feet for, and the program offers | 58 | 57 |
| Overhead, park | both stored | both stored |
| Pickup | stored, with its way back | not at this stance |
| Feet tolerance | 2 mm and 1° | 10 mm and 5° |

- **Every target that has a posture has a path.** None was dropped for want of one.
- **5 mm of support was not enough.** The search asks for it on rigid legs. The leg servos give way, and on legs that do, many of the far reaches tipped the robot over. See [below](#staying-on-its-feet). What still tips is not offered.
- **The walking hub is where the policy stops,** with the trunk level. The policy itself stands leaning 15° to the left. From there its feet read 17.7 mm and 4.8° off the hub, so that stand has a tolerance of its own, 8 mm and 4°, and the legs move to the hub before the arm does anything.
- **The exported file passes the checks again.** `replay.py` gave every posture of `robot/soduck/data/motions.json`, as rounded, the full check: 29,605 of 29,605 passed. The replay was run on every motion with the shapes of the parts of 2026-12-23, and again on the study's park, which changed afterwards. On 2026-12-24 two reaches, 50 and 53 at the walking stance, were taken out. The 29,021 postures left are the same to the last digit, so it was not run again then. With the parts of 2026-12-25 it was run on both stances again: 29,941 of 29,941 checks passed, with the pickup's way back and the hubs counted too. On 2026-12-26 75 was taken out at the study's stance. The 28,773 postures left are the same to the last digit. On the parts of 2026-12-27 it was run on the motions of now, 28,959 postures: 29,873 of 29,873 checks passed.
- **At least 5 mm of support in all eleven layouts of the equipment,** as stored and as played: [equipment replay](../handoff/REPORT.md).

## Staying on its feet

[`reach.py`](../walking/reach.py) plays every stored motion as the program does, on legs with the servos' own stiffness: out, two seconds there, and back. It runs without the policy. At the walking stance it starts where the policy stops, and settles to the hub first. A reach counts as tipping over when the trunk leans 10° away from where its stored posture has it. Nine robots decide: the nominal one, a floor with friction 0.5, an arm 10 % heavier, a low battery, a mount that gives way, and four with every fault at once.

| Reaches that tip over on any of the nine | Study's stance | Walking stance |
|---|---|---|
| The search's own postures, at the 30°/s of the study | 27 of 80 | 44 of 79 |
| After [`firmer.py`](firmer.py), which looks for more support | 30 of 80 | 24 of 79 |
| The same at 12°/s | 18 of 80 | 13 of 79 |
| The same on the final parts, with the settle from the policy's stand first | 19 of 80 | 19 of 79 |
| **Offered: the rest, at 12°/s** | **0 of 61** | **0 of 59** |

- **What `firmer.py` does.** For each reach that tips over it looks for another posture with the tool in the same place and 9 to 24 mm of support, gives it the search's own exact checks, and searches its path from the hub again. It found one for 54 of 71.
- **Two more on 2026-12-27.** With the stronger forearm, shoulder part and brackets, 33 g heavier in all, 24 and 56 at the walking stance each tipped one of the nine over, 56 only with the feet as a person sets them down. Both had 15 mm of support or more on their path and had never needed `firmer.py`. It found postures with 24 mm for both, the tool within 0.02 mm and 0.05° of where it was, and both stay up on all nine. So nothing more is left out.
- **Four ways and one end, the same day.** On that heavier arm the ways to 66 and 76 at the study's stance and to 76 and 84 at the walking stance loaded the shoulder servo 0.2 to 0.9 % beyond the limit. `firmer.py --overloaded` found another way for each, with the same end. Target 11 at the study's stance ended 4.92 mm from the gripper, now that the forearm is thicker there; its end moved by 0.2°, to 5 mm. The last 1.2 g inside the forearm then took the pickup's way 0.1 % beyond the shoulder's limit. A new way for it tipped one of the nine robots over, so the two corners of the old one moved by up to 2° instead, and all nine stay up. All 58 and 57 targets stay, and `replay.py` passes every posture of the file on the last weights: 29,873, none failing.
- **Four more on 2026-12-28.** Targets 22, 26, 41 and 84 at the walking stance stayed up on the nine robots, and had never needed `firmer.py`. On [made-up Ducks as stage 3 leaves them](../walking/REPORT.md#reaching) 41 tipped four of twenty over, 22 and 26 one each, and 84 one before the hips were levelled. `firmer.py` found postures with 24 mm of support for all four, the tool within 0.01 mm and 0.01° of its place. Their ways pass the exact replay: 936 postures, none failing.
- **Left out of the export:** 10, 17, 25, 33, 38, 54, 58, 65, 67, 68, 70, 73, 75, 82, 84, 86, 87, 88, 90 and 94 at the study's stance; 07, 08, 15, 17, 21, 30, 40, 43, 50, 53, 55, 61, 62, 63, 67, 70, 71, 73, 77, 85 and 94 at the walking stance. Each of them but 50, 53 and the study's 75 tipped one of the nine robots over in at least one of the last two runs. Walking 62 did so only on the parts before, on which the robot weighed 1.5 g less, and stays out for that. **50 and 53** stay up from where the policy stops. But stage 4 starts with a person setting the feet down at the hub, and from there both tipped one robot over, the one with every fault at once and half the twist in its soles (`reach.py --set-down`). **75 at the study's stance** stayed up until the final neck mount, which is 9 g heavier. With it two of the four robots with every fault at once lean more than 10° once the arm is there. `firmer.py` had found no posture for it with more than 9 mm of support. At the walking stance it has 22 mm and stays. `stored.json` keeps them all, and [`support_fit.json`](support_fit.json) names those left out.
- **Why 12°/s.** A leg's goal is corrected with a time constant of 0.7 s. A quicker correction lets a robot with every fault at once swing into a fall, a slower one lags behind the reach. So a slower arm is what helps: the lean about halves. Every reach, the parks and their ways back play at 12°/s; the pickup and the move between the hubs keep 30°/s. Free control moves no joint faster than 12°/s either, keeps 34 mm of support to the front and 16 mm to the other sides, and starts only near a level trunk ([walking report](../walking/REPORT.md#free-control)).
- **The first row counts seven of the nine robots,** without the two whose ankles are twisted against each other; the rows below it count all nine. Those two have their ankles 0.5° off in opposite directions. With twice that, 6 of the 61 motions then offered at the walking stance tip one of the two over, and the other leans over before it reaches, in this replay without a policy; at the study's stance 18 of 62 tip a robot over, its park among them. So the feet have to stand flat: with soles twisted by 2° against each other the study's stance has little left to stand on. [Stage 3](../../BRINGUP.md#stage-3-the-whole-robot-on-its-stand) shows that twist, and stage 4 starts with the reaches that have the most support, on the tether.

## Study's stance

- **Postures.** As stored by the study, 91 targets are reached and 85 are within the shoulder load limit. Of these 85, 12 lie beyond the angle at which the wrist link and the gripper meet, and 26 more keep less than 5 mm between the arm's own bodies. These 38 were searched again, 128 starts each; 31 have a posture that passes. That makes 78: 55 of the 64 front targets and 23 of the 32 broad ones.
- **Paths.** 73 are direct and five go through one waypoint: 65, 66, 67, 76 and 94. Each is sampled at most 0.5° apart at every joint, 127 to 396 samples.
- **Overhead:** direct, 141 samples. **Park:** direct, 89 samples, margin 5.7 mm bare. With the equipment on, the shoulder yaw swings 5° on the way down to keep the 5 mm. On legs that give way that park still tipped the robot over on seven of the nine robots. So the export leans the trunk forward under the parked arm, by 7° at the hips, which leaves 15 mm, and it plays at 12°/s: it stays up on all nine.
- **Pickup.** From the hub through two waypoints to above the cube, then the clip, joined at 0.5°: 916 samples, margin 16.9 mm. The jaw opens to 60° above the cube and closes to 3.3°. The way back, the same postures with the jaw held at 3.3°, passes every check.
- **No posture, 18 targets:**

  | Targets | Why |
  |---|---|
  | 5, 18, 21, 50, 53 and 60 | Over the shoulder load limit; the study does not count them either |
  | 64, 74, 78, 89 and 93 | No posture passes at this stance; the study does not reach them either |
  | 3, 63, 83 and 91 | As stored it keeps less than 5 mm between the arm's own bodies; searched again, and no other posture passes every rule |
  | 12, 81 and 95 | As stored it lies beyond the angle at which the links at wrist_roll meet, where no path from the hub reaches it; searched again, and no other posture passes every rule |

  The last two rows are the 7 of the study's 85 that this search does not store.

## Walking stance

- **Legs.** The ten angles of the policy's stand ([clearance](../walking/REPORT.md#where-it-stops)), flattened: both soles on one floor and the trunk level.
- **Postures.** All 96 targets were searched, 128 starts each. 78 have a posture that passes: 59 of the 64 front targets and 19 of the 32 broad ones.
- **Paths.** 72 are direct, five go through one waypoint, 8, 73, 76, 84 and 94, and 66 through two. 126 to 556 samples.
- **Overhead:** direct, 141 samples. **Park:** direct, 89 samples, margin 15.3 mm.
- **No posture, 18 targets:** 5, 18, 25, 54, 60, 64, 65, 68, 74, 78, 81, 83, 87, 89, 90, 91, 93 and 95.

72 targets have a posture at both stances and 84 at one or the other. Only at the study's stance: 25, 54, 65, 68, 87 and 90. Only at the walking stance: 3, 12, 21, 50, 53 and 63.

## Feet tolerance

The program reads where the right sole is against the left from the leg angles, and takes a stance when that reading is within the tolerance of the hub's. A level is tried with legs that read that offset, in eight directions and both turns. Three things must pass there: standing, the legs' move to the hub, and the park from there. The smallest support margin over the three, on the final parts:

| Reading off by | Study's stance | Walking stance | Around the policy's stand |
|---|---|---|---|
| 1 mm, 0.5° | passes, 5.4 mm | passes, 15.0 mm | passes, 19.6 mm |
| 2 mm, 1° | passes, 5.2 mm | passes, 14.8 mm | passes, 19.3 mm |
| 3 mm, 2° | park fails, 4.7 mm | passes, 14.4 mm | passes, 18.6 mm |
| 5 mm, 3° | park fails, 4.2 mm | passes, 14.0 mm | passes, 18.0 mm |
| 8 mm, 4° | park fails, 3.7 mm | passes, 13.7 mm | passes, 17.5 mm |
| 10 mm, 5° | park fails, 3.2 mm | passes, 13.3 mm | park and standing fail |

- **Chosen:** the largest level before the first that fails. Nothing larger than 10 mm and 5° was tried.
- **At the study's stance the park decides.** Its margin with the feet at the hub's is 5.7 mm, and the rule is 5 mm.
- **What the reading does not see.** Both legs bent alike read as no offset at all. A stance that reads inside the tolerance with its legs further from the hub's than the states tried was not tried. The README lists it under "Inputs still open".

## The move between the hubs

49 samples, with the robot lifted off the floor. Every one is clear. The way back is the same postures in reverse. A move stopped half way goes on, or back, along these same samples, again only with the robot lifted (`robot/README.md`).

## Time and memory

- The search: 74 minutes with a process for each stance, 114,860 postures given the full check, 2.8 GB for a process.
- `firmer.py`: 35 minutes on four processes for 71 reaches. `reach.py`: 15 minutes for both stances and nine robots.
- The replay of the exported file: 39 minutes on one process.

## What this does not show

- **Nothing about hardware.** Backlash, foot placement and the printed parts' flex are the accuracy budget's business.
- **The cube is not in the model.** The way back from the pickup is checked with the jaw at 3.3° only.
- **The feet tolerance covers the cases named above**, not stored targets reached with the feet off: a stored motion starts only from the hub, after the legs have settled.
- **A second search on the final parts.** It ran on the parts before. On the final ones, whose joints sit in the same places, every stored posture was given the exact check again. The targets without a posture were not searched again. `stored.json` names its inputs by checksum: its `hollow/robot.xml` is that of 2026-12-15 (`d99363e`), and its `search.py` was still changed before it was committed, so no commit has exactly that file. What stands for the result is the replay, not the search.
- **No test runs the search.** `robot/tests/test_motions_file.py` checks the exported file: its counts, steps, limits, timing, and that every target is stored or listed with a reason.

`python robot/tools/check_stance.py` compares ten leg angles with both hubs by the program's own code. Upstream's initial pose stands in neither, and the program refuses to change from Walk to Arm there.
