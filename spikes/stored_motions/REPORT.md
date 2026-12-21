# Stored motions for both stances: results of the search

Written 2026-12-10 for package 7.6 of [DESIGN.md](../../DESIGN.md). **Simulation only. No SO-Duck has been built**, and nothing here was tried on a robot. The numbers come from `search.py` in this folder, run in full; its printout is [search.txt](search.txt) and its result is `stored.json`. This file is written from those two. The [README](README.md) says what the search does and what two reviews corrected before this run.

The figures below describe the original search. The [equipment replay](../handoff/REPORT.md) documents the later changes to six exported paths, their jaw ranges and the rounded playback check. The search inputs, target counts, hub and pad postures are unchanged.

## The answer

| | Study's stance | Walking stance |
|---|---|---|
| Feet | 184 mm apart, each turned out 10° | parallel, 181 mm apart |
| Hub's support margin | 16.9 mm | 24.9 mm |
| Targets with a posture that passes every rule | 78 of 96 | 75 of 96 |
| Of them with a checked path from the hub | 78 | 75 |
| Overhead, park | both stored | both stored |
| Pickup | stored, with its way back | not at this stance |
| Feet tolerance | 2 mm and 1° | 10 mm and 5° |

- **Every target that has a posture has a path.** No target was dropped for want of one.
- **The study's own count holds:** the postures as stored give 91 reached and 85 within the shoulder load limit. This search asks more of a stored posture, and 78 of the 85 pass.
- **69 targets are stored at both stances, 84 at one or the other.** Only at the study's stance: 8, 35, 54, 56, 65, 66, 68, 70 and 90. Only at the walking stance: 3, 12, 50, 78, 81 and 83.
- **The exported file passes the checks again.** `replay.py` gave every posture of `robot/soduck/data/motions.json`, as rounded, the full check: 41,319 postures, none failing.
- **One thing stops the walking set from being used as it is.** Upstream's standing posture reads 21.0 mm and 6.8° from the walking hub, outside the tolerance of 10 mm and 5°. See "Where the policy stands" below.

## Study's stance

- **Postures.** Of the study's 85, 12 lie beyond the angle at which the wrist link and the gripper meet, and 26 more keep less than 5 mm between the arm's own bodies. These 38 were searched again, 128 starts each; 31 have a posture that passes. With the 47 that pass as stored, that makes 78: 55 of the 64 front targets and 23 of the 32 broad ones.
- **Paths.** 73 are direct. Five go through one waypoint: 65, 66, 67, 76 and 94. A path has 127 to 396 samples, at most 0.5° apart at every joint; the 78 have 19,270 in all. The smallest support margin on any of them is 5.8 mm, on the way to target 90.
- **Overhead:** direct, 141 samples. **Park:** direct, 89 samples, margin 5.6 mm.
- **Pickup.** From the hub through two waypoints to above the cube, then the clip, joined at 0.5°: 916 samples, margin 16.9 mm. The jaw opens to 60° above the cube and closes to 3.3°. The way back, the same postures with the jaw held at 3.3°, passes every check.
- **Not stored, 18 targets:**

  | Targets | Why |
  |---|---|
  | 5, 18, 21, 50, 53 and 60 | Over the shoulder load limit; the study does not count them either |
  | 64, 74, 78, 89 and 93 | No posture passes at this stance; the study does not reach them either |
  | 3, 63, 83 and 91 | As stored it keeps less than 5 mm between the arm's own bodies; searched again, and no other posture passes every rule |
  | 12, 81 and 95 | As stored it lies beyond the angle at which the links at wrist_roll meet, where no path from the hub reaches it; searched again, and no other posture passes every rule |

  The rows that begin "As stored" are the 7 of the study's 85 that this search does not store. For them the search looked for another posture. How far it got, of the candidates that are within the shoulder load limit and the build limits and keep the 5 mm:

  | Target | Candidates | Of them with support margin and floor | Of them with the leg gap |
  |---|---|---|---|
  | 3 | 304 | 125 | 0 |
  | 12 | 53 | 53 | 0 |
  | 63 | 134 | 134 | 0 |
  | 81 | 20 | 0 | |
  | 83 | 233 | 64 | 0 |
  | 91 | 0 | | |
  | 95 | 569 | 0 | |

  A target with no candidates has none inside those three rules; the printout does not say which of the three its starts failed.

## Walking stance

- **Legs.** Upstream's standing posture at commit `c1876c5`, flattened: both soles on one floor and the trunk level.
- **Postures.** All 96 targets were searched, 128 starts each. 75 have a posture that passes: 54 of the 64 front targets and 21 of the 32 broad ones. The first search of this stance, in DESIGN's findings, covered 79 without the 5 mm rule.
- **Paths.** 70 are direct. Four go through one waypoint: 27, 73, 76 and 83. One goes through two waypoints: 67. A path has 136 to 593 samples; the 75 have 19,729 in all. The smallest support margin is 5.1 mm, on the way to target 83.
- **Overhead:** direct, 141 samples. **Park:** direct, 89 samples, margin 13.7 mm.
- **Not stored, 21 targets.** None has a posture that passes at this stance:

  | Targets | How far the search got |
  |---|---|
  | 5, 8, 18, 21, 53, 54, 56, 60, 63, 65, 74 and 91 | no candidate within the shoulder load limit and the build limits that keeps the 5 mm; the printout does not say which of the three its starts failed, or whether they reached the target |
  | 35, 64, 66, 68, 70, 89, 90, 93 and 95 | candidates within those rules, none with the 5 mm support margin and clear of the floor |

## Feet tolerance

The program reads where the right sole is against the left from the leg angles, and takes a stance when that reading is within the tolerance of the hub's. A level is tried with legs that read that offset, in eight directions and both turns. Three things must pass there: standing, the legs' move to the hub, and the park from there. The smallest support margin over the three:

| Reading off by | Study's stance | Walking stance |
|---|---|---|
| 1 mm, 0.5° | passes, 5.5 mm | passes, 13.5 mm |
| 2 mm, 1° | passes, 5.3 mm | passes, 13.4 mm |
| 3 mm, 2° | park fails, 4.8 mm | passes, 13.1 mm |
| 5 mm, 3° | park fails, 4.4 mm | passes, 12.8 mm |
| 8 mm, 4° | park fails, 4.1 mm | passes, 12.6 mm |
| 10 mm, 5° | park fails, 3.7 mm | passes, 12.3 mm |

- **Chosen:** the largest level before the first that fails, 2 mm and 1° at the study's stance and 10 mm and 5° at the walking stance. Nothing larger than 10 mm and 5° was tried.
- **Each level was tried at its full reading.** In the sixteen states of a level the legs read between 99.7 % and 100.5 % of the level, in distance and in turn. The legs were at most 2.5° from the hub's at any joint.
- **At the study's stance the park decides.** Its margin with the feet at the hub's is 5.6 mm, and the rule is 5 mm.
- **What the reading does not see.** Both legs bent alike read as no offset at all. A stance that reads inside the tolerance with its legs further from the hub's than the states tried was not tried. The README lists it under "Inputs still open".

### Where the policy stands

The walking hub is upstream's standing posture made flat. The posture itself, as upstream gives it, reads **21.0 mm and 6.8°** from that hub. That is outside the tolerance, so the program does not take the policy's standing posture for the walking stance: from Walk it refuses to go to the arm. Standing there passes every check, with 17.9 mm of margin. Whether the hub belongs where the policy stands, or the study's leg model puts the soles elsewhere than upstream's, is for the walking simulation of 7.7 to show. The README has it under "Inputs still open", with what follows for the program.

## The move between the hubs

26 samples, with the robot lifted off the floor. Every one is clear. The way back is the same postures in reverse. A move stopped half way goes on, or back, along these same samples, again only with the robot lifted (`robot/README.md`).

## Time and memory

- One run, one thread: 1 hour 21 minutes. The study's stance took 42 minutes and the walking stance 39.
- 117,764 postures were given the full check.
- Memory at the peak: 2.8 GB.
- `stored.json` is 6.2 MB and the exported `robot/soduck/data/motions.json` 5.5 MB.
- The replay of the exported file: 41,319 postures, 24 minutes. Its widest step is 0.500°: rounding to five decimals can add a little to the search's 0.5°.

## What this does not show

- **Nothing about hardware.** Flex of the mount, sag, backlash and foot placement are the accuracy budget's business.
- **The cube is not in the model.** The way back from the pickup is checked with the jaw at 3.3° only.
- **The feet tolerance covers the cases named above**, not stored targets reached with the feet off: a stored motion starts only from the hub, after the legs have settled.
- **No test runs the search.** `robot/tests/test_motions_file.py` checks the exported file: its counts, steps, limits, timing, and that every target is stored or listed with a reason. `replay.py` gives the file's postures the full check.

## Walking transition check

On the #75 baseline, the [offline comparison](../../robot/tools/check_stance.py) uses the program's own leg order, sole frames and shipped tolerances. It compares the right sole relative to the left at the simulated stop and at the walking hub. The reference angles come from the HWI initial pose. They do not predict where a running policy will stop.

| Simulated pose | Translation | Rotation | Walking tolerance |
| --- | ---: | ---: | --- |
| Initial pose | 20.962 mm | 6.784° | Outside |
| Initial pose rounded to zero-offset steps | 21.003 mm | 6.791° | Outside |
| Walking hub | 0 mm | 0° | Inside |

From the repository root, `python robot/tools/check_stance.py` reproduces the initial pose refusal (exit 1). An optional file argument accepts a JSON object with exactly the ten leg names in [config.py](../../robot/soduck/config.py) and values in radians. Exit 0 means both the nominal and rounded legs classify as walking under the existing 10 mm and 5° limits. The [simulated bus test](../../robot/tests/test_program.py) holds all other inputs stationary and verifies the Walk to Arm transition at the walking hub and refusal at the initial pose and the study hub.

This checks stance compatibility only. A policy stop and carry posture still need the [walking evidence](../../BUILD_PLAN.md#10-what-the-walking-repository-still-has-to-settle). Moving the hub requires a new search and replay. The controller's limits and stored motions are unchanged.
