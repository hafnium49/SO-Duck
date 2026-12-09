# Stored motions for both stances: results of the search

Written 2026-12-09 for package 7.6 of [DESIGN.md](../../DESIGN.md). **Simulation only. No SO-Duck has been built**, and nothing here was tried on a robot. The numbers come from `search.py` in this folder, run in full once; its printout is [search.txt](search.txt) and its result is `stored.json`. The [README](README.md) says what the search does and what was corrected before this run.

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
- **69 targets are stored at both stances, 84 at one or the other.** Only at the study's stance: 8, 35, 54, 56, 65, 66, 68, 70, 90. Only at the walking stance: 3, 12, 50, 78, 81, 83.
- **One thing stops the walking set from being used as it is.** Upstream's standing posture reads 21.0 mm and 6.8° from the walking hub, outside the tolerance of 10 mm and 5°. See "Where the policy stands" below.

## Study's stance

- **Postures.** Of the study's 85, 12 lie beyond the angle at which the wrist link and the gripper meet, and 26 more keep less than 5 mm between the arm's own bodies. These 38 were searched again, 128 starts each; 31 have a posture that passes. With the 47 that pass as stored, that makes 78: 55 of the 64 front targets and 23 of the 32 broad ones.
- **Paths.** 73 are direct. Five go through one waypoint: 65, 66, 67, 76 and 94. A path has 127 to 396 samples, at most 0.5° apart at every joint; the 78 have 19,270 in all. The smallest support margin on any of them is 5.8 mm, on the way to target 90.
- **Overhead:** direct, 141 samples. **Park:** direct, 89 samples, margin 5.6 mm.
- **Pickup.** From the hub through two waypoints to above the cube, then the clip, joined at 0.5°: 916 samples, margin 16.9 mm. The jaw opens above the cube and closes to 3.3°. The way back, the same postures with the jaw held at 3.3°, passes every check.
- **Not stored, 18 targets:**

  | Targets | Why |
  |---|---|
  | 5, 18, 21, 50, 53, 60 | over the shoulder load limit; the study does not count them either |
  | 64, 74, 78, 89, 93 | no posture passes at this stance; the study does not reach them either |
  | 3, 63, 83, 91 | no posture keeps 5 mm between the arm's own bodies |
  | 12, 81, 95 | the only posture lies beyond the wrist's stop, and no path from the hub reaches it |

  The last two rows are the seven of the study's 85 that this search does not store.

## Walking stance

- **Legs.** Upstream's standing posture at commit `c1876c5`, flattened: both soles on one floor and the trunk level.
- **Postures.** All 96 targets were searched, 128 starts each. 75 have a posture that passes: 54 of the 64 front targets and 21 of the 32 broad ones. The first search of this stance, in DESIGN's findings, covered 79 without the 5 mm rule.
- **Paths.** 70 are direct, four go through one waypoint (27, 73, 76, 83) and one through two (67). A path has 136 to 593 samples; the 75 have 19,729 in all. The smallest support margin is 5.1 mm, on the way to target 83.
- **Overhead:** direct, 141 samples. **Park:** direct, 89 samples, margin 13.7 mm.
- **Not stored, 21 targets.** None has a posture that passes at this stance:

  | Targets | How far the search got |
  |---|---|
  | 5, 8, 18, 21, 53, 54, 56, 60, 63, 65, 74, 91 | no start reached the target with both soles on the floor |
  | 35, 64, 66, 68, 70, 89, 90, 93, 95 | postures reach the target, none with the 5 mm support margin and clear of the floor |

## Feet tolerance

The program reads where the feet are from the leg angles and accepts a stance whose reading is within the tolerance of the hub's. A level is tried with legs that read that offset. Three things must pass there: standing, the legs' move to the hub, and the park from there. The smallest support margin over the three:

| Reading off by | Study's stance | Walking stance |
|---|---|---|
| 1 mm, 0.5° | passes, 5.5 mm | passes, 13.5 mm |
| 2 mm, 1° | passes, 5.3 mm | passes, 13.4 mm |
| 3 mm, 2° | park fails, 4.8 mm | passes, 13.1 mm |
| 5 mm, 3° | park fails, 4.4 mm | passes, 12.8 mm |
| 8 mm, 4° | park fails, 4.1 mm | passes, 12.5 mm |
| 10 mm, 5° | park fails, 3.6 mm | passes, 12.2 mm |

- **Chosen:** the largest level that passes, 2 mm and 1° at the study's stance and 10 mm and 5° at the walking stance. Nothing larger than 10 mm and 5° was tried.
- **At the study's stance the park decides.** Its margin at the hub is 5.6 mm, and the rule is 5 mm.

### Where the policy stands

The walking hub is upstream's standing posture made flat. The posture itself, as upstream gives it, reads **21.0 mm and 6.8°** from that hub. That is outside the tolerance, so the program would refuse to leave Walk for the arm where the policy stands. Standing there passes every check, with 17.9 mm of margin. Two ways out, neither tried here: make the hub the posture the policy stands in, or settle in two stages. It is the owner's choice, and it is listed in the README under "Inputs still open".

## The move between the hubs

26 samples, with the robot lifted off the floor. Every one is clear. The way back is the same postures in reverse.

## Time and memory

- One run, one thread: 1 hour 20 minutes. The study's stance took 41 minutes and the walking stance 39.
- 117,791 postures were given the full check.
- Memory at the peak: 2.8 GB.
- `stored.json` is 6.2 MB and the exported `robot/soduck/data/motions.json` 5.5 MB.

## What this does not show

- **Nothing about hardware.** Flex of the mount, sag, backlash and foot placement are the accuracy budget's business.
- **The cube is not in the model.** The way back from the pickup is checked with the jaw at 3.3° only.
- **The feet tolerance covers the cases named above**, not stored targets reached with the feet off: a stored motion starts only from the hub, after the legs have settled.
- **No test runs the search.** `robot/tests/test_motions_file.py` checks the exported file: its counts, steps, limits, and that every target is stored or listed with a reason.
- **A wording slip in the file:** target 66 at the study's stance is stored as going through "1 waypoints". It is one waypoint. The search was not changed after the run, so that the file names the code that wrote it.
