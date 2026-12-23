# Reinforcing the sides of the neck shelf

**This is the record of a study before 2026-12-23.** The parts and settings in use since then are in [BUILD.md](BUILD.md#printing), and their strength in [STRENGTH.md](STRENGTH.md).

**Three sliced profiles clearly meet both roadmap simulation targets while retaining all 85 targets.** The 18% band9 case gives the most target clearance of those three, 5.086 mm, and a default historical fall factor of 1.09. Keep the original comparison mount as the fabrication reference. The stiffer falls and the screw analysis still predict overload.

## Design and checks

SO-Duck 91cdf9a with the [corrected print meshes](PRINT_MESHES.md), Physical Engineering 7df7a41. The earlier full-width mixed 19% shelf had a default fall factor of 1.03 but target 75 had only 4.9885 mm of support with rear equipment. The critical element in the backward reaching fall was near y = −13.6 mm. These trials retain solid fill around both shelf sides and leave a central strip at the base gyroid percentage.

The three [modifiers](strength.py) span x from −42 to −25 mm and z from 141 to 153 mm in the trunk frame. Each covers both sides from the stated distance from y = 0 to the part boundary. For example, band9 leaves the central 18 mm sparse. The [slicer and solver](print_replay.py) use the same two boxes. External surfaces, screw bores, seats, joint ranges and commands stay unchanged.

[Mixed settings](PRINT_REPLAY.md) use three 0.45 mm walls on the mount, four solid layers on each face and +y up. Both links use two 0.42 mm walls, three solid layers and 15% fill. PrusaSlicer 2.7.2 supplied the three plastic masses and centroids. Each scratch model and guard replace plastic first moments and masses, retaining the servos and approximate rotational inertias. [Raw results](shelf_bands.txt) include the centroids, loads in both layer directions, gravity, stalled push and screw checks.

## Results

All support columns are minima in mm over seven layouts. The target column covers 85 study poses and both shoulder limits. The +1 g column repeats the target check with one extra gram at the same mount centroid. It is a sensitivity test. Stored and grid cover 41,294 stored rows and 51,310 samples at 20 ms on the zero-offset servo grid, plus hub and end jaw ranges. Fall columns are factors across layers on the 0.75 mm mesh. A factor below 1 predicts local yielding.

| Gyroid | Band start, mm from centre | Mount g | Targets | +1 g | Stored | Grid | Default historical | Default hub | Stiffer historical | Stiffer hub |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 18% | 6 | 76.654 | 5.0706 | 5.0418 | 5.1540 | 5.1235 | 0.97 | 1.05 | 0.44 | 0.72 |
| 18% | 9 | 76.273 | 5.0858 | 5.0570 | 5.1489 | 5.1184 | 1.09 | 1.13 | 0.44 | 0.75 |
| 18% | 11 | 76.018 | 5.0959 | 5.0672 | 5.1455 | 5.1150 | 1.00 | 1.16 | 0.44 | 0.75 |
| 19% | 6 | 78.427 | 5.0170 | 4.9882 | 5.1746 | 5.1280 | 1.10 | 1.12 | 0.42 | 0.74 |
| 19% | 9 | 78.060 | 5.0315 | 5.0028 | 5.1697 | 5.1328 | 0.98 | 1.16 | 0.42 | 0.69 |
| 19% | 11 | 77.810 | 5.0415 | 5.0128 | 5.1663 | 5.1358 | 1.02 | 1.20 | 0.42 | 0.73 |
| 20% | 6 | 80.442 | 4.9573 | – | 5.1964 | 5.1161 | – | – | – | – |
| 20% | 9 | 80.091 | 4.9710 | – | 5.1917 | 5.1207 | – | – | – | – |
| 20% | 11 | 79.846 | 4.9808 | – | 5.1884 | 5.1239 | – | – | – | – |

The 20% cases lost target 75 in the rear layout. Dashes mark checks omitted after that rejection. All six other settings passed posture replay, 5,000 random guard checks and 1,000 boundary checks each. The one-gram reduction retained all targets. The heavier perturbation lost target 75 for band6 at 19%. Its worst margin fell to 4.9882 mm. Even the other two 19% cases left less than 0.013 mm spare in that test. The [independent mass check](PRINT_VARIATION.md) also varies both links through the full replay. Neither study establishes a manufacturing tolerance.

The other two clear passes are band6 and band11 at 19%. The 18% band11 factor displays as 1.00. The [full load history](FALL_HISTORY.md) resolves it to 0.99929, below the limit.

In the 18% band9 study the limiting default impact is a backward push from target 66 with the limp response. The default historical screw-only bounds are 459 N shear and 568 N shelf pull. Even allowing frictionless socket bearing, the neck shear requirement reaches at least 1.91 times the allowance in the historical default falls. The stiffer case gives a material factor of 0.44. These risks preclude a claim of fall survival.

## Limits

The [fall screen](PRINT_STRENGTH.md) runs 48 pushes per shortlisted case. Historical covers the parked arm and reaching target 66. Hub uses the stationary walking pose with the open jaw. The original finite element screen in 65cf71f used the 40 largest seat moment magnitudes per trace, while [socket equilibrium](SOCKET_LOADS.md) covers the full history. Added equipment is omitted in falls. No policy runs. There is no physical SO-Duck, measured material distribution, fastener preload or impact test.

## Reproduction

The current solver covers the full history. From the standard hollow study environment with PrusaSlicer on the path, the following runs one complete case. Substitute the table values for the remaining trials. The 20% controls use only the settings, fill and modifier options and return nonzero. The verification option adds postures, exact mesh checks on the reweighted guard and two target sensitivity runs. The diagnostic trials and strength factors are reported separately from the nominal target and path exit status.

```sh
python hollow/print_replay.py --settings mixed --fill 19 --modifier band9 --verify --socket --strength
python -m pytest hollow/tests/test_local_core.py hollow/tests/test_print_replay.py -q
```
