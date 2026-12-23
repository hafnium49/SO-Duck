# Local reinforcement at the neck

**This is the record of a study before 2026-12-23.** The parts and settings in use since then are in [BUILD.md](BUILD.md#printing), and their strength in [STRENGTH.md](STRENGTH.md).

**Four of twelve variants passed both simulation targets.** The three-wall, 19% shelf case left the largest rounded support margin among them, 5.041 mm. Its default fall factor across the layers was 1.07. It is the preferred simulation candidate. Retain the existing 75.1 g design as the fabrication reference pending resolution of the stiffer impacts, load sharing at the screws and sensitivity to the actual print. No SO-Duck has been built.

[Sliced print replay](PRINT_REPLAY.md) checks the sensitivity of these CAD estimates to actual toolpaths in simulation.


## What changed

SO-Duck `38799b0`, Physical Engineering `7df7a41`. The [uniform profiles](MOUNT_PROFILES.md) peaked at 0.97. The baseline default fall concentrated stress near the servo tail. A solid core there shifted the critical location toward the upright in several trials. A second series filled both zones.

All use PLA, +y up, 0.45 mm per wall. The [modifier boxes](strength.py) span the width in trunk coordinates. In the preferred case the solid zone covers x from −42 to −25 mm and z from 141 to 153 mm, lower bounds inclusive and upper bounds exclusive. Only the existing core inside the box gains material. There is no external rib and no change to any seat, bore, cable path or fabrication surface. The same 0.75 mm element centres determine added mass and stiffness. Solid material replaces the remaining void at 1.24 g/cm³. This is a model of an infill modifier, with no physical print or slicer calibration.

The preferred base at 19% weighs 81.514 g by the CAD rule. The modifier adds 3.572 g centred at (−37.648, 0.002, 147.338) mm. The yaw servo stays fixed. The [runner](mount_profiles.py) updates the combined centre and mass in MuJoCo and the support guard in scratch copies, checks agreement, regenerates the seven installed mass cases, then replays the exported motions. The kinematics and motion commands remain unchanged. As in the uniform study, the model retains approximate rotational inertias. The falls exclude added equipment.

## Comparison

Mass is printed plastic only. Centres are in trunk mm. The two support columns give unloaded minima in mm across seven layouts with jaw ranges. Each layout covers 41,294 stored samples and 51,310 playback samples at 20 ms with zero offsets. Fall columns give minimum across-layer factors with default and stiffer contacts. A pass requires the posture checks, at least 5 mm on both replays and at least 1.0 in the default fall. The stiffer case is reported separately.

| Walls | Infill | Zone | g | Centre x, y, z | Stored | Playback | Default | Stiffer | Result |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 3 | 15% | baseline | 75.109 | -25.694, 0.024, 121.835 | 5.149 | 5.119 | 0.72 | 0.36 | fail |
| 3 | 12% | extended | 82.296 | -27.235, 0.021, 124.471 | 5.126735 | 5.009397 | 0.83 | 0.49 | fail |
| 3 | 15% | collar | 95.309 | -28.812, 0.025, 127.099 | 4.963490 | 4.847106 | 0.86 | 0.33 | fail |
| 3 | 15% | paired | 81.849 | -26.334, 0.022, 123.002 | 5.170810 | 5.053414 | 0.97 | 0.47 | fail |
| 3 | 15% | tail | 83.699 | -27.067, 0.022, 124.340 | 5.125135 | 5.007893 | 0.92 | 0.36 | fail |
| 3 | 17% | paired | 84.893 | -26.297, 0.022, 122.933 | 5.155526 | 5.038337 | 1.06 | 0.46 | pass |
| 3 | 19% | shelf | 85.086 | -26.196, 0.023, 122.906 | 5.158366 | 5.041190 | 1.07 | 0.44 | pass |
| 4 | 10% | collar | 101.968 | -28.622, 0.024, 126.590 | 4.930074 | 4.814135 | 0.77 | 0.34 | fail |
| 4 | 10% | paired | 88.387 | -26.246, 0.023, 122.802 | 5.138857 | 5.021905 | 0.94 | 0.53 | fail |
| 4 | 10% | tail | 90.559 | -26.940, 0.023, 124.026 | 5.091098 | 4.974321 | 0.90 | 0.34 | fail |
| 4 | 12% | tail | 93.240 | -26.877, 0.023, 123.916 | 5.078580 | 4.961984 | 0.92 | 0.38 | fail |
| 4 | 13% | shelf | 90.004 | -26.147, 0.024, 122.765 | 5.134028 | 5.017186 | 1.02 | 0.43 | pass |
| 4 | 15% | shelf | 92.790 | -26.123, 0.024, 122.716 | 5.120036 | 5.003384 | 1.08 | 0.43 | pass |

The [full results](local_core.txt) include both layer directions, gravity, doubled gravity, stalled push, both fall sets, screw loads, and all fourteen support minima per variant. The [baseline rerun](https://github.com/hafnium49/SO-Duck/blob/96ac6f1fcaec02f7504920aafdf6e8dfca240013/hollow/strength_075.txt) matched the archived fine mesh result byte for byte. The broad collar cases lost study target 75. The four-wall tail cases passed stored rows but failed playback. For the preferred shelf case the rear electronics layout limits both passes on the outward study path to target 65, at stored index 204 and playback index 240.

| Preferred case | Along layers | Across layers | Neck pull / shear, N | Shelf pull, N |
| --- | --- | --- | --- | --- |
| Gravity | 9.90 | 6.23 | See doubled case | See doubled case |
| Twice gravity | 4.95 | 3.11 | 24 / 88 | 109 |
| Stalled push plus gravity | 2.15 | 1.54 | 36 / 240 | 285 |
| Default fall | 1.24 | 1.07 | 149 / 464 | 566 |
| Stiffer fall | 0.59 | 0.44 | 312 / 642 | 1149 |

The screw-only bounds exceed the model capacities (240 N neck pull, 151 N shear, 270 N shelf pull) even in the stalled case for shear and shelf pull. Bearing against the socket may share load, but the analysis does not quantify that share. Stiffer contacts predict yielding in every variant. Small changes in mass can change the worst fall. The 0.041 mm of spare static support does not cover calibration, tracking, actual material distribution or dynamic walking.

## Reproduction

After the [uniform study setup](MOUNT_PROFILES.md#reproduce), run from the repository root. Substitute the first three columns above for other cases. A failed posture or support check still returns a failure after the other diagnostics. The strength table reports predicted failures numerically.

```sh
python hollow/mount_profiles.py 3 19 --modifier shelf --strength
python -m pytest hollow/tests/test_local_core.py hollow/tests/test_mount_profiles.py -q
```

The preferred case retained 85 targets under the shoulder limit, with peak shoulder torque 0.850 N m empty and 1.148 N m with 100 g. Pickup and clip replay passed. In the reweighted copy, `python spikes/ik_guard/make_assets.py` and `python spikes/ik_guard/check_guard.py --check` passed 5,000 random and 1,000 boundary postures. The closest accepted boundary posture measured 5.30 mm in the mesh check. These are simulated results.
