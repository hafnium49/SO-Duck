# Print mesh verification

**This is the record of a study before 2026-12-23.** The parts and settings in use since then are in [BUILD.md](BUILD.md#printing), and their strength in [STRENGTH.md](STRENGTH.md).

**The revised mount, forearm and wrist STLs passed the 0.05 mm sampled surface limit.** The original files failed an independent comparison against their own STEP surfaces. No STEP solid, part dimension, stock mesh, printing decision, joint limit, posture or mass parameter changed. These checks use CAD and simulation. Physical fit, layer adhesion and strength remain unverified.

## Why the original check missed this

The previous check compared two meshes made with the same export settings. The printed parts inherited relative deflection from the stock mesh routine. On long edges, 0.05 as a relative parameter can permit more than 0.05 mm of chord error. CadQuery 2.7.0 reproduced the earlier export on the pinned runner. With CadQuery 2.8.0 and OCP 7.9.3.1.1 the forearm comparison differed by 0.065 mm. That discrepancy led to a separate check from the stored STL to the STEP surface.

[The exporter](cad/build_parts.py) now clears previous triangulation and requests **absolute** linear deflection of 0.016 mm at 0.2 rad angular tolerance for all three printed parts. This is an input to the mesher. Actual deviations still need checking. Each mesh must bound a consistently oriented volume. The original sampling threshold remains in force.

## Geometry

The comparison uses 3c384a9 and this revision on ARM with CadQuery 2.8.0, Physical Engineering 7df7a41. Values are in mm. The first pair of columns gives the larger of two directed distances from 20,000 seeded surface samples per direction, STL against a separate STEP tessellation at relative deflection 0.01 and angle 0.08 rad.

The [second check](cad/print_deviation.py) compares every STL vertex, edge midpoint and triangle centre to a finer STEP mesh (0.005 and 0.05 rad). It then measures the worst sampled point directly against the STEP boundary. The second pair shows that boundary distance. Neither check establishes a global maximum.

| Part | Old sample | Revised sample | Old boundary | Revised boundary | Revised triangles |
| --- | ---: | ---: | ---: | ---: | ---: |
| Mount | 0.057 | 0.015 | 0.072 | 0.020 | 16,416 |
| Forearm | 0.105 | 0.017 | 0.114 | 0.017 | 27,042 |
| Wrist | 0.077 | 0.017 | 0.079 | 0.023 | 22,176 |

Both checks rejected the original prints. An 80 mm radius cylinder after a coarse preview also failed with the old exporter and passed with the new one. The [viewer](viewer.html) and its cutaways were regenerated on the original 0.1 mm display grid. The viewer is for inspection. The print files are the STLs in [parts](parts/).

## Consequences for the study

- The CAD mass model retains 5.149 mm on stored rows and 5.119 mm on rounded playback across seven equipment layouts. Target, pickup, fold and viewer replay passed. The guard passed 5,000 random and 1,000 boundary cases. The nearest accepted boundary posture had 5.30 mm of mesh clearance. The stiffness check agreed with the stored table.
- The 64 simulated falls, run then with the mount of that day ([current figures](../spikes/falls/REPORT.md)), still showed the largest gear load with a limp arm. The peak for low hold rose from 5.52 to 5.58 times stall with default contact and from 9.65 to 9.77 with stiffer contact. The reference [socket calculation](SOCKET_LOADS.md) reproduced its reported values.
- The [reference strength run](https://github.com/hafnium49/SO-Duck/blob/96ac6f1fcaec02f7504920aafdf6e8dfca240013/hollow/strength_075.txt) retains the default and stiffer fall factors of 0.72 and 0.36. The 0.75 mm mesh predicts yielding in both cases.
- Assembly checks with #83 still give 1.00 mm roof clearance for the mount before installing the shoulder stage, 1.875 mm shaft clearance after hip removal and 2.851 mm Pi envelope clearance. The 111 mm feed route retains 2.34 mm clearance to fixed parts. The six cable estimates reproduced exactly.

### Slicer sensitivity

[Original results](PRINT_REPLAY.md) and the [eleven-case fall comparison](PRINT_STRENGTH.md) refer to the earlier meshes. Five cases were re-sliced with PrusaSlicer 2.7.2 to check the decision. All margins are simulated minima in mm over the same seven layouts. The final column is the simulated historical default factor across the layers on the 0.75 mm mesh.

| Case | Targets | Stored | Rounded | Default factor |
| --- | ---: | ---: | ---: | ---: |
| Standard 15% | 4.613 | 4.537 | 4.507 | Not rerun |
| Mixed 17% paired | 4.995 | 5.181 | 5.117 | Not rerun |
| Mixed 19% shelf | 4.989 | 5.184 | 5.119 | 1.03 |
| Light 19% shelf | 5.113 | 5.147 | 5.116 | 0.92 |
| Mixed 16% shelf | 5.123 | 5.130 | 5.099 | 0.92 |

The standard case still loses targets 65 and 90 with cables. The paired and 19% mixed shelf cases lose target 75 with rear equipment. The two settings that keep every target and path still predict yielding in default falls. No setting is promoted. [Check results](print_meshes.txt) include all five controls and the strength runs for the three shelf cases. The other original configurations were not re-sliced.

## Reproduction

With the standard assets restored, the [hollow study setup](../HANDOFF.md#setting-up-on-another-pc) and NetworkX for cutaways, the following commands check the committed files. The first command regenerates the viewer. The [sliced load procedure](PRINT_STRENGTH.md#reproduction) uses the settings in the table. Rejected profiles exit nonzero.

```sh
python hollow/viewer_build.py
python hollow/cad/build_parts.py --check
python hollow/cad/print_deviation.py
python -m pytest hollow/tests/test_print_mesh.py hollow/tests/test_viewer.py -q
python hollow/inspect_viewer.py --screen --legs --replay
python hollow/postures.py
python hollow/stiffness.py --check
python spikes/ik_guard/make_assets.py
python spikes/ik_guard/check_guard.py --check
python spikes/handoff/check_paths.py
python hollow/socket_loads.py
python hollow/strength.py --element 0.75 --out reference.txt
```
