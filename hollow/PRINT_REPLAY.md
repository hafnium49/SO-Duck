# Replaying the sliced arm

## The chosen profile

**The [print project](BUILD.md#printing) keeps 82 of the 85 targets with every cable and board aboard, with at least 5.24 mm of unloaded static support in all eleven equipment layouts, and at least 10.77 mm on the stored motions as played.** The other three, 65, 66 and 83, keep their support but load the shoulder servo at its limit or up to about 1 % over it ([why](README.md#shoulder-load-and-coverage)). Without equipment all 85 pass. The required minimum is 5 mm. Simulation only. The profile is that of 2026-12-23 with less infill in the forearm. The parts are those of 2026-12-27: the mount with four pilot holes for the trunk's two brackets, and a forearm link and a shoulder part that are solid inside where [walking and falls](LINK_STRENGTH.md) work them. They carry the [original's structure](README.md#the-originals-structure-carried-over).

| Part | Walls | End layers | Infill | Sliced mass |
| --- | ---: | ---: | ---: | ---: |
| Neck socket mount, with its solid zones | 3 | 4 | 12 % | 93.6 g |
| Elbow-to-forearm-roll link, with its solid zones | 2 | 3 | 6.5 % | 56.9 g |
| Forearm-roll-to-wrist link | 2 | 3 | 13 % | 27.2 g |
| Each of the trunk's two brackets | 3 | 4 | solid | 7.0 g |
| Shoulder part `Rotation_Pitch_SO101`, with its solid zones | 2 | 3 | 15 % | 38.5 g |

The parts were chosen together: a heavier link loads the shoulder servo and tips the robot forward, a heavier rear of the mount tips it back.

Support in mm. The minimum is 5 mm. The table is the one the profile was chosen on: the parts of 2026-12-23 (76.3 g, 47.9 g and 28.2 g), with the stored motions and the seven equipment layouts before the walking stance was settled:

| Equipment | Least support at the 85 targets | Stored rows and jaw ranges | Playback on the servo grid |
| --- | ---: | ---: | ---: |
| Bare model | 5.72 mm (target 75) | 5.94 mm (to 90) | 5.91 mm (to 90) |
| Six inter-servo leads | 5.29 mm (target 90) | 5.22 mm (to 90) | 5.19 mm (to 90) |
| Six leads and supply lead | 5.30 mm (target 90) | 5.22 mm (to 90) | 5.19 mm (to 90) |
| 72.1 g, all electronics at rear | 5.06 mm (target 75) | 5.17 mm (to 65) | 5.05 mm (to 65) |
| 72.1 g, only regulator forward | 5.44 mm (target 75) | 5.62 mm (to 65) | 5.50 mm (to 65) |
| 72.1 g, only lights forward | 5.23 mm (target 75) | 5.38 mm (to 65) | 5.26 mm (to 65) |
| 72.1 g, both forward | 5.61 mm (target 75) | 5.83 mm (to 65) | 5.72 mm (to 65) |

**With the motions and the eleven layouts the program has now,** which add 45 g of connectors near the neck, the parts of 2026-12-27 keep at least 5.24 mm at the 82 targets, 11.06 mm on the stored rows and 10.77 mm on the servo grid ([equipment replay](../spikes/handoff/REPORT.md)). The far reaches that set the figures above got steadier postures or are [no longer offered](../spikes/stored_motions/REPORT.md#staying-on-its-feet). The parts of 2026-12-23 kept 5.20, 8.41 and 8.23 mm. Target 75, which set the 5.20 mm, got a steadier posture on 2026-12-26 and another on 2026-12-27.

- **The masses are the slicer's.** The model takes each part's mass and centre from the sliced project. Until 2026-12-23 a printed part had its centre at the centre of its solid, 3 to 5 mm from where the slicer puts the plastic of the mount and the forearm.
- **The wrist link has 13 % infill** and not 15 %. On the parts of 2026-12-23, target 65 kept only 0.7 mN·m below the shoulder's empty limit at 15 % with all equipment aboard, and 2.1 mN·m at 13 %. The lighter links of 2026-12-25 kept 5.6 mN·m. The forearm link of 2026-12-27, 9 g heavier so that walking does not crack it, goes 8.1 mN·m over at target 65 and 6.9 at target 83, about 1 % of the limit.
- **Printed a little heavier or lighter:** with each part 1 g off, in all eight combinations and eleven layouts, each of the 82 targets and every path passes: the least support is 5.05 mm, and the shoulder keeps 11.7 mN·m below the stock arm's load at target 95 ([output](print_variation_project.txt)). The parts of 2026-12-23 passed with 0.5 g and not with 1 g.
- **Turned on the bed:** the mount of 2026-12-23 sliced in another direction weighed 0.6 g less. [`print_replay.py`](print_replay.py) slices the parts that way, and they pass there as well.

```sh
python hollow/print_project.py --slice
python spikes/handoff/as_built.py
python spikes/handoff/check_paths.py
python hollow/print_replay.py --settings print --verify --check-layers
python hollow/print_variation.py --project
```

## The earlier comparison

**Three of ten print settings kept every target and at least 5 mm of unloaded static support in simulation.** The best clearance above the path threshold was just 0.122 mm. None of these settings is a print release. There is no physical SO-Duck.

The [fall study](PRINT_STRENGTH.md) checks six of these settings and five further shelf variants.

### Results

Each row covers seven equipment layouts, including the intermediate wiring stages. The target column gives the fewest of 85 covered study poses retained in any one layout. The last two columns give minimum path support in mm, including hub and end jaw ranges, before and after rounding on the zero-offset 20 ms servo grid. [Results by layout](print_replay.txt) include the weakest path in each case and every rejected target. Extra digits show threshold crossings in the model.

| Settings | Mount core | Plastic in mount, g | Targets | Stored | Grid |
| --- | --- | ---: | ---: | ---: | ---: |
| light | 15% | 64.221 | 85 | 5.025 | 4.995 |
| light | 19% | 71.190 | 85 | 5.105 | 5.075 |
| light | 17% paired | 74.777 | 85 | 5.151 | 5.120 |
| light | 19% shelf | 75.120 | 85 | 5.153 | 5.122 |
| standard | 15% | 69.065 | 83 | 4.540 | 4.509 |
| standard | 19% | 75.327 | 83 | 4.614 | 4.583 |
| standard | 17% paired | 78.716 | 83 | 4.658 | 4.620 |
| standard | 19% shelf | 79.103 | 83 | 4.661 | 4.624 |
| mixed | 17% paired | 78.716 | 84 | 5.185 | 5.117 |
| mixed | 19% shelf | 79.103 | 84 | 5.188 | 5.118 |

- The light 15% mount fails on two rounded outward samples toward 90 with six leads. Stored rows alone miss this.
- Standard links with cables put target 65 at 0.87052 N m against the empty shoulder limit of 0.86421 N m. The loaded value stays below 1.26661 N m. Target 90 loses support with six leads and with the feed.
- Keeping the light links with a standard mount fixes the shoulder overload. Both mixed cases lose rear-layout support at target 75 (4.9952 and 4.9887 mm). The exported paths alone miss this.

### Reproduction

SO-Duck 3df2c44 plus [the replay script](print_replay.py), Physical Engineering 7df7a41, PrusaSlicer CLI 2.7.2, CadQuery 2.8.0. From the repository root with the hollow dependencies and model assets available, one case runs with

```sh
python hollow/print_replay.py --settings light --fill 19 --modifier shelf
```

Use the first two columns for the other runs, omitting the modifier on uniform cores. A rejected setting exits nonzero. The CLI slices into temporary files only. It replaces the mass and first moment of plastic in the three bodies using the original STEP centroids for subtraction. Servos remain fixed in their links. It checks agreement of the scratch guard and model, regenerates equipment masses and runs the existing path check over 41,294 stored and 51,310 rounded samples per layout.

Light uses 0.42 mm width and three solid layers per face. Standard uses 0.45 mm and four. Mixed uses a standard mount with light links. Width here sets default, perimeter, external perimeter and first layer. The two 15% two-wall links weigh 47.229 and 27.745 g light, 50.633 and 30.297 g standard. The mount has three walls. All use 0.2 mm layers, a 0.4 mm nozzle, gyroid, 1.75 mm filament and assumed PLA density 1.24 g/cm³. Support material is excluded.

The [local zones](LOCAL_CORE.md) travel with the mount through rotation into the print frame. AMF parameter volumes specify solid rectilinear fill. A 19% unmodified mount gave the same mass and centre via AMF and STL. The runner rejects a modifier adding at most 0.1 g over the corresponding plain slice. The light 19% shelf adds 3.930 g. The resulting 75.120 g is a different distribution from the [CAD comparison](LOCAL_CORE.md), despite similar weight to the original reference. Slicer version, material, actual wiring and joint offsets can change these results. Static support gives no evidence of impact survival or walking stability.
