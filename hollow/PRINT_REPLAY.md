# Replaying the sliced arm

**Three of ten print settings kept every target and at least 5 mm of unloaded static support in simulation.** The best clearance above the path threshold was just 0.122 mm. None of these settings is a print release. There is no physical SO-Duck.

The [fall study](PRINT_STRENGTH.md) checks six of these settings and five further shelf variants.

## Results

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

## Reproduction

SO-Duck 3df2c44 plus [the replay script](print_replay.py), Physical Engineering 7df7a41, PrusaSlicer CLI 2.7.2, CadQuery 2.8.0. From the repository root with the hollow dependencies and model assets available, one case runs with

```sh
python hollow/print_replay.py --settings light --fill 19 --modifier shelf
```

Use the first two columns for the other runs, omitting the modifier on uniform cores. A rejected setting exits nonzero. The CLI slices into temporary files only. It replaces the mass and first moment of plastic in the three bodies using the original STEP centroids for subtraction. Servos remain fixed in their links. It checks agreement of the scratch guard and model, regenerates equipment masses and runs the existing path check over 41,294 stored and 51,310 rounded samples per layout.

Light uses 0.42 mm width and three solid layers per face. Standard uses 0.45 mm and four. Mixed uses a standard mount with light links. Width here sets default, perimeter, external perimeter and first layer. The two 15% two-wall links weigh 47.229 and 27.745 g light, 50.633 and 30.297 g standard. The mount has three walls. All use 0.2 mm layers, a 0.4 mm nozzle, gyroid, 1.75 mm filament and assumed PLA density 1.24 g/cm³. Support material is excluded.

The [local zones](LOCAL_CORE.md) travel with the mount through rotation into the print frame. AMF parameter volumes specify solid rectilinear fill. A 19% unmodified mount gave the same mass and centre via AMF and STL. The runner rejects a modifier adding at most 0.1 g over the corresponding plain slice. The light 19% shelf adds 3.930 g. The resulting 75.120 g is a different distribution from the [CAD comparison](LOCAL_CORE.md), despite similar weight to the original reference. Slicer version, material, actual wiring and joint offsets can change these results. Static support gives no evidence of impact survival or walking stability.
