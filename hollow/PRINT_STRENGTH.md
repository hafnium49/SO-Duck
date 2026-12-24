# Sliced mass and falls from the walking hub

**This is the record of a study before 2026-12-23.** The parts and settings in use since then are in [BUILD.md](BUILD.md#printing), and their strength in [STRENGTH.md](STRENGTH.md).

**None of eleven sliced configurations passed the default fall, target and path checks together.** The best historical default factor among cases that retained all targets and paths was 0.93, below the 1.0 target. All eleven predicted local yielding in stiffer impacts. Retain the existing three-wall CAD as the comparison baseline. There is no physical SO-Duck or print release.

## Simulation results

The three support columns show the minimum unloaded margin in mm over the seven layouts for the 85 targets, stored motion rows and rounded playback. The last four columns give the minimum strength factor **across** the layers. A value below one predicts local yielding. The [full results](print_strength.txt) give both layer directions, gravity, stalled pushes, worst locations and screw loads. The [first ten slices](PRINT_REPLAY.md) include the four standard controls excluded here for excess shoulder torque. The other six are repeated here along with five new shelf settings.

| Settings | Core | Mount g | Targets | Stored | Grid | Default historical | Default hub | Stiffer historical | Stiffer hub |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| light | 15% none | 64.22 | 5.101 | 5.025 | 4.995 | 0.63 | 0.90 | 0.35 | 0.54 |
| light | 17% paired | 74.78 | 5.114 | 5.151 | 5.120 | 0.90 | 1.00 | 0.53 | 0.67 |
| light | 19% none | 71.19 | 5.181 | 5.105 | 5.075 | 0.76 | 1.07 | 0.38 | 0.58 |
| light | 19% shelf | 75.12 | 5.104 | 5.153 | 5.122 | 0.93 | 1.04 | 0.42 | 0.69 |
| mixed | 14% shelf | 71.20 | 5.172 | 5.097 | 5.067 | 0.90 | 1.16 | 0.34 | 0.63 |
| mixed | 15% shelf | 73.03 | 5.159 | 5.118 | 5.088 | 0.83 | 0.94 | 0.37 | 0.64 |
| mixed | 16% shelf | 74.32 | 5.122 | 5.134 | 5.104 | 0.93 | 1.10 | 0.39 | 0.66 |
| mixed | 17% paired | 78.72 | 4.995 | 5.185 | 5.117 | 0.99 | 1.07 | 0.50 | 0.69 |
| mixed | 17% shelf | 75.63 | 5.085 | 5.148 | 5.118 | 0.91 | 1.03 | 0.41 | 0.67 |
| mixed | 18% shelf | 77.45 | 5.038 | 5.169 | 5.129 | 0.91 | 1.08 | 0.44 | 0.69 |
| mixed | 19% shelf | 79.10 | 4.989 | 5.188 | 5.118 | 1.11 | 1.20 | 0.42 | 0.72 |

The light 19% shelf case drops from the [CAD estimate](LOCAL_CORE.md) of 1.07 to 0.93 on historical default falls. Both the mass distribution and wall assumptions changed. The mixed 19% shelf case reaches 1.11 but leaves 4.98872 mm at target 75 with rear equipment. Reducing the sparse fill recovers that target. The paired modifier is a separate geometry inside the core. Cases near 1.00 are sensitive to rounding and model assumptions.

For example, the 16% mixed shelf keeps 5.104 mm on rounded playback. Its critical historical default case is a backward push while reaching with the limp response. The worst location is near the servo tail. The separate hub factor of 1.10 cannot cover this failure. The screw-only estimates for a stalled push reach 239 N neck shear and 283 N shelf pull against allowances of 151 and 270 N. The historical default falls raise those estimates to 463 and 550 N.

The [socket equilibrium study](SOCKET_LOADS.md) tests how much bearing can relieve neck screw shear over the entire load history.

## What the fall labels mean

The historical group pools the two original starting postures with an empty, closed jaw. The raw label `walking` means the upstream initial legs and parked arm. The other posture, `reaching`, uses target 66. The new `carry` group starts from the exported walking hub for both legs and arm with the jaw open at 0.9 rad, as commanded in [walking mode](../robot/soduck/modes.py). These are pushes from rest. They do not qualify a walking policy.

For each posture the simulator uses four directions, two fall reactions (low holding limit and limp arm) and contact time constants of 20 and 10 ms. This study predates the [full history check](FALL_HISTORY.md). The earlier calculation retained the 40 largest seat moment magnitudes per trace for the stress and screw screens. These samples may miss other peaks. The original 64-run fall archive regenerated unchanged. The historical and additional load traces also matched when the global step recorder was replaced by a per-run observer.

## Model limits

The [slicer study](PRINT_REPLAY.md) supplies the mass and centroid of each printed part. The model keeps approximate rotational inertias. Equipment is included in the seven static layouts and omitted from falls. On the 0.75 mm mesh the mount wall is three nominal widths, 1.26 mm light or 1.35 mm mixed. The existing effective stiffness model applies inside the walls and the selected core region is solid. The load model uses an affine correction to positive element masses to match the sliced weight and all three first moments. It rejects nonpositive weights. The analysis does not resolve filament paths, interlayer defects or actual joint contact.

## Reproduction

SO-Duck 4bc3562 with this change, Physical Engineering 7df7a41 and the [slicer setup](PRINT_REPLAY.md#reproduction). Use the first two columns for each case, omitting the modifier for uniform cores. The program runs in a scratch copy. Target or path failures return nonzero after diagnostics. Strength factors are numerical results, so an exit code alone cannot establish a pass.

```sh
python hollow/print_replay.py --settings mixed --fill 16 --modifier shelf --strength
python -m pytest hollow/tests/test_print_strength.py hollow/tests/test_print_replay.py -q
```
