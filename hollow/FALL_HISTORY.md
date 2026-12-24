# Peak stress over the full simulated fall history

**This is the record of a study before 2026-12-23.** The parts and settings in use since then are in [BUILD.md](BUILD.md#printing), and their strength in [STRENGTH.md](STRENGTH.md).

**Three shelf profiles meet the nominal support and default impact targets.** The full history gives 0.99929 for band11 at 18%, just below the 1.0 threshold that the earlier report could only show as 1.00. That case fails. This result does not change the fabrication reference.

## Verification

SO-Duck 65cf71f with the [revised calculation](strength.py), Physical Engineering 7df7a41. The six shortlisted [shelf bands](SHELF_BANDS.md) use the same sliced weights, first moments, stiffened regions and walls as before. Each 0.75 mm run solves the nine static unit loads again and reruns the 48 pushes. The first results column is the earlier historical default screen with 40 moment samples per push. The following four columns cover all recorded time steps and show minimum factors across layers. Values below one predict local yielding.

| Gyroid | Band start, mm from centre | Earlier default | Default historical | Default hub | Stiffer historical | Stiffer hub |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 18% | 6 | 0.97 | 0.97166 | 1.05086 | 0.43600 | 0.71859 |
| 18% | 9 | 1.09 | 1.09251 | 1.12879 | 0.43963 | 0.75469 |
| 18% | 11 | 1.00 | 0.99929 | 1.15953 | 0.44017 | 0.75356 |
| 19% | 6 | 1.10 | 1.10393 | 1.11999 | 0.42202 | 0.74359 |
| 19% | 9 | 0.98 | 0.98415 | 1.16103 | 0.41859 | 0.69012 |
| 19% | 11 | 1.02 | 1.01786 | 1.20256 | 0.41847 | 0.72858 |

[Full results](fall_history.txt) include the separate along-layer factors, times, critical locations, gravity and stalled loads, and screw bounds. Extra digits distinguish threshold crossings in simulation. They do not imply physical accuracy.

Band9 at 18% has the greatest minimum target support among the three passes. In its default historical group, 49 vertices cover 12,032 time samples. The minimum factor is 1.09251 in the backward push from target 66 with the limp response, at 1.838 s from simulation start. For the stationary walking hub the default factor is 1.12879. Stiffer contacts give 0.43963 and 0.75469 respectively. Screw-only historical default shear reaches 459 N against 151 N. Even the separate frictionless bearing model requires 1.91 times the assumed shear allowance. These are simulation results only.

The 75.1 g CAD reference was rerun for 32 pushes on each of two meshes. The [1 mm result](https://github.com/hafnium49/SO-Duck/blob/96ac6f1fcaec02f7504920aafdf6e8dfca240013/hollow/strength.txt) gives 1.02803 across layers in default impacts. The older 1.02 value also predates the change in the print meshes, so the difference cannot be attributed to sample selection alone. The [0.75 mm result](https://github.com/hafnium49/SO-Duck/blob/96ac6f1fcaec02f7504920aafdf6e8dfca240013/hollow/strength_075.txt) governs the comparison at 0.72107 for default impacts and 0.35812 for stiffer impacts. The reference has no physical qualification.

## Why the reduction works

The previous screen sorted each fall by moment magnitude at the seat. A load with a smaller moment can still have a large force or act along a weaker direction. The tests include a case where the peak force is outside the 40 largest moments.

The new calculation groups records by contact model, keeping the stationary walking hub separate from the parked and reaching postures. Each sample supplies three force components in N and three moment components about the seat in N m. The three gravity coefficients are zero for every impact sample. This model maps those six inputs linearly to each element's stress tensor.

At a fixed element, von Mises stress and the across-layer failure index are norms of linear combinations of the six inputs. Their maxima over elements are convex functions of the six load components. A weighted average of loads therefore cannot exceed the largest failure index of the contributing loads. It suffices to evaluate every vertex of the convex hull of the observed loads. Axis scaling preserves convex combinations. Degenerate inputs or a hull solver error fall back to evaluating all samples. Nonfinite loads fail the check.

The 99.9th percentile describes stresses under the single reported critical load. It is not a maximum over time. Screw bounds use the entire sequence directly. The [socket study](SOCKET_LOADS.md) separately accounts for frictionless bearing. This change concerns impact sampling only. The stalled tool push still screens 30 directions per target. It does not address time discretization, finite element mesh sensitivity, omitted equipment, filament defects or real contact stiffness.

## Reproduction

With the [slicer and hollow prerequisites](PRINT_REPLAY.md#reproduction), run from the repository root. Repeat the last simulation for each table row. The earlier 40-sample reports are retained as comparisons.

```sh
# at commit 96ac6f1; later the first two compute the mount of 2026-12-23
python hollow/strength.py
python hollow/strength.py --element 0.75 --out hollow/strength_075.txt
python hollow/print_replay.py --settings mixed --fill 18 --modifier band9 --verify --socket --strength
python -m pytest hollow/tests/test_fall_history.py -q
```
