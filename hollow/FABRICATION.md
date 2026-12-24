# Fabrication review of the comparison design

**This is the record of the parts before 2026-12-23.** The parts and settings to print are in [BUILD.md](BUILD.md#printing), with one [project file](parts/print_project.3mf) for all of them. `python hollow/cad/build_parts.py --check` holds their STEP and STL files to the drawing within the same sampled 0.05 mm, and `python hollow/print_project.py --check` holds the project to the STL files and the settings.

The source is SO-Duck `8f9341e`. Physical Engineering `7df7a41` inspected all three STEP files and found one solid in each. The native checks below use the unchanged export files from `38799b0` (PR #76, job 155028467963). The CAD parameter file differs only in commentary. The comparison mount still predicts yielding in a default fall. This review makes no change to its print profile.

| Part | Printed mass estimate | Walls and axis up | STEP / STL gaps in mm, pinned CAD |
| --- | --- | --- | --- |
| Neck socket mount | 75.1 g | 3, +y | 0.005 / 0.000 |
| Elbow to forearm roll | 47.8 g | 2, +y | 0.016 / 0.005 |
| Forearm roll to wrist | 28.0 g | 2, +x | 0.003 / 0.023 |

[Build settings](BUILD.md#printing) use PLA, 0.4 mm nozzle, 0.2 mm layers and 15% infill. The model assumes 0.45 mm per wall. All three STLs and the separate parking pad bound volumes. The pad is required for parking. Stock parts, screw sizes and the six cable lengths are checked against the [build list](../BUILD_PLAN.md) and [wiring list](../WIRING.md#purchase-list).

Run `python hollow/cad/build_parts.py --check` with [the pinned environment](../crosswise/requirements.txt), then `python -m pytest hollow/tests/test_parts_list.py hollow/tests/test_docs.py -q` after the [standard setup](../HANDOFF.md#setting-up-on-another-pc). The sampled surface limit is 0.05 mm. CadQuery 2.7.0 passed on the pinned runner. A second run on ARM with CadQuery 2.8.0 and OCP 7.9.3.1.1 measured 0.065 mm for the forearm STL and failed. This review changed no tolerance or mesh. #88 has since exported all three STLs again, and they pass the same limit on ARM ([print meshes](PRINT_MESHES.md)).

The [seats are tried with a servo](../OWNER_TASKS.md#3-print-and-buy) before assembly. The assembly order seats its four horn screws before the wrist servo closes access. Seat friction, filing, fastener engagement, cable bends, print variation and survival of an impact remain unverified.
