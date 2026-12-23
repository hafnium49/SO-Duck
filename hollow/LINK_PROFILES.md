# Link settings and the neck support margin

**This is the record of a study before 2026-12-23.** The parts and settings in use since then are in [BUILD.md](BUILD.md#printing), and their strength in [STRENGTH.md](STRENGTH.md).

**One profile, 17-caps2, keeps 5 mm of support under independent ±1 g changes and passes the nominal default fall and uniform-wall link checks. It fails when end layers are modeled separately.** The forearm tool movement changes from 0.692 to 0.777 mm against a 0.71 mm limit. The historical stiffer-contact factor is 0.394 and the historical default screw demand with bearing exceeds the allowance. No profile is qualified for fabrication by this comparison.

This is a slicer and simulation study on SO-Duck 0c20593 with Physical Engineering 7df7a41. Nothing has been printed. The original three-wall comparison mount remains the fabrication reference.

## What changed

The [previous sweep](PRINT_VARIATION.md) found that the reach to 90 could fall below 5 mm when the mount was lighter and both links heavier by 1 g each. In the opposite direction, target 75 with rear electronics limited the available change. This study keeps the [band9 reinforcement](SHELF_BANDS.md), three mount walls of 0.45 mm, four solid layers per face and the same motions. The mount gyroid fill is the number before each setting name. The forearm and wrist keep two walls. The table gives extrusion width in mm, solid layers per face and gyroid fill.

| Setting | Forearm | Wrist |
| --- | --- | --- |
| mixed, previous control | 0.42, 3, 15% | 0.42, 3, 15% |
| links41 | 0.41, 3, 15% | 0.41, 3, 15% |
| wrist12 | 0.45, 3, 12% | 0.40, 3, 12% |
| wrist15 | 0.45, 3, 12% | 0.40, 3, 15% |
| caps2 | 0.45, 2, 15% | 0.40, 3, 15% |

PrusaSlicer 2.7.2 on Linux ARM produced the masses and first moments for temporary models. The [results](link_profiles.txt) include nominal targets, shoulder reserves, path minima, perturbed cases, loads in both layer directions, and screw and bearing bounds. Every profile below was checked against the stored postures and the exact meshes at 5,000 random and 1,000 boundary poses. The geometry and motion export are unchanged.

## Support and impact results

The first three distances in mm take the worst independent ±1 g change at the fixed centre of each print. Each profile covers seven equipment layouts, 85 targets, 41,294 stored samples and 51,310 rounded samples per layout and mass combination, including separate checks of the jaw ranges. The minimum is 5 mm. Both shoulder limits also apply to the targets.

The four impact columns apply to the **nominal** slice only. They show the minimum factor across layers on the 0.75 mm mesh over the [complete load histories](FALL_HISTORY.md) of 48 simulated pushes per profile. Historical covers the parked and reaching cases. Hub covers the stationary walking posture. The target is at least 1 in both default groups. Values below 1 predict yielding. The final column gives historical default neck screw shear divided by the assumed allowance in the [frictionless bearing model](SOCKET_LOADS.md). Values above 1 exceed that allowance.

| Profile | Target | Stored | Grid | Default historical | Default hub | Stiffer historical | Stiffer hub | Bearing ratio |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 17-caps2 | 5.01298 | 5.03967 | 5.00926 | 1.06074 | 1.32665 | 0.39358 | 0.69038 | 1.9139 |
| 16-caps2 | 5.04827 | 5.02613 | 4.99576 | 1.01657 | 1.29638 | 0.37362 | 0.69413 | 1.9237 |
| 17-wrist15 | 5.00625 | 5.04615 | 5.01574 | 1.05477 | 1.32095 | 0.39408 | 0.69086 | 1.9165 |
| 16-wrist12 | 5.00189 | 5.13551 | 5.07104 | 0.93161 | 1.24762 | 0.38091 | 0.72966 | 1.8696 |
| 16-wrist15 | 5.04153 | 5.03261 | 5.00224 | 1.01548 | 1.29745 | 0.37095 | 0.69449 | 1.9196 |
| 17-links41 | 5.02148 | 5.05988 | 5.02949 | 0.98738 | 1.31463 | 0.38940 | 0.68730 | 1.9223 |
| 16-links41 | 5.05678 | 5.04634 | 5.01599 | 0.96702 | 1.27362 | 0.40716 | 0.71586 | 1.8695 |

At 17-caps2 the worst target is 75 with rear equipment, the mount 1 g heavier and both links 1 g lighter. The worst rounded path goes to 90 with six leads and the opposite signs. Only 0.00926 mm remains over the threshold. The 16-caps2 grid result misses the limit. The grip, tracking and physical stability of a robot cannot be inferred from this margin.

## Link deflection

The [stiffness checks](tests/test_stiffness.py) expect the worst seat rotation under a unit moment to be below twice the largest stock value of 0.257 degrees per N m. The forearm limit is 48 g, tool displacement at most 0.71 mm, and at least 8% improvement in rotational stiffness per gram over the short slabs. The ratio is (0.451 × 48) divided by the product of seat rotation and printed mass. The screen uses unrounded values.

For the earlier mixed profile, replaying the saved 18% band9 slice gives 0.4254076 degrees per N m and 0.7048834 mm at 47.286682 g for the forearm. The ratio is 1.07615, below 1.08. This is a new comparison with the sliced mass and two 0.42 mm perimeters. The [reference table of that day](https://github.com/hafnium49/SO-Duck/blob/96ac6f1fcaec02f7504920aafdf6e8dfca240013/hollow/stiffness.csv) uses a 0.90 mm wall and the CAD mass. Its result is unchanged.

| Profile | Link | g | Degrees per N m | Tool mm | Forearm ratio | Result |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| 17-caps2 | Forearm | 47.148021 | 0.4167710 | 0.6916429 | 1.10168 | PASS |
| 17-caps2 | Wrist | 26.866913 | 0.2889858 | 0.3738002 | – | PASS |
| 16-caps2 | Forearm | 47.148021 | 0.4167710 | 0.6916429 | 1.10168 | PASS |
| 16-caps2 | Wrist | 26.866913 | 0.2889858 | 0.3738002 | – | PASS |
| 17-wrist15 | Forearm | 47.096596 | 0.4349033 | 0.7077222 | 1.05690 | FAIL |
| 17-wrist15 | Wrist | 26.866913 | 0.2889858 | 0.3738002 | – | PASS |
| 16-wrist12 | Forearm | 47.096596 | 0.4349033 | 0.7074041 | 1.05690 | FAIL |
| 16-wrist12 | Wrist | 25.889197 | 0.3082371 | 0.3986512 | – | PASS |
| 16-wrist15 | Forearm | 47.096596 | 0.4349033 | 0.7077222 | 1.05690 | FAIL |
| 16-wrist15 | Wrist | 26.866913 | 0.2889858 | 0.3738002 | – | PASS |
| 17-links41 | Forearm | 46.251681 | 0.5464504 | 0.9075097 | 0.85652 | FAIL |
| 17-links41 | Wrist | 27.335825 | 0.2889858 | 0.3738002 | – | PASS |
| 16-links41 | Forearm | 46.251681 | 0.5464504 | 0.9075097 | 0.85652 | FAIL |
| 16-links41 | Wrist | 27.335825 | 0.2889858 | 0.3738002 | – | PASS |

The [link model](stiffness.py) clamps the fastener area, loads the servo seat and uses a 100 g payload in the zero pose. Carried masses come from the reweighted XML. The default stiffness grid represents all faces by the nominal perimeter thickness. It cannot represent individual deposited roads or the thinner top and bottom skins. In particular, the effective end layers of caps2 need separate verification. The 1 mm elements use three cells per axis. A small width change can include or exclude a whole row of cells. The sharp difference between 0.41 and 0.42 mm lines does not establish such a change on real parts. Centroid shifts, tracking errors, physical print quality, fastener preload and real contact stiffness remain unverified.

### Sensitivity to end layers

The second calculation takes each cross section perpendicular to the print axis (+y forearm, +x wrist), applies the two perimeters in that plane, and adds the solid layers along the print axis. It rounds the end thickness to the nearest grid cell at three cells per mm. The two nominal 0.2 mm layers of caps2 become one cell. Three layers become two cells. This estimates a change of stiffness, with discretization error. It is neither a toolpath-resolved simulation nor a physical measurement.

The following results use the same sliced masses, link geometry and loads as above. Only the skin model changes. One run per link pair suffices because the neck mount is upstream of both seats. The previous mixed control uses 18% band9, wrist12 uses 16% and the other rows use 17%. The [log](link_profiles.txt) includes both links and decisions. No forearm in this table passes all three forearm checks.

| Setting | Forearm degrees per N m | Forearm tool mm | Wrist degrees per N m | Wrist tool mm |
| --- | ---: | ---: | ---: | ---: |
| mixed | 0.4649243 | 0.7578256 | 0.2754050 | 0.3584392 |
| links41 | 0.5919373 | 0.9958017 | 0.3326880 | 0.4327727 |
| wrist12 | 0.4825004 | 0.7696504 | 0.3577166 | 0.4655122 |
| wrist15 | 0.4825004 | 0.7699947 | 0.3326880 | 0.4327727 |
| caps2 | 0.4958267 | 0.7769725 | 0.3326880 | 0.4327727 |

## Reproduction

With the [slicer and hollow setup](PRINT_REPLAY.md#reproduction), run the following from the repository root. Substitute each profile and mount fill from the table. The first command returns failure if a target or motion fails at nominal or varied mass. The second runs the posture, guard and link checks, the bearing calculation and the full nominal neck analysis. The third command repeats the link check with the separate end layers. A failed link check returns nonzero after reporting. The strength factors and joint loads are separate reported results and need comparison with the limits above regardless of exit status.

```sh
python hollow/print_variation.py --settings wrist15 --fill 17 --modifier band9 --grams 1
python hollow/print_replay.py --settings wrist15 --fill 17 --modifier band9 --verify --check-links --socket --strength
python hollow/print_replay.py --settings caps2 --fill 17 --modifier band9 --check-layers
python -m pytest hollow/tests/test_link_profiles.py hollow/tests/test_print_variation.py -q
```
