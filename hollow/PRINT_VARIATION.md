# Effect of print mass variation on static support

**This is the record of a study before 2026-12-23.** The parts and settings in use since then are in [BUILD.md](BUILD.md#printing), and their strength in [STRENGTH.md](STRENGTH.md).

**The 18% band9 profile keeps all 85 targets and both path checks when each print changes by up to 0.5 g independently in this model.** At 1 g the targets still pass, but the rounded study reach to target 90 falls to 4.925 mm. None of the three profiles clears all checks at 1 g. The 75.1 g comparison mount remains the fabrication reference.

These are new simulations of the [three nominal passes](FALL_HISTORY.md) at SO-Duck 72a9335 with Physical Engineering 7df7a41. The variations are sensitivity cases. No actual print masses, centres or process tolerances are known. The [earlier sensitivity check](SHELF_BANDS.md) changed the mount alone.

The [follow-up link comparison](LINK_PROFILES.md) changes the forearm and wrist settings, rechecks the neck under the new loads and tests whether the end layers change the stiffness verdict.

## Minimum support in mm

Each row takes the minimum over seven layouts and, for nonzero changes, eight combinations of lighter and heavier prints. The three columns may have different limiting cases. The decision uses unrounded distances and both shoulder torque limits.

| Profile | Change per print | Target | Stored | 20 ms grid | Result |
| --- | ---: | ---: | ---: | ---: | --- |
| 18% band9 | 0 g | 5.08578 | 5.14886 | 5.11840 | PASS |
| 18% band9 | 0.25 g | 5.06449 | 5.10056 | 5.07008 | PASS |
| 18% band9 | 0.5 g | 5.04319 | 5.05226 | 5.02176 | PASS |
| 18% band9 | 1 g | 5.00058 | 4.95570 | 4.92517 | FAIL |
| 19% band6 | 0 g | 5.01703 | 5.17457 | 5.12799 | PASS |
| 19% band6 | 0.25 g | 4.99573 | 5.12629 | 5.09574 | FAIL |
| 19% band6 | 0.5 g | 4.97442 | 5.07802 | 5.04745 | FAIL |
| 19% band6 | 1 g | 4.93179 | 4.98152 | 4.95092 | FAIL |
| 19% band11 | 0 g | 5.04149 | 5.16632 | 5.13580 | PASS |
| 19% band11 | 0.25 g | 5.02021 | 5.11804 | 5.08750 | PASS |
| 19% band11 | 0.5 g | 4.99892 | 5.06976 | 5.03921 | FAIL |
| 19% band11 | 1 g | 4.95633 | 4.97325 | 4.94267 | FAIL |

[Detailed results](print_variation.txt) give the sliced masses and centres, limiting targets, paths and sample indices, and empty and loaded shoulder torque reserves. Signs are in mount, forearm, wrist order. The limiting target is 75 with rear electronics, a heavier mount and both links lighter. The limiting perturbed grid case has the opposite signs and six leads. For band9 at 18% with 1 g changes, the empty shoulder reserve at target 65 is only 0.161 mN m with all three prints heavier. The loaded reserve at target 66 is 104.552 mN m.

## Method and limits

PrusaSlicer 2.7.2 uses the [mixed settings and band modifiers](SHELF_BANDS.md). For each profile the script replaces the plastic mass and first moment of each part with its slice in a temporary copy. The perturbations then add or remove mass at those same three plastic centres. Servo masses stay fixed. Each case checks 85 target postures, 41,294 stored path samples and 51,310 grid samples plus hubs and jaw ranges with zero calibration offsets. The [path replay](../spikes/handoff/check_paths.py) also tests any interior jaw minimum. Each path uses the original joint commands.

For a fixed pose, jaw angle and support edge, multiplying the margin above 5 mm by total mass gives an affine function of the three mass changes. Total mass stays positive. The two signed shoulder moments are affine too, and each absolute torque limit is a pair of linear inequalities. Checking every corner therefore covers every combination inside the box for these constraints. The same argument applies separately to each allowed jaw angle. It does not cover shifts in plastic centres, tracking errors, contact dynamics or variation in stiffness. No new fall or joint strength claim follows from this replay.

As a cross-check, the original [single-profile replay](print_replay.py) rebuilt the XML and guard directly from the 18% band9 slice twice. The mount lost 0.5 g and then 1 g while each link gained the same amount. Stored and grid minima agreed with the table within 0.000002 mm. At 1 g, four of the 357 grid samples on the outward reach to target 90 with six leads fell below 5 mm. Both runs kept all 85 targets. The single-profile check and the sweep share the kinematics and support calculation.

## Reproduction

Use the [print replay setup](PRINT_REPLAY.md#reproduction) and run each command from the repository root. Each full sweep returns nonzero because it includes a failed 1 g case. The final single-radius simulation is a passing control.

```sh
python -m pytest hollow/tests/test_print_variation.py -q
python hollow/print_variation.py --fill 18 --modifier band9
python hollow/print_variation.py --fill 19 --modifier band6
python hollow/print_variation.py --fill 19 --modifier band11
python hollow/print_variation.py --fill 18 --modifier band9 --grams 0.5
```
