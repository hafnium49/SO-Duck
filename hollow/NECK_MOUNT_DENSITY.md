# Neck mount: effective print-density check

## Result

At the modeled print settings, the neck mount went from **0.360 to 0.441 g/cm³** (+22.5%) and 60.44 to 75.11 g (+24.3%). This is **estimated bare-part mass per CAD solid volume before slicing**, not the material density of PLA (1.24 g/cm³), a bounding-box density, or a physical measurement. CAD volumes already exclude modeled holes and cutouts; the numerator additionally discounts slicer infill voids.

At the **same two-wall profile**, the updated mount is **0.356 g/cm³ and 60.63 g**, versus **0.360 g/cm³ and 60.44 g** previously. The geometry changes add an estimated 0.19 g at the old profile; the third wall adds 14.47 g to the updated geometry. Thus more perimeters, not a change to PLA or infill percentage, explain nearly all the mass increase. The updated mount uses three walls in PR #64, which is the intended design, not an alternate material.

## Original parts and custom links

All rows below use 15% infill and the same bare-part model. The stock parts have no verified factory/physical print profile. Their two-wall values are a comparison assumption, not a claim that these are their actual densities.

| Part / source | CAD volume (cm³) | Surface (mm²) | Mass at 2 walls (g) | Density at 2 walls (g/cm³) | Density at 3 walls (g/cm³) |
|---|---:|---:|---:|---:|---:|
| Previous neck mount, main at `b37631f` | 167.875 | 30,799.073 | 60.44 | 0.360 | 0.447 |
| Updated neck mount, PR #64 at `00d7a2c` | 170.346 | 30,517.359 | 60.63 | 0.356 | **0.441** |
| Custom elbow-to-forearm-roll, PR #64 | 81.159 | 34,497.293 | 47.82 | 0.589 | 0.791 |
| Custom forearm-roll-to-wrist, PR #64 | 44.989 | 20,637.025 | 27.94 | 0.621 | 0.839 |
| Original SO-101 Base_motor_holder, direct donor | 23.716 | 13,304.619 | 17.03 | 0.718 | 0.984 |
| Original SO-101 Upper_arm | 117.402 | 27,917.672 | 48.32 | 0.412 | 0.524 |
| Original SO-101 Rotation_Pitch | 68.803 | 18,187.338 | 30.05 | 0.437 | 0.562 |

The three-wall custom mount is about **39% less dense** than the modeled two-wall stock donor yet is much heavier because the full mount's CAD volume is about **7.2×** the donor's. It is near the two-wall stock pitch link (0.437), but this is not strength parity: their functions and load paths differ. The SO-101 pieces are the original-arm comparison references, not the removed Open Duck neck assembly. The pristine base holder is distinct from the clipped section reused inside the mount. Servo, horn, screws, wiring and supports are excluded throughout.

### How this was checked

Sources: [previous mount mesh](https://github.com/hafnium49/SO-Duck/blob/b37631f6c0f44ffb9682197eafd2158ecb062420/hollow/parts/neck_socket_mount.stl), [PR #64 revision](https://github.com/hafnium49/SO-Duck/pull/64) and [pinned model constants](https://github.com/hafnium49/SO-Duck/blob/00d7a2c846137725840e6351ecfdef286a7330c6/hollow/cad/params.py). Custom meshes are `hollow/parts/{neck_socket_mount,elbow_to_forearm_roll,forearm_roll_to_wrist}.stl`; stock originals are `stock/assets/{base_motor_holder_so101_v1,upper_arm_so101_v1,rotation_pitch_so101_v1}.stl`, all at `00d7a2c846137725840e6351ecfdef286a7330c6` unless otherwise noted. The stock asset coordinates are in meters, converted to mm before computing area and volume. Check: the stock upper arm spans 142.17 mm and the new mount measures 80.50 × 48.00 × 126.70 mm.

Read the binary STL triangles; check that the byte count is `84 + 50 × triangle_count` and every undirected edge has exactly two oppositely directed uses. All seven meshes reported above passed. An additional stock shoulder seat mesh (`motor_holder_so101_base_v1.stl`, not the base donor) has a non-manifold edge and is excluded, rather than silently repaired. Sum triangle areas with `0.5 × norm((b-a) × (c-a))` and oriented enclosed volume with `abs(sum(dot(a,(b-a) × (c-a))/6))`. With `V` in mm³ and `A` in mm²:

```text
wall_mm = 0.90 or 1.35
skin_mm3 = min(V, A * wall_mm)
grams = 0.00124 * (skin_mm3 + 0.15 * (V - skin_mm3))
effective_density_g_cm3 = grams / (V / 1000)
```

The old and current neck mass estimates round to the repository's 60.4 and 75.1 g; the upper-arm estimate rounds to the published 48.3 g. This validates input units and reproduces the repository's printed-mass rule; it does not independently validate that rule. The area-times-thickness approximation can overlap the modeled shell around corners or thin sections and is not a slicer or measured mass.

## What would verify the print

First reslice the two pinned mounts and stock donor with recorded printer, material, orientation, line width, layers and infill. Use the same profile for the geometry comparison and a separate two-versus-three wall comparison. Report model-only material, not supports, brims or purge. Then, if parts are printed or available, weigh each cleaned, unassembled part without hardware; record the scale resolution, actual profile and part revision and divide the mass by the same CAD denominator above. An original of unknown manufacture is a separate as-built comparison, not a matched-print control. No slicer run, printing, physical weighing, or hardware validation was performed here. A heavier actual mount must not be inferred safe from this comparison; [the modeled walking margin is already tight](https://github.com/hafnium49/SO-Duck/blob/00d7a2c846137725840e6351ecfdef286a7330c6/hollow/STRENGTH.md#why-not-1).
