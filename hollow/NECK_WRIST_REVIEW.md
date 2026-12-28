# How the wrist and neck use printed plastic

The best change in this comparison is a **taper into the wrist servo seat**. It reduces predicted rotation by 33% with 0.26 g more plastic. **Keep the neck upright and collar**. Two attempts to move plastic out of the neck core and into its walls at similar weight barely changed rotation.

**This is the record of a study before 2026-12-23.** The parts and settings in use since then are in [BUILD.md](BUILD.md#printing), and their strength in [STRENGTH.md](STRENGTH.md). The wrist link has been a shaped arm since 2026-12-25.

The print files used the combined taper then. The straight wrist [STEP](review-meshes/straight-wrist-a0ac58c.step) and [STL](review-meshes/straight-wrist-a0ac58c.stl) are historical references from `a0ac58c`. The neck comparison keeps the original wrist mass and center fixed so all neck variants carry the same load. All masses below come from slicing unless marked as CAD estimates. No parts were printed or load tested.

## Wrist link

![Straight and tapered wrists with the added slopes highlighted and the corresponding print layers](wrist-comparison.png)

The SO-101 horn cheek and wrist servo pocket overlap 31,256 of 43,589 mm³ of the straight wrist STEP solid (71.7%). The custom bridge is a 22.5 × 28 mm block. Four 6.2 mm driver bores leave 509 mm² of section at z = 20 mm. Slicing makes a shell around a sparse core, including walls around each bore.

![Straight and tapered wrist layers flanking the energy map of the straight wrist](wrist-loads.png)

In this study figure, “Current” means the original straight wrist and “Trial” means the combined taper. The outer panels show toolpaths at print height 24 mm, +X up. The dotted corners on the right trace the former transition. The rear taper lies in another plane. The middle panel shows where a 1 N·m moment stores strain energy. The band from z = 33 to 42 mm accounts for **52.3%** of the total, against **10.6%** from z = 12 to 25 mm along the straight bridge. For the gravity direction that moves the tool most, the same bands account for 51.2% and 11.3%.

| Geometry | Part mass | Worst rotation (°/N·m) | Tool shift (mm) |
| --- | ---: | ---: | ---: |
| Straight wrist | 30.02 g | 0.331 | 0.427 |
| Two side gussets | 30.10 g | 0.260 | 0.338 |
| Rear taper | 30.20 g | 0.254 | 0.325 |
| Both sides and rear taper | 30.28 g | 0.223 | 0.288 |
| Straight wrist at 30% infill | 34.28 g | 0.287 | 0.370 |

The combined taper brings the energy share of the seat band down from 52% to 34% under a moment. The two 45° side gussets spread the bridge out from y = ±14 to ±20.9 mm. The third spreads it toward x = −20.8 mm. They run into the bottom of the servo pocket and leave the mating surfaces and four driver paths alone. [The trial function](seat_review.py) applies the prisms that the CAD generator had then to the archived straight STEP solid.

For rotational stiffness per gram, divide one by the product of worst rotation per unit moment and part mass. With unrounded numbers the combined taper gains **47%**. A second calculation at 0.75 mm element spacing gives 0.391 and 0.250°/N·m, a 36.2% reduction in rotation. Both comparisons load exactly the same points on the old and new seat at each spacing. The extra 8 and 25 nodes inside the padded load box are excluded.

For scale, the [SO-101 wrist reference](stiffness.csv) gives 0.257°/N·m at 23.1 g, against 0.331°/N·m at 27.8 g for the original straight bridge under the same CAD mass rule. That is about 35% less rotational stiffness per gram for the custom wrist. The stock link has a different span and load path, and the grid can overestimate thin-wall stiffness by up to 30%. The comparison between two versions of the same custom part is more informative.

Before adoption, the combined trial passed the 16 original checks in [test_wrist_link.py](tests/test_wrist_link.py), including driver and connector access, insertion and roll from −155° to +155° in 5° steps. The three added prisms were screened against the other meshes in 41,319 [stored motion](../spikes/stored_motions/replay.py) frames and all 91 reachable target postures. They added no mesh intersections and cleared the 5 mm requirement between nonadjacent arm bodies. This differential screen covers the additions only. It does not certify cable routing or collisions between sample times.

## Neck mount

The trimmed SO-101 base holder overlaps 16,366 of 167,651 mm³ (9.8%). The custom plug, slope, shelf and collar solve a different mounting problem from the stock base. The upright grows from 26.7 × 31.8 mm in the socket to 40 mm wide above it, then 44 mm wide higher up. The 48 mm collar already passes through a 50 mm opening with only 1 mm per side.

![Neck layer before 2026-12-23, and projected energy under a moment and the worst gravity direction](neck-loads.png)

The left panel shows the +Y-up slice at 24 mm. The front strip joins the rest of the holder in other layers. At z ≥ 150 mm the yaw holder region stores 51.1% of the energy under the worst moment, but only 26.7% under the gravity direction that moves the tool most. The slope at z = 88–128 mm accounts for 44.8% in the latter case. Removing that slope to save mass would cut through a loaded section.

| Perimeters | Solid layers per face | Gyroid | Part mass | Worst rotation (°/N·m) | Tool shift (mm) |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 2 | 4 | 15% | 61.83 g | 0.385 | 4.856 |
| 3 | 4 | 10.6% | 62.19 g | 0.381 | 4.860 |
| 2 | 6 | 11% | 60.80 g | 0.377 | 5.032 |
| 2 | 4 | 30% | 86.08 g | 0.292 | 3.355 |

The first two alternatives are within 1.1 g of the reference and reduce rotation by just 1–2%. Neither improves displacement under gravity. Doubling infill costs 24.25 g, for about 5% less rotational stiffness per gram. There is a tradeoff for positioning. The denser neck cuts the tool shift under gravity by 31%, or about 4% more inverse displacement per gram at that load. The neck and wrist carry different masses over different lever arms.

## Filament and balance

PrusaSlicer 2.9.2, 1.75 mm PLA at 1.24 g/cm³, 0.4 mm nozzle, 0.2 mm layers including the first, gyroid, automatic supports with a 0.2 mm contact gap. The reference uses two 0.45 mm perimeters and four top and bottom layers with minimum thickness overrides disabled. The other arm link is the published forearm, +Y up. Brims and skirts are omitted for accounting only. [BUILD.md](BUILD.md) still specifies a brim for the mount.

| Reference slice | Perimeters | Solid and bridge fill | Sparse fill | Supports, excluded |
| --- | ---: | ---: | ---: | ---: |
| Straight wrist | 14.79 g | 8.43 g | 6.80 g | 9.84 g |
| Tapered wrist | 14.81 g | 8.36 g | 7.11 g | 9.95 g |
| Neck | 18.50 g | 15.43 g | 27.90 g | 18.31 g |

With the tapered wrist, the reference slices weigh 61.83 g for the neck, 50.64 g for the forearm and 30.28 g for the wrist. With 0.42 mm lines and three solid layers per face at the same 15% infill, they weigh 57.86, 47.49 and 27.74 g. The slicer uses the two stored wrist STLs for the straight and combined cases, and tessellates the partial tapers from the archived STEP. The calculation uses the midpoint of each extrusion, weighted by filament length and mapped back into the part frame. It replaces those masses and plastic centers in the [static balance model](../spikes/ik_guard/armguard.py). It splits each of the [six cable masses](../spikes/cables/cables.json) between its two plug locations, 9.6 g total. It rechecks shoulder torque and support margin for the original 85 passing [target postures](targets.csv) without searching for replacements.

| Lines / layers per face | Straight wrist, retained | Tapered wrist, retained | Minimum support margin with taper |
| --- | ---: | ---: | ---: |
| 0.45 mm / 4 | 83 | 83 | 4.54 mm |
| 0.42 mm / 3 | 85 | 85 | 5.01 mm |

With the lighter arm links and the 30% neck alone at 0.45 mm and four layers, the tapered wrist retains 85 at 5.325 mm minimum. That puts the extra mass below the shoulder. Its effect on walking was outside this static check.

The heavier combination loses target 65 on empty shoulder torque and 90 on the 5 mm support threshold. Without cable mass both combinations retain 85. Using the solid CAD centers gives the lighter tapered wrist 5.09 mm. Locating the plastic by the actual toolpaths leaves only 0.01 mm of modeled margin to spare. This is a sensitivity result. A slicer estimate cannot establish the final center of mass, cable route or performance in motion.

## Reproducing the comparisons

After the [standard setup](../HANDOFF.md#setting-up-on-another-pc) and generation of stock meshes, from the repository root run the studies separately.

```sh
OPENBLAS_NUM_THREADS=1 python hollow/seat_review.py wrist
OPENBLAS_NUM_THREADS=1 python hollow/seat_review.py wrist --fine
OPENBLAS_NUM_THREADS=1 python hollow/seat_review.py neck
python hollow/seat_slices.py --slicer prusa-slicer
```

[The slicer script](seat_slices.py) sums deposited filament by feature and checks the total against the G-code footer. [The mechanics script](seat_review.py) uses the [existing plastic model](stiffness.py), 1 mm elements with 27 subcells, a 0.9 mm skin and core modulus proportional to infill fraction squared. A third perimeter extends the skin to 1.35 mm in the print plane only. Six solid layers extend it to 1.2 mm along the bed normal. These idealized masks approximate the print paths. The stiffness figures apply to the reference profiles in the comparison tables. Only mass and balance were evaluated at the lighter line width.

The worst axis comes from the largest singular value of the three-axis rotation response. Gravity acts on the zero-pose carried mass including a 100 g payload (333 g at the wrist and 722 g at the neck). Tool shift is the largest contribution of this part over three orthogonal gravity directions. Each map sums element strain energy through the depth of each 1 mm² column, from 0.001% to 1% of total on a clipped log scale. Energy identifies where elastic deformation contributes to compliance. Failure load, layer bonding, screw retention, gear play and fatigue life remain unmeasured.
