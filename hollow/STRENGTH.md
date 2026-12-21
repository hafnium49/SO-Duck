# Strength of the neck socket mount

Checked 2026-12-13, in simulation. Its three most stressed inside corners were rounded on 2026-12-14, and on 2026-12-15 it was thickened in three more places and is printed with three walls instead of two, so that a fall is less likely to crack it. **No mount has been printed**, and nothing here has been tried on a part. [`strength.py`](strength.py) computes every figure; [`strength_075.txt`](strength_075.txt) is its output for the mount as now designed with 0.75 mm cubes, and [`strength.txt`](strength.txt) the same with 1 mm cubes.

The [revised print meshes](PRINT_MESHES.md) were checked again on the 0.75 mm mesh. The default fall peak changed from 53.4 to 53.5 MPa. Both strength factors stayed the same at the reported precision.

## The answer

**The 75.1 g mount has a simulated strength factor across the layers of 1.33 under a stalled push and 0.72 in a fall with default contacts on the fine mesh.** A factor of 0.72 means the model predicts local yielding. The coarser mesh gives 1.03 for the same fall case. The [print profile comparison](MOUNT_PROFILES.md) uses the revised motions from #74. The earlier [weight limit](#why-not-1) applied to the original paths. The most stressed place in a fall is where the collar's floor meets the back of the upright, on either side of the servo's tail (x −37.4 mm, y ±20 mm, z 145 mm in the trunk frame).

| Load | Stress at the worst place (99.9th pct) | Factor along the layers | Factor across the layers |
| --- | --- | --- | --- |
| Gravity, worst reached posture, 100 g in the gripper | 5.0 MPa (3.1) | 8.1 | 4.8 |
| The same × 2, for motion | 9.9 MPa (6.2) | 4.1 | 2.4 |
| Gravity and a stalled push at the tool, at the program's torque limits | 26.8 MPa (13.4) | 1.88 | 1.33 |
| Falls of [`spikes/falls`](../spikes/falls/REPORT.md), default contacts | 53.5 MPa (28.1) | 0.95 | 0.72 |
| Falls, stiffer contacts | 74.3 MPa (36.8) | 0.50 | 0.36 |

A factor is the strength divided by the stress at the most stressed cube of the mesh; below 1, the plastic yields there. These are with 0.75 mm cubes, the more cautious mesh; with 1 mm cubes the falls with the default contacts give 1.03 across the layers ([below](#before-and-after)).

- **Held still**, the mount carries at most 1.6 MPa (the parked arm, empty or with 100 g). That is low enough that slow creep of PLA should not matter at room temperature (see sources).
- **Walking** shakes the parked arm. A bounce of ±2.3 g at every step would reach the fatigue design limit across the layers for two million cycles; ±2.7 g along them (±1.5 g and ±2.0 g before 2026-12-15).
- **Away from the corners** the mount is lightly loaded. In the worst posture 99.9 % of the wall stays below 3.1 MPa. As a cross-check, a beam calculation of six cross-sections of the upright (z 76 to 120 mm, done by hand for this record, not in the script, on the mount of 2026-12-13 with two walls) gave 0.7 to 1.4 MPa where the mesh's highest wall stress in the same slices was 1.6 to 2.4 MPa: the mesh is the more cautious of the two.
- **The screws** stand the arm in use. With the whole load on the screws alone, the neck screws see at most 88 N of shear and the shelf screws 109 N of pull, against capacities of 151 N and 270 N (half of what each is computed to carry). A full-torque push takes the same bound just past those capacities (239 N and 283 N), though under the full computed strengths (302 N and 540 N), and falls take it well past (461 N and 511 N with the default contacts, 652 N and 1236 N with the stiffer ones). Three walls do not change these: the screws' loads come from the robot, and their capacities from the plastic round each screw, which the change leaves as it was. In the real part the plug also bears on the socket's walls, which the bound leaves out, so the screws are the place to look after a hard push or a fall.

The same falls put 3 to 6 times the stall torque through the arm servos' gears with the default contacts, so a fall is a risk to the whole arm, not only the mount. After a fall, the back of the collar beside the servo's tail and the roots of the holder's walls are the first places a crack in the mount would show.

## The change of 2026-12-15

Rounding the corners on 2026-12-14 left a fall at 0.53 on the finer mesh, with the peak at the roots of the holder's walls. Four changes were made, each checked by the same script ([`cad/parts.py`](cad/parts.py), [`cad/params.py`](cad/params.py)):

- **The collar fills behind each holder wall** right up to the wall's inside face (14.3 mm from the middle instead of 17.6 mm), so the wall's root is backed over its whole thickness.
- **The neck behind the servo is rounded at 6 mm** where it meets the collar's inside faces (3 mm before), which leaves 1.2 mm to the servo's tail.
- **Three more inside corners are rounded or filled:** a block behind the servo's tail fills from the shelf up to the collar (1.3 mm thick, as much as the servo's 0.7 mm clearance allows); the corners where the shelf's sides meet the upright's front face are rounded at 3 mm; and the step where the upright widens above the socket is rounded at 4 mm.
- **The mount is printed with three walls (1.35 mm)** instead of two, at the same 15 % infill. The two links keep two walls.

The geometry alone added 0.2 g and took the fall from 0.53 to 0.54: it moved the peak rather than lowering it. The third wall added 14.5 g and took the fall to 0.72, and the full-torque push from 1.01 to 1.33. The block behind the tail was checked with three walls by leaving it out: the fall stayed at 0.74 in that comparison and the push fell from 1.34 to 1.26, so the block stays.

The mount weighs 75.1 g as printed (60.4 g before), and the robot 2.168 kg in the model (2.153 kg). The seat turns 0.259° per N m instead of 0.370°, and the tool moves 3.47 mm instead of 4.80 mm in the stiffness check ([README](README.md#stiffness)). The servo still fits, every moving clearance holds (`tests/test_neck_mount.py`), the targets keep all 85 covered postures with the smallest support margin 5.87 mm at target 75, and all 41,319 postures of the stored motions replay within their checks.

## Why not 1

The weight comparisons below describe the paths used for this strength study. The [later support replay](../spikes/handoff/REPORT.md) changes six motions at the same 75.1 g mount weight. It does not qualify a heavier mount or change the strength results.

In the original comparison, adding plastic at the mount’s centre moved the robot’s centre of mass backwards. The original walking motion to target 83 was closest to its limit. At 75.1 g it ended with a support margin of 5.01 mm, against the 5 mm minimum. At about 76 g it fell below the minimum, although the 85 targets alone would tolerate about 30 g.

What was tried, with 0.75 mm cubes and the falls with the default contacts (factor across the layers, the lower one):

| Mount | Mass | Fall | Push | Why it was not kept |
| --- | --- | --- | --- | --- |
| Rounded corners, 2026-12-14 | 60.4 g | 0.53 | 1.01 | |
| The geometry above, two walls | 60.6 g | 0.54 | 1.03 | the peak moved, the factor stayed |
| The same, three walls (as kept) | 75.1 g | 0.72 | 1.33 | |
| Three walls, 17 % infill | 78.3 g | 0.77 | | target 83's walking motion ends at 4.99 mm |
| Holder walls clad on their outsides, two walls | 91.9 g | 0.99 | | the forearm touched the cladding in one stored motion, and four stored postures lost their margin |
| A strip of cladding below the forearm's path | 77.3 g | 0.78 | | the peak moved to the strip's end |
| Solid infill in the most stressed places, two walls | 76.1 g | 0.79 | 1.46 | over the weight, and solid zones need slicer modifiers |
| The whole collar and neck solid, two walls | 106.6 g | 1.03 | 1.91 | far over the weight |

The solid collar shows where the remaining limit sits: with the whole of it solid, the peak is still the block behind the servo's tail, which the servo's tail leaves 1.3 mm thick. Every other place reached 1 at 76 g with solid infill.

Three things would close the gap; none was done here:

- **Increase support margin.** The revised motions now do this. The following estimates use the original path. Each tenth of a millimetre of margin there frees about 15 g at the mount's centre, so a margin of 5.2 mm would allow the solid zones of the table (they end the motion at 4.90 mm), which took every place but the block past 1.
- **Reshape the place behind the servo's tail**, for instance by letting the shelf carry the servo a little further forward, so the block there can be thicker than 1.3 mm.
- **Soften the falls themselves.** The factor is set by how hard the trunk lands; a bumper on the trunk's back corners, or a fall that the walking program turns into a sit, would lower the load on everything at once. A stronger filament or better layer bonding would also raise the strength across the layers, which every fall case is limited by.

A drop test of a printed mount on the owner's robot is the only way to know how a real fall compares; it is a recommendation, not a step of this work.

## Before and after

The lower of the two factors, along or across the layers (across in every case below):

| Load | 1 mm cubes, 2026-12-14 | 1 mm cubes, now | 0.75 mm cubes, 2026-12-14 | 0.75 mm cubes, now |
| --- | --- | --- | --- | --- |
| Gravity × 2 | 2.8 | 3.87 | 2.11 | 2.39 |
| Gravity and a stalled push | 1.25 | 1.58 | 1.01 | 1.33 |
| Falls, default contacts | 0.78 | 1.03 | 0.53 | 0.72 |
| Falls, stiffer contacts | 0.29 | 0.37 | 0.27 | 0.36 |

The two meshes no longer peak at the same place. On the 0.75 mm mesh the loads peak at the back of the collar beside the servo's tail, and the falls with stiffer contacts at the root of a holder wall; on the 1 mm mesh every load peaks at [-26.5, 16.5, 123.5], where the bracket's front face stands about 0.8 mm proud of the sloped upright, just below the lower end of the shelf-corner fillet (z 124). That edge may be a meshing effect of the coarser cubes rather than a weak place, and it has not been rounded. A finer mesh resolves the small corners better, so the 0.75 mm figures are the ones to plan by; the 1 mm figures are the ones the rest of the repository's checks use, and they put the fall just above 1. The 2026-12-13 mount with sharp corners gave 0.37 for a fall on the finer mesh.

## Cables and the stored walking motions

The original strength study replayed the stored motions without the cables on the arm, by the rule that cables join the model only above 6.5 g per metre ([`spikes/cables`](../spikes/cables/cables.json) gives 6 g per metre, 9.6 g on the arm). With that 9.6 g split between the plugs, three walking motions already ended under the 5 mm support margin with the 60.4 g mount: to target 83 at 4.38 mm, to 94 at 4.48 mm and to 37 at 4.81 mm. With the 75.1 g mount the original closed-jaw paths reached minima of 4.29, 4.49 and 4.69 mm. The 85 targets themselves keep their margin with the cables: 5.26 mm with the lighter slicer profile of [BUILD.md](BUILD.md#printing). The [revised export](../spikes/handoff/REPORT.md) gives closed-jaw minima of 6.36, 6.16 and 6.37 mm on those three paths with the six leads.

## How it was computed

- **Mesh.** As [`stiffness.py`](stiffness.py): cubes of 1 mm or 0.75 mm, each averaged from 27 cells, a 1.35 mm wall of solid PLA (3000 MPa; three walls of 0.45 mm, `params.part_wall_mm`) and 15 % infill inside, clamped below z 70 mm where the plug sits in the socket, loaded through the plastic within 2 mm of the yaw servo's box. Stress is read in the wall cubes above the plug, at each cube's centre, as solid PLA strained as the cube is.
- **Layers.** The mount prints on its side ([BUILD.md](BUILD.md#printing)), so its layers are planes of constant y. Across them, the normal stress σyy and the shear on those planes are combined against 27.0 MPa and 27.0/√3 MPa; along them, von Mises against 50.8 MPa.
- **Gravity.** Everything the mount carries in [`robot.xml`](robot.xml) (567 g), the yaw servo, and 100 g at the gripper, in every reached posture of `targets.csv`, `pickup.csv`, the fold path, park and overhead, with the trunk tilted as each posture has it (up to 58.5°).
- **Stalled push.** At each target, 3000 directions of push at the tool, each as strong as the joint torque limits in `robot/soduck/data/torque_limits.json` allow (1.91 N m at 100 %) and at most the robot's weight; the 30 with the largest moment at the seat.
- **Falls.** [`spikes/falls/falls.py`](../spikes/falls/falls.py) rerun as it stands with the robot as now modelled (32 falls), recording the force and moment the trunk puts into the mount at every step. The [full history check](FALL_HISTORY.md) takes the convex hull of the six load components to find peak stresses. Screw loads use every sample.
- **Screws.** Each screw bound puts the whole load on the screws, as a bolt group, and none on the plug bearing in the socket. The capacities are half of: an M2 thread formed 4.9 mm deep sheared across the layers; the 1.05 mm of plastic behind the rear neck holes torn out along the layers; an M2 head punching through the 2.9 mm shelf across the layers.
- **Weight.** Each candidate was weighed by the print rule with its own walls and infill, its centre at the centre of its solid, and the support margin of every stored motion and target replayed with it.

## Sources

- Strength of printed PLA: Prusa Research, Prusament PLA technical data sheet: tensile yield 50.8 MPa along the layers (XY), 27.0 MPa across them (Z).
- Fatigue: Ezeh and Susmel, "Fatigue strength of additively manufactured polylactide (PLA): effect of raster angle and non-zero mean stresses", International Journal of Fatigue 126 (2019) 319–326. Their design curve: an amplitude of 0.1 of the tensile strength (42.6 MPa) at two million cycles. Across the layers it is scaled here by the ratio of the yield strengths, an assumption.
- Creep: Waseem et al., Polymers 12 (2020) 2962, printed PLA held at 15 MPa ruptured within 1.2 to 2.3 hours at room temperature; Doğan, Strojniški vestnik 68 (2022) 451–460, ruptures at 60 °C even at 10 MPa. The mount's 1.6 MPa held load is a tenth of the first. The mount sits beside the yaw servo; PLA softens from about 55 °C.

## Limits

- The mesh treats the printed wall as solid PLA and the infill as a uniform softer core. Layer bonding and voids are not modelled, and the corner radii are those of the model; a printed fillet on its side is stepped by the layers. A slicer lays three perimeters as three lines; the model takes them as one 1.35 mm wall on every surface.
- The accuracy budget of [`spikes/accuracy`](../spikes/accuracy/REPORT.md) was run again on 2026-12-15 with this mount (see that report).
- Strength figures are the data sheet's, for one filament and its test prints; others differ.
- The motion factor of 2 is assumed, not measured.
- The falls are the spike's: four directions, two stances, two contact stiffnesses; how hard a real fall is depends on the floor.
