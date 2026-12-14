# Strength of the neck socket mount

Checked 2026-12-13, in simulation; its three most stressed inside corners were rounded on 2026-12-14 and the check run again. **No mount has been printed**, and nothing here has been tried on a part. [`strength.py`](strength.py) computes every figure; [`strength.txt`](strength.txt) is its output for the mount as now designed, and [`strength_075.txt`](strength_075.txt) the same with a finer mesh.

## The answer

**In use, the mount holds with margin, and with its corners rounded its plastic also holds against the arm pushing at full torque, by a small margin. A fall can still crack it, and a full-torque push or a fall can overload its screws by the cautious bound below.** The most stressed places are where the stock SO-101 holder's two walls meet the front face of the collar (x −24.5 mm, z 150.5 mm in the trunk frame) and where the neck behind the yaw servo meets the collar's inside faces (x −36.5 mm, z 171.5 mm).

| Load | Stress at the worst place (99.9th pct) | Factor along the layers | Factor across the layers |
| --- | --- | --- | --- |
| Gravity, worst reached posture, 100 g in the gripper | 6.1 MPa (4.1) | 6.9 | 5.7 |
| The same × 2, for motion | 12.1 MPa (8.2) | 3.4 | 2.8 |
| Gravity and a stalled push at the tool, at the program's torque limits | 26.1 MPa (17.3) | 1.46 | 1.25 |
| Falls of [`spikes/falls`](../spikes/falls/REPORT.md), default contacts | 35.7 MPa (22.3) | 0.93 | 0.78 |
| Falls, stiffer contacts | 106 MPa (69.6) | 0.48 | 0.29 |

A factor is the strength divided by the stress at the most stressed cube of the mesh; below 1, the plastic yields there. These are with 1 mm cubes; the finer mesh gives lower factors ([below](#before-and-after)).

- **Held still**, the mount carries at most 1.5 MPa (2.1 MPa with the finer mesh; the parked arm, empty or with 100 g). That is low enough that slow creep of PLA should not matter at room temperature (see sources).
- **Walking** shakes the parked arm. A bounce of ±1.6 g at every step would reach the fatigue design limit across the layers for two million cycles (±1.5 g with the finer mesh); ±2.8 g along them (±2.0 g).
- **Away from the corners** the mount is lightly loaded. In the worst posture 99.9 % of the wall stays below 4.1 MPa. As a cross-check, a beam calculation of six cross-sections of the upright (z 76 to 120 mm, done by hand for this record, not in the script, on the mount before rounding; the upright did not change) gives 0.7 to 1.4 MPa where the mesh's highest wall stress in the same slices was 1.6 to 2.4 MPa: the mesh is the more cautious of the two.
- **The screws** stand the arm in use. With the whole load on the screws alone, the neck screws see at most 88 N of shear and the shelf screws 109 N of pull, against capacities of 151 N and 270 N (half of what each is computed to carry). A full-torque push takes the same bound just past those capacities (238 N and 282 N), though under the full computed strengths (302 N and 540 N), and falls take it well past (458 N and 550 N with the default contacts). In the real part the plug also bears on the socket's walls, which the bound leaves out, so the screws are the place to look after a hard push or a fall.

The same falls put 3 to 6 times the stall torque through the arm servos' gears with the default contacts, so a fall is a risk to the whole arm, not only the mount. After a fall, the corners above are the first place a crack in the mount would show.

## The rounded corners

The 2026-12-13 check found the worst place at a sharp inside corner: the holder's walls met the collar's front face with 4.0 mm of wall below the collar's floor and 1.7 mm above its top. Rounding that corner alone moved the peak to the next two sharp corners, so all three are rounded, each as large as the room allows ([`cad/parts.py`](cad/parts.py)):

- **Holder walls to collar front:** 2.4 mm, above and below each wall, inside the 2.6 mm the holder leaves.
- **Collar floor to upright:** 3.6 mm at the front and 1.9 mm at the sides, where the collar's outer faces stop it.
- **Neck behind the servo to the collar's inside faces:** 3 mm, clear of the servo's tail.

Nothing else changed: the walls stay two, the infill 15 %, and the upright keeps its section. The mount weighs 60.4 g as printed (60.5 g before); the seat turns 0.370° per N m instead of 0.385°, and the tool moves 4.80 mm instead of 4.86 mm in the stiffness check ([README](README.md#stiffness)). The servo still fits, every moving clearance holds (`tests/test_neck_mount.py`), and the stored postures replay with all 85 covered targets, the smallest support margin 5.79 mm at target 90 against the 5 mm minimum.

## Before and after

The lower of the two factors, along or across the layers (across in every case but the stalled push on the finer mesh after rounding, which is along):

| Load | 1 mm cubes, before | 1 mm cubes, after | 0.75 mm cubes, before | 0.75 mm cubes, after |
| --- | --- | --- | --- | --- |
| Gravity × 2 | 2.0 | 2.8 | 1.27 | 2.11 |
| Gravity and a stalled push | 1.00 | 1.25 | 0.68 | 1.01 |
| Falls, default contacts | 0.54 | 0.78 | 0.37 | 0.53 |
| Falls, stiffer contacts | 0.27 | 0.29 | 0.18 | 0.27 |

At a sharp inside corner the computed peak grows without limit as the mesh gets finer, which is why the sharp-cornered mount lost a third of its factor going from 1 mm to 0.75 mm cubes. Rounded, the corners are resolved by the mesh, and the two meshes agree more closely. A printed corner is also rounded by the nozzle, so the sharp-cornered figures were the pessimistic bound; the rounded ones are closer to what a part would see. The finer mesh puts the full-torque push at 1.01 along the layers and 1.05 across them, at the neck's rounded corner behind the servo: it holds, with little margin. Gravity × 2 has its 99.9th percentile at 9.7 MPa, and the parked peak is 2.1 MPa.

## A stronger print

Computed on 2026-12-13, **on the mount before its corners were rounded, and not applied.** Printed with four walls (1.8 mm) instead of two, at the same 15 % infill, the mount weighed 89.9 g instead of 60.5 g, and every stress fell by about a third (1 mm cubes):

| Load | Factor along the layers | Factor across the layers |
| --- | --- | --- |
| Gravity × 2 | 4.3 | 3.2 |
| Gravity and a stalled push | 1.9 | 1.6 |
| Falls, default contacts | 0.96 | 0.88 |

The seat also turned about a third less under a moment. The stored postures replayed with the mount 29.3 g heavier keep all 85 covered targets, within the 44 g the mount alone may gain ([README](README.md#limits)), but the balance gets tight: target 75's support margin falls from 6.31 mm to 5.45 mm against the 5 mm minimum, before the cables, which [BUILD.md](BUILD.md#printing) finds already take most of what is left. The model, the masses and the build guide all assume two walls; with the corners rounded, four walls would mainly buy margin in falls, and the weight has to be weighed against the balance in a change of its own.

## How it was computed

- **Mesh.** As [`stiffness.py`](stiffness.py): 1 mm cubes, each averaged from 27 cells, a 0.9 mm wall of solid PLA (3000 MPa) and 15 % infill inside, clamped below z 70 mm where the plug sits in the socket, loaded through the plastic within 2 mm of the yaw servo's box. Stress is read in the wall cubes above the plug, at each cube's centre, as solid PLA strained as the cube is.
- **Layers.** The mount prints on its side ([BUILD.md](BUILD.md#printing)), so its layers are planes of constant y. Across them, the normal stress σyy and the shear on those planes are combined against 27.0 MPa and 27.0/√3 MPa; along them, von Mises against 50.8 MPa.
- **Gravity.** Everything the mount carries in [`robot.xml`](robot.xml) (567 g), the yaw servo, and 100 g at the gripper, in every reached posture of `targets.csv`, `pickup.csv`, the fold path, park and overhead, with the trunk tilted as each posture has it (up to 58.5°).
- **Stalled push.** At each target, 3000 directions of push at the tool, each as strong as the joint torque limits in `robot/soduck/data/torque_limits.json` allow (1.91 N m at 100 %) and at most the robot's weight; the 30 with the largest moment at the seat.
- **Falls.** [`spikes/falls/falls.py`](../spikes/falls/falls.py) rerun as it stands (32 falls), recording the force and moment the trunk puts into the mount at every step, and the 40 largest of each fall.
- **Screws.** Each screw bound puts the whole load on the screws, as a bolt group, and none on the plug bearing in the socket. The capacities are half of: an M2 thread formed 4.9 mm deep sheared across the layers; the 1.05 mm of plastic behind the rear neck holes torn out along the layers; an M2 head punching through the 2.9 mm shelf across the layers.

## Sources

- Strength of printed PLA: Prusa Research, Prusament PLA technical data sheet: tensile yield 50.8 MPa along the layers (XY), 27.0 MPa across them (Z).
- Fatigue: Ezeh and Susmel, "Fatigue strength of additively manufactured polylactide (PLA): effect of raster angle and non-zero mean stresses", International Journal of Fatigue 126 (2019) 319–326. Their design curve: an amplitude of 0.1 of the tensile strength (42.6 MPa) at two million cycles. Across the layers it is scaled here by the ratio of the yield strengths, an assumption.
- Creep: Waseem et al., Polymers 12 (2020) 2962, printed PLA held at 15 MPa ruptured within 1.2 to 2.3 hours at room temperature; Doğan, Strojniški vestnik 68 (2022) 451–460, ruptures at 60 °C even at 10 MPa. The mount's 1.5 MPa held load is a tenth of the first. The mount sits beside the yaw servo; PLA softens from about 55 °C.

## Limits

- The mesh treats the printed wall as solid PLA and the infill as a uniform softer core. Layer bonding and voids are not modelled, and the corner radii are those of the model; a printed fillet on its side is stepped by the layers.
- The accuracy budget of [`spikes/accuracy`](../spikes/accuracy/REPORT.md) was run again on 2026-12-14 with the rounded mount: its flex at the tool fell by up to 0.06 mm, and no sum of the budget moved by more than 0.1 mm.
- Strength figures are the data sheet's, for one filament and its test prints; others differ.
- The motion factor of 2 is assumed, not measured.
- The falls are the spike's: four directions, two stances, two contact stiffnesses; how hard a real fall is depends on the floor.
