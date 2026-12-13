# Strength of the neck socket mount

Checked 2026-12-13, in simulation. **No mount has been printed**, and nothing here has been tried on a part. [`strength.py`](strength.py) computes every figure; [`strength.txt`](strength.txt) is its output for the mount as designed, and [`strength_075.txt`](strength_075.txt) the same with a finer mesh.

## The answer

**In use, the mount holds with margin. A fall can crack it, and so can the arm pushing against something at full torque.** The weakest place is the same in every case: the corners where the stock SO-101 holder's two walls meet the front face of the collar, at x −25 mm, z 150.6 and 170 mm in the trunk frame.

| Load | Stress at the worst place | Factor along the layers | Factor across the layers |
| --- | --- | --- | --- |
| Gravity, worst reached posture, 100 g in the gripper | 8.3 MPa | 6.0 | 3.9 |
| The same × 2, for motion | 16.7 MPa | 3.0 | 2.0 |
| Gravity and a stalled push at the tool, at the program's torque limits | 36.7 MPa | 1.39 | 1.00 |
| Falls of [`spikes/falls`](../spikes/falls/REPORT.md), default contacts | 57.3 MPa | 0.69 | 0.54 |
| Falls, stiffer contacts | 128 MPa | 0.39 | 0.27 |

A factor is the strength divided by the stress at the most stressed cube of the mesh; below 1, the plastic yields there. These are with 1 mm cubes; a finer mesh gives lower factors at the corner ([below](#mesh-and-corners)).

- **Held still**, the mount carries at most 1.5 MPa (2.2 MPa with the finer mesh; the parked arm, empty or with 100 g). That is low enough that slow creep of PLA should not matter at room temperature (see sources).
- **Walking** shakes the parked arm. A bounce of ±1.9 g at every step would reach the fatigue design limit across the layers for two million cycles (±1.2 g with the finer mesh); ±2.8 g along them (±2.0 g).
- **Away from the holder's corners** the mount is lightly loaded. In the worst posture 99.9 % of the wall stays below 4.4 MPa. As a cross-check, a beam calculation of six cross-sections of the upright (z 76 to 120 mm, done by hand for this record, not in the script) gives 0.7 to 1.4 MPa where the mesh's highest wall stress in the same slices is 1.6 to 2.4 MPa: the mesh is the more cautious of the two.
- **The screws** stand the arm in use. With the whole load on the screws alone, the neck screws see at most 88 N of shear and the shelf screws 91 N of pull, against roughly 300 N and 540 N. In falls the same bound passes their capacity (460 N and 430 N with the default contacts); in the real part the plug also bears on the socket's walls, which the bound leaves out.

The same falls put 3 to 6 times the stall torque through the arm servos' gears with the default contacts, so a fall is a risk to the whole arm, not only the mount. After a fall, the holder's corners are the first place a crack in the mount would show.

## Mesh and corners

The worst place is a sharp inside corner: the holder's walls stand 4.0 mm above the collar's floor and 1.7 mm below its top. At a sharp corner the computed peak grows as the mesh gets finer, so the same check was run with 0.75 mm cubes (`python hollow/strength.py --element 0.75 --out hollow/strength_075.txt`):

| Load | Factor across the layers, 1 mm cubes | Factor across the layers, 0.75 mm cubes |
| --- | --- | --- |
| Gravity × 2 | 2.0 | 1.27 |
| Gravity and a stalled push | 1.00 | 0.68 |
| Falls, default contacts | 0.54 | 0.37 |

The worst place stays at the same corner. Away from it the figures barely move: for gravity × 2 the 99.9th percentile goes from 8.8 to 9.5 MPa, and the parked peak from 1.5 to 2.2 MPa. A printed corner is rounded by the nozzle, so the real peak lies between the two columns; either way, the corner is where a crack would start, and a full-torque push is enough to start one.

## A stronger print

Printed with **four walls (1.8 mm) instead of two**, at the same 15 % infill, the mount weighs 89.9 g instead of 60.5 g, and every stress falls by about a third (1 mm cubes):

| Load | Factor along the layers | Factor across the layers |
| --- | --- | --- |
| Gravity × 2 | 4.3 | 3.2 |
| Gravity and a stalled push | 1.9 | 1.6 |
| Falls, default contacts | 0.96 | 0.88 |

The seat also turns about a third less under a moment. The stored postures replayed with the mount 29.3 g heavier keep all 85 covered targets, within the 44 g the mount alone may gain ([README](README.md#limits)), but the balance gets tight: target 75's support margin falls from 6.31 mm to 5.45 mm against the 5 mm minimum, before the cables, which [BUILD.md](BUILD.md#printing) finds already take most of what is left. This is **not applied**: the model, the masses and the build guide all assume two walls, and the weight has to be weighed against the balance in a change of its own.

A 0.1 g ramp filling the step under and over each holder wall was also tried. It moved the peak to the next corner, where the collar's floor meets the upright at x −36 mm, and lowered it by under a tenth. It is not applied.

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

- The mesh treats the printed wall as solid PLA and the infill as a uniform softer core. Layer bonding, voids and the actual corner radius are not modelled.
- Strength figures are the data sheet's, for one filament and its test prints; others differ.
- The motion factor of 2 is assumed, not measured.
- The falls are the spike's: four directions, two stances, two contact stiffnesses; how hard a real fall is depends on the floor.
