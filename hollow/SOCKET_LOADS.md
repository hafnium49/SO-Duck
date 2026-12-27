# What holds the neck mount in a fall

> **Since 2026-12-27 two brackets on the trunk hold the mount as well** ([TRUNK_BRACKETS.md](TRUNK_BRACKETS.md)), because the trunk itself cannot bear what is computed here. The figures on this page leave the brackets out: with them the neck screws and the block carry less.

**Since 2026-12-23 a saddle does, and the four neck screws only keep the mount in place.** With it, the screws need at most 0.30 of their assumed shear allowance in the default simulated falls and 0.64 in the stiffer ones. The socket alone would leave them 2.69 and 3.00 times the allowance. For that the plastic round a screw has to give a little, up to 1.26 mm in the default falls, so the screws are checked after any fall. The figures are of 2026-12-27, for the 93.6 g mount and the arm parts of that day. Simulation only: no joint has been built or tested.

## The saddle

Behind the neck socket the Duck's trunk has one solid block, flat on top at z = 85.8 mm in the trunk frame, with an upright rear face. The mount now reaches back over that block and hooks down behind it. In a fall the arm tips the mount in its socket. Forward, the hook pulls on the block's rear face. Backward, the saddle's heel presses on its top. Both are about 60 mm from the neck screws, which stand only 20 mm apart, so the block takes the moment. The mount still goes on straight down, and nothing was added to buy or to do. The geometry is in [`cad/parts.py`](cad/parts.py) (`_saddle`).

The drawn gaps are 0.17 mm over and behind the block, and 0.07 mm at two narrow ribs on the hook, which can be filed ([BUILD.md](BUILD.md#assembly) step 3). The driver bores to the yaw servo's two lower screws run through the saddle.

## The screws' share

[`saddle_loads.py`](saddle_loads.py) asks for the smallest share of the [151 N allowance](STRENGTH.md) with which the screws and the contacts together can balance every load of every fall, in all six components. The contacts can only push, each up to half the yield strength of the plastic, and only where the trunk's mesh has a face: more than half of each side wall is recessed and left out. Friction and the screws' preload are left out: with them the screws need less. [Full output](saddle_loads.txt).

| Falls | Socket alone | With the saddle, the hook's ribs alone | With the saddle, the hook's whole face |
| --- | ---: | ---: | ---: |
| Default contacts, parked or reaching | 2.69 | 0.30 | 0.30 |
| Default contacts, from the walking posture | 1.10 | 0.28 | 0.28 |
| Stiffer contacts, parked or reaching | 3.00 | 0.64 | 0.64 |
| Stiffer contacts, from the walking posture | 2.28 | 0.58 | 0.58 |

The hook first touches with its two ribs. If they press flat by 0.10 mm, its whole face bears. The table gives both, and since 2026-12-25 they are the same: the ribs are 8 mm wide, where they were 3 mm, so that they carry the hardest falls on their own.

This holds if the plastic round a screw gives a little before it breaks, which printed PLA does in bearing. How much it has to give is the next question.

## How far the screw holes stretch

A mount that bends, gaps that have to close first and stiff screws would load the screws before the block. So a second calculation takes the mount as a finite-element model, lets every screw yield at its allowance, and measures how far its hole is stretched beyond the elastic part when the block has taken the load.

| Falls | No gaps | Gaps as drawn | Gaps 0.15 mm wider |
| --- | ---: | ---: | ---: |
| Default contacts, parked or reaching | 0.32 mm | 0.85 mm | 1.46 mm |
| Default contacts, from the walking posture | 0.05 mm | 0.78 mm | 1.32 mm |
| Stiffer contacts, parked or reaching | 0.85 mm | 1.64 mm | 2.39 mm |
| Stiffer contacts, from the walking posture | 0.42 mm | 1.41 mm | 2.05 mm |

These are the largest of any screw in the falls of the four directions, with the end layers counted apart. The points below take in all twelve ([falls all round](STRENGTH.md#the-answer)). On 0.75 mm cubes, and in the other model of the print, they are the same to 0.15 mm.

- **In a default fall** the worst screw's hole stretches by up to 1.26 mm before the block has the load. The screw can be loose afterwards. The two rear holes have only 1.05 mm of plastic behind them, so that edge can tear. The hook and the saddle still hold the mount. A fall from the walking posture stretches them by up to 0.97 mm.
- **In a stiffer fall** it is up to 1.89 mm, near the width of the screw. Then the screws and their holes are to be taken as spent, and the mount may have to be printed again.
- **Without the saddle** some of the same falls find no balance at all: the screws yield and nothing else holds the mount.

## What this leaves open

- **The trunk's own strength is not judged here** but in [TRUNK_BRACKETS.md](TRUNK_BRACKETS.md): without its two brackets it cracks. In the falls the hook pulls on the block's rear face with up to 590 N with the default contacts and 710 N with the stiffer ones, and the heel presses on its top with up to 240 N and 480 N.
- **The hook is no longer the weakest place.** The mount's stress below the shelf is computed with these contacts, with the end layers counted apart. By the single most stressed cube, the lowest factor across the layers in the default falls is 1.85 on 1 mm cubes and 1.45 on 0.75 mm cubes, and 1.46 with gaps 0.15 mm wider; none of these places is under the hook's ribs. The hook as a whole is far from breaking: 563 N on it bends its 7.0 mm root with 7 MPa along the layers if it pulls at the middle of the face, and 10 MPa if it all pulls at the lower end, against 50.8 MPa (`hook_bending_mpa`).
- **In a stiffer fall the foot is at its limit.** A single cube of 0.75 mm reads 0.47 there, beside the rear neck screws. [`fine_strength.py`](fine_strength.py) judges the foot by the stress averaged over a small ball, which hangs less on the mesh ([why](STRENGTH.md#why-the-figure-used-to-fall-with-every-finer-mesh)). In the four directions of the study here, over both meshes and gaps, it gives at least 1.74 in the default falls and 1.03 in the stiffer ones. Over twelve directions the whole mount, foot and holder together, gives 1.17 and 0.60, and 30 of the 213 stiffer falls go under 1. So a harder fall can crack the foot.
- **The trunk is taken to be upstream's file,** with the block where the file has it. Printed parts differ by a few tenths of a millimetre. If the saddle does not lie on the block, the joint is the socket alone, at 2.69 times the allowance in the default falls; the assembly guide checks for it.
- **The yaw servo's four screws** are not relieved by the saddle. If the lower pair alone held the servo, it would see 496 N in the default falls and 1261 N in the stiffer ones, against an allowance of 308 N; the upper pair alone 461 N and 1121 N, against 270 N ([STRENGTH.md](STRENGTH.md)). The two pairs share the load, and the holder's walls take part of it, by amounts not worked out.
- **The allowance is computed**, not measured ([STRENGTH.md](STRENGTH.md)), and so is the stiffness of a screw in its hole.
- **A hard fall** can still crack the mount ([STRENGTH.md](STRENGTH.md)). After any fall the eight screws, the hook and the saddle are looked at first ([MAINTENANCE.md](../MAINTENANCE.md)).

```sh
python hollow/saddle_loads.py            # about 75 minutes on four cores
python hollow/saddle_loads.py --quick    # the shares alone, a minute
python -m pytest hollow/tests/test_saddle_loads.py -q
```

# The earlier study: the socket alone

This is the record of the joint before the saddle, on the 75.1 g mount and its print variants.

**Frictionless bearing alone falls short in the historical default falls.** Even with unlimited pressure on the floor and back of the socket, the projected equilibrium requires at least 1.92 times the assumed shear allowance at a screw on the reference mount. In the stationary walking hub cases the same lower bound drops below one for default contacts. That leaves feasibility unresolved. Stiffer impacts exceed one in both groups.

These are simulated reactions and assumed capacities. No joint has been built or tested. The result rules out relying solely on these two faces and the existing shear allowance in this model. It does not predict which part will break.

## Results

Each entry is a lower bound on the largest shear force at any neck screw divided by the [151 N design allowance](STRENGTH.md). Higher is worse. Columns use the same two groups and contact settings as the [sliced strength study](PRINT_STRENGTH.md). [Full results](socket_loads.txt) give the screw-only and bearing cases, time from simulation start and the signed reaction at each peak.

| Simulation | Default historical | Default hub | Stiffer historical | Stiffer hub |
| --- | ---: | ---: | ---: | ---: |
| CAD reference | 1.922 | 0.807 | 1.895 | 1.718 |
| Mixed shelf 14% | 1.915 | 0.833 | 1.928 | 1.746 |
| Mixed shelf 15% | 1.894 | 0.832 | 3.087 | 1.746 |
| Mixed shelf 16% | 1.930 | 0.827 | 1.887 | 1.733 |
| Mixed shelf 17% | 1.912 | 0.814 | 1.890 | 1.727 |
| Mixed shelf 18% | 1.906 | 0.812 | 3.105 | 1.716 |
| Mixed shelf 19% | 1.881 | 0.851 | 3.053 | 1.702 |

For the reference, the default peak comes at 1.444 s with the historical parked arm, a forward push and the limp reaction. The screws alone require at least 2.7825 times their allowance. The independent pitch calculation gives 1.9295 with bearing, about 291 N at one or more screws. Changing infill leaves the joint geometry unchanged. Even the lowest historical default value with contact exceeds 1.88. Real preload, friction, compliance and damage are unknown. Shelf pull and screw tension remain separate concerns.

## Equilibrium check

The [calculation](socket_loads.py) uses the four actual [model screw coordinates](cad/params.py), with their staggered heights. It takes every MuJoCo sample after settling, including the boundary, across 48 pushes per configuration. The parent reaction on the upper mount is transformed into trunk axes about the centroid of the four screw locations. For each time step the necessary balances are fore-aft force, vertical force and pitch. A force at offsets x, z contributes z Fx − x Fz to pitch in N mm. Omitting the other three balances makes the calculation optimistic.

At each screw the two shear components can point anywhere. The linear program minimizes a common multiplier on the four allowances. A 32-sided polygon circumscribes the circular shear limit, relaxing it by at most 0.49%. Only convex hull vertices of the reaction samples need solving. Combining feasible solutions at the largest multiplier handles every convex combination of those samples.

The bearing model adds independent, nonnegative reactions in +x over the back wall at z from 55 to 72.5 mm and +z on the floor over x from −11.2 to 15.5 mm, per [socket and plug geometry](cad/parts.py). Endpoints span any pressure distribution in each interval. The model allows both gaps to close together. Frictionless side walls contribute no force or moment in this projection.

A second calculation takes pitch about the top rear and bottom front corners. At each corner both face reactions can contribute only one sign of pitch. For the opposite sign, divide the required moment by the shear allowance times the sum of the four screw distances from the corner in the x-z plane. This is an independent lower bound with circular limits. The runner checks consistency with the polygon relaxation at every reported bearing peak.

## Reproduction

Physical Engineering 7df7a41 with the hollow study dependencies and model assets. Run at the repository root. For each sliced case substitute the infill percentage in the second command. The 19% control reports the socket loads and exits nonzero for the target failure.

```sh
python hollow/socket_loads.py
python hollow/print_replay.py --settings mixed --fill 16 --modifier shelf --socket
python -m pytest hollow/tests/test_socket_loads.py -q
```
