# Can the socket take enough load off the screws?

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
