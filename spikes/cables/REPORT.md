# Spike: the arm's servo cables

BUILD_PLAN section 4 asks for each of the six hops between the arm's servos: its length, route, fixing and slack, and for the cables' weight in the model (DESIGN 7.2). This spike computes them from the model. Simulation only, 2026-12-08; no cable has been fitted.

## Answer

| Hop | Servos | Crosses | Length to order | Slack at the far end of the range | Shortest straight distance (fold) |
| --- | --- | --- | --- | --- | --- |
| 1 | 40 → 41 | shoulder yaw | 140 mm | 20 mm | 99 mm |
| 2 | 41 → 42 | shoulder pitch | 160 mm | 26 mm | 110 mm |
| 3 | 42 → 43 | elbow | 150 mm | 26 mm | 87 mm |
| 4 | 43 → 44 | forearm roll | 150 mm | 26 mm | 93 mm |
| 5 | 44 → 45 | wrist flex | 80 mm | 30 mm | 28 mm |
| 6 | 45 → 46 | wrist roll | 120 mm | 23 mm | 75 mm |

- **Lengths.** Each length to order covers the joint at every angle, plus 30 mm for passing beside the horn rather than over the axis and for the bends at the plugs. The 30 mm is assumed. Hops 3 and 4 cross the new forearm roll stage and need cables of their own. The other four join servos placed as on the stock SO-101, and the kit's cables can be used where they are at least as long as the table.
- **Weight.** At an assumed 6 g a metre and 0.4 g a plug, the six cables weigh 9.6 g. Half of each is put at each of its plugs.
- **Effect,** with the parts of 2026-12-27. The 91 passing targets and the 81 pickup frames were checked with that weight, each at its own legs. The support margin falls by at most 0.80 mm, and the shoulder torque rises by at most 14 mN·m. All but two still pass:
  - targets 65 and 83 go about 1 % over the shoulder's limit, and would with far lighter cables too ([why](../../hollow/README.md#shoulder-load-and-coverage));
  - from 7 g a metre (11.2 g in all), target 66 does too;
  - at 12 g a metre (19.2 g), target 90 drops below the 5 mm support margin.

  Three 26 AWG wires weigh about 5 g a metre and three 24 AWG about 7, so the gauge decides it. So they are bought at 26 AWG, about 5 g a metre (one of the six is the follower's own; were it 24 AWG, the six would weigh 0.3 g more), and no kit cable needs weighing ([OWNER_TASKS.md](../../OWNER_TASKS.md#taken-off-on-2026-12-10)). Over 6.5 g a metre, the next search of the stored postures (BUILD_PLAN section 4) would include the cables and search target 66 again, or count them as not covered.

## Method

`cable_hops.py`, NumPy only, from the repository root.

- **Plugs.** Each servo case's place in its body comes from `hollow/cad/placements.json`, and the gripper servo's from `hollow/robot.xml`. Each plug's space is `stock.SERVO_CONNECTORS`: two plugs under the idler-side cover, entered from below. A cable leaves the middle of the space's lower face and runs straight for 5 mm before it bends. The pair of plugs used, one at each end, is the pair with the shorter route.
- **Length over a joint.** A cable that crosses a joint over its axis keeps the same length at every angle, because each end keeps its distance from the axis. That length, `L_axis = sqrt((rho_A + rho_B)^2 + (s_A - s_B)^2)`, is also the largest straight distance between the ends over a full turn. The straight distance over the joint's own range is reported to show how much the cable folds at its shortest.
- **Weight.** Half of each hop's weight goes to the body at each end, at the plug. Balance and the shoulder load come from the guard's functions (`spikes/ik_guard/armguard.py`), which match the study's to 1e-7 mm and 1e-13 N·m ([guard spike](../ik_guard/REPORT.md)).

## Route and fixing

- Each cable leaves its plug downward, out of the idler-side cover, and runs along its link to the joint.
- It crosses the joint beside the horn, on the side away from the next link's swing, so the joint does not pinch it at either end of its range.
- A cable tie or printed clip holds it to each link 20 mm from the plug. The bend then happens in the free length over the joint and never at a plug.
- The fold at the shortest distance is taken up as a loop beside the joint.
- The cable into the trunk, from the yaw servo's free plug, is the [mount spike](../mount_access/REPORT.md)'s route: 111 mm from the plug, in front of the mount's upright and down through the roof opening, with no cut in the mount. In the trunk its power comes from the servos' supply and its signal is joined in at any port of the servo board ([WIRING.md](../../WIRING.md)), so where the leg chains end does not matter. Its 300 mm is assumed, and the slack is tied in the body at the conversion, step 7 ([CONVERSION.md](../../CONVERSION.md)).

## Not done

- **Collisions of the cable itself.** No check that a cable clears every part over the whole range, or that a tie sits where the next link cannot reach it. Stage 2 sweeps every joint through its range with the cables fitted, and stops at any pull on a plug or any pinch (BRINGUP).
- **The model itself.** `hollow/robot.xml` is not changed. The cables' weight goes into the walking model's hand-off and into this recheck. The model takes it when the stored postures are searched again (BUILD_PLAN section 4). No cable is weighed: they are bought at 26 AWG.

## Files

| File | What |
| --- | --- |
| `cable_hops.py` | The computation |
| `cables.txt` | Its output |
| `cables.json` | Per hop: the plugs used, both exits in their bodies (mm), lengths, weight |
