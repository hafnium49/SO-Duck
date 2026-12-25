# Installation check for the three-wall mount

**Run again on 2026-12-25** with the 89.4 g mount, whose holder closes round the servo. Every figure of the table is the same to 0.02 mm. The Pi's 61 g keep all 172 postures on their own too, since target 75 has a steadier posture: at least 5.09 mm.

SO-Duck `4ad9fa2`, 75.1 g comparison mount, Physical Engineering `7df7a41`. These are mesh checks and static simulations. The actual body, fasteners, wiring and board stack remain unverified under the [conversion gate](../../OWNER_TASKS.md#4-convert-the-body).

| [Conversion](../../CONVERSION.md) step | Fresh result | Limit of the check |
| --- | --- | --- |
| 2, 3 and 8, rear screws | With the legs, hip yaw servos and shell out, both driver shafts clear the frame by 1.875 mm. Both handles clear by at least 73.93 mm. | Straight 3 mm shaft, 25 mm handle, screw head seated against the wall. Restoring the hip cases blocks the tool. |
| 5, Pi | A solid 32 × 67 × 12 mm envelope centred at (−78, 1, −11) mm in the trunk frame clears the nearest mesh by 2.851 mm in the standing pose. Lowering it 7 mm intersects the lower shell. | Cells, other boards, plugs, supports and cable bends are absent. The envelope may be too low for the stack. |
| 6 and 8, arm feed | The front route from the right plug takes 111 mm to z = 38 mm. With 3.6 mm cable and 5 mm bends it clears fixed parts by 2.34 mm, the roof edge by 3.70 mm and the stage by 2.32 mm over the sampled yaw sweep. | The remaining distance to the adapter and the rear fallback depend on the actual body. The assumed 300 mm feed remains provisional. |
| 9, shell | The 100 × 50 mm opening clears the fitted mount by 1.00 mm per side and yaw case by 12.49 mm in a straight vertical sweep at 0.5 mm intervals. The assembled shoulder blocks it. | Shell before the rest of the arm. No allowance for tilt or print variation. |

The [six cable hops](../cables/cables.txt) reproduce 20.1, 26.3, 25.5, 26.3, 29.5 and 22.6 mm of slack in assembly order. These are geometric reserves at the longest spans after the plug allowance. They do not establish clearance for a loose loop. The assumed 9.6 g of cables retains all 172 static postures in isolation.

The [Pi sensitivity run](../electrical/pi_place.txt) uses the same coordinates as the installed mass model. In isolation 61 g loses no target and leaves at least 5.09 mm, at target 60; 90 g would lose that target, at 4.86 mm. Its margins cannot be added to cable margins. The [combined path replay](../handoff/REPORT.md) includes the feed, cable ends, electronics and jaw ranges.

## Reproduce from the repository root

Use the [mesh dependencies and asset setup](REPORT.md#how-to-run-it-again) in a fresh working copy. The shell, route and hop studies regenerate figures or data. The last command compares the report without writing it.

```sh
python spikes/mount_access/shell.py
python spikes/mount_access/drivers.py --no-hip-servos
python spikes/mount_access/installation.py
python spikes/mount_access/route.py
python spikes/cables/cable_hops.py
python spikes/electrical/pi_place.py --check
```
