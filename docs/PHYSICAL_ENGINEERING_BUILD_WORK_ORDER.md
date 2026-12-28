# Physical Engineering work order for the SO-Duck build

Use [Codex Physical Engineering](https://github.com/openai/community-plugins/blob/main/plugins/physical-engineering/README.md) to implement and verify work from the [build plan](../BUILD_PLAN.md). Each package should deliver a tested change. This document describes the planned work. The SO-Duck has yet to be built.

Follow the order and the gates of the [roadmap](../ROADMAP.md). The numbered sections below are checks for each kind of work, not an order. For each PR, identify the source and plugin revisions, use the Physical Engineering verification skill to trace changed inputs to affected reports, and include the native checks, limits, results and unresolved risks. Distinguish a replay or review of saved data from a new simulation. Keep independent work moving while a walking decision is pending.

A [stage-by-stage review](STAGE_REVIEW.md) records what the offline checks establish and where physical evidence is still missing.

## Review status

The [seven results and remaining limits](../HANDOFF.md#the-seven-offline-reviews) cover the offline work through #96. The [baseline rehearsal](../spikes/ready-to-build/README.md) uses stand-ins. It provides no physical stage result. Keep each result tied to its tested inputs when continuing this work. Record changed inputs, affected outputs and evidence that can be reused.

## 1. Neck mount and balance

The [mass sweep](../hollow/PRINT_VARIATION.md) and [link comparison](../hollow/LINK_PROFILES.md) extend the checks below. Use distinct cases at full input precision. Compare both uniform walls and separate end layers, and keep nominal impacts separate from the static mass sweep. A passing default impact result alone cannot settle screw loading, stiffer contacts or forearm compliance.

These targets are met in simulation since 2026-12-23 ([strength](../hollow/STRENGTH.md), [support](../hollow/PRINT_REPLAY.md#the-chosen-profile), [screws](../hollow/SOCKET_LOADS.md)). Since 2026-12-25 the falls are judged by the stress averaged over a small ball, which hangs less on the mesh ([why](../hollow/STRENGTH.md#why-the-figure-used-to-fall-with-every-finer-mesh)). In simulation the mount keeps a factor of at least 1.14 in all 213 ordinary falls from standing, onto a floor that gives 5 to 23 mm. In 30 of 215 harder falls, onto one that gives 2 to 13 mm, it goes under 1, and nothing is claimed for wood or tile. On the single cube of the 0.75 mm mesh, in which the target was set, the default falls read 1.24, and 1.10 in the cautious model. The bullets stay as the checks for any later change to the parts. A factor below 1 predicts local yielding.

- Compare reinforcement candidates at the collar and upright with the three-wall baseline. Include the print orientation, wall count, mass and centre of mass. Update the model and regenerate affected exports before comparing candidates.
- Rerun the [strength analysis](../hollow/strength.py) with loads from the revised model. Target a factor of at least 1.0 across the layers on the 0.75 mm mesh for default fall contacts. Report both layer directions, the stiffer-contact case, gravity, stalled push and screw loads. Flag residual risks even if the target passes.
- Repeat the [support replay](../spikes/handoff/REPORT.md#reproduce-the-check) for all eleven mass cases. Require at least 5 mm unloaded on stored rows and on 20 ms servo-grid playback, including the jaw ranges. The [current minima](../hollow/PRINT_REPLAY.md#the-chosen-profile) assume zero calibration offsets for playback. Check changed geometry for interference and rerun the affected load and motion checks.
- If no candidate meets both targets, retain the current CAD as the comparison baseline and report the limiting load and motion. Keep reinforcement open. Static replay cannot establish dynamic stability or physical fall survival.

## 2. Walking stance compatibility

The [stored-motion study](../spikes/stored_motions/REPORT.md) puts the reference standing pose 21.0 mm and 6.8° from the walking hub. The walking tolerances are 10 mm and 5°. Reproduce the difference with the same joint order, sole frames and stance definition. Test that [Walk to Arm](../robot/soduck/modes.py) refuses the out-of-tolerance pose and accepts a valid stationary case with the other guards satisfied.

Keep the limits in force. A hub change depends on [the walking decision](../BUILD_PLAN.md#10-what-the-walking-repository-still-has-to-settle) and requires a [new walking search](../spikes/stored_motions/README.md), export and replay including the eleven mass cases. Leave policy qualification in the walking repository.

## 3. Wiring and driver integration

Check the [planned wiring](../WIRING.md#diagram) against the [robot program](../robot/README.md). Reuse its 17-servo interface, simulated bus and gamepad driver. Work on the development computer only. The [gates](../ROADMAP.md#gates) place the wiring at the conversion.

1. **Map the connections.** Pin the repository and plugin revisions and verify the plugin runtime on the development computer. Produce an editable, versioned map of the bus branches, servo IDs, joint names and order, and the separate Pi and servo power paths. Cite the source for each assignment, direction and offset. Mark provisional values and cite any planned [measurements](../BRINGUP.md), including those before conversion. Keep native design files authoritative and reuse the existing adapter and harness if they suffice.
2. **Check the drivers.** Compare the map with [config.py](../robot/soduck/config.py), [the hardware interface](../robot/soduck/hwi.py), [bus code](../robot/soduck/bus.py) and [simulated bus tests](../robot/tests/test_bus.py). Add a repeatable comparison even if everything agrees. Change driver behavior only where the design establishes a mismatch. Preserve startup, stop and mode protections. Changes to the independent stop or walking contract require a separate work order.
3. **Open a tested PR.** Include the map, any wiring or driver edits, the tests below, and the commands and results for reproducing them. Use the simulated bus only. Do not issue hardware commands or energize anything.

### Acceptance tests on the simulated bus

- Derive expected IDs independently of the driver. Use the [wiring diagram](../WIRING.md#diagram) for the branch ranges and the [assembly table](../hollow/BUILD.md#assembly) for each arm joint. Take the leg assignments from [upstream’s joint table at `c1876c5`](https://github.com/apirrone/Open_Duck_Mini_Runtime/blob/c1876c57ce67e35852da9a9be819791d425e7251/mini_bdx_runtime/mini_bdx_runtime/rustypot_position_hwi.py#L14-L31). The four old head IDs (30 to 33) must be absent from the converted bus. Keep the expected map fixed when testing a change to `config.py`.
- Send distinct joint goals through `HWI` and check each simulated servo's `Goal_Position` register by its expected ID. Exercise joint order and nonzero offsets. Exercise arm signs of `+1` and `−1` using simulated values. Check the read path separately by supplying known positions at those IDs.
- In a test, swap only the driver's assignments for elbow (`forearm_pitch`, ID 42) and forearm roll (ID 43). The comparison must flag both wrong destinations and pass again when restored. A round trip through the same driver can hide the swap because both directions use the same mapping.
- Mute IDs 22, 42 and 46 in separate runs. After each `read()`, `HWI.missing` must name the muted ID. With the leg servo (22) missing, `get_present_positions()` must return `None`. With the elbow (42) or gripper (46) missing, the leg observation must remain available. The elbow loss must make `posture16()` return `None`. The gripper loss must make `jaw()` return `None` while `posture16()` stays available.

## 4. Mechanical assembly

Check the selected mount against the [installation sequence](../CONVERSION.md) and [access study](../spikes/mount_access/REPORT.md). Record minimum clearances through the roof opening, rear screw access with the hip yaw servos removed, and cable slack through the arm's motion. Check the planned Pi position and [cable routes](../spikes/cables/REPORT.md) against the same revision. Mark any fit that depends on the actual body as unverified.

## 5. Robustness and failure modes

Run the [robot tests](../robot/tests) and review the [fall simulations](../spikes/falls/REPORT.md) for the selected configuration. Cover missing servo and IMU feedback, lost gamepad input, fall torque limits including the gripper, and recovery or shutdown after a stop. Record the expected response and observed result for each. Keep physical timing and independent stop checks in the [bring-up checklist](../BRINGUP.md).

## 6. Manufacturing readiness

Check that CAD, fabrication exports, [print settings](../hollow/BUILD.md), the [parts list](../WIRING.md) and assembly instructions agree. Record which revision passed each check and any unresolved fit or strength issue. Preserve the seats' fit test before assembly in [the print step](../OWNER_TASKS.md#3-print-and-buy).

## 7. Physical system verification

The offline deliverable is a review of the [six-stage checklist](../BRINGUP.md) against the accepted configuration and program. Keep predicted values separate from measurements. Physical verification remains open through conversion and staged bring-up under the [existing owner sequence](../OWNER_TASKS.md). Stage 5 retains the walking prerequisites in BUILD_PLAN §10. This work order authorizes no printing, purchasing, hardware commands or policy changes.
