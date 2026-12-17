# Physical Engineering work order for the SO-Duck build

Use [Codex Physical Engineering](https://github.com/openai/community-plugins/blob/main/plugins/physical-engineering/README.md) to implement and verify work from the [build plan](../BUILD_PLAN.md). Each package should deliver a tested change. This document describes the planned work. The SO-Duck has yet to be built.

## First package — wiring and driver integration

Check the [planned wiring](../WIRING.md#diagram) against the [robot program](../robot/README.md). Reuse its 17-servo interface, simulated bus and gamepad driver. Work on the development computer only. The build plan places conversion wiring in §7 after §2 and §6, and staged bring-up in §8.

1. **Map the connections.** Pin the repository and plugin revisions and verify the plugin runtime on the development computer. Produce an editable, versioned map of the bus branches, servo IDs, joint names and order, and the separate Pi and servo power paths. Cite the source for each assignment, direction and offset. Mark provisional values and cite any planned [measurements](../BRINGUP.md), including those before conversion. Keep native design files authoritative and reuse the existing adapter and harness if they suffice.
2. **Check the drivers.** Compare the map with [config.py](../robot/soduck/config.py), [the hardware interface](../robot/soduck/hwi.py), [bus code](../robot/soduck/bus.py) and [simulated bus tests](../robot/tests/test_bus.py). Add a repeatable comparison even if everything agrees. Change driver behavior only where the design establishes a mismatch. Preserve startup, stop and mode protections. Changes to the independent stop or walking contract require a separate work order.
3. **Return a tested patch.** Include the map, any wiring or driver edits, the tests below, and the commands and results for reproducing them. Use the simulated bus only. Do not issue hardware commands or energize anything.

### Acceptance tests on the simulated bus

- Derive expected IDs independently of the driver. Use the [wiring diagram](../WIRING.md#diagram) for the branch ranges and the [assembly table](../hollow/BUILD.md#assembly) for each arm joint. Take the leg assignments from [upstream’s joint table at `c1876c5`](https://github.com/apirrone/Open_Duck_Mini_Runtime/blob/c1876c57ce67e35852da9a9be819791d425e7251/mini_bdx_runtime/mini_bdx_runtime/rustypot_position_hwi.py#L14-L31). The four old head IDs (30 to 33) must be absent from the converted bus. Keep the expected map fixed when testing a change to `config.py`.
- Send distinct joint goals through `HWI` and check each simulated servo's `Goal_Position` register by its expected ID. Exercise joint order and nonzero offsets. Exercise arm signs of `+1` and `−1` using simulated values. Check the read path separately by supplying known positions at those IDs.
- In a test, swap only the driver's assignments for elbow (`forearm_pitch`, ID 42) and forearm roll (ID 43). The comparison must flag both wrong destinations and pass again when restored. A round trip through the same driver can hide the swap because both directions use the same mapping.
- Mute IDs 22, 42 and 46 in separate runs. After each `read()`, `HWI.missing` must name the muted ID. With the leg servo (22) missing, `get_present_positions()` must return `None`. With the elbow (42) or gripper (46) missing, the leg observation must remain available. The elbow loss must make `posture16()` return `None`. The gripper loss must make `jaw()` return `None` while `posture16()` stays available.

## Continue the build

Follow [DESIGN.md](../DESIGN.md), [HANDOFF.md](../HANDOFF.md) and the existing gate order. Use the plugin to make and verify needed CAD changes across the assembly, keep fabrication files and the parts list consistent, and prepare conversion and bring-up instructions. Use native CAD and simulation tools for geometry and motion checks. Keep policy qualification in the walking repository. This offline work excludes moving the robot, procuring parts, printing, changing build gates or adding owner tasks.
