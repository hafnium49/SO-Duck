# SO-Duck

An update of an Open Duck Mini V2 biped: its head comes off, and an SO-101 arm goes on the original neck socket, with six positioning axes and the gripper. The robot has 17 actuators. **Nothing has been built.** Every figure here comes from simulation, CAD or reading code.

<img src="docs/so_duck.png" height="640" alt="SO-Duck from its front right: the Duck's body and legs, and on its neck socket the arm, raised forward">

*The current design, drawn by [`blueprint/build.py`](blueprint/build.py) from the model, the arm at its highest reach forward; the green parts are printed new. Nothing of it is built. The [blueprint](blueprint/README.md) has the rest.*

## Where it stands

**Building it? Begin with [what the owner does](OWNER_TASKS.md): print, buy, convert, bring up.** Nothing is open before the build. [ROADMAP.md](ROADMAP.md) is the one roadmap, and its gates go from printing and buying to the first pickup. The [seven engineering reviews](HANDOFF.md#the-seven-offline-reviews) cover CAD, simulation and code. None of the [six physical stages](docs/STAGE_REVIEW.md) has been run.

[HANDOFF.md](HANDOFF.md) says where the work stands, and [what each pull request did](docs/PULL_REQUESTS.md). [BUILD_PLAN.md](BUILD_PLAN.md) has the detail of each step from the owner's Duck and an SO-101 follower to a working robot, with the decisions they need. [BRINGUP.md](BRINGUP.md) is the checklist for first powering it, stage by stage, with one command for each. [CONVERSION.md](CONVERSION.md) says what comes off the Duck, what moves into its body and what stays, and [MAINTENANCE.md](MAINTENANCE.md) what to check and keep as spares.

## The current design: a hollow three-part arm at the original neck socket

The neck mount, elbow-to-forearm-roll link and forearm-roll-to-wrist link are drawn from the SO-101 donor solids and have STEP and STL print files. Four screws hold the mount in the holes of the original neck screws, two small brackets under the roof carry the arm's load past the neck socket to the hip servos, and its holder wall is trimmed so that the Duck's shell passes over it. With a required gap between the legs and the trunk, 91 of the 96 published grasp targets pass the replay, 85 of them without loading the shoulder servo more than the stock SO-101 arm does. The shoulder part of the SO-101 above the mount is printed anew too, with a solid neck, because walking would crack the kit's own. The parts are not yet printed.

[The three parts, loads and checks](hollow/README.md) · [parts list, printing and assembly](hollow/BUILD.md) · [download the assembly viewer](hollow/viewer.html).

**[The whole robot as a blueprint](blueprint/README.md):** body, legs, arm, servos, electronics, wiring and stand in one 3D page, with six dimensioned drawing sheets and a parts list.

## Earlier six-part grasp-coverage design

The revised SO-Duck arm reaches **95 of the 96 published grasp targets** with both feet planted and a required gap between the legs and the trunk. It keeps the crosswise elbow and repositions an existing motor to roll the forearm. The resulting six-axis arm retains the stock SO-101 gripper and uses 17 actuators across the robot.

| Grasp target set | Previous crosswise arm | Revised arm |
|---|---:|---:|
| Forward | 45/64 | 64/64 |
| Broad orientation | 12/32 | 31/32 |

[Design and validation](coverage/README.md) · [offline 3D pose explorer](coverage/poses.html) · [custom links in STEP](coverage/mounts.step) · [whole-robot MuJoCo model](coverage/robot.xml).

The revised model also grasps a 20 mm floor cube in kinematic replay and seats its fixed fingertip on the rear roof pad. Its parked height is 578 mm. The target result covers individual endpoint poses with unloaded static balance. Each leg link below the hip-yaw link keeps a gap to the trunk: 0.3 mm for the hip link and 1 mm for the thigh, shin and foot. Target 64 has no posture that passes. The crosswise counts predate this rule and have not been recounted. Hardware grasp reliability and paths between all targets remain open.

## Previous crosswise design

The earlier design uses a **crosswise forearm connector** on an Open Duck Mini V2 biped. The last Duck neck motor now pitches the stock SO-101 forearm forward and back. The robot has 17 actuators: ten leg joints, four neck/forearm joints, two wrist joints and the gripper. The original head shell is outside the arm load path.

| Open the earlier design | Contents |
|---|---|
| [Connector assembly (STEP)](crosswise/connector_assembly.step) | Yaw servo, printed carrier, crosswise terminal servo and stock forearm in their mounting positions |
| [Carrier STEP](crosswise/carrier.step) · [carrier STL](crosswise/carrier.stl) · [rear pad STL](crosswise/park_pad.stl) | Fabrication geometry in mm |
| [Whole-robot pose explorer](SO_Duck_pose_explorer.html) | Download and open locally to orbit the assembled robot through the fold, floor pickup and upper reach |
| [MuJoCo model](crosswise/robot.xml) · [assembly and reproduction guide](crosswise/README.md) | Complete joint chain, actuator bindings, parking-pad placement, six keyframes and replay checks |

With both feet planted, the folded model is **449 mm high**, down from **659 mm** upright. The fixed finger seats on a small pad bonded to the rear roof. At the floor, the jaws can enclose a 20 mm cube 140 mm ahead of the toes and follow a 30 mm lift. At a separate overhead pose, the gripper reference point reaches **651 mm above the floor** at 200 mm forward of the torso origin. These results come from CAD and kinematic replay. Printed fit, harness clearance, motor duty, grip friction and walking with the arm parked remain unverified.

## Centered elbow stow for the earlier four-axis neck

A torso-mounted cradle supports the empty forearm at rest. All 329 sampled approach poses clear the checked pairs, with a minimum static balance margin of 31.9 mm. With the leg-to-trunk gaps applied, the installed cradle retains 33/64 forward and 10/32 broad-orientation targets across the three stances.

[Design and verified replay](stow/README.md) · [Folding animation](stow/Centered_stow.glb).

## Stock SO-101 on the first Duck neck joint

A single printed adapter carries the stock SO-101 arm on the original Duck neck pitch axis. The installed range is −20° to +30°. In fixed-foot replay, 26/64 forward and 3/32 broad-orientation grasp targets clear the trunk. A separate 81-frame replay lifts a 20 mm floor cube by 30 mm under a no-slip assumption.

[Assembly and validation](stock/README.md) · [Connector STEP](stock/connector.step) · [Printable STL](stock/connector.stl) · [Offline pose viewer](stock/poses.html).

## Earlier whole-body study

The original longitudinal-roll design, orientation search, changing-stance experiments and published data remain available through the [study index](docs/STUDY_INDEX.md) and [original pose explorer](study/legacy_pose_explorer.html). The [earlier crosswise results](crosswise/nominal_targets.csv) use the crosswise model and its revised joint limits. [Upstream geometry and licenses](docs/PROVENANCE.md) cover Open Duck Mini V2, Duck Playground and TheRobotStudio SO-101.
