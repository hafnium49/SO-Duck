# SO-Duck: ready to build

Design of the preparation, written on 2026-12-04 and kept current since. Status: on `main` since 2026-12-04, kept current by pull requests.

Lines marked **(call)** are choices made by the author of this document, not decisions the owner stated. The owner stated five things: the goal ("prepare SO-Duck ready to build"); that the preparation must cover all bases; that the design is written in this file; that the robot keeps two sets of stored postures, one for each stance (section 7.6); that the design covers the Raspberry Pi's specification, a gamepad driver, and parity of function with the original Open Duck Mini v2 (sections 5, 7.10 and 7.11); and that the build is an update of the owner's existing Open Duck Mini v2, not a new robot (sections 5 and 7.12).

## 1. Intent

The hollow three-part design on `main` (see [hollow/README.md](hollow/README.md) and [hollow/BUILD.md](hollow/BUILD.md)) is a CAD and kinematic study. It says which parts to print and how the arm goes together, and it shows that 85 of 96 grasp targets can be held with both feet planted. It does not say how the arm is wired into the Duck, what runs on the Raspberry Pi, how the arm moves from one posture to the next, or whether the robot still walks.

The owner has an Open Duck Mini v2, bought assembled and walking, and will convert it into the SO-Duck. The preparation exists so that the conversion does not fail on something that could have been known beforehand, and so that a working robot is not turned into one that does not work.

## 2. What "ready to build" means

**(call)** The robot is ready to build when both of these hold:

1. Everything that can be decided without hardware is decided, written down and checked in CAD or simulation: every part, cable, servo ID, connector, setting and program the builder needs.
2. Everything that can only be learned on hardware is on a bring-up checklist, in order, each step with a pass criterion and a rule for when to stop.

The test of the preparation: nothing printed, bought or flashed for the first build has to be redone because of something this preparation could have found.

## 3. Goals, non-goals, anti-goals

**Goals**

- A builder can go from the parts list to a robot that stands, holds stored postures, picks up the 20 mm cube and walks with the arm on, following documents in this repository alone.
- The first power-on cannot drive the arm with commands meant for another joint.
- Every hardware claim in the documents is marked as checked in CAD, checked in simulation, or not checked.
- **(call)** The conversion can be undone. The head, the neck and their servos are kept whole, the Duck's own program stays on its own branch, and the SD card is copied before anything on it changes, so that the Duck can be put back as it was.

**Non-goals**

- No change to the joint configuration: joint frames and `params.RANGES_DEG` stay as merged.
- No custom part beyond the three printed ones and, since 2026-12-27, the two small brackets that carry the arm's load round the Duck's neck socket, which cannot bear it ([TRUNK_BRACKETS.md](hollow/TRUNK_BRACKETS.md)). The three may change shape. The parking pad of the earlier designs stays as it is.
- No training of a walking policy inside this preparation. Training happens in the owner's walking repository: decision 1 of BUILD_PLAN, which goes on with its recommendation ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)).
- No perception, autonomy or teleoperation from a leader arm. The operator starts stored motions by gamepad or command line.
- No payload rating beyond what the study states.

**Anti-goals** (a result that would count as failure even if every check passes)

- A check made to pass by changing a joint range, a test threshold or a weighing rule without saying so.
- Weight added to the arm without the count of covered targets being run again and the change stated.
- A document that reads as if hardware was tested when it was not.
- Software that lets the arm go limp above the robot on an error.

## 4. Constraints

- **Hardware is the owner's.** The author of the preparation cannot print, wire, power or measure anything. What the owner does is [OWNER_TASKS.md](OWNER_TASKS.md), and why is section 9.
- **No silent human tasks, and as few as possible** (the owner's rule, 2026-12-09). Before a person is given a task, it is designed away if it can be: computed, taken at its worst case, replaced by an option that works either way, measured by the robot anyway, or folded into a step the person takes anyway. What is left goes into [OWNER_TASKS.md](OWNER_TASKS.md) only, and is told to the owner.
- **Servo seats are the stock SO-101 seats**, with all four screws. Custom and stock parts are weighed by the same rule.
- **Weight margin.** Worked out part by part on 2026-12-07 and again on 2026-12-27 ([hollow/BUILD.md](hollow/BUILD.md), printing): the count of 85 holds until the two links together weigh about 3 g more than modelled, or the mount about 39 g more. It was 10 g and 110 g until the forearm link was made 9 g heavier, so that walking does not crack it. With the cables and electronics counted as well, 82 pass with each part 1 g off, the most that was tried ([hollow/PRINT_REPLAY.md](hollow/PRINT_REPLAY.md#the-chosen-profile)). Cables and connectors on the arm are weight on the arm and count against this.
- **Like is compared with like.** The load limit is the stock SO-101 arm's own worst shoulder torque, and both arms are modelled today without cables, screws and horns. The owner's rule is that custom and stock parts are weighed alike. **(call, applying that rule)** When cables, screws and horns are added to the SO-Duck's model, the same kinds of items are added to the stock arm's model and the limit is recomputed. Both counts are reported: like for like, and with the additions on the SO-Duck alone. The support margin is not a comparison and takes the additions as they are.
- **The Duck's computer is a Raspberry Pi Zero 2W** running [Open_Duck_Mini_Runtime](https://github.com/apirrone/Open_Duck_Mini_Runtime) (read at commit `376de65`): one Feetech bus at 1 Mbaud through `rustypot` on `/dev/ttyACM0`, a BNO055 on I2C, foot switches on GPIO 22 and 27, a 50 Hz control loop.
- **The walking policy's contract is fixed:** 101 observations in, 14 joint targets out, of which four are head joints (`neck_pitch`, `head_pitch`, `head_yaw`, `head_roll`). The SO-Duck has none of those four joints.
- **The Open Duck work order stays in force.** It is the hand-off document of the owner's repository for the Duck's walking policy, which also holds the walking benchmark used here (appendix A). The copy of that repository this design was written beside is an old one; see "Related work" in section 5. Its rules that bear on this preparation: no training of a policy; the pinned official policy, its simulation and its benchmark are not edited; nothing the author produces is put onto the robot by the author. Installing `robot/` on the Pi is therefore done in bring-up stage 1 (7.8, [OWNER_TASKS.md](OWNER_TASKS.md#5-bring-up)), not in 7.5.
- **Repository rules:** each finished item becomes its own pull request, without asking; merging only at the owner's word; `scripts/study_inventory.py` before each commit; the workflows' commands must pass here (`scripts/run_checks.py`), and nothing waits on hosted CI.

## 5. What is known now

### From the repository

- Three printable parts, a fastener list, eleven assembly steps, a horn-indexing check and print orientations are in `hollow/BUILD.md`. Nothing has been printed.
- The servo seats were expected to be tight: in the model the servo sat up to 0.40 mm inside the seat band. Since 2026-12-23 both links' bands are opened by that much.
- The model weighs 2.215 kg. The stock Duck model weighs 2.107 kg. Arm, mount and the trunk's two brackets weigh 0.745 kg; the head they replace weighs 0.582 kg.
- `hollow/BUILD.md` numbered the arm's servos 31 to 37 and said the bus runs from the trunk to the gripper. Cable lengths and routes were not worked out. Since 2026-12-09 it has the IDs 40 to 46, the cable lengths and routes of BUILD_PLAN section 4, and a print and fit checklist (7.9).
- The study checked end postures only. Since 2026-12-23 every stored motion between them is checked in steps of 0.5° ([report](spikes/stored_motions/REPORT.md)).

### From five spikes run on 2026-12-04 (throwaway scripts, kept in `spikes/ready-to-build/`)

1. **Servo IDs clash.** The Duck's program addresses its head servos as IDs 30 to 33. With the arm numbered 31 to 37, the unmodified program would command the shoulder yaw, shoulder pitch and elbow servos as head joints.
2. **Walking depends on how the arm is held.** The official policy was run in simulation on the official Duck model, with the head made massless and the trunk given the mass, centre and inertia of the SO-Duck trunk with its arm held rigid. This is an approximation: the arm's joints do not give, and the head joints still exist in the model.

   | Arm posture | Stand, walk, release (8 runs, half with a dead IMU) | 20 s walk at 0.15 m/s |
   | --- | --- | --- |
   | Stock Duck, for reference | 8 of 8 survive | 1.91 m, 0.37 m sideways drift |
   | Parked on the pad | 4 of 8; falls backward while standing with a dead IMU | 0.02 m forward, 0.84 m drift |
   | Zero pose, arm upright | 8 of 8 | 1.46 m, 1.58 m drift |
   | Weight over the old head position, as low as possible | 8 of 8 | 1.74 m, 1.26 m drift |
| Four more postures with the weight over the old head position (run on 2026-12-07) | 8 of 8 for one; 4 of 8 for the other three, which fall forward with a dead IMU | 1.38 to 1.64 m, 1.36 to 1.48 m drift |
   | Overhead reach | 0 of 8; falls forward while standing | falls after 1.4 s |

   Two consequences. Walking needs a carry posture of its own; the parking posture is not it, and among postures that all put the weight over the old head position, small differences decide whether the robot survives a dead IMU. And the walking policy cannot run while the arm reaches: reaching has to happen with the legs held in the stored posture.
3. **No cable passage through the socket.** The mount's plug is a solid block 26.7 × 31.8 × 18 mm that fills the neck socket. Sections through the trunk show no designed way for the arm's bus cable from the yaw servo into the trunk. Whether the gap beside the plug or an opening in the roof leads inside is not established. *Settled on 2026-12-07 ([spike](spikes/mount_access/REPORT.md)):* the gap beside the plug is 0.1 to 0.2 mm, but the roof's opening in front of the mount leads inside; 7.2 gives the route.
4. **The reaching stance is not the walking stance.** Every stored posture has its soles on the anchors of the study's reference stance: 184 mm apart and each foot turned out 10°. The walking policy stands with its feet parallel and 162 mm apart, and stops wherever its last step landed. No motion with both feet planted joins the two. A search of the 96 targets with the feet parallel (181 mm apart, one pass of the usual search) reached 88 and covered 79, against 91 and 85 at the study's stance. The pickup clip passes unchanged; the park and fold clips need a new search.

5. **The computer lived in the head.** In the original Duck the Raspberry Pi, its 5 V regulator, and every light, speaker, antenna servo and camera are mounted inside the head (upstream's assembly guide and wiring diagram). The SO-Duck removes the head. Neither `hollow/BUILD.md` nor the model says where these go, or how an existing Duck is converted. In the model, the body shell encloses about 580 cm³ that no modelled part takes, and a box of 67 × 32 × 12 mm for the Pi's board fits in one pocket only: lying flat across the body, 66 to 90 mm behind the trunk's origin and 7 to 15 mm below it. The model holds no battery cells, boards or cables, so whether the Duck's own electronics already fill that pocket is not known.

### The owner's Duck

What is on record, from the owner's maintenance records of November 2026 (kept outside this repository) and from reading the robot over ssh, without changing anything:

- It was bought assembled, from a seller whose version differs from upstream's in places. It is driven by gamepad.
- **Its program is upstream's runtime with a few changes by the seller, and not a git checkout.** Compared file by file on 2026-12-07, 35 of its 42 code files are identical to upstream's commit `c1876c5` of 19 April 2025, among them the gamepad module; the walking script differs only in its last line ending. The seller changed where the IMU's calibration file is kept, rewrote the motor setup script to set all fourteen IDs by name, and added a script that writes acceleration 0 and D 0 into all fourteen servos, an audio setup script and a requirements file. Its policy file is the official one: on 2026-11-17 its checksum matched upstream's `BEST_WALK_ONNX_2.onnx` (appendix A).
- **It starts the walking program at every interactive login.** The Pi logs itself in on its console at boot, and the login script starts the walking program in the background. So the robot starts at power-on, and every interactive login, ssh included, starts the program again: torque on, legs to the standing pose. An ssh session that runs a single command does not, because the login script stops early for those. Without a connected gamepad the program exits and leaves the servos holding the pose.
- The computer is a Raspberry Pi Zero 2 W running Debian 12, with 416 MB of memory visible. It sits in the head and carries the seller's expansion board on its pin header, with the connectors for the eyes, the antennas and the I2C bus. The IMU is screwed under the servo board's shelf in the body. The configuration marks it as mounted upside down.
- On 2026-11-17 it fell forward whenever the stick was released in the first steps. A printed part of the neck was then found broken: the seller's own, thicker variant of the official part. It was replaced on 2026-11-19 with a print of the official part, and the robot has since walked and stopped without falling.
- **Its IMU has failed twice.** First its readings came and went: the expansion board, pushed onto the Pi's pin header with nothing to hold it, had worked about 5 mm loose. Pressed back on, it gave 518 readings in 518. Later the same day, in the walk with the falls, the BNO055 was in an error state (system error 9, a fault in its fusion setup) and read zero on every axis. The walking program does not notice this. The cause of the error state was not found.
- **All 14 joint offsets in its configuration are zero.** The seller describes the offsets in that file as the unit's factory settings. Whether the legs were calibrated some other way, for example with an offset written into each servo, has not been read. In simulation an ankle that is 6° off makes the stock Duck fall forward.
- While walking, the Pi reached 82 °C and slowed its own clock. The policy's inference library kept two cores fully busy.
- Its gamepad came with the robot. It is paired with the Pi, connects by itself when switched on, and presents itself as an Xbox controller with 6 axes and 16 buttons. The program on the robot reads it with upstream's module and binds it as upstream does (described below): A pause, B a sound, X the projector, Y head mode. Instructions that came with the robot give Y for a sound; that is not what the program on the robot does.
- Its configuration switches on the eyes, the projector, the antennas and the speaker, and leaves the microphone and the camera off. Whether each of them works has not been checked.

What is not on record, and therefore not known here: the settings inside each servo; which optional parts work; the cells, protection board, regulator and servo board as fitted (the seller's documents disagree on the battery, though all of them give 7.4 V); how it is wired; what the inside of the body looks like. A bought Duck need not match upstream's parts list, and this one does not in places. Package 7.12 closes these gaps from the robot itself.

### Related work in the owner's walking repository

Found on 2026-12-04, after the rest of this design was written, and **not yet read in detail by its author.** The owner's walking repository has moved on from the copy this design was written beside. Its main branch now holds:

- a closed work order for a walking policy on the SO-Duck body, with a simulation of the SO-Duck that has the arm's joints, a walk-and-stop benchmark with a gate, and results. Its summary says the standard policy falls with the arm overhead and, with the arm parked, stands but turns in a circle. That agrees with finding 2 above;
- a proposal for sim-to-real work towards a built SO-Duck, not approved;
- further branches of training work, the newest of 2026-12-04.

Consequences for this design. Package 7.7 starts by reading that work and uses its simulation and benchmark instead of building a second one; appendix A then describes only the spike. The non-goal "no training inside this preparation" stands, but whether the robot will run the standard policy or a trained one is decided there, not here, and the fork of 7.5 must take whichever policy file comes out of it. The model that work is pinned to is an older SO-Duck commit than today's parts.

### The owner's SO-101

- On this PC, SO-101 arms run through LeRobot (local copy at commit `1572482`). That driver numbers the follower's servos 1 to 6 and sets P 16, I 0, D 32 on each, with the comment that the default P of 32 shakes. On the gripper it sets the torque limit to 50 %, the protection current to 250 and the overload torque to 25 %.
- LeRobot's calibration writes an offset and both angle limits into each servo. A servo that has been used this way still carries them.
- The STS3215 has registers for an unloading condition, a protective torque, a protection time, an overload torque, and limits of temperature and voltage. So the firmware can let a servo go by itself.
- Whether the arm that goes onto the Duck is one of these or a new kit is decision 8, which goes on with its recommendation, any arm of the 7.4 V kind, unless the owner changes it ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)).

### The Raspberry Pi Zero 2 W

From Raspberry Pi's product brief of April 2024, read on 2026-12-04.

| Item | Value | What it means here |
| --- | --- | --- |
| Processor | Broadcom BCM2710A1, four 64-bit Cortex-A53 cores at 1 GHz | Upstream runs the policy and the 50 Hz loop on it. The SO-Duck adds seven servos to that loop and nothing that computes: stored motions are files of joint angles, played back. No solver and no simulator runs on the Pi. |
| Memory | 512 MB | Upstream's programs fit. The SO-Duck's programs add no large library. Peak memory is measured on the Pi in bring-up. |
| USB | one USB 2.0 port with OTG, micro-USB | Taken by the servo board. A second bus board or a wired gamepad needs a hub. |
| Radio | 2.4 GHz 802.11 b/g/n and Bluetooth 4.2 with BLE, one onboard antenna | The gamepad (Bluetooth) and the operator's terminal (ssh over Wi-Fi) share one radio, from inside the body. A lost link is a designed case (7.10). |
| Power | 5 V DC, 2.5 A, micro-USB socket | From the Duck's 5 V regulator, which sat in the head. |
| Header | footprint for a 40-pin header, unpopulated as sold | Pin use is listed below. The arm needs no pin: it is on the servo bus. |
| Camera | CSI-2 connector | Free unless the owner's Duck has a camera (7.11). |
| Storage | microSD | The Duck's power switch cuts the Pi without a shutdown. |
| Size | 65 × 30 mm, four mounting holes 58 × 23 mm apart | The board needs a place in the body (7.3). |
| Operating temperature | −20 to +70 °C | It will sit in a closed body beside servos. Temperature is read in bring-up. |

Pins the original Duck uses (upstream's assembly guide): BNO055 on 3V3, GPIO 2 (SDA) and GPIO 3 (SCL); foot switches on GPIO 22 and 27; eye LEDs on GPIO 23 and 24; projector LED on GPIO 25; antenna servos on GPIO 12 and 13 with 5 V; the speaker's amplifier (MAX98357A) on GPIO 18, 19 and 21 with 5 V.

Software on it: upstream's ready-made image is Raspberry Pi OS Lite, 64-bit, Bookworm. Upstream pins `rustypot` 0.1.0, `onnxruntime` 1.18.1, `numpy` 1.26.4, `pygame` 2.6.0, `scipy` 1.15.1, `adafruit-circuitpython-bno055` 5.4.13, `openai` 1.70.0 and a fork of `pypot` with STS3215 support. Depending on the runtime installs all of them.

### The original Duck, as upstream builds and runs it

Read on 2026-12-04 from apirrone/Open_Duck_Mini at `b23317a` (parts list, assembly guide, wiring diagram) and Open_Duck_Mini_Runtime at `376de65` (programs). The owner's Duck may differ: the capture of 7.12 reads what it can, and bring-up measures the rest.

- **Parts.** Two 18650 cells in series with a 2S protection board, a USB-C charger and a power switch; a 5 V regulator; a Waveshare bus servo adapter (A), joined to the Pi by a 15 cm USB cable; 14 STS3215 of the 7.4 V kind; a BNO055; two foot switches. Optional "expression" parts, all in the head: two eye LEDs, a projector LED, two 9 g antenna servos, a speaker with its amplifier. The parts list marks a microphone and a camera as not integrated.
- **Wiring.** The servo board has two servo ports. The diagram draws one to the left leg and one to the right leg, with the neck's chain as a continuation of the left leg's. The IMU and the servo board are in the body. The Pi and the regulator are in the head, so the USB cable, the IMU's four wires, the foot switches' wires and the 7.4 V feed all run up the neck.
- **Servo setup.** `configure_motor.py` sets, for one servo at a time: position mode, P 32, I 0, D 0, acceleration 0, the new ID, and goal 0. Offsets for each joint are found with `find_soft_offsets.py` and kept in `~/duck_config.json` on the Pi, not in the servo.
- **Start.** Stiffness 2 for one second, move to the standing pose, then P 30 on the legs and 8 on the head.
- **Gamepad.** An Xbox One controller over Bluetooth, read through pygame at 20 Hz. Left stick: forward and back up to 0.15 m/s, sideways up to 0.2 m/s. Right stick: turning up to 1.0 rad/s. A: pause. LB held: gait 1.3 times faster. D-pad up and down: gait frequency trim. Y: head mode, in which the sticks pose the head and walking commands are zero. B: a random sound. X: the projector. Triggers: the antennas. Nothing in the program handles a lost gamepad: the last command stays in force.
- **Other programs.** `configure_all_motors.py`, `check_motors.py`, `check_voltage.py`, `calibrate_imu.py`, `turn_on.py`, `turn_off.py`, `head_puppet.py`; tests of the foot switches, camera and antennas (`fc_test.py`, `cam_test.py`, `antennas_controller_test.py`); a check of the IMU's frame from a PC (`imu_server.py`, `imu_client.py`); a step-response recorder for one servo (`record_data.py`). The walking program can record its observations (`--save_obs`), replay recorded ones (`--replay_obs`) and low-pass its targets (`--cutoff_frequency`). It accepts a `--pitch_bias`, but the IMU class it uses does not apply it. The camera has an experimental class and a switch in the configuration.
- **What the walking program needs at start.** It loads `polynomial_coefficients.pkl`, the IMU's calibration file and the sounds from the directory it is started in, needs I2C switched on, and stops if no controller is connected.
- **The bus library.** The loop uses six calls of `rustypot`: set P, set D, write goal positions, read positions, read velocities, release torque. One servo that does not answer voids a whole read. Voltage is read through the `pypot` fork, outside the loop.
- **Boot.** The ready-made image starts walking or the head puppet at boot, according to which foot switch is held down. It assumes an unmodified Duck.

### The SO-101

- The SO-101 follower uses six STS3215 of the 7.4 V kind with 1/345 gears. A 12 V kind exists. The Duck's bus and battery need the 7.4 V kind. The Duck's four head servos are the same kind.
- The stock SO-101 runs its six servos as one chain from a Waveshare bus servo board.

## 6. Approaches considered

**A. Build first.** Print everything, assemble, and solve wiring and software on the bench. Fastest to a physical arm. Rejected: each of the five spike findings would have been met with the arm already built, and the first one at power-on.

**B. Paper and simulation first, hardware after.** Settle wiring, IDs, power, software and motion without hardware, then build. Safest. Its weakness is the seat fit, which no calculation settles and which could force a reprint of two parts.

**C. Paper and simulation first, with one test print in parallel.** As B, but the owner prints the wrist link at the start, because it is the smallest part, uses the least support material, and carries the same seat as the forearm link. **(call) This is the approach of this design.** The owner has not chosen between A, B and C in so many words; the choice follows from "cover all bases". On 2026-12-10 the separate test print became the first part of the print itself ([OWNER_TASKS.md](OWNER_TASKS.md#3-print-and-buy)), which costs no extra task when the seat fits. On 2026-12-23 it was dropped for a single print job, with the seats opened in CAD first ([BUILD_PLAN.md](BUILD_PLAN.md#3-the-test-print) section 3).

## 7. The preparation

Twelve work packages. Each says what it settles, what it produces, and when it is done. Section 8 gives their order.

### 7.1 Mechanics

Settles whether the printed parts fit and can be printed as drawn.

- The seats of both links are opened in `hollow/cad/parts.py` by the overlap with the servo's model. All parts are then printed in one job and the seats tried with a servo before assembly ([OWNER_TASKS.md](OWNER_TASKS.md#3-print-and-buy)). The parts are not weighed.
- If a seat still does not take the servo after filing, its clearance is changed again for both links and both are printed again. The stock seat stays the reference; only the closed band's fit changes.
- A print and fit checklist for all three parts, the trunk's brackets and the parking pad, in `hollow/BUILD.md`. The pad is the small printed piece of the earlier designs, glued to the roof; Park depends on it.
- **The body shell.** On the Duck, `body_middle_top` goes on over the neck during assembly. Checked in CAD on 2026-12-07 ([spike](spikes/mount_access/REPORT.md)):
  - The mount, with its servo and with or without the arm, passes straight down through the shell's opening, 5 mm clear at each side. Around it, 28.6 of the opening's 50 cm² stay open.
  - As first drawn, the shell could not be lowered over a fitted mount: the left wall of the yaw servo's holder stood 0.30 mm beyond the opening. That wall is trimmed by 1.3 mm (2026-12-11), to where the right one already is, which leaves 1.0 mm a side for a straight move. With the arm fitted the shell cannot come off at all, so the arm goes on last.
  - The front pair of the mount's four screws is reached only with the shell off, or lifted by 11.5 mm. The rear pair is reached only while the hip yaw servos are out of the trunk: on each rear screw's axis, a hip yaw servo's case stands 0.7 to 2.3 mm from the socket wall. The neck servo's screws use the same holes, so taking the neck servo out of a built Duck takes the hip yaw servos out too. Upstream's guide fits the neck servo before the hips.
  - The order, settled by the trim and written into the assembly steps: the mount with its servo goes into the neck socket during the conversion, while the legs are out, and the shell goes over it; the arm, built on the table, goes onto it on the robot, and stage 2 runs there (CONVERSION.md step 8, BRINGUP.md).

Done when the seat fit is confirmed or corrected, the checklist exists, and the order of shell and mount is written.

### 7.2 Cable routing

Settles how the bus gets from the Duck's servo board to the gripper servo.

- Establish in CAD whether a cable can pass from the yaw servo's plugs into the trunk, and confirm on the owner's robot where the head's cables entered. *Established on 2026-12-07 ([spike](spikes/mount_access/REPORT.md)):*
  - There is no room beside the plug in the socket.
  - There is a way in front of the mount's upright: down from the plug, forward over the upright's sloped top and its front edge, then straight down through the shell's opening, past the front of `trunk_top`.
  - The way is 111 mm from the plug to the level of the trunk's floor, with two bends of 5 mm radius.
  - It keeps at least 2.3 mm from every part over the whole yaw range and in every stored posture, for a cable up to 3.6 mm across.
  - No channel is cut, so the mount is unchanged.
  - Still to confirm on the owner's Duck: that the battery pack and boards leave that space in front of the trunk free. The cable is fixed along the upright, so that it stays on that way.
- If there is no passage, cut a cable channel in the mount. This changes a custom part: the stiffness check, the weight tests and the numbers in the guides are run again. *Not needed (above).*
- For each of the six hops between neighbouring servos, the cable length needed over the whole range of the joint between them, with the route, the fixing points and the slack. Compare with the cable lengths that exist to buy.
- The yaw servo's plugs, across which the shoulder stage turns. They are fixed behind the yaw axis; only the stage turns. The repository's space for each plug overlaps `Rotation_Pitch_SO101` by 0.4 to 0.9 mm within ±100° of yaw and by 1.6 to 1.8 mm at the build limits, exactly as on the stock SO-101, so the overlap is not of this design's making. The build's first hand sweep, with both cables plugged in, shows whether real plugs touch at the yaw ends (`hollow/BUILD.md`, the checklist's item 9). If they do, shoulder yaw is limited to ±100° ([OWNER_TASKS.md](OWNER_TASKS.md#only-if-something-is-found)).
- The weight of cables on the arm, added to the model, and the count of covered targets run again.

Done when every cable has a length, a route and a fixing, the count of covered targets is restated with cable weight, and `test_connectors_are_open` still passes.

### 7.3 Electrical

Settles IDs, bus layout and power.

- **(call) The arm's servos are numbered 40 to 46** from the trunk outward, replacing 31 to 37 in `hollow/BUILD.md`. The Duck uses 10 to 14, 20 to 24 and 30 to 33.
- **(call) One bus.** The arm's chain joins the Duck's servo board, so the Pi talks to 17 servos on one port. The alternative, a second bus board, needs a USB hub on a Pi Zero 2W and is kept as the fallback if the timing below does not hold. It comes last: with the pinned `rustypot` 0.1.0, which holds Python's lock while it waits for the bus, two buses take turns, and the estimate below puts that loop at 15 ms where one bus takes 10.
- A timing estimate for reading and writing 17 servos inside the 20 ms loop at 1 Mbaud, from the protocol's frame lengths. Confirmed on hardware in bring-up. *Made on 2026-12-07 ([spike](spikes/bus_timing/REPORT.md)):*
  - Upstream's loop makes two sync reads and one sync write.
  - With every servo answering at its shortest return delay, a loop of 17 servos takes about 10 ms. That leaves 10 ms of the 20 (4 to 14 ms over the assumed range of USB, inference and Python times).
  - At the 500 µs that LeRobot's driver gives as Feetech's factory setting, it takes about 26 ms and does not fit. The Duck's own 14 would then take 23 ms.
  - The deciding figure is the wait before each answer: 17 servos fit while it stays under about 310 µs (140 to 410 µs).
  - Neither upstream's setup script nor the two on the owner's Duck writes that register (address 7). So the leg servos have whatever they left the factory with; 7.4 sets it.
  - `spikes/bus_timing/bus_probe.py` measures it. The probe only reads, and refuses to send anything but a read. It runs through the follower's board at stage 2 and with all seventeen at stage 3.
- A power budget: current at the battery for the legs while walking plus the arm holding its worst stored posture, against what the Duck's battery and protection board supply, and the voltage drop along a chain of seven servos through one cable.
- Which of the board's two ports the arm's chain joins. It takes the place the neck's chain had, with seven servos where there were four; the budget includes the current in the thinnest wire of that chain.
- **A place for the Raspberry Pi and the 5 V regulator in the body** (section 5, finding 5). The place is the pocket the model gives (WIRING.md), tried at the conversion with the body open; only if the Pi does not fit is another place given from the conversion's photographs ([OWNER_TASKS.md](OWNER_TASKS.md#only-if-something-is-found)). The place is fixed in CAD with how the board is held, how the SD card is reached, and where the antenna ends up relative to the cells. On the owner's Duck the seller's expansion board moves with the Pi. It sat on the pin header with nothing holding it and once worked loose enough to cut the IMU off (section 5), so at the new place stand-offs or screws hold it down, and that is part of the place. The first attempt is without a new printed part: existing screw points, stand-offs or adhesive pads. If nothing holds the board safely that way, a holder is put to the owner as a request, with its weight, either as a fourth part or as an addition to the mount ([OWNER_TASKS.md](OWNER_TASKS.md#only-if-something-is-found)); it is not added silently.
- New lengths for the cables that ran up the neck and now stay in the body: USB to the servo board, the IMU's wires, the foot switches' wires, the feed to the regulator.
- A 5 V budget: the Pi's 2.5 A and any expression part that is kept, against the regulator's rating.
- Battery voltage thresholds for the watch in 7.5, from the cells and the protection board as built.
- A wiring diagram and a purchase list: seventh servo, cables by length, any connector or board, with the servo kind (7.4 V, 1/345). The seventh servo can be one of the four head servos the conversion frees, which are the same kind; using them makes the conversion harder to undo, so a new servo is the default and the owner may choose a freed one instead ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)).

Done when the diagram, the purchase list and the budgets exist, each budget either holds with stated margin or names the change that makes it hold, and the Pi and the regulator have a place.

### 7.4 Servo setup and calibration

Settles how each servo is prepared before and after assembly.

- One procedure: set the ID, centre at 2048, assemble, index the horn (the existing table in `hollow/BUILD.md`), then measure and store a fine offset for each joint.
- **The arm's starting values** are those of LeRobot's follower: P 16, I 0, D 32, and its three limits on the gripper. The Duck's legs keep what the Duck has.
- **(call)** Angle limits written into each servo at the ends of `params.RANGES_DEG`, so that a wrong command cannot drive a joint past its range. Every stored posture already stays 2° inside those ranges, which leaves a band between where motions go and where the servo refuses. A servo counts from its own zero, so each limit is worked out for that servo after its offset is known and written then, at stage 2 of bring-up.
- **Gains for the arm.** P, I and D for each arm joint, with the reason. Upstream runs the legs on P alone, and a joint on P alone sags under load. The SO-101's own settings are the starting point; `record_data.py`'s step test, run for each arm joint at stage 2, settles them.
- **What a servo does to protect itself.** The registers for overload, protection time, temperature and voltage limits are read from Feetech's memory table and set for the arm's seven; the legs' stay as the Duck has them. Neither upstream setup touches them. If the firmware can release a stalled servo by itself, that is a way for the arm to drop with no error in the program: the program reads torque state and position error every cycle, and when one servo has let go it holds the others and says which.
- A torque limit for each arm servo, set from the largest static torque the study gives for that joint with margin, and the gripper's closing force.
- A known starting state. The two upstream setups write different things into a servo: the Duck's sets mode, P, I, D, acceleration and ID; the SO-101's own calibration can also leave an offset and angle limits in the servo. Every setting either of them touches is written explicitly for the arm's seven servos, from one table, and read back. Of the legs only the return delay is written. None is assumed.
- **The return delay (address 7)** is in that table for all seventeen: read first, then written to its minimum, as LeRobot does for the arm. At the factory value LeRobot gives, 500 µs, seventeen servos do not fit in the 20 ms loop (7.3). The Duck's setup never writes it, so the legs' value is read in 7.12 and with the probe of BUILD_PLAN section 2 before it is changed.
- **The legs' calibration is read before it is touched.** The owner's configuration holds zero for every leg offset, so the calibration may live in the servos instead. The offset and angle-limit registers of all ten leg servos are read first, at stage 3 (7.12), and none of their settings is written until that reading says what is there.
- Offsets for the arm's joints are kept where the Duck keeps its legs': in `~/duck_config.json`. They are found at stage 2 of bring-up, with the arm on the robot on its stand and supported by hand, one joint at a time. Upstream's `find_soft_offsets.py` is not reused for the arm: it sends every joint to zero at once and releases torque joint by joint, which an arm standing above a robot must not do.
- A counterpart of `configure_all_motors.py` for the seven arm servos.
- A script that reads all 17 servos and reports ID, position, voltage and temperature, to run before every session. It is the counterpart of upstream's `check_motors.py` and `check_voltage.py`.

Done when the procedure is written, the settings table exists, and the check script passes against a simulated bus.

### 7.5 Raspberry Pi software

Settles what runs on the robot.

- **(call) The robot's program is a fork of the program that works on the owner's robot.** This replaces the earlier plan of new code that only depends on upstream.
  - *What is forked:* the walking program and its hardware layer as they are on the owner's Pi. That copy is upstream's commit `c1876c5` with the seller's few changes, and not a git checkout (section 5). The fork therefore starts at `c1876c5`, confirmed against the checksums of 7.12. Whether the seller's changes go on top as one commit, so that they stay visible as a difference, is the owner's decision ([BUILD_PLAN.md](BUILD_PLAN.md), decision 7; nothing waits on it: [OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)): they carry no licence either, and a GitHub fork of a public repository is itself public. Not upstream's newest: upstream was last changed on 2026-11-29, and only the copy on the robot is proven on this hardware.
  - *Why:* the loop, the IMU handling, the timing and the start-up of that copy are known to walk this Duck. New code would have to earn that again. A fork makes every change a visible difference from working code, and going back is a change of branch.
  - *Where:* a fork of apirrone/Open_Duck_Mini_Runtime under the owner's GitHub account, on a branch `so-duck`. Upstream publishes no licence for the runtime, so its files are not copied into this repository ([what follows them](docs/PROVENANCE.md)); GitHub's terms allow a fork there. Creating it on GitHub is decision 7, the owner's alone, and nothing waits on it: until then the fork is made locally and never pushed ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)).
  - *The rule for the difference:* the legs' path through the program is not touched, except the list of joints, the IDs and what is fed for the head. Every change is covered by the comparison of outputs below.
  - *What stays in this repository*, in a new directory `robot/`: everything that is not upstream's: the stored motions, the arm's motion player, the gamepad driver, the simulated bus, the tests and the install steps. The fork calls into it.
  - *Not forked:* the bus libraries. `rustypot` and the `pypot` fork are pinned at the versions installed on the robot. A library is forked only if a needed reading is missing from every released version.
  - *The arm's servo settings* are taken from the driver that works on the owner's arm, LeRobot's. LeRobot itself is not put on the Pi.
- A hardware layer for 17 joints: ten legs as upstream, seven arm servos with offsets, limits, a speed and acceleration limit per move, and no head.
- A walking program that keeps the policy's contract. The observation has 101 entries, of which the head joints fill four in each of six blocks: joint angles, joint velocities, the last three actions, and motor targets. **(call)** The action-history and motor-target blocks carry what the policy put out, unchanged, as on a real Duck. The angle block reports each head joint at its last target and the velocity block reports zero, as a head that follows its commands would. The alternative, angles reading zero, is tried beside it in 7.7 and the one that walks better is kept. The head part of the command stays zero for the public policy; for one with a contract file it carries what that names (`soduck/com.py`). The four head actions are sent to no servo.
- An arm program: go to a stored posture by name, play a stored path, open and close the gripper, hold.
- Start-up reads the arm's present posture and ramps from there; it never jumps to a target. Stiffness starts low and is raised, as upstream does for the legs.
- On a missed deadline, a lost servo or an out-of-range reading, the arm holds its position and the program reports. It does not release torque by itself.
- **Something of a person's in a leg joint. (call)** The held legs move only on the stand, both feet in the air, where they carry nothing. A joint that stays more than 3° behind there for 0.3 s, or 1.5° for a second once the move is over, ends it: the legs hold where they read, and the trim that takes the sag out does not press on. Before the trip the simulated servo is asked for up to 9° beyond, which is its full torque; afterwards for nothing. An error under 1.5° is not seen, and there it presses with up to 2.5°, some 1 N m.
- **In somebody's hands** the policy would balance on them: with both feet off the floor for half a second a walk ends, and A is refused.
- Operator interface: the gamepad driver of 7.10 and a command line. Every action exists as a command, so the robot can be run from a terminal alone. **(call)**
- **Platform.** The system that is on the owner's Pi now, with the versions found there (7.12). It is not reinstalled. The SD card is copied before the first change, and the fork is installed in a directory of its own beside the seller's copy, which is left as it is; going back means starting the old program again. Whatever starts the walking program today is switched off, because it would start the old program, which addresses servos 30 to 33. On the owner's Duck that is the console's automatic login and the line in the login script (section 5), not a service; on upstream's ready-made image it is a start-at-boot service. 7.12 records which.
- **An IMU check. (call)** This Duck's IMU has failed twice, once from a loose board and once in an error state, without the program noticing. The fork reads the BNO055's status at start and watches for readings that are all zero or that stop changing: upstream's reader keeps returning its last reading after an error. With a dead IMU it does not start walking. If the IMU dies while walking, the policy is given gravity as the robot last stood and three tenths of the turning that the legs show, and is told to stop, and then the legs are held. In simulation the robot fell in none of 288 such cases, and in 8 of 384 on robots with every other fault at once ([report](spikes/walking/REPORT.md#what-the-program-does-differently-now)), so the tether stays the protection.
- **Configuration.** The Duck's own `~/duck_config.json`, extended with the arm's IDs and offsets. Its head entries are ignored; its switches for expression parts work as upstream.
- **Time and memory.** Every cycle of the loop records its bus time, its inference time and its total, and counts overruns, as upstream prints them. Peak memory is reported. CI reports the same on a PC as a first indication; the figures that count are taken on the Pi in bring-up.
- **Boot. (call)** Nothing moves at boot. The service starts idle with torque off, and the robot starts only when the operator holds A for a second or gives the command. Upstream's start by a held foot switch is not carried over: a switch stuck down at power-on would start seventeen servos with nobody ready.
- **Power-off.** The arm goes limp when power is cut, so it is parked first. Shutdown is taken only in Park: it releases torque with the finger on the pad and halts the Pi. Logs are kept in memory unless a recording is asked for, so that cutting the power does not damage the card. **(call)**
- **Battery watch. (call)** The bus voltage is read once a second. Below a first threshold the program says so and starts no new reach. Below a second threshold in Reach it returns to the hub and parks. In Walk it warns, and after some five seconds it ends the walk by itself; the operator parks with a held Y. The thresholds come from 7.3.
- **Recording**, as upstream's `--save_obs`, with the arm's joints included.
- **What the bus library can do.** The battery watch, the temperature readings, the torque limits and the check on a servo that has let go all need more than the six calls upstream uses. This package establishes first what `rustypot` 0.1.0 offers. What it lacks is read through a second library between cycles, or with a newer `rustypot`, and either way the time it costs is counted in the loop's budget. The hardware layer names the servo that did not answer instead of losing the whole read.
- **A missed answer, in time.** `rustypot` 0.1.0 waits up to 1 s for an answer, and upstream's loop then skips its write and its sleep. So one servo that does not answer holds every leg at its last goal for up to 1 s, and for up to 2 s if both reads fail ([spike](spikes/bus_timing/REPORT.md)). The fork reads with a timeout a few milliseconds over the expected answer, so that a missed answer costs one cycle. What the loop does with that cycle stays upstream's. If stage 3's probe shows too little margin with the return delay at its minimum, the fork also reads position and speed in one sync read of 4 bytes from address 56. Taken as 8 bytes, the same read also gives load, voltage and temperature for the watches above. Released `rustypot` versions offer no such read to Python, so both are a few lines of the fork's own hardware layer, as `bus_probe.py --backend raw` shows; the libraries stay unforked. Both change the legs' reads, so both are covered by the comparison of outputs below.
- **What the service needs at start** is checked one by one, each with its own message: the policy file, upstream's gait file, the IMU's calibration file, I2C on, the servo board present, all seventeen servos answering. A missing gamepad does not stop it; it waits, idle.
- **Feedback to the operator. (call)** Every refusal, warning and motion name is printed. Since the robot can be started with no terminal open, two more channels are used when they exist: the gamepad's rumble, and sounds if a speaker is fitted. Stage 1 of bring-up finds which exist. If neither does, the operator's card says that a terminal must be open.
- **A way back when the network is gone.** The install steps set up a second known network, as upstream's image does with its fallback hotspot. Parking and shutdown are also on the gamepad (7.10), so a clean power-off never needs the network.
- **Same output as the program on the robot.** On the same recorded observations, the new walking program must give the ten leg targets that the seller's program on the robot gives, since that is the program known to walk this Duck. Upstream's program is compared as well, to show where the seller's differs. The copy on the robot keeps upstream's options to record and replay observations, so this is a direct test. It runs in CI.
- Tests that run without hardware against a simulated bus, in CI.

Done when the programs run end to end against the simulated bus and the simulation of 7.7, the comparison with the program on the robot passes, and the install steps for the Pi are written.

### 7.6 Motion and modes

Settles how the robot gets from one checked posture to another.

**Two stances, decided by the owner on 2026-12-04.** The study's stance and the walking policy's stance differ (section 5, finding 4), so the robot keeps two sets of stored postures:

- **The study set**, as merged: 85 covered targets, feet 184 mm apart and turned out 10° each. The robot uses it when the operator has set it down on a floor template. The template, with both sole outlines and the cube's place for the pickup, is one of the documents of 7.9.
- **The walking set**, new: the targets searched again with the feet where the policy leaves them. The robot uses it by itself after walking. The first search covered 79. The search of 2026-12-09 also asks for 5 mm between the arm's own bodies and a checked path from the hub: it stored 75 at this stance and 78 of the study set's 85. The search of 2026-12-23, from where the first walk's policy stops, stores 78 at this stance, of which the 57 that keep the robot on its feet are offered, and 58 of the study set ([report](spikes/stored_motions/REPORT.md)).

The gate of 85 in `hollow/tests` stays on the study set. The walking set gets its own stored file and its own test, which pins the count the search reaches; that count is stated, not required to be 85. **(call)**

**(call)** The walking set is solved at the foot positions the policy holds when it stands still in the simulation of 7.7, not at the 181 mm of the spike. How far the feet land from those positions after a stop is measured there too. Before the legs are taken over, the program works out from the leg angles where the feet are; if they are further from the walking set's anchors than a stated tolerance, it does not reach and says so. The tolerance comes from how much misplacement the stored postures still pass with, and is confirmed in bring-up. *Measured on 2026-12-23:* the policy of the first walk stops with its feet within 2.6 mm and 0.8° of the same place, and 3.7 mm and 2.0° on the worst simulated robots.

**(call) Three modes, with a hub posture for each stance:**

| Mode | Legs | Arm | Policy |
| --- | --- | --- | --- |
| Walk | driven by the policy | held in the carry posture | on |
| Reach | held, both feet planted | moves to a stored target | off |
| Park | held in the standing posture of the set in use | fixed finger on the pad | off |

- Each stance has a hub: its standing leg posture with the arm in the carry posture. Every motion of a set starts and ends at its hub. The walking set's hub is the posture the policy is switched off in and switched on from.
- A carry posture, chosen for walking (7.7) and checked like every stored posture.
- For each covered target of each set, and for the pickup, the overhead reach and the park in each set: a path from the hub and back, sampled finely, on which every sample passes the checks the end postures pass (collisions, leg-to-trunk gaps, planted feet, support margin, shoulder load). Targets with no clear path are listed, not dropped silently.
- The park and fold motions are searched again for the walking set; the first search showed they do not carry over.
- The switch from Walk to Reach: the robot must be standing still, with its feet within tolerance of the walking set's anchors, before the policy is switched off and the legs are held. How "standing still" is judged is part of this package.
- The switch from Reach back to Walk happens only in the walking set, at its hub. From the study set the operator lifts the robot off the template.
- Speeds: slow enough that the static checks are a fair model. The limit is stated with its reason.
- **A park that is always available. (call)** Parking is what makes power-off, a low battery and a lost link safe, so it must not depend on the feet being within the tolerance for reaching. One park motion is checked over the whole spread of foot positions in which the policy stops (measured in 7.7). From Walk the path to it is: command zero, stand still, hold the legs, park. *Since 2026-12-27* the legs go to the hub first where the feet are in tolerance: from the policy's lean the arm's way to the pad tipped a simulated robot over now and then ([report](spikes/walking/REPORT.md#what-the-program-does-differently-now)). If no motion passes over the whole spread, the spread it does cover is stated as a limit.
- **An accuracy budget for the tool point.** The study solves each target to 1.5 mm and assumes rigid joints. Against that stand: the mount's flex (4.86 mm at the tool in the stiffness check; 3.47 mm with the mount revised on 2026-12-15, 4.74 mm with that of 2026-12-23 in a stricter model of the print, and 3.55 mm in the same model with that of 2026-12-27), sag of each joint under its gains, backlash, offset error, and feet that are not exactly on their anchors. The budget adds these for the pickup and for the worst target and says what the gripper's opening forgives. The pickup clip lowers the fixed jaw past the cube with under 0.05 mm of clearance, which a real arm cannot do; the clip is changed to approach with clearance, and checked again. *Made on 2026-12-08 and 09 ([spike](spikes/accuracy/REPORT.md)):*
  - Holding the stored joint targets, the pickup misses by up to 85.6 mm (root-sum-square 33.8 mm), mostly from sag and gear friction. Reading the joints back once settled and re-solving the arm leaves 30.3 mm (14.6 mm): the feet, backlash and offsets, which no reading corrects.
  - A pickup with clearance exists: the fixed jaw on the far face, backed off 21 mm (the budget's worst case in x), the jaw open 60° on the way down, the grasp raised 4.5 mm. One crouch passes every check on all 91 frames. A 10 mm back-off has one too; with the fixed jaw on the near face, neither has.
  - It forgives 21 mm away from the robot and about 10 mm sideways, which covers the worst case in x and the root-sum-square budget in x and z, but not y. With the soles placed to 1 mm and 0.5° on a one-piece template, and backlash read back by the encoder (stage 2), the budget falls to 9.3 mm (4.2 mm) and is covered. A funnel for the cube on the template is the next step if stage 6 shows sideways misses. **(call)** for the owner: replacing the stored clip by the 21 mm one.
- **The look box**, for the gamepad's counterpart of the Duck's head mode (7.10, 7.11): at each hub, the largest box of angles for the last three arm joints (forearm roll, wrist flex, wrist roll) in which every sample passes the same checks. Inside it the operator poses the gripper freely with the sticks.

Done when every stored motion of both sets has a checked path or is listed as having none, the walking set's count is stated and pinned by a test, and the mode switches are specified with their conditions.

### 7.7 Walking

Settles whether the official policy carries the arm, as far as simulation can tell.

- **First, read the owner's walking repository** (section 5, "Related work"): its SO-Duck simulation, its benchmark and gate, and its results. What follows in this package is done with those tools where they exist, and anything they already answer is cited, not repeated.
- A 17-joint simulation: the SO-Duck model with the official model's actuator and joint properties on the legs, and the arm's seven joints as position servos with the same properties, held at the carry posture. This removes the two approximations of the spike.
- The carry posture is searched for walking quality, not only for where the weight sits: forward distance, sideways drift, and survival in the stand, walk, release runs with a working and a dead IMU.
- The harness and the meaning of each run are in appendix A.
- **(call) Pass:** all eight nominal runs of appendix A survive, as they do for the stock Duck (four with a working IMU and four with a dead one); forward distance in the 20 s walk is at least 80 % of the stock Duck's in the same simulation; the drift is stated. The stock Duck's own figures in the same harness are reported beside it.
- The same runs with the arm 20 g and 50 g heavier, and with the carry posture off by 5° at each joint, to show how much margin there is.
- The weight of the Pi, the regulator and any kept expression part at their new place in the body is in the model.
- **Every command the gamepad can give**, not only forward: backward, sideways both ways, turning both ways, at the ends of upstream's ranges, and the faster gait. The stock Duck is run with the same commands. Where the SO-Duck falls and the stock Duck does not, the gamepad's range for that command is narrowed and the narrowing stated (7.10). These runs set limits; they are not part of the pass criterion. **(call)**
- A pitch bias on the IMU's reading is tried as a second adjustment beside the carry posture. Upstream's program accepts such an argument but does not apply it, so using one on the robot is a small addition in `robot/`.
- The spread of foot positions in which the policy comes to rest after each kind of command, for the tolerance and the park of 7.6.

Done when the figures are reported. If the pass criterion is not met, this package ends with a report to the owner; it does not start training.

*Done on 2026-12-23 ([report](spikes/walking/REPORT.md)).* The owner's policy file named there walks with the arm at `fold_waypoint` and is the one for the first walk. The official policy stays up with the arm folded and walks crooked. The pitch bias on the IMU was not needed. What changed against the list above:

- The runs are more than appendix A's: fourteen robots, twenty directions, both gaits, stops and pauses at different moments of the stride. A gait is cleared only if the policy falls in none of these at it. Larger faults of the sensors and the body are tried and reported, not required.
- A dead IMU is not in the pass criterion any more. No policy can balance on a dead reading, so the program stops the walk (7.5), and the falls that remain are stated.
- The stock Duck's figures in the same simulation came on 2026-12-25 ([beside the SO-Duck's](spikes/walking/REPORT.md#beside-the-stock-duck)): the SO-Duck walks 124 % of the stock Duck's distance at the same command, and drifts less. At the 0.12 m/s that its program gives at the most it walks 101 % of it.
- The stop has a small spread, but the policy stands with its trunk leaning 15° to the left, so the hub of the walking set is that stance with the trunk level (7.6).

### 7.8 Safety and bring-up

Settles the order in which hardware is first powered, and what counts as passing.

**Nothing is recorded before the Duck is taken apart** (changed on 2026-12-23; the earlier design took a full record first). The legs, their servos, the Pi and its card stay in the robot, so each reading moved to a stage that is run anyway: the card's copy, the capture and the comparison of the two programs to stage 1, and the leg servos' settings and the check of the legs' zeros to stage 3, before the arm moves ([BRINGUP.md](BRINGUP.md#before-the-conversion-the-duck-as-it-is)). An uncalibrated ankle is the largest known cause of falls in simulation, so nothing walks before that check. A walk of the Duck as it was is optional ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)). The IMU is calibrated again, if it needs it, while the head is off and before the arm is on: calibration means turning the robot through several orientations, which is not to be done with the arm fitted. To recalibrate later, the arm comes off at the mount's yaw horn first, as [MAINTENANCE.md](MAINTENANCE.md#calibrating-the-imu-again) says.

**(call) Six stages, each entered only after the one before passes:**

1. Nothing powered but the Pi, at its new place: install, gamepad pairing and `identify`, rumble, the lost-link test, the IMU and its frame (upstream's `imu_server.py` and `imu_client.py`), foot switches (`fc_test.py`), temperature in the closed body. The arm's servos are prepared on their own board before the conversion.
2. The arm alone on the robot on its stand, the Duck switched off, on the follower's board and a 7.5 V supply: indexing check, offsets, angle limits, step tests for the gains, slow sweep of each joint, the arm's part of several stored postures, temperatures after holding, and what happens when a servo stops answering, tested against the simulated bus rather than by unplugging one.
3. The arm on the robot, the robot on its stand with its feet off the ground: full stored postures, mode switches without load on the legs.
4. Standing on the floor with a tether, set down on the floor template: Reach postures of the study set, starting with those that have the largest support margin. Then the walking set from its own hub, the robot placed by hand at the walking stance.
5. Walking with the arm in the carry posture, on a tether; then the switch from walking to reaching and back.
6. The floor pickup.

Each stage gets a written pass criterion, the readings to record, and stop rules (temperature, voltage, position error, any contact not planned). What the arm does when the robot falls is decided here. So are two handling rules: where the robot is held when it is lifted, now that it has no head and the arm must not serve as a handle; and that the arm is parked before the power switch is touched.

Done when the checklist is written and every earlier package's "confirmed on hardware" item appears in it.

### 7.9 Documents and checks

- `hollow/BUILD.md`: new IDs, cable routes, print and fit checklist.
- A wiring document with the diagram and the purchase list.
- A bring-up document with the six stages: [BRINGUP.md](BRINGUP.md), a draft written before the hardware.
- A conversion guide for an existing Duck: what comes off (head, neck, neck servo, the cables up the neck), what moves into the body (the Pi, the regulator, any kept expression part), what stays: [CONVERSION.md](CONVERSION.md).
- Steps to put the fork onto the Pi beside the Duck's own program, and to go back to that program.
- An operator's card: the gamepad's bindings by mode, the commands, what each refusal means: [robot/OPERATOR.md](robot/OPERATOR.md).
- The parity table of 7.11, kept current.
- A maintenance page: a thread-locker that is safe on plastics on every screw into a servo or a horn, because walking shakes screws loose and the threads' material is recorded nowhere, and none on screws into the printed parts; what to inspect after the first hour of walking and then at a stated interval (screws, play at each horn, cables where they bend); which printed parts are worth keeping as spares: [MAINTENANCE.md](MAINTENANCE.md).
- The floor template for the study stance, to print or draw at full size: [`hollow/template/floor_template.svg`](hollow/template/floor_template.svg), with its coordinates in `floor_template.txt`.
- The limits section of `hollow/README.md` brought up to date: what is now checked and what is still not.
- CI: the software tests and the motion-path checks, with their running time stated.

Done when a reader with the parts and the repository needs nothing else.

### 7.10 Gamepad driver

Settles how the operator drives the robot, and what happens when the link fails.

Upstream's `xbox_controller.py` cannot be used as it is: the head mode is built into it, and it does nothing about a lost controller. **(call)** `robot/` gets its own driver, with the controller that came with the owner's Duck, the same library (pygame) and upstream's bindings wherever the function still exists. The owner's controller presents itself as an Xbox controller (section 5), so upstream's mapping table is the starting point. The program on the owner's robot binds it as upstream does (section 5); the operator's card says where the SO-Duck differs from that.

**Four layers**, each testable without a controller:

1. **Device.** A thread reads axes, buttons and the d-pad through pygame at 20 Hz, as upstream, and stamps each sample with its time. Controls get names through a mapping table in a file. The default table is upstream's: left stick on axes 0 and 1, right stick on axes 2 and 3, right trigger on axis 4, left trigger on axis 5; A, B, X, Y, LB, RB on buttons 0, 1, 3, 4, 6, 7; the d-pad on hat 0. An `identify` command prints the index of each control as the operator presses it, because indices differ between controller models and drivers.
2. **Conditioning.** Sign and scale as upstream. A dead zone of 0.15 on each stick axis, for a used gamepad whose sticks do not come back quite to the middle; upstream has none. **(call)** Triggers read 0 to 1 with upstream's threshold of 0.1. A button gives one press event, with upstream's 0.2 s lock-out. A hold is a press kept for one second. A and Y have both a press and a hold meaning, so their press acts on release, and only if the button came up within the second. B acts the moment it goes down.
3. **Intents.** A pure function from the mode and the conditioned controls to one intent: a walking command, a mode request, a selection, go, stop, jaw, pause. It refuses what the mode forbids and prints why.
4. **Link watch. (call)** If no fresh sample arrives for 0.3 s, the device disappears, or a stick that is held over keeps one value for as long as stage 1 found a thumb never does (0.6 s at least): the walking command goes to zero, a moving arm slows to a stop and holds, and no new motion starts. When the link returns, nothing resumes until both sticks are centred and A is pressed. A d-pad, a trigger and a stick at its rim read the same with the link and without: such a jog, and the jaw on a trigger, ends after 3 s.

**Bindings, as first proposed.** [BUILD_PLAN.md](BUILD_PLAN.md) section 9 and the [operator's card](robot/OPERATOR.md) have the ones that were built: Reach is called Arm there, its sticks jog the gripper in place of the look box, and RB, A, X, the d-pad and the triggers do other things. The controls are those upstream already reads, so their indices are known. One is new: left and right on the d-pad, the sideways value of the hat whose up-and-down value upstream reads.

| Control | Walk | Reach |
| --- | --- | --- |
| Left stick | forward and back to 0.15 m/s, sideways to 0.2 m/s, as upstream, narrowed where 7.7 says | look: forearm roll and wrist flex, inside the look box of 7.6 |
| Right stick, sideways | turning to 1.0 rad/s, as upstream | look: wrist roll |
| LB held | faster gait, as upstream, if 7.7 allows it | nothing |
| D-pad up, down | gait frequency trim, as upstream | nothing |
| D-pad left, right | nothing | previous or next stored motion; its name is printed |
| RB | nothing | go to the selected motion; pressed again, return to the hub |
| A | pause and resume, as upstream | pause and resume the motion |
| B | stop, with a sound, as upstream, if a speaker is fitted | stop: slow to a halt and hold |
| X | the projector, as upstream, if fitted | close or open the jaw |
| Y | to Reach; accepted only when the robot stands still with its feet in tolerance (upstream: head mode) | to Walk; accepted only at the walking set's hub |
| Y held | Park, by the always-available park of 7.6 | Park; held again, leave Park for the hub |
| B held, in Park only | | release torque with the finger on the pad, then halt the Pi |
| Triggers | the antennas, as upstream, if fitted | the same |

- Walk needs the jaw open and keeps it open ([decision 3](BUILD_PLAN.md)), so nothing is carried while walking.
- The d-pad steps through a short list of stored motions named in a file. Every stored motion can be called by number from the command line. **(call)**
- Torque is released from the gamepad in one case only: parked, with the finger on the pad, as the first step of shutdown. Everywhere else it is a command with a confirmation.
- Entering the study set is a command, because the robot must be placed on its template first.
- Refusals and warnings reach the operator by the channels of 7.5.
- Pairing is upstream's procedure with `bluetoothctl`. The owner's controller is already paired with the Pi and connects by itself; `identify` at stage 1 confirms its indices.

**Tests.** A fake device replays recorded samples. Tests cover the mapping table, the dead zone, press and hold, every refusal, and a lost link while walking and while reaching. They run in CI.

Done when the driver passes its tests against the fake device, the bindings are on the operator's card, and the lost-link test is on the bring-up checklist.

### 7.11 Parity with the original Duck

Settles what the SO-Duck still does that the Duck did, function by function.

**(call) The rule:** a function that does not need the head stays exactly as upstream. A function of the head's joints gets a counterpart in the arm. Hardware that lived in the head moves into the body if the owner's Duck has it; if not, its software switch stays, so it can be added later without a change of program. Nothing is dropped without a row here.

| The original Duck | The SO-Duck | Settled in |
| --- | --- | --- |
| Walking by gamepad: forward, back, sideways, turning | The same sticks and ranges, narrowed only where simulation shows a fall the stock Duck does not have | 7.7, 7.10 |
| Pause and resume; the start-paused setting | The same | 7.5 |
| Faster gait; gait frequency trim by d-pad and by setting | The same, checked in simulation with the arm on | 7.7 |
| Head mode: the sticks pose the head; `head_puppet.py` | Reach mode: the sticks pose the gripper inside the look box, and stored motions are played | 7.6, 7.10 |
| Head commands into the policy | Stay zero for the public policy, and carry what the contract file names for another; the policy's four head outputs go to no servo | 7.5 |
| The four head joints and the head itself | Gone. This is the one outright loss. | |
| Eyes that blink; the projector | In the head. They stay there, unplugged: in the body they would need a hole for their light and a holder each ([WIRING.md](WIRING.md#the-speaker-the-eyes-and-the-projector)). The program's switches stay as upstream | 7.3, this package |
| Sounds from the speaker | The same treatment; the B button makes them as upstream, and stops the walk | 7.3, this package |
| Antennas on the triggers | The same treatment. Two servos need holders, so a place without a new printed part is unlikely; if so it is put to the owner with its cost ([OWNER_TASKS.md](OWNER_TASKS.md#only-if-something-is-found)) | this package |
| Microphone | Marked as not integrated in upstream's parts list. Nothing to carry over | |
| Camera | Experimental upstream: a class, a test script and a switch. The same treatment as the other head parts if the owner's Duck has one | this package |
| IMU, its calibration, the upside-down setting | The same. The IMU stays where it is in the body. Calibration is done with the arm off | 7.5, 7.8 |
| Foot switches | The same | 7.5 |
| `duck_config.json` | The same file, extended for the arm | 7.5 |
| Servo setup and checks: `configure_motor.py`, `find_soft_offsets.py`, `check_motors.py`, `check_voltage.py`, `turn_on.py`, `turn_off.py` | A counterpart of each for seventeen servos. Turning off parks the arm first | 7.4, 7.5 |
| Soft start: low stiffness, then the standing pose | The same for the legs; the arm ramps from where it is | 7.5 |
| Recording and replay of observations | The same, with the arm's joints. Replay is also the test that the new program gives upstream's leg targets | 7.5 |
| Low-pass filter on the targets (`--cutoff_frequency`) | The same option | 7.5 |
| Step-response recorder for one servo | The same tool; it settles the arm's gains | 7.4 |
| Checks of the IMU's frame, the foot switches, the camera, the antennas | The same scripts, run at stage 1 | 7.8 |
| Setting up all servos in one run (`configure_all_motors.py`) | A counterpart for the arm's seven | 7.4 |
| Ready-made image; start at boot by a held foot switch | The system on the owner's Pi stays, with the fork installed beside the seller's program; idle at boot, started by the operator | 7.5 |
| Access over Wi-Fi and ssh | The same means. No password, key or network name goes into the repository | 7.5 |
| Battery, charger, power switch | The same parts. Added: a voltage watch, and parking before power-off | 7.3, 7.5 |
| Lifting and carrying the robot | A stated place to hold it | 7.8 |

Work in this package:

- From the capture of 7.12: which optional parts the owner's Duck has, and how it is wired.
- For each optional part it has: a place on the body, first without a new printed part; cable lengths to the Pi's new place; its weight in the walking model. A part that cannot be placed that way is put to the owner with what a holder would weigh ([OWNER_TASKS.md](OWNER_TASKS.md#only-if-something-is-found)).
- The conversion guide of 7.9.
- Each row of the table marked as checked in simulation, checked against the simulated bus, or not checked.

Done when every row has a counterpart that passes its test, or a stated reason and cost.

### 7.12 The specification of the owner's Duck

Settles what the robot actually is. Since 2026-12-23 it is read at bring-up stages 1 and 3, after the conversion, so the design rests on upstream's figures and on what is on record in section 5 until then.

- **A capture script**, read-only, run on the Duck's Pi by stage 1's command ([BRINGUP.md](BRINGUP.md#stage-1-the-pi-in-the-body)), with the walking program stopped, as one ssh command and never in an interactive login (section 5). It records: the board, system, memory and temperature; the boot configuration; USB devices and serial ports; services that start at boot, and the usual other ways a program starts at login or at boot (login scripts, crontabs, systemd units, desktop autostart, automatic login on the console or a serial line; root's crontab only when run with sudo); the program's copy, with its commit, branch and local changes if it is a git checkout, and otherwise the size and checksum of every file in it; every policy file with its checksum; `duck_config.json`; the installed versions of the libraries; the IMU's chip, status and error registers; and, for every servo that answers, its ID, voltage, temperature, mode, gains, acceleration, offset and whatever else the installed library can read, with the list of readings that library offers. It never writes to a servo, never switches torque, and reads neither the servos nor the IMU while the walking program runs or another process holds the servo port; another user's process that may be a robot program counts as holding it unless the script runs with sudo. It leaves out host name, network names and serial numbers, masks addresses in the text it keeps, and withholds any start-up or process line that may carry a key or a password. A first version is `spikes/ready-to-build/duck_capture.py`, tried only without a robot.
- **Nothing is read by eye.** The cells', protection board's and regulator's ratings are shown by measurement instead: stage 3's recording and stage 1's load on the Pi's 5 V ([WIRING.md](WIRING.md), [OWNER_TASKS.md](OWNER_TASKS.md#taken-off-on-2026-12-10)). One phone photograph of the inside, before anything is unplugged at the conversion, is what the way back follows. Which port carries which chain is no longer needed: the arm's signal is joined in at any port, and its power comes from the servos' supply ([WIRING.md](WIRING.md#the-arms-lead)). The optional parts switched on are in `duck_config.json`, and the gamepad's model is read over ssh from the Pi's Bluetooth pairing.
- **No weighing.** The SO-Duck walking training scales every body's mass by 0.9 to 1.1, the arm's included, and adds −0.05 to +0.1 kg to the trunk (BUILD_PLAN section 10), so the model's masses stand: 2.107 kg for the whole Duck, of which 0.582 kg is the head that comes off and is not in the training's model at all. The prints are well inside the arm's ±10 %. The Duck's own body is assumed, not checked, to be inside the ranges; stage 5 shows it if not.
- The result is a page in this repository, checked for anything private before it is committed.

Done when the page exists and each package that named an unknown about the Duck has its answer or knows it must wait for hardware.

## 8. Order

In the [roadmap](ROADMAP.md#order-of-work). The packages above were carried out from 2026-12-07 on, and [BUILD_PLAN.md](BUILD_PLAN.md#12-where-each-item-of-this-list-went) section 12 records what became of each. One rule stays: a change to a printed part from 7.1 or 7.2 is finished, with its checks, before 7.6 computes paths.

## 9. What people do, and why

Since 2026-12-10 the owner's part is [OWNER_TASKS.md](OWNER_TASKS.md) and nothing else. The owner's rule is no silent human tasks, and as few as possible. `scripts/check_owner_tasks.py` fails CI on any other line that gives the owner a task without linking the list.

**Today the design waits on no one.** CAD, simulation and the program go on without anyone ([roadmap](ROADMAP.md#order-of-work)). Where heavy computing runs is the owner's to change, and until then each run stays where it already runs ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)).

**The build itself has four tasks ([OWNER_TASKS.md](OWNER_TASKS.md)), and only once the owner decides to build.** The robot does not exist yet.

| Task | What it is for | Why it needs a person |
| --- | --- | --- |
| [3. Print and buy](OWNER_TASKS.md#3-print-and-buy) | One print job on two plates (three parts, two small brackets, the shoulder part, the parking pad and the spares) and one order | A printer and a payment |
| [4. Convert the body](OWNER_TASKS.md#4-convert-the-body) | The build | Hands |
| [5. Bring-up](OWNER_TASKS.md#5-bring-up) | Each stage's first power-on, from the Pi alone to walking with the arm, with the program installed at stage 1 | A person who can cut the power by hand. The independent stop exists because software cannot be trusted to stop itself |
| [6. Maintenance](OWNER_TASKS.md#6-maintenance) | Screws loosen and printed parts crack as the robot walks | Eyes and a screwdriver |

**Designed away.** Nothing is weighed, read off a label or measured by hand for the builder:
- The SO-Duck walking training scales every body's mass by 0.9 to 1.1, the arm's included, so no printed part is weighed. That the Duck's own body is inside its ranges is assumed, and stage 5 shows it if not (7.12).
- The stop is bought for the worst case.
- Stages 1 and 3 show whether the supply holds, without a meter: the Pi with every core busy, and the servos' own voltage readings with and without load.
- The cables in the body reach, so they are rerouted uncut.
- The servo board's ports are interchangeable.

[OWNER_TASKS.md](OWNER_TASKS.md#taken-off-on-2026-12-10) lists every task taken off and how.

**Further cuts, each with a cost, at the owner's choice** ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)):
- **Order the three parts and the parking pad printed by a service,** with the purchase list, so no printing. The service must print PLA at the settings the builder names, or the weight margin of section 4 no longer holds. A seat that filing cannot fix then takes a new order.

**Facts once asked of the owner,** and where they come from instead:
- **Which SO-101 kit, 7.4 V or 12 V:** decision 8 takes one of the 7.4 V kind; its servos are read at the arm's preparation before anything is written, and one that allows itself 12 V or more is asked about.
- **The Duck's battery, protection board and regulator:** not read; stages 1 and 3 show whether they hold (WIRING.md).
- **Where the head's cables enter the trunk:** seen at the conversion's step 3, in its photograph.
- **Whether the Pi was set up from upstream's image, which optional parts it switches on, which gamepad is paired:** read over ssh (the capture of 7.12 and the Pi's Bluetooth pairing).
- **The inside of the body:** phone photographs at the conversion's steps 1 to 3, for the way back. Which port carries which chain is no longer needed.
- **Whether the SO-101's servos have been set up or calibrated before:** read from the servos at the arm's preparation.
- **Whether the head servos may be reused, and which arm:** decisions 6 and 8, which go on with their recommendations.

**Decisions that stay with the owner:** merging; where heavy computing runs; decision 7, publishing a fork of upstream's runtime and asking upstream for a licence; any change this document lists as a non-goal. Every other decision goes on with its default until the owner changes it ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)).

## 10. Left to the builder

- The method for computing paths with both feet planted, and the sampling step.
- The layout of `robot/` and of the simulated bus.
- The inside of the gamepad driver's four layers, and the format of its mapping table.
- The search method for the carry posture.
- Cable part numbers and suppliers.
- The wording and layout of the documents.
- Whether the walking simulation is fetched from upstream at pinned commits, as the owner's benchmark repository does, or vendored in another permitted way.

## 11. Risks

- **A bought Duck may not match upstream.** Different cells, boards or program would change the power budget, the wiring or the fork. 7.12 now shows that only at stages 1 and 3, after the conversion. What limits the risk: the stop is bought for the worst case, the Pi's supply is loaded at stage 1 harder than it will be, a short battery supply shows while the robot is still held at stage 3, and the program on the Duck was compared with upstream's file by file (section 5).
- **The IMU fault is not understood.** The check in 7.5 catches a dead IMU; it does not cure one. With the arm on, a dead IMU is less forgiving. The program stops the walk when it notices, balancing on what the legs read, and in simulation the robot still falls in some cases ([report](spikes/walking/REPORT.md#what-the-program-does-differently-now)).
- **Simulation is not the robot.** The walking result may not carry over. Stage 5 of bring-up is where it is found out, on a tether.
- **The seat fit** may force a second print of both links. The seats are opened in CAD first for that reason, and tried before assembly.
- **Seventeen servos on one bus** may not fit the 20 ms loop. The fallback is a second bus.
- **Cable weight** may cost covered targets. The cable spike for 7.2 computes it ([spikes/cables/REPORT.md](spikes/cables/REPORT.md)): 9.6 g at an assumed 6 g a metre costs none, and the cables are bought at 26 AWG, about 5 g a metre, to keep it so.
- **Drift while walking** was three times the stock Duck's in the spike, which had the official policy. With the owner's policy it is less than the stock Duck's: 0.10 m to the side and 14° of turning in 20 s, against 0.39 m and 15° ([beside the stock Duck](spikes/walking/REPORT.md#beside-the-stock-duck)). That is of the nominal robot, in simulation.
- **No room for the Pi in the body.** The model shows one pocket, and the Duck's own electronics may be in it. If so, another place is given from the conversion's photograph. Only a part that needs a printed holder goes to the owner ([OWNER_TASKS.md](OWNER_TASKS.md#only-if-something-is-found)).
- **The radio link from inside the body** may be weaker than from the head. The link watch makes a lost gamepad safe, not rare.
- **A cut of power drops the arm** from wherever it is: the switch, an empty battery, or the protection board tripping. Parking first and the voltage watch reduce this; nothing removes it.
- **Sideways walking, turning and the faster gait** were tried with the arm in simulation, last on the parts of 2026-12-27, at steps 1.1 times as quick as upstream's. Turning is cleared for the owner's policy up to 0.8 rad/s, sideways walking up to 0.15 m/s, and walking ahead and back up to 0.12 m/s; the faster gait is not ([spikes/walking](spikes/walking/REPORT.md)).
- **Accuracy.** The mount's flex alone is three times the tolerance the targets are solved to. The budget of 7.6 may show that some stored motions do not do on a real arm what they do in the model.
- **A servo that protects itself** may let go without the program having asked. 7.4 finds out what the firmware does.

## Appendix A. The walking harness

The spike used the benchmark of the owner's private Duck repository without changing it. For 7.7 the same definitions are rebuilt in this repository from the public sources, so that the check does not depend on a private repository.

- **Policy:** `BEST_WALK_ONNX_2.onnx` from apirrone/Open_Duck_Mini at commit `b23317a`, SHA-256 `3c606f93…3a1067`. The owner's robot runs this file (section 5).
- **Model and simulator:** the Open Duck Mini v2 model of apirrone/Open_Duck_Playground at commit `b9be205`, flat floor with friction 0.6, MuJoCo with a 2 ms step, ten steps per control step (50 Hz).
- **Controller:** the contract of section 4: action scale 0.25, no action filter, targets slewed at no more than 5.24 rad/s, head commands zero. The slew limit is the benchmark's. In upstream's program at `376de65` the same limit is written but switched off, so 7.7 runs both ways. The owner's robot runs it switched off: its program is `c1876c5` (section 5), where the limit is commented out.
- **Commands.** The owner's benchmark accepts forward commands up to 0.15 m/s only. The harness rebuilt here also takes backward, sideways and turning commands over upstream's gamepad ranges, and the faster gait.
- **A nominal run:** stand for 2 s, command 0.15 m/s forward for 0.5, 1, 2 or 5 s, set the command to zero, watch for 6 s. Four runs with a working IMU and four with a dead one make the eight nominal runs.
- **A dead IMU** reads zero on all gyro and accelerometer axes for the whole run, as measured once on the owner's robot.
- **A fall:** the trunk tilted more than 60°, or its origin lower than 70 mm.
- **The 20 s walk:** 0.15 m/s forward for 20 s, with forward distance, sideways drift and largest tilt recorded.
- **Stock figures in this harness:** eight of eight nominal runs survive; 1.91 m forward and 0.37 m of drift in the 20 s walk.
