# The SO-Duck build list

**Nothing on this list has been built.** The SO-Duck does not exist yet. Figures about the SO-Duck come from simulation, CAD or reading code. Figures about the owner's Duck come from reading the robot as it is (DESIGN §5).

This list gives the steps from the owner's Open Duck Mini v2 plus one SO-101 follower arm to a working SO-Duck. The finished robot has the hollow arm of [`hollow/`](hollow/) on the Duck's neck socket. It walks on a policy from the owner's walking repository, and the Duck's Bluetooth gamepad drives both the walking and the arm. [DESIGN.md](DESIGN.md) gives the reasons, the pass criteria and the packages (7.1 to 7.12) cited below. Each step is taken by one of two people:

- **owner**: the hands-on work, everything powered, and the decisions;
- **builder**: software, CAD, simulation and documents.

Wiring and assembly on the Duck are done with its battery disconnected. Powered work happens only in the bring-up stages of section 8. Each stage starts only after the one before has passed, and each has written stop rules.

## 0. Decisions before work starts

| # | Decision | Recommended | Why | What it changes |
| --- | --- | --- | --- | --- |
| 1 | Which walking policy | A policy from the owner's walking repository, trained on the arm as it will be built | Training there moves the arm while the robot walks. The official policy walks only in some carry postures, and with the arm parked it falls when the IMU is dead (DESIGN §5, finding 2). The current candidate there was trained on an earlier revision of the hollow arm, about 40 g lighter than this one (0.68 kg with its mount). A file trained on this revision has been proposed; the decision waits on a robustness package. | DESIGN 7.5 and 7.11 keep the head-command inputs at zero. This policy needs the arm's centre of mass there at every step, and fails with zeros. 7.5's rule that the legs' path is untouched no longer holds, because the program must match training (section 10). 7.7 and appendix A test the official policy. 7.5's comparison with the program on the robot therefore runs with the official policy file: it shows the legs' path unchanged before the contract changes. The trained policy is checked by replay against the walking repository's simulation. |
| 2 | Moving the arm freely from the gamepad | Yes. The sticks jog the gripper in space, and a guard on the Pi checks every step. | You asked for arm control from the gamepad. The design so far gives three wrist joints inside a box, plus stored motions. | DESIGN §5's table for the Pi says no solver runs on it. This adds a small inverse-kinematics solver and the guard (sections 4 and 5). |
| 3 | The arm while walking | The arm may move between a few checked **carry postures**, no faster than the walking simulation has passed. Free jogging only while the legs are held. In Walk the jaw stays open until the walking repository has cleared a load. | In that simulation every fall that came while the arm moved during walking came at moves of 1 s, none at 2 s or longer. A first payload test there found falls with 50 g held overhead. No payload test has passed, and no load limit exists. | Adds carry postures to DESIGN 7.6; these are not its "walking set", which is the reach postures at the walking stance. Changes DESIGN 7.10, where the jaw keeps its state across modes. |
| 4 | What the triggers do | The jaw, in Arm mode | The gripper is the part used most. Upstream gives the triggers to the antennas, which sat in the head. | DESIGN 7.10 and 7.11 |
| 5 | Eyes, projector, antennas and speaker | Eyes, projector and speaker into the body; the antennas retired | The owner's configuration switches all four on. In upstream's design all four sit in the head with the Pi (DESIGN §5). The projector could instead go on the wrist, as a light the arm aims. That needs a holder, which would be a fourth custom part (a non-goal in DESIGN §3); weight on links that tolerate about 7 g; and a wire through six joints, which 7.2 does not route. | DESIGN 7.3 and 7.11. Each part kept adds weight that the walking model must carry. |
| 6 | The seventh servo | A new STS3215 of the 7.4 V kind (1/345) | The arm has seven joints and a follower kit has six. A new servo keeps the head whole, so the conversion can be undone. One of the four freed head servos is the same kind and is the fallback. | DESIGN 7.3 |
| 7 | Where the robot's program lives | A public GitHub fork of upstream's runtime at `c1876c5`, without the seller's changes | Upstream publishes no licence. GitHub's terms allow a fork of a public repository, and such a fork is itself public; a private repository would be a copy rather than a fork, which those terms do not cover. The seller's changes only move the IMU's calibration file, replace the servo setup scripts and add an audio script. The fork does those its own way, so no unlicensed seller code and no path from the robot is published. | DESIGN 7.5, which plans a private fork with the seller's changes as one commit |
| 8 | Which follower arm | One of the 7.4 V kind | The Duck's battery is 7.4 V. If the arm has been calibrated with LeRobot, its servos hold offsets and angle limits, which are read first and then overwritten. Its own bus board and power supply serve the bench work of section 8. | DESIGN 7.4 |
| 9 | An independent stop | A switch on the servos' supply within the operator's reach, used in every powered stage, with the robot held by a stand or a tether | Every other stop goes through the Pi and the gamepad link. The walking repository requires an independent stop before its first test on hardware. Cutting the power drops the arm (DESIGN §11), so while the switch may be used the arm is kept low and the robot held. | Adds a part to DESIGN 7.3 and a check to 7.8 |

## 1. Order and gates

1. **Record the Duck as it is** (section 2). Nothing is changed before this is done.
2. **At once and in parallel:** the test print (section 3), CAD and simulation (section 4), and the robot's program (section 5).
3. **Print the rest and buy** (section 6). Wait until section 4 has settled the mount, the cable lengths and the Pi's place.
4. **Convert the body** (section 7). Wait until the program passes its tests against the simulated bus: once the head is off, the Duck no longer walks on its old program.
5. **Bring-up**, stage by stage (section 8): the Pi in the body, then the arm on the bench, then the arm on the robot.

## 2. Record the Duck as it is

| Who | Step | Package |
| --- | --- | --- |
| owner | Shut the Pi down over ssh, take out the SD card and copy it. Copy `~/duck_config.json` and the IMU's calibration file. | 7.8 |
| owner | Run [`duck_capture.py`](spikes/ready-to-build/duck_capture.py) on the Pi as one ssh command, never in an interactive login (that starts the walking program). The `--bus` run needs the walking program stopped, and it is started at every boot. So put the robot on a stand with its feet off the floor and stop the program with one ssh command; the servos keep their torque and hold the pose. Then run the capture with the runtime's virtualenv python. Read the file before passing it on. | 7.12 |
| owner | Fill in the sheet: cells, protection board, regulator, servo board, which port carries which chain. Add photographs of the inside of the body. | 7.12 |
| owner | Hold the Pi's expansion board down so it cannot work loose again. Check that the BNO055 reports no system error. | 7.3, 7.5 |
| builder, owner | Read the legs' calibration (the offset and limit registers) before writing anything. Calibrate only if nothing is there. | 7.4 |
| owner | Record the Duck walking: loop overruns, battery voltage, drift over a measured distance, servo and Pi temperatures (the Pi has reached 82 °C). If the legs were calibrated in the step before, record before and after. Stage 5 is compared with this record. | 7.8 |
| owner | Weigh the whole Duck. | 7.12 |

## 3. The test print (owner, at once)

Print `forearm_roll_to_wrist` (27.8 g) as [`hollow/BUILD.md`](hollow/BUILD.md) says and try it on a servo. Report:

- its weight;
- how the seat fits;
- whether the four screws and the driver bores work;
- how the supports came off.

If the seat needs more than light filing, the builder changes its clearance in CAD for both links before anything else is printed (7.1).

## 4. CAD and simulation (builder, at once)

- **Cable route (7.2).**
  - Find a way for the arm's bus cable from the yaw servo into the trunk. If there is none, cut a channel in the mount and rerun its checks; this can change the mount, which is why the mount is printed after this.
  - Give the length, route, fixing and slack of each of the six hops between servos.
  - Add the cables' weight to the model.
- **Order of shell, mount and arm (7.1).** Find out whether the mount's four screws can be reached with the arm already built on it. Section 8 builds the arm on the bench first.
- **The Pi's place (7.3).** Settle a place for the Pi, its expansion board, the regulator and the eyes, projector and speaker. Give the cable lengths and the weights at those places.
- **Power (7.3).**
  - Draw up the power budget for 17 servos from the 2S battery and its protection board, and the 5 V budget.
  - Set the voltage watch's thresholds.
  - Draw the wiring diagram, with the independent stop of decision 9.
  - Write the purchase list, with cable lengths.
- **The walking model.** Hand the weights (the model's first, then the printed ones), the cables, the Pi and the kept parts to the owner's walking repository, so its policy is checked against the robot as it will be built.
- **Stored motions (7.6).** Search the stored postures and their checked paths again for both stances.
- **Carry postures** (decision 3).
  - Choose a few postures for walking from those the walking simulation has tried, with the moves between them.
  - Check them against the legs over a recorded walking motion; the study's checks hold the legs fixed.
  - State a shortest move time from the walking results.
- **The guard for free arm control.**
  - A model of the arm and body made of capsules, conservative by construction: each capsule encloses its link's mesh, and that is checked.
  - The study's limits: joint ranges with their 2° reserve, the support margin computed from where the leg angles put the feet, and the shoulder load limit.
  - Random postures checked against the study's full-resolution collision checks confirm the model.
  - Time it, with the inverse kinematics, on a Pi Zero 2 W or on a PC scaled to one.
- **Accuracy budget (7.6).** Add up the mount's flex, joint sag, backlash, offset error and foot placement, for the pickup and for the worst target.

## 5. The robot's program (builder, at once)

- **Where.** A public fork of upstream's [Open_Duck_Mini_Runtime](https://github.com/apirrone/Open_Duck_Mini_Runtime) at `c1876c5`, the commit the robot's program matches (DESIGN §5); see decision 7.
  - It is installed beside the seller's copy, which stays as it is.
  - When it goes in, the console's automatic login and the line in `~/.bashrc` that starts the old program are switched off.
- **Hardware layer.**
  - Seventeen joints: legs 10 to 14 and 20 to 24, and the arm 40 to 46. The four head joints get no servo.
  - Each servo that does not answer is named.
  - Bus time is counted against the 20 ms loop. A second bus is the fallback.
- **The policy's inputs.**
  - The arm's centre of mass is computed from its joint angles and the mass table at every step, and filled into the head-command inputs as the walking repository defines them.
  - The head joints are reported at their target with zero speed, as in training.
  - The program is changed to match the training where they differ (section 10), and a replay against the walking repository's simulation proves each change.
  - Before those changes, the program's leg targets are compared with the program on the robot, both running the official policy.
- **The arm program.**
  - Stored postures and their checked paths. Jaw open, close and hold.
  - The arm starts from wherever it is and ramps; it never jumps. Speed and acceleration are limited per move.
- **Free arm control** (decision 2).
  - Small steps of the gripper's position and angle are turned into joint targets by a damped least-squares solver, a few lines of NumPy.
  - Each step is checked by the guard of section 4 before it is sent. A refused step is not taken, and the gamepad rumbles.
  - Every accepted step is kept, so the way back to the hub is the jog's own path in reverse. After a stored motion it is that motion's own path back.
- **Safety.**
  - **Lost link.** Without a fresh sample the walking command goes to zero and the arm slows and holds. Stage 1 measures how a lost link actually shows through pygame (the controller dropping off, or samples that stop changing) and sets the watch by that. DESIGN 7.10 asks for 0.3 s.
  - **Sticks centred.** After every mode switch, resume or lost link, nothing moves until both sticks are centred. The triggers count only after each has been seen at rest.
  - **IMU.** Its status is checked at start and watched while running. With a dead IMU the robot does not walk. If it dies while walking, the command goes to zero, the robot comes to rest and parks.
  - **Watches.** Battery voltage, and the temperatures of the servos and the Pi.
  - **A servo that lets go by itself** is detected, and the others hold.
  - **Park and shutdown.** A park is always available, and shutdown parks first.
  - **Boot.** Nothing moves at boot: the program starts idle. (7.5, 7.10)
- **Gamepad driver.**
  - The four layers of DESIGN 7.10: device, conditioning, intents and link watch.
  - The bindings of section 9.
  - An `identify` command that prints each control's index.
- **Tools.**
  - Servo setup, one servo at a time on a bus of its own, since new servos share a default ID.
  - Checks of all seventeen servos, offsets, voltage, turn on and turn off.
  - Recording and replay of observations with the arm included, and upstream's low-pass option.
- **Tests in CI.**
  - A simulated bus and a fake gamepad, covering every rule of section 9.
  - The leg comparison above.
  - The guard against the full checks.
- **Install steps** for the Pi, and the steps to go back to the seller's program.

## 6. Print the rest and buy (owner, after section 4)

| Part | Notes |
| --- | --- |
| `elbow_to_forearm_roll` (48.0 g) and `neck_socket_mount` (60.6 g), as section 4 leaves them | PLA, 0.4 mm nozzle, 0.2 mm layers, two walls, 15 % infill, in the orientations of `hollow/BUILD.md`. Weigh each part and pass the weights to the builder. The count of 85 covered targets holds until the two links together weigh about 7 g more than the table, or the mount about 44 g more. |
| The parking pad, [`crosswise/park_pad.stl`](crosswise/park_pad.stl) | Park depends on it. |
| A holder for the Pi | Only if section 4 finds no way to hold the board without one; it is put to the owner first. |
| The floor template, on paper | For the study's stance (7.9) |

The follower arm supplies six stock parts: `Rotation_Pitch_SO101`, `Motor_holder_SO101_Base`, `Upper_arm_SO101`, `Wrist_Roll_Pitch_SO101`, `Wrist_Roll_Follower_SO101` and `Moving_Jaw_SO101`. Five of its parts are not used: the base, the base motor holder, the under arm, the wrist motor holder and the mounting plate. Keep them, so the follower can be rebuilt.

To buy:

- One STS3215 of the 7.4 V kind (1/345), with its horn, unless decision 6 reuses a head servo.
- Servo cables in the lengths section 4 gives.
- Screws:
  - 4 × M2 × 10 thread-forming
  - 10 × M2 × 6
  - 12 × M3 × 6 with heads no wider than 5.4 mm, like those of the SO-101 kit
- Thread-locker, for screws that go metal into metal only.
- Stand-offs or adhesive pads to hold the Pi and its expansion board, and a heatsink for the Pi.
- For decision 9: the switch for the servos' supply, a stand or frame to hang the robot from, and a tether for the floor stages.
- Only if the bus timing fails (7.3): a second bus board and a micro-USB OTG hub.

## 7. Converting the body (owner, battery disconnected)

1. Take off the head, with its servos 30 to 33, the eyes, the projector, the antennas, the speaker, the Pi and the regulator, and take out the neck servo and the neck parts. Weigh the head and the neck.
2. Fit the Pi with its expansion board held down, the regulator, and each part kept by decision 5, at the places from section 4. The IMU stays where it is in the body.
3. Shorten or reroute the cables that ran up the neck: the USB cable to the servo board, the IMU's wires, the foot switches' wires and the regulator's feed.
4. Fit the independent stop in the servos' supply.

The arm goes on after stage 2.

## 8. Bring-up

These are the six stages of DESIGN 7.8, with the arm's preparation and fitting between them. The arm is parked before the power switch is touched.

1. **Stage 1: the Pi in the body.**
   - Install the program.
   - Gamepad: pairing, `identify`, rumble, how a lost link shows (which sets the watch), and the rule that the sticks must be centred.
   - The IMU and its frame. Calibrate it now if it needs it, with the head off and the arm not yet on: calibration means turning the robot through several orientations.
   - The foot switches, the temperature in the closed body, and the independent stop.
2. **The arm, prepared off the robot** (owner, with the builder's tools).
   - Work on the follower's own bus board and supply, never on the Duck's bus, and one servo at a time.
   - Read every setting, then set the ID. The IDs run 40 to 46 from the trunk outward: shoulder yaw 40, shoulder pitch 41, elbow 42, forearm roll 43, wrist flex 44, wrist roll 45, gripper 46. They replace the 31 to 37 of `hollow/BUILD.md`, whose warning against wiring or powering stands until then.
   - Clear old offsets and limits and centre the servo at 2048. Write the settings table and read it back: P 16, I 0, D 32, LeRobot's three gripper limits, and the protection registers set explicitly (7.4).
   - Build the arm on the mount with the mount clamped to the bench: `hollow/BUILD.md` steps 2 and 4 to 9, indexing each horn by its table.
3. **Stage 2: the arm on the bench**, powered from the follower's supply.
   - Check the indexing, find the offsets and write the angle limits.
   - Run a step test per joint to settle the gains, and sweep each joint slowly.
   - The arm's part of the stored postures, and temperatures after holding.
   - Unplug one servo under power. This is the one powered test that pulls a connector, and it is done on the bench supply.
   - The guard at its limits.
4. **The arm onto the robot** (battery disconnected). `hollow/BUILD.md` steps 1, 3 and 10, in the order section 4 found:
   - the mount into the neck socket (4 × M2 × 10);
   - the pad glued to the roof;
   - the arm's chain into the port the head's chain used, as the sheet of section 2 records it.
5. **Stage 3: the robot hanging, feet off the floor.**
   - Stored postures.
   - Free jogging near the body: the guard must refuse before any contact.
   - The mode switches, and the independent stop.
6. **Stage 4: standing on the floor on a tether.**
   - Reaching in the study's stance on the template, starting with the postures that have the largest support margin.
   - Then the walking set, from its hub.
7. **Stage 5: walking on a tether.**
   - Entered only when all of these hold:
     - section 10's items are settled;
     - the as-built masses have been checked in the walking repository;
     - recorded inputs have been replayed offline, with stale-data handling and the stop path verified;
     - the arm's centre of mass computed on the robot agrees with the simulation's;
     - the walking repository's transfer tests have been repeated with the measured values, latency among them.
   - Then, in the walking repository's order: a supported stand, a stop and unload check, a slow walk with the arm parked and the jaw empty, slow arm motion without load.
   - Then this list's own additions: moving between carry postures while walking, and the switch from Walk to Arm and back on the floor.
   - Compare each with the record of section 2.
8. **Stage 6: the floor pickup.** Holding a load, standing or walking, is a separate gate after the walking repository has cleared it.

## 9. Gamepad bindings, proposed

These start from upstream's bindings, which the owner's robot uses, and from DESIGN 7.10. In Arm mode the d-pad works as in phosphobot: tilt on up and down, roll on left and right. The sticks are swapped on purpose from phosphobot's layout, so the left stick moves in the plane in both modes, as it does for walking. Upstream reads only the d-pad's up and down. Left and right are new: they are the sideways value of the same hat, and `identify` confirms every index at stage 1.

| Control | Walk | Arm (legs held, policy off) | Park |
| --- | --- | --- | --- |
| Left stick | Walk forward, back and sideways, at upstream's ranges, narrowed until simulation clears them | Gripper forward, back, left and right, in the trunk's frame | — |
| Right stick, up and down | — | Gripper up and down | — |
| Right stick, sideways | Turn | Gripper turns left and right | — |
| D-pad up, down | Gait frequency trim (upstream) | Gripper tilts | — |
| D-pad left, right | Arm to the previous or next carry posture, no faster than the stated move time | Gripper rolls. With stored motions: picks a motion | — |
| X | Nothing: the jaw stays open in Walk until a load is cleared (upstream: projector) | Jaw open or close | — |
| Triggers | Nothing (upstream: antennas) | Jaw, finer: right closes, left opens, at a rate set by the pull. Both pulled: nothing | — |
| LB held | Faster gait, only if simulation allows it (upstream) | Fine speed | — |
| RB | The projector on or off, if fitted | Switch between free control and stored motions | — |
| A | Pause and resume: the legs hold their last targets (upstream). Held 1 s when idle: start | With stored motions: go to the picked motion when none runs; pause or resume the one running. In free control: pause and resume | — |
| B | A sound (upstream) | Stop and hold | Held: torque off with the finger on the pad, then halt the Pi |
| Y | To Arm, when the robot stands still with its feet in tolerance | Back to the hub, then to Walk, paused. Accepted only in the walking stance and with the jaw open | — |
| Y held | Park | Park | Out of Park, to the hub |

- **The stop in each mode.** In Walk: A pauses, and releasing the sticks commands zero. In Arm: B. In every mode: the independent stop of decision 9, which also drops the arm.
- **Sticks after a switch.** After a mode switch, a resume or a lost link, nothing moves until both sticks are centred.

What phosphobot (MIT licence, read at `a5de051`) shows:

- Its gamepad control runs in a browser, which sends about 30 relative moves a second to a server that solves the arm's pose with PyBullet. Only the bindings are taken from it.
- It has no watchdog for a lost gamepad and no check that a pose can be reached. It writes no speed limit, and its stop only stops sending. The SO-Duck adds a link watch, the guard, speed limits, a stop that holds, and the independent stop.

## 10. What the walking repository still has to settle

The owner's walking repository decides these questions. The robot's program follows its answers.

- **Which file is the candidate.** Promotion waits on the robustness package. The newer file was trained on this revision of the arm.
- **Where the robot's program differs from training's contract.** The program is changed to match, each change proven by replay:
  - the phase is advanced before the observation is read, where upstream's program reads first;
  - training limits target speed to 5.24 rad/s, a limit that is commented out in upstream's program;
  - the order of the past actions in the input (still open with the owner there).
- **The action delay.** Recent training runs leave it out, and a built robot's delay is not known. It is measured at bring-up and fed back.
- **Not yet tried on the SO-Duck in simulation:**
  - a dead or frozen IMU;
  - sideways walking and turning (the benchmarks walk straight ahead);
  - a load in the gripper beyond a first look;
  - the arm touching the body;
  - joint sag and flex of the printed parts;
  - sensor lag;
  - battery sag.
- **As-built masses.** The printed weights, the cables and the Pi's place are fed back to it, and its checks are run again.

## 11. Parity and upgrades

| The Duck now | The SO-Duck |
| --- | --- |
| Walking by gamepad, pause, gait trim, faster gait | The same bindings. Ranges and the faster gait are narrowed until simulation clears them with the arm. |
| Head mode: the sticks pose the head | Arm mode: the sticks move the gripper in space, with a guard. Stored motions, park and pickup. **Upgrade.** |
| Four head joints and the head | Gone. The arm takes their place: six joints and a jaw. |
| Eyes, projector, antennas, speaker | As decision 5: eyes, projector and speaker in the body, the antennas retired. |
| IMU, foot switches, `duck_config.json` | The same; the configuration is extended for the arm. |
| Servo tools, soft start, recording and replay, low-pass | Counterparts for seventeen servos. |
| Starts walking at every login | Idle at boot, started by the operator. **Safer.** |
| Nothing happens when the gamepad is lost; the last command stays | Link watch. **Upgrade.** |
| A dead IMU goes unnoticed | IMU check. **Upgrade.** |
| No battery or temperature watch | Both. **Upgrade.** |
| The power switch is the only stop | A stop that holds in Arm mode, and an independent stop on the servos' supply. **Upgrade.** |
| Power-off at any moment | Park first, with shutdown from the gamepad. **Upgrade.** |
