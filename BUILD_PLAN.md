# The SO-Duck build list

**Nothing on this list has been built.** The SO-Duck does not exist yet. Every figure quoted here comes from simulation, CAD or reading code, and none from hardware.

This list covers everything between the owner's Open Duck Mini v2 plus one SO-101 follower arm and a working SO-Duck. The finished robot has the hollow arm of [`hollow/`](hollow/) on the Duck's neck socket. It walks on a policy from the owner's walking repository, and the Duck's Bluetooth gamepad drives both the walking and the arm. [DESIGN.md](DESIGN.md) gives the reasons, the pass criteria and the packages (7.1 to 7.12) cited below. This list gives every step, in order, and who takes it:

- **owner**: the hands-on work, everything powered, and the decisions;
- **builder**: software, CAD, simulation and documents.

All wiring and assembly is done with the battery disconnected.

## 0. Decisions before work starts

| # | Decision | Recommended | Why | What it changes |
| --- | --- | --- | --- | --- |
| 1 | Which walking policy | The policy trained for the SO-Duck in the owner's walking repository | It was trained on this design: the hollow arm, 17 actuators, 0.682 kg of arm and mount, with the arm moving while the robot walks. The official policy walks only in some carry postures, and with the arm parked it falls when the IMU is dead (DESIGN §5, finding 2). | DESIGN 7.5 and 7.11 keep the four head-command inputs at zero. This policy needs the arm's centre of mass there, at every step, and fails with zeros. |
| 2 | Moving the arm freely from the gamepad | Yes: the gripper is jogged in space from the sticks, and a guard on the Pi checks every step | You asked for arm control from the gamepad. The design so far gives three wrist joints inside a box plus stored motions. | DESIGN 7.5 runs no solver on the Pi. This adds a small inverse-kinematics solver and the guard (section 7). |
| 3 | The arm while walking | It may change between stored walking postures, slowly. Free jogging only while the legs are held. No load in the gripper until the walking repository has tested one. | The trained policy has seen the arm move while walking. Its falls cluster at the fastest moves. Nothing has been carried in simulation. | Adds a walking set of postures to DESIGN 7.6. |
| 4 | What the triggers do | The jaw | The gripper is the part used most. Upstream gives the triggers to the antennas, which sit in the head. | DESIGN 7.10 and 7.11 |
| 5 | Eyes, projector, antennas and speaker | Speaker and eyes into the body; the projector onto the wrist as a light the arm can aim; the antennas retired | The owner's configuration switches all four on, and all four but the speaker sat in the head with the Pi. | DESIGN 7.3 and 7.11. Each part kept adds weight that the walking model must carry. |
| 6 | The seventh servo | A new STS3215 of the 7.4 V kind (1/345) | The arm has seven joints and a follower kit has six. A new servo keeps the head whole, so the conversion can be undone. One of the four freed head servos is the same kind and is the fallback. | DESIGN 7.3 |
| 7 | Where the Duck's program is forked | A private repository under the owner's GitHub account | Upstream publishes no licence for its runtime. | DESIGN 7.5 |
| 8 | Which follower arm | One of the 7.4 V kind | The Duck's battery is 7.4 V. If the arm has been calibrated with LeRobot, its servos hold offsets and angle limits; these are read first and then overwritten. | DESIGN 7.4 |

## 1. Before anything is taken apart

| Who | Step | Package |
| --- | --- | --- |
| owner | Copy the Pi's SD card, `~/duck_config.json` and the IMU's calibration file. | 7.8 |
| owner | Run [`duck_capture.py`](spikes/ready-to-build/duck_capture.py) on the Pi as one ssh command, once as it is and once with `--bus`, and read the file before passing it on. Never log in interactively: that starts the walking program. | 7.12 |
| owner | Fill in the sheet: cells, protection board, regulator, servo board, which port carries which chain. Add photographs of the inside of the body. | 7.12 |
| owner | Hold the Pi's expansion board down so it cannot work loose again. Check that the BNO055 reports no system error. | 7.3, 7.5 |
| builder, owner | Read the legs' calibration (offset and limit registers) before writing anything. Calibrate only if nothing is there. | 7.4 |
| owner | Record the Duck walking as it is: loop overruns, battery voltage, drift over a measured distance, servo and Pi temperatures (the Pi reached 82 °C before). This is the record that stage 5 is compared with. | 7.8 |
| owner | Weigh the whole Duck, then the head and neck once they are off. | 7.12 |

## 2. Printing

| Who | Part | Notes |
| --- | --- | --- |
| owner | `forearm_roll_to_wrist`, 27.8 g: **print this one first** | Try it on a servo. Report the weight, how the seat fits, whether the four screws and the driver bores work, and how the supports came off. If the seat needs more than light filing, the builder changes its clearance in CAD for both links before the rest is printed (7.1). |
| owner | `elbow_to_forearm_roll`, 48.0 g, and `neck_socket_mount`, 60.6 g | Use PLA, a 0.4 mm nozzle, 0.2 mm layers, two walls, 15 % infill and the orientations in [`hollow/BUILD.md`](hollow/BUILD.md). Weigh each part. The count of 85 covered targets holds until the two links together weigh about 7 g more than the table, or the mount about 44 g more. |
| owner | The parking pad, [`crosswise/park_pad.stl`](crosswise/park_pad.stl) | Glued to the roof. Park depends on it. |
| owner | Only if the CAD work of section 4 asks for them: a mount with a cable channel, and a holder for the Pi | The builder supplies the files and their weights. |
| owner | The floor template, on paper | For the study's stance (7.9) |

The follower arm supplies six stock parts: `Rotation_Pitch_SO101`, `Motor_holder_SO101_Base`, `Upper_arm_SO101`, `Wrist_Roll_Pitch_SO101`, `Wrist_Roll_Follower_SO101` and `Moving_Jaw_SO101`. Four of its parts are not used: the base, the base motor holder, the under arm and the wrist motor holder. Keep them, so the follower can be rebuilt.

## 3. Purchases

- One STS3215 of the 7.4 V kind (1/345), with its horn, unless decision 6 reuses a head servo.
- Servo cables in the lengths package 7.2 gives, including a longer one from the trunk to the shoulder yaw servo.
- Screws:
  - 4 × M2 × 10 thread-forming
  - 10 × M2 × 6
  - 12 × M3 × 6 with heads no wider than 5.4 mm, like those of the SO-101 kit
- Thread-locker, for screws that go metal into metal only.
- Stand-offs or adhesive pads to hold the Pi and its expansion board at their new place, and a heatsink for the Pi.
- Only if the bus timing fails (7.3): a second bus board and a micro-USB OTG hub.

## 4. CAD and simulation before assembly (builder)

- **Cable route (7.2).** Find a way for the arm's bus cable from the yaw servo into the trunk; if there is none, cut a channel in the mount and rerun its checks. Give the length, route, fixing and slack of each of the six hops between servos. Add the cables' weight to the model.
- **The Pi's new place (7.3).** Settle the place for the Pi, its expansion board, the regulator and each expression part that is kept. Give the cable lengths and the weights at those places.
- **Power (7.3).** Draw up the power budget for 17 servos from the 2S battery and its protection board, and the 5 V budget. Set the battery thresholds for the voltage watch. Draw the wiring diagram.
- **Walking model.** Hand the as-printed weights, the cables and the Pi's place to the owner's walking repository, so its policy is checked against the robot as it will be built.
- **Motions (7.6).** Search the stored postures and their checked paths again for both stances. Add a **walking set** of arm postures the robot may take while walking, chosen from those the walking simulation has tried.
- **The guard for free arm control.**
  - Build a light model of the arm and body from capsules, with the joint limits, the support margin and the shoulder load limit of the study.
  - Check it offline against the study's full-resolution collision checks on many random postures. It must never accept a posture that the full checks reject.
  - Time it, with the inverse kinematics, on a Pi Zero 2 W or on a PC scaled to one.
- **Accuracy budget (7.6).** Add up the mount's flex, joint sag, backlash, offset error and foot placement for the pickup and the worst target.

## 5. The arm, prepared off the robot

| Who | Step |
| --- | --- |
| owner, builder | On a bus board of its own, never on the Duck's bus: read every setting of each servo, then set the IDs. They run 40 to 46 from the trunk outward: shoulder yaw 40, shoulder pitch 41, elbow 42, forearm roll 43, wrist flex 44, wrist roll 45, gripper 46. Clear old offsets and limits, centre each servo at 2048, write the settings table and read it back. The table's starting values are P 16, I 0, D 32 and LeRobot's three gripper limits. It sets the protection registers explicitly. (7.4) |
| owner | Assemble the arm as `hollow/BUILD.md` says, indexing each horn by its table. |
| owner | **Stage 2 of bring-up**, with the arm clamped to the bench: check the indexing, then find offsets and write angle limits. Run a step test per joint to settle the gains. Sweep each joint slowly. Check what happens when one servo is unplugged. Try the guard at its limits. (7.8) |

## 6. Converting the Duck (owner, battery disconnected)

1. Take off the head, with its servos 30 to 33, the eyes, the projector, the antennas, the Pi and the regulator, and take out the neck parts.
2. Fit the Pi with its expansion board, the regulator and each kept expression part at the places of section 4. Hold the board down. The IMU stays where it is in the body.
3. Shorten or reroute the cables that ran up the neck: the USB cable to the servo board, the IMU's wires, the foot switches' wires and the regulator's feed.
4. If the IMU needs calibrating, do it now, with the head off and the arm not yet on: calibration means turning the robot through several orientations.
5. Screw the mount into the neck socket (4 × M2 × 10), fit the arm and glue the pad to the roof. The shell and the mount go on in the order of 7.1.
6. Plug the arm's chain into the port the head's chain used, as the sheet of section 1 records it.

## 7. Software: the robot's program (builder)

- **The fork (7.5).**
  - The program on the owner's robot is upstream's [Open_Duck_Mini_Runtime](https://github.com/apirrone/Open_Duck_Mini_Runtime) at commit `c1876c5` (19 April 2025), with a few changes by the seller. The fork starts there, and the seller's changes go on top as one commit.
  - The fork is installed beside the seller's copy, which stays as it is.
  - The console's automatic login and the line in `~/.bashrc` that starts the old program are switched off.
- **Hardware layer.** Seventeen joints: legs 10 to 14 and 20 to 24, and the arm 40 to 46. The four head joints get no servo.
  - Each servo that does not answer is named.
  - Bus time is counted against the 20 ms loop. A second bus is the fallback.
- **The policy's inputs.**
  - The arm's centre of mass is computed from its joint angles and the mass table at every step, and filled into the four inputs that carry head commands upstream, as the walking repository defines them.
  - The head joints are reported at their target with zero speed, as in training.
  - The program is made to match the training where they differ today (section 10), and a replay against the simulation proves it.
- **The arm program.**
  - Stored postures and their checked paths. Jaw open, close and hold.
  - The arm starts from wherever it is and ramps; it never jumps. Speed and acceleration are limited per move.
- **Free arm control** (decision 2).
  - Small steps of the gripper's position and angle are turned into joint targets by a damped least-squares solver, a few lines of NumPy.
  - Each step is checked by the guard of section 4 before it is sent. A refused step is not taken, and the gamepad rumbles.
  - Every accepted step is kept, so **the way back to the hub is the jog's own path in reverse**, which the guard has already passed.
- **Safety.**
  - Lost link: after 0.3 s without a sample, the walking command goes to zero and the arm slows and holds.
  - IMU: its status is checked at start and watched while running. With a dead IMU the robot does not walk. If it dies while walking, the command goes to zero, the robot comes to rest and parks.
  - Battery watch, and temperatures of the servos and the Pi.
  - A servo that lets go by itself is detected, and the others hold.
  - A park that is always available. Shutdown from the gamepad parks first.
  - Nothing moves at boot: the service starts idle and waits for the operator. (7.5, 7.10)
- **Gamepad driver.**
  - Four layers, as in DESIGN 7.10: device, conditioning, intents and link watch.
  - The bindings of section 8.
  - An `identify` command that prints each control's index.
- **Tools for seventeen servos.**
  - Setup, check, offsets, voltage, turn on and turn off.
  - Recording and replay of observations with the arm included, and upstream's low-pass option.
- **Tests in CI.**
  - A simulated bus and a fake gamepad.
  - The leg targets on replayed observations, against the program on the robot.
  - The guard against the full checks.
- **Install steps** for the Pi, and the steps to go back to the seller's program.

## 8. Gamepad bindings, proposed

These start from upstream's bindings, which the owner's robot uses, and from DESIGN 7.10. They borrow phosphobot's layout for moving the gripper with the sticks. The control indices are those upstream reads; `identify` confirms them on the owner's controller at stage 1.

| Control | Walk | Arm (legs held, policy off) | Park |
| --- | --- | --- | --- |
| Left stick | Walk forward, back and sideways, at upstream's ranges, narrowed until simulation clears them | Gripper forward, back, left and right, in the trunk's frame | — |
| Right stick, up and down | — | Gripper up and down | — |
| Right stick, sideways | Turn | Gripper turns left and right | — |
| D-pad up, down | Gait frequency trim (upstream) | Gripper tilts | — |
| D-pad left, right | Arm to the previous or next walking posture, slowly | Gripper rolls | — |
| X | Jaw open or close | Jaw open or close | — |
| Triggers | Jaw finer: right closes, left opens, at a rate set by the pull (upstream: antennas) | The same | — |
| LB held | Faster gait, only if simulation allows it (upstream) | Fine speed | — |
| RB | The projector, if it is moved to the wrist (upstream: X) | Stored motions: the d-pad picks, A goes; RB again for free control | — |
| A | Pause and resume (upstream). Held for 1 s when idle: start | Pause and resume the motion | — |
| B | A sound (upstream) | Stop and hold | Held: torque off with the finger on the pad, then halt the Pi |
| Y | To Arm, when the robot stands still with its feet in tolerance | Back along the jog's path to the hub, then to Walk | Held: out of Park, to the hub |
| Y held | Park | Park | — |

After a lost link, nothing resumes until both sticks are centred and A is pressed.

What phosphobot (MIT licence) shows, read at `a5de051`:

- Its gamepad control runs in a browser, which sends about 30 relative moves a second to a server that solves the arm's pose with PyBullet. None of it fits on the Duck's Pi. The bindings are the part worth taking.
- It has no watchdog for a lost gamepad, no check that a pose can be reached, no limit on speed and no emergency stop. The SO-Duck has all four.
- Its calibration re-centres every servo it addresses. On a bus shared with the legs that would be dangerous, so the arm is set up on a bus of its own (section 5).

## 9. Bring-up (owner on hardware, builder reading the records)

The six stages of DESIGN 7.8. Each is entered only when the one before has passed, each has written stop rules, and the arm is parked before the power switch is touched.

1. **The Pi alone, at its new place.** Install the program. Check gamepad pairing and `identify`, rumble, the lost-link test, the IMU and its frame, the foot switches, and the temperature inside the closed body.
2. **The arm on the bench** (section 5).
3. **The robot hanging, feet off the floor.** Stored postures, free jogging near the body (the guard must refuse before any contact), and the mode switches.
4. **Standing on the floor on a tether.** Reaching in the study's stance on the template. Then the walking set, from its hub.
5. **Walking on a tether.** In this order, as the walking repository asks:
   - a stop check;
   - a slow walk with the arm parked and the jaw empty;
   - slow arm motion;
   - changing walking postures while walking.

   Compare each with the record of section 1.
6. **The floor pickup.** Carrying a load comes after that, and only when the walking repository has cleared it.

## 10. What the walking repository still has to settle

The owner's walking repository decides these questions. The robot's program follows its answers.

- **Which policy file is the candidate.** Promotion is pending a robustness package.
- **Where the robot's program and training differ:**
  - the order of the past actions in the input;
  - an accelerometer bias that the robot's program adds and training does not;
  - the action delay, which recent training runs leave out.

  These are matched before hardware.
- **Not yet tried on the SO-Duck in simulation:**
  - a dead or frozen IMU;
  - sideways walking and turning (the benchmarks walk straight ahead);
  - a load in the gripper;
  - the arm touching the body;
  - joint sag and flex of the printed parts;
  - sensor lag;
  - battery sag.
- **As-built masses.** The weights from section 2, the cables and the Pi's place are fed back to it, and its checks are run again.

## 11. Parity and upgrades

| The Duck now | The SO-Duck |
| --- | --- |
| Walking by gamepad, pause, gait trim, faster gait | The same bindings. Ranges and the faster gait are narrowed until simulation clears them with the arm. |
| Head mode: the sticks pose the head | Arm mode: the sticks move the gripper in space, with a guard. Stored motions, park and pickup. **Upgrade.** |
| Four head joints and the head | Gone. The arm takes their place: six joints and a jaw. |
| Eyes, projector, antennas, speaker | As decision 5: moved into the body, onto the wrist, or retired, each stated. |
| IMU, foot switches, `duck_config.json` | The same; the configuration is extended for the arm. |
| Servo tools, soft start, recording and replay, low-pass | Counterparts for seventeen servos. |
| Starts walking at every login | Idle at boot, started by the operator. **Safer.** |
| Nothing happens when the gamepad is lost; the last command stays | Link watch. **Upgrade.** |
| A dead IMU goes unnoticed | IMU check. **Upgrade.** |
| No battery or temperature watch | Both. **Upgrade.** |
| Power-off at any moment | Park first, with shutdown from the gamepad. **Upgrade.** |
