# The SO-Duck bring-up checklist

**Nothing in this checklist has been run.** The SO-Duck does not exist yet. This is the checklist of [DESIGN.md](DESIGN.md) package 7.8, written before the hardware, as [BUILD_PLAN.md](BUILD_PLAN.md) section 4 asks. It covers the stages of BUILD_PLAN section 8, in the same order.

Some limits cannot be known yet: they come from the power budget, from the servos' own settings, or from what an earlier stage measures. Each such limit is written as **[set by …]**, naming the step that supplies it. A stage does not start while any of its own limits is still open. Fill each in, with its source, before the stage starts.

The [offline review](docs/STAGE_REVIEW.md) separates the program checks from the physical evidence still missing at each stage.

## Rules for every stage

- **Entry.** A stage starts only after the one before has passed and its record is filed. A result with the robot supported does not count as unsupported.
- **The stop.**
  - In stage 2 the arm runs from the follower arm's own supply. A switch within reach on that supply is the stop.
  - From stage 3 on, the stop is the independent switch or relay of decision 9, in the servos' supply. It does not depend on the Pi.
  - Cutting the power drops the arm from wherever it is. Whenever the stop may be used, hands stay clear of the arm and the robot is held by its stand or tether.
- **Hands.** No wiring is changed and no connector is pulled while anything is powered, on the robot or on the bench. What a lost servo does is tested against the simulated bus (`robot/tests`), not by unplugging one.
- **Lifting the robot.** Lift it by the body with both hands, never by the arm: the arm is not a handle and the head is gone. Where exactly the hands go is fixed in stage 1, from the body as converted, and written here. Until then, the model's places are the working assumption ([spike](spikes/handling/REPORT.md)):
  - **To lift and carry it**, with the arm parked and the legs still: both hands on the upper half of the sides, 20 to 60 mm behind the arm's mount, over the centre of mass. That keeps them 54 mm from the parked arm. The hip assemblies sit just inside the sides there, so the legs must not move while the hands are there. Never lift from above on the left, where the parked arm overhangs by up to 97 mm.
  - **To change stance**, when the legs move with the robot lifted: hold it at the tail, on the upper half of the sides over the rearmost 40 mm. That is at least 33 mm from the legs in every stored stance and 38 mm from the arm.
- **Power-off.** In normal use, the arm is parked before the main power switch is touched. Shutdown from the gamepad or the command line parks first.
- **What the arm does when the robot falls.** Option 1 is the rule; the owner may change it ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)). The two options:
  1. The arm holds its posture at a lowered torque limit, so that an impact back-drives the joints rather than stripping gears.
  2. The arm goes limp.

  Either way no new motion starts, and the operator uses the stop. The simulated falls favour option 1 ([spikes/falls](spikes/falls/REPORT.md)); the arm's servo settings found in stage 2 are checked against it.

  **Working assumption until then: option 1**, from simulation ([spike](spikes/falls/REPORT.md)):
  - **Limp is the worst option.** In falls in four directions from the walking and the reaching stance, a limp arm swings up to twice as fast before it lands. It puts the largest torque through the gears in 7 of 8 falls with the default contacts and 6 of 8 with stiffer contacts.
  - **The lowered limit barely changes the impact.** Most of the impact is the rotor being stopped, which no motor setting changes. The lowered limit stops the arm pushing at full torque while the robot lies on it.
  - **The program's side.** When the trunk has tilted 35°, the walking policy stops, the legs and the arm hold where they are, and all seven arm servos including the gripper have `Torque_Limit` capped at 15 % of full duty or their lower startup limit. The 35° and 15 % are assumed figures.
- **After any fall.** Every option puts several times the stall torque through the arm's gears, and no figure for their strength is known. So a fall stops the stage. The robot is lifted, and each arm servo then gets stage 2's step test and is listened to for a gear sound, and each joint's backlash is checked by hand with the servo off. Only then does the stage go on.
- **The saturation stop's figures, and how a load reading compares with a torque limit.**
  - **Comparing a reading with a limit.** A servo's load reading (`Present_Load`) is the duty cycle driving its motor, in 0.1 %. Its `Torque_Limit` caps that duty in the same unit (Waveshare's ST servo memory table). So a reading is compared with the servo's own limit directly, as the program's saturation watch does.
  - **Comparing a reading with a simulation's torque.** A torque *T* (N·m) at speed *ω* (rad/s) on a bus at *V* volts reads `1000 × ((|T| + friction) R / (kt V) + kt |ω| / V)`, with Rhoban's BAM m6 figures for the STS3215 (kt 1.275, R 2.753 Ω; friction as `robot/tools/saturation.py` on the robot program's branch, PR #29). At rest, before friction, that is about 0.56 of the share of the datasheet's stall torque, which the simulated bus and `torque_limits.json` use. Moving at the program's 30°/s adds about 90 to the reading at 7.4 V, and 100 at 6.6 V.
  - **The predicted figures.** `saturation.py` predicts both figures from every stored posture at the 6.6 V stop, moving at 30°/s with the payload. No stored motion reaches 95 % of its servo's limit. The wrist flex comes closest: 25.8 % duty moving out of the fold at 6.6 V, against its limit of 30 %. The largest position errors are those of P 16 under gravity: the shoulder pitch sags 10.6° holding a stored posture and errs 14.5° moving into the overhead reach. The error figures are the predicted moving error times 1.5, at least 3°. Stage 2's own figures replace them, kept in `~/duck_config.json` as `"saturation"`, and the start check says which set is in use.
  - **Walk mode (stage 5).** The arm holds a carry posture while the policy walks, and the walking repository's simulation scores those moves. There the arm sits at its simulated torque limit for much of each move, so a fixed time at the limit cannot be the rule. For each move the policy file has passed, the [simulation](spikes/walking/REPORT.md#arm-moves-while-walking) gives the time at its limit and the largest position error. Its torque limit converts to a reading by the formula above. A move on the robot that stays above that reading longer than the simulation's time, or lags further, by more than half as much again, stops progression. The figures for the first walk's policy, moving at the program's own speed limits:

    | Move while walking | Takes | Longest at the limit | Largest error |
    | --- | --- | --- | --- |
    | `fold_waypoint` to `overhead` | 2.83 s | 1.10 s | 5.4° |
    | `overhead` to `fold_waypoint` | 2.83 s | 1.86 s | 3.5° |
    | `fold_waypoint` to `park` | 1.95 s | 1.28 s | 2.6° |
    | `park` to `fold_waypoint` | 1.95 s | 0.52 s | 6.3° |

    The program offers none of these in Walk yet (decision 3): it holds `fold_waypoint`.
- **Stop rules for every powered stage.** Any one of these stops the stage and is recorded:
  - a servo's temperature within **10 °C of its own protection limit**, the limit read from each servo in the arm's preparation (the program's temperature watch, [WIRING.md](WIRING.md));
  - battery voltage below **6.6 V at the bus**, 3.3 V a cell, as the median of the servos' readings ([WIRING.md](WIRING.md)'s second threshold);
  - an arm joint's position error above **its figure**. Stage 2's measurements set it. Until then the program uses the predicted figures (above, "The saturation stop's figures"): 12°, 22°, 15.5°, 11°, 9° and 6°, from the shoulder yaw to the wrist roll;
  - an arm servo at its torque limit for longer than **0.2 s**: any sustained time at the limit, since no stored motion is predicted to reach it. Stage 2 may change this. "At its limit" is a load reading of 95 % of the servo's own `Torque_Limit`, as the program reads it from the servo at start;
  - any contact that was not planned;
  - a servo that does not answer, or one that lets go by itself;
  - an IMU fault, or the gamepad link lost while anything moves;
  - a smell, smoke, or a sound from a gear.

## Before the conversion: the Duck as it is

**Nothing is required here.** A record taken before the conversion once held up everything after it. Its readings are now taken in stages that are run anyway, because the legs, their servos, the Pi and its card stay in the robot and the conversion writes nothing to any of them. Each stage's command judges its own readings.

| Reading | Who needs it | Where it comes from now |
| --- | --- | --- |
| Copy of the card, `duck_config.json` and the IMU's calibration | The way back to the seller's program | Stage 1, before anything on the card changes |
| The Pi's system, programs and policy files | The installation | Stage 1, the capture |
| The IMU's error state | Every start | Stage 1; the program refuses to start on an error |
| The guard's timing on the Pi | Free jogging | Stage 1. No part depends on it |
| The new program's leg goals against the seller's | The legs' path unchanged before stage 5 | Stage 1, on the Pi, where both programs are, with made-up observations |
| The Pi's supply | Stage 1 | Stage 1's voltage. The load does not rise with the conversion |
| Offsets, limits and return delay of the ten leg servos | The legs' zeros and the bus timing | Stage 3, read and filed before the return delay is written. The zeros are checked there too, before the arm moves |
| The same of the four head servos | Only a head servo used in the arm | The arm's preparation reads every servo before writing |
| Bus timing | Whether 17 servos fit one bus | Predicted from the arm's seven at stage 2, measured with all 17 at stage 3 before anything moves |
| Loop overruns and temperatures while walking | Stage 5 | Measured at stage 5: the loop against stage 3's 15 ms at the 99th percentile, the temperatures against the stop rules |
| A walk of the Duck as it was | A comparison at stage 5 | **Not recoverable, and optional** ([what is lost](OWNER_TASKS.md#decisions-that-wait-on-no-one)) |

Commands on the Duck are single ssh commands, never an interactive login, which starts the walking program.

## Stage 1: the Pi in the body

Nothing is powered but the Pi. The robot is on its stand. The independent stop is open, so no servo has power: until the first change below, the seller's program still starts at boot.

| Step | Reading | Pass |
| --- | --- | --- |
| **First, before any change:** stop the seller's walking program with one ssh command, which changes nothing on the card; then copy the Pi's card, `~/duck_config.json` and the IMU's calibration file to the owner's PC, and run [`duck_capture.py`](spikes/ready-to-build/duck_capture.py) without `--bus` | Files | The copy completed and its archive reads to the end. Otherwise nothing on the card is changed. Without the right to read the whole card, the copy is an archive of the home folder with the system's settings and package lists: it holds the seller's program, configuration and calibration, which going back needs, but it is not an image of the card. Restoring from either is unverified. A missing IMU file is reported and the IMU calibrated below |
| Install the program beside the seller's copy; switch off the automatic login and the line in `~/.bashrc` that starts the old program | What starts at boot | Nothing moves at boot; the program starts idle |
| The program's start checks: policy file, gait file, the IMU's calibration file where the program loads it, I2C on, servo board present | One message per check | Every check reports. With servo power off, missing replies give a nonzero exit from `check`. This is expected at this stage only. No powered start is cleared by that result. |
| Peak memory of the program, idle and replaying made-up observations | MB | Fits in 512 MB with margin |
| The new program against the seller's: `compare_legs.py` with both programs on the Pi, the official policy and made-up observations | The ten leg goals | Within one servo step ([robot/INSTALL.md](robot/INSTALL.md)) |
| The guard's cycle: [`bench_pi.py`](spikes/ik_guard/REPORT.md) | ms | Fits the 20 ms loop with the policy off. Otherwise free jogging gets a lower rate or stays off, and stored motions are used |
| The Pi's temperature in the closed body, idle and during replay, and the throttling flag | °C, flag | No throttling (the Pi has reached 82 °C in the Duck as it is) |
| The 5 V supply at the Pi under load, on a voltmeter ([OWNER_TASKS.md](OWNER_TASKS.md#5-bring-up)) | V | At or above 4.75 V ([WIRING.md](WIRING.md)'s 5 V budget). The Pi's under-voltage flag cannot replace the meter: [no Pi of the Zero range has the circuit](https://github.com/raspberrypi/documentation/blob/master/documentation/asciidoc/computers/raspberry-pi/power-supplies.adoc) |
| Gamepad: pairing and `identify` | Every control's index | Matches the mapping table, or the table is corrected |
| Rumble and, if a speaker is fitted, sound | Which channels exist | Written on the operator's card |
| **The lost link**: switch the controller off; take it out of range; and hold a stick still, to see whether a frozen link can be told from a steady stick | How each shows through pygame, and the time to detect it | Detected within 0.3 s (DESIGN 7.10), or the measured time is stated and the walking speed limited to suit it |
| Sticks centred: after a lost link, nothing resumes until both sticks are centred and A is pressed; triggers count only after each has been seen at rest | Program log | Both rules hold |
| The IMU: status at start, its frame (upstream's `imu_server.py` and `imu_client.py`), and the watch for all-zero or frozen readings, tested by injecting such readings in software (not by unplugging anything) | Frame signs; watch output | Frame correct; the watch fires; with a dead IMU the program refuses to walk |
| Calibrate the IMU if it needs it, now, with the head off and the arm not yet on | Calibration status | Calibrated, or kept as it was |
| The foot switches (`fc_test.py`) | Each switch | Both read correctly |
| Where the hands go to lift the converted robot, and where the sling and the tether hold it: the rules' places from the model, checked on the body (a grip, an edge for each line) | Each place can be held, or cannot | Confirmed, or corrected in the rules above and in stages 3 to 5 |

## The arm, prepared off the robot

On the follower arm's own bus board and supply, never on the Duck's bus. Its switch is within reach. All seven servos are prepared in one go before the conversion, out of any arm. Until [B9](ROADMAP.md#fewer-steps-by-hand) gives the command that does the follower's six in one chain, `setup` takes them one at a time, and it refuses a second servo on the bus. In either case only one servo moves at once.

| Step | Reading | Pass |
| --- | --- | --- |
| Read every setting of the servo before writing anything, including offsets, limits and the protection registers | The full register dump, filed | Read |
| Set the ID: shoulder yaw 40, shoulder pitch 41, elbow 42, forearm roll 43, wrist flex 44, wrist roll 45, gripper 46 | ID | Answers on its new ID only |
| Clear old offsets and limits, centre at 2048 | Position | 2048 |
| Write the settings table (7.4): P 16, I 0, D 32, LeRobot's three gripper limits, the protection registers set explicitly, the return delay at its minimum, the torque limit from the study's largest static torque for that joint with margin | Read-back | Read-back equals the table, every register |
| Build the arm on the mount, on the trunk since the conversion, the robot on its stand and the Duck's battery disconnected: `hollow/BUILD.md` steps 4 to 9, indexing each horn | — | Every step done |

The temperature limit for the stop rules is set here, from the protection limit just read.

## Stage 2: the arm on the robot, on its stand

The mount is on the trunk since the conversion, and the robot is on its stand with the Duck's battery disconnected. Power comes from the follower arm's supply through its own board, and its switch within reach is the stop. The Duck's servos are not powered.

Guarded motion uses [the stage 2 fixture conditions](OWNER_TASKS.md#5-bring-up) and [the seven-servo runner](robot/INSTALL.md#5-running). Only the targets listed at startup are available. The study trajectories are rechecked with the legs fixed. In simulation 27 paths pass, including overhead. Target 66 fails the shoulder load check in this fixture and remains a full-bus check. The load comparison here uses the lowest, middle and highest available shoulder loads for the fixed stance. The pad, Walk and stance changes are unavailable here.

For the shipped fixture paths, the predicted empty shoulder pitch torques at the lowest, median and highest endpoints are respectively 20 (0.003 N m), 29 (0.270 N m) and 34 (0.490 N m). These are target IDs and simulated magnitudes with the jaw closed. They describe endpoints only. The paths do not certify either approach direction outside the checked motion.

| Step | Reading | Pass |
| --- | --- | --- |
| Indexing check with all servos at 2048 | The checks of `hollow/BUILD.md` | Every check within one tooth's table entry |
| Each joint's play, by hand, its servo's torque off: rock the link gently and watch its far end | Movement at the far end, per joint | Recorded: the first reading that [MAINTENANCE.md](MAINTENANCE.md)'s inspections and the check after any fall compare with |
| Offsets, one joint at a time, the arm supported by hand. Not upstream's `find_soft_offsets.py`, which moves every joint at once | Offset per joint | Stored in `~/duck_config.json` |
| Direction of each joint against the model's signs, before any limit that is not symmetric | Sign per joint | Matches, or the table is corrected |
| Angle limits written into each servo, worked out from its offset, at the ends of the study's ranges | Read-back | Every stored posture stays 2° inside |
| Step test per joint: `python3 -m soduck step --port PORT --id N --config ~/duck_config.json` (the robot program, PR #28), in place of upstream's one-servo recorder `record_data.py` | Rise time, overshoot, final error, load, per joint | Gains chosen and the reason written |
| **The load reading against the motor model.** Hold the arm in three stored postures whose gravity torque on the shoulder pitch the model gives: the smallest, a middle one and the largest. Approach each from above and from below, and read every servo's load | Readings against `saturation.py`'s prediction | Each reading inside the band the model's friction gives. Otherwise the model's kt/R is refitted to the readings, and `saturation.py` and the figures are run again |
| Slow sweep within the connected clear range of each joint. Wrist roll stays strictly above −115°. The meshes cross from −117.5° to −115° | Load and position error along the sweep | No contact. Any sustained time at the torque limit stops the move. |
| The arm's part of the stored postures, and holding the worst one | Load, position error, temperature after holding | Within the limits written in the arm's preparation |
| **The figures for the saturation stop.** From the sweeps and the stored postures: each servo's load and position error, against the torque limit written into it | Per joint, against the predicted figures | Written into `~/duck_config.json` as `"saturation"` and into the stop rules above, replacing the predicted figures |
| The bus timing of the seven, on the Pi through the follower's board: `bus_probe.py --preset arm7 --sweep`, then `--backend raw --registers` | Cost of one more servo; each return delay | Recorded; `model.py --from-probe` predicts the seventeen from it |
| The guard at its limits: free jogging into each joint limit and into the arm's own links | Refusals | The guard refuses before any contact |

## Mounting the arm on the robot

The battery is disconnected. The mount went into the neck socket at the conversion (`hollow/BUILD.md` step 3). Now `hollow/BUILD.md` step 10: the pad glued to the roof, and the arm's chain on its own lead from the servo board, not hung off a leg's chain ([WIRING.md](WIRING.md): through a leg's chain, the drop at the gripper servo is two to three times larger). The arm does not move at stage 3, and nothing walks, until the legs' settings are read and filed and their zeros pass there.

## Stage 3: the robot hanging, feet off the floor

The robot hangs from a two-line sling ([spike](spikes/handling/REPORT.md)), placed as stage 1 confirmed:
- each line runs from the top edge of a side over the centre of mass (40 mm behind the arm's mount), out at 60° from vertical to a frame's two posts or a spreader bar;
- the lines clear the arm by 37 mm and the legs by 26 mm in every stored posture;
- lines straight up, or nearer vertical than 60°, are crossed by the arm's stored postures;
- a post under the belly is crossed by the legs.

| Step | Reading | Pass |
| --- | --- | --- |
| **First, the independent stop**: with the arm low and hands clear, the switch must cut every servo | Every servo unpowered | All seventeen cut |
| The ten leg servos, read before the return delay is written: offset, angle limits, return delay (`bus_probe.py --preset legs10 --backend raw --registers --seconds 0`) | Registers | All ten read and filed on the owner's PC. The conversion writes to no leg servo, so these are the values the Duck walked with. A servo that gives no offset or limits stops the stage. Then the return delay is written to its minimum ([B9](ROADMAP.md#builder) has the command) |
| **The legs' zeros, before the arm moves.** The arm stays low. The legs take the study's stance, and the sling lowers the robot until its soles rest on the [floor template](hollow/template/floor_template.svg), its scale bars measured, with the sling still holding it | Sole outlines; both soles' contact; the trunk's tilt from the IMU | Each sole inside its outline to 1 mm and 0.5°, flat with no gap at toe or heel, both foot switches closed, and the trunk within 2° of the model's tilt **(call)**. In simulation an ankle that is 6° off makes the stock Duck fall. Outside it, the zeros are found again with the robot hanging, and this row is repeated |
| Bus timing: `bus_probe.py --backend raw --electrical --preset soduck17 --sweep --seconds 120 --onnx <policy>`, a read-only probe with the 15-byte recording pattern at 50 Hz. The sweep still uses two bytes | Loop time distribution, missed answers | No missed answer in the 120 s; the 99th percentile of loop plus modelled write at or below 15 ms; the median within 2 ms of `model.py --from-probe`'s prediction. Otherwise, in this order: return delays at their minimum (7.4), the combined read (7.5), and last the second bus of section 4 |
| [Gripper voltage against an independent meter at the board](WIRING.md#recording-under-load), with the arm holding study target 66 (its heaviest covered posture) with 100 g and the gripper squeezing | V | Drop at most 0.5 V. More, and the arm's own lead is made heavier ([WIRING.md](WIRING.md)). |
| Stored postures, from the hub and back | Position error, load | Within the limits; no contact |
| Free jogging near the body | Refusals | The guard refuses before any contact |
| Mode switches: Walk, Arm, Park and back, with the legs unloaded | Program log | Each switch only where its conditions hold |
| Park and shutdown from the gamepad | — | Parks first, then releases torque with the finger on the pad, then halts |
| The battery watch reads the voltage once a second | Readings | Matches the board meter's reading taken for the gripper's voltage above, within the modelled cable drop. No second reading is needed |
| Record what stage 5 needs: zeros and signs of every joint as built, timestamped telemetry with command against actual, foot contacts, the servos' limits, and the loop's latency | Files | Filed. Stage 5 waits if the delay of readings and goals together is over 60 ms: beyond that the policy fell in [simulation](spikes/walking/REPORT.md#what-this-does-not-show) |

## Stage 4: standing on the floor, on a tether

The tether is one line from the top of the tail, leading up and back at 45° to 60° from vertical, slack while the robot stands. It clears the arm by 30 to 43 mm in every stored posture and the legs by 121 mm ([spike](spikes/handling/REPORT.md)).

| Step | Reading | Pass |
| --- | --- | --- |
| Set down on the floor template ([`hollow/template`](hollow/template/floor_template.svg), its scale bars measured) in the study's stance, each sole inside its outline to 1 mm and 0.5°; reaching, starting with the postures with the largest support margin | Position error, foot switches, load | Both feet stay planted; no contact; errors within the limits |
| The walking set from its hub, the robot placed by hand at the walking stance | The same | The same |
| The feet's tolerance for reaching after walking (7.6) | How far the feet sit from the walking set's anchors | The program refuses to reach beyond the walking limits of 10 mm or 5°. The study limits are 2 mm and 1° |
| Recording, as in stage 3 | Files | Filed |

What the arm does when the robot falls is option 1 of the rules above, unless the owner has changed it ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)).

## Stage 5: walking on a tether

The tether is stage 4's, held behind the robot as it walks.

Entered only when every entry condition of BUILD_PLAN stage 5 holds: section 10's items settled; the as-built masses checked in the walking repository; recorded inputs replayed offline with stale-data handling and the stop path verified; the arm's centre of mass on the robot agreeing with the simulation's; and the walking repository's transfer tests repeated with the measured values, latency among them.

Then, in order:

1. A supported stand.
2. A stop and unload check.
3. A slow walk with the arm in the carry posture, where the program's Walk mode holds it, and the jaw empty (DESIGN 7.8). The policy file is the one [named by its checksum](spikes/walking/REPORT.md#the-answer), with its two files beside it ([robot/INSTALL.md](robot/INSTALL.md#4-the-fork-and-its-walking-script)); the program refuses any other. In the simulation this policy stands and walks **leaning 15° to the left**, turns rather than walks when both sticks are pushed, and hardly moves for a stick pushed only a little. That is not a fault. A pause brings it to a stand first.
4. Slow arm motion, without load.
5. Moving between carry postures while walking, only as decision 3 allows.
6. The switch from Walk to Arm and back, on the floor. The legs first move from the lean to the level hub, and in the simulation the feet slide by up to 6 mm as they do.

**Progression stops** on a slip, an unexpected contact, a servo at its limit as defined above (in Walk, against the walking simulation's figures for the same move), a dropout of telemetry, or a loss of balance. Each step is compared with the walking simulation, and with the Duck's earlier walk where the optional check was done.

## Stage 6: the floor pickup

With the legs held and the policy off, gated by the study's checks and DESIGN 7.8. The stored study motion follows the [21 mm far-face approach](spikes/accuracy/REPORT.md). The clearance below 0.05 mm belongs to the earlier viewer clip. The [path search](spikes/stored_motions/REPORT.md) omits the held cube. Sideways placement error and physical clearance remain unverified.

| Step | Reading | Pass |
| --- | --- | --- |
| The pickup, repeated | Tool-point error against the accuracy budget, contacts | The cube is lifted with no contact other than the planned one |

Walking with a load is a separate gate. It waits until the walking repository has cleared a load.

## Where each design package's hardware checks are

| Package | Confirmed on hardware | Where |
| --- | --- | --- |
| 7.1 Mechanics | The seat's fit; the order of shell, mount and arm | `hollow/BUILD.md`, print and fit checklist; mounting the arm |
| 7.2 Cables | Where the head's cables entered the trunk; the cable route | The conversion's photograph; mounting the arm |
| 7.3 Electrical | Bus timing; voltage drop along the arm; the Pi's place and temperature; the 5 V supply | Stages 3 and 1 |
| 7.4 Servos | The settings table, offsets, limits, gains, protection registers, torque limits; the legs' calibration read first | The arm's preparation; stages 2 and 3 |
| 7.5 Pi software | Start checks, memory, time per cycle, feedback channels, the IMU check, idle at boot, park before power-off, the battery watch | Stages 1 and 3 |
| 7.6 Motion | The feet's tolerance; the park; stored motions and their speeds | Stages 3 and 4 |
| 7.7 Walking | Whether simulation carries over | Stage 5 |
| 7.10 Gamepad | `identify`; rumble; the lost link; centred sticks | Stage 1 |
| 7.11 Parity | The IMU's frame and the foot switches by upstream's scripts | Stage 1 |
| 7.12 The Duck as it is | The capture; the legs' registers; the legs' zeros | Stages 1 and 3 |
