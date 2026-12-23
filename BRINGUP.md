# The SO-Duck bring-up checklist

**Nothing in this checklist has been run.** The SO-Duck does not exist yet. This is the checklist of [DESIGN.md](DESIGN.md) package 7.8, written before the hardware, as [BUILD_PLAN.md](BUILD_PLAN.md) section 4 asks. It covers the stages of BUILD_PLAN section 8, in the same order.

The [offline review](docs/STAGE_REVIEW.md) separates the program checks from the physical evidence still missing at each stage.

## Rules for every stage

- **Entry.** A stage starts only after the one before has passed and its record is filed. A result with the robot supported does not count as unsupported.
- **The stop.**
  - It is one push button on a lead, the independent switch of decision 9 ([WIRING.md](WIRING.md#the-independent-stop)). In stage 2 it is in the arm's own supply, from stage 3 on in the servos' supply. It does not depend on the Pi.
  - Cutting the power drops the arm from wherever it is. Whenever the stop may be used, hands stay clear of the arm and the robot is held by its stand or tether.
- **Hands.** No wiring is changed and no connector is pulled while anything is powered, on the robot or on the bench. What a lost servo does is tested against the simulated bus (`robot/tests`), not by unplugging one.
- **Lifting the robot.** Lift it by the body with both hands, never by the arm: the arm is not a handle and the head is gone. The places come from the model ([spike](spikes/handling/REPORT.md)) and are tried whenever the robot is put on its stand:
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
- **After any fall.** Every option puts several times the stall torque through the arm's gears, and no figure for their strength is known. So a fall stops the stage. The robot goes back onto its stand and is inspected as [MAINTENANCE.md](MAINTENANCE.md#inspection) says, each link rocked against its horn. Then stage 3 is run again: it takes every arm joint through the stored postures against its error and torque limits, and is listened to for a gear sound. Its pass takes back those of the later stages, which follow again.
- **The saturation stop's figures, and how a load reading compares with a torque limit.**
  - **Comparing a reading with a limit.** A servo's load reading (`Present_Load`) is the duty cycle driving its motor, in 0.1 %. Its `Torque_Limit` caps that duty in the same unit (Waveshare's ST servo memory table). So a reading is compared with the servo's own limit directly, as the program's saturation watch does.
  - **Comparing a reading with a simulation's torque.** A torque *T* (N·m) at speed *ω* (rad/s) on a bus at *V* volts reads `1000 × ((|T| + friction) R / (kt V) + kt |ω| / V)`, with Rhoban's BAM m6 figures for the STS3215 (kt 1.275, R 2.753 Ω; friction as `robot/tools/saturation.py` on the robot program's branch, PR #29). At rest, before friction, that is about 0.56 of the share of the datasheet's stall torque, which the simulated bus and `torque_limits.json` use. Moving at the program's 30°/s adds about 90 to the reading at 7.4 V, and 100 at 6.6 V.
  - **The predicted figures.** `saturation.py` predicts both figures from every stored posture at the 6.6 V stop, moving at 30°/s with the payload. No stored motion reaches 95 % of its servo's limit. The wrist flex comes closest: 25.8 % duty moving out of the fold at 6.6 V, against its limit of 30 %. The largest position errors are those of P 16 under gravity: the shoulder pitch sags 10.6° holding a stored posture and errs 14.5° moving into the overhead reach. The error figures are the predicted moving error times 1.5, at least 3°. Stage 2's own figures replace them, kept in `~/duck_config.json` as `"saturation"`, and the start check says which set is in use.
  - **Walk mode (stage 5).** The arm holds a carry posture while the policy walks, and the walking repository's simulation scores those moves. There the arm sits at its simulated torque limit for much of each move (BUILD_PLAN section 4), so a fixed time at the limit cannot be the rule. For each move the policy file has passed, the simulation gives the time at its limit and the largest position error. Its torque limit converts to a reading by the formula above. A move on the robot that stays above that reading longer than the simulation's time, or lags further, by a margin stated with the figures, stops progression. They come with the walking repository's file ([stage 5](#stage-5-walking-on-a-tether)).
- **Stop rules for every powered stage.** Any one of these stops the stage and is recorded:
  - a servo's temperature within **10 °C of its own protection limit**, the limit read from each servo at start (the program's temperature watch, [WIRING.md](WIRING.md));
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

## How a stage is run

One command on the owner's PC runs a stage ([OWNER_TASKS.md](OWNER_TASKS.md#5-bring-up)):

```
bash robot/stage.sh 1        # then 2, 3, 4, 5 and 6
```

- It says what to do by hand and waits for Enter. It then takes the readings, holds each against its limit in the tables below, and ends in **PASS** or **STOP**. A STOP says in one line what to do, and the same command goes on from the step that stopped. Nobody reads a log.
- What is done with plugs, it asks for before the power comes on.
- The steps that make the robot safe or put it in its place are taken again at every start. The others are not repeated once they have passed, unless the program has changed since.
- A stage starts only when the one before it has passed. After a pass, running an earlier stage again takes back the later passes.
- An answer that is missing, not a number, or of the wrong kind is a STOP, never a pass.
- The results are on the PC, in `~/so-duck-record`, readable by its user alone.

The stages are [`robot/soduck/stage_pi.py`](robot/soduck/stage_pi.py), [`stage_arm.py`](robot/soduck/stage_arm.py) and [`stage_robot.py`](robot/soduck/stage_robot.py). Every one has run on the simulated bus, to its PASS and into a failure of each kind. **None has run on hardware.** Limits marked (call) are the author's, without a measurement behind them.

## The arm, prepared off the robot

On the follower arm's own bus board and its [7.5 V supply](WIRING.md#power-for-stage-2), never on the Duck's bus. The board's USB goes to the owner's PC. All seven servos are prepared in one go before the conversion, out of any arm, by one command:

```
bash robot/stage.sh prepare
```

It finds the board. The six of the follower arm are done in one chain when each answers on its own ID, and the new seventh alone; otherwise one at a time. Only one servo moves at once.

| Step | Reading | Pass |
| --- | --- | --- |
| Read every setting of the servo before writing anything, including offsets, limits and the protection registers | The full register dump, filed | Read |
| Set the ID: shoulder yaw 40, shoulder pitch 41, elbow 42, forearm roll 43, wrist flex 44, wrist roll 45, gripper 46 | ID | Answers on its new ID only |
| Clear old offsets and limits, centre at 2048 | Position | 2048 |
| Write the [settings table](robot/README.md#the-arm-servos-settings): P 16, I 0, D 32, the protection registers, the return delay at its minimum, the torque limit for that joint | Read-back | Read-back equals the table, every register |

Then the arm is built on the mount, on the trunk since the conversion, with the robot on its stand and nothing powered: `hollow/BUILD.md` steps 4 to 10, indexing each horn. Step 10 is the pad glued to the roof, and the arm's own lead laid from the servo board, not hung off a leg's chain ([WIRING.md](WIRING.md): through a leg's chain, the drop at the gripper servo is two to three times larger).

## Stage 1: the Pi in the body

Nothing is powered but the Pi. The robot is on its [stand](spikes/stand/REPORT.md), the independent stop pressed, so no servo has power. The voltmeter is put on the Pi's 5 V before the power comes on.

The first half is about the card. **Nothing on it is changed until the copy on the PC has been read to its end.**

| Step | Reading | Pass |
| --- | --- | --- |
| Stop the seller's walking program; copy the Pi's card to the PC | The archive | Complete, and it reads to its end. Without the right to read the whole card, the copy is an archive of the home folder with the system's settings and package lists: it holds the seller's program, configuration and calibration, which going back needs, but it is not an image of the card. Restoring from either is unverified |
| List the Pi's system and what starts by itself (`duck_capture.py`, without the servos) | File | Filed |
| Put the program beside the seller's copy; switch off the line that starts the old program at login; restart the Pi | What runs after a restart, and after a login | Nothing walks |
| A second Wi-Fi network, if one is typed in ([INSTALL.md](robot/INSTALL.md#a-second-network)) | The stored connection | It is stored and joins by itself. Going on without is not a STOP |

The second half runs on the Pi.

| Step | Reading | Pass |
| --- | --- | --- |
| The stop is pressed | Servos answering | None |
| The program's start checks: policy file, gait file, stored motions, guard data, I2C, servo board | One line per check | Every one reports. (`soduck check` by itself has a nonzero exit here, because no servo answers. That clears no powered start.) |
| The IMU | Its status and error registers | Works, no error. Without the seller's calibration file, the IMU is calibrated here first |
| The IMU's directions: the robot tipped nose down, onto its left side, and turned left, by hand | Accelerometer and gyro | Each reads as what it is; level, 8.8 to 10.8 m/s² down |
| A dead and a frozen IMU, both made up in software | The watch | Noticed within 1 s, and the real one is not taken for dead |
| The foot switches, each sole pressed with a finger | Each switch | Left reads left, right reads right, neither when untouched |
| The gamepad, each control once | Its index | Matches the mapping, or the program's mapping is written to match |
| **The lost link**: a stick held still, then the batteries taken out while it moves | How long a steady stick keeps one value; when the loss shows | Noticed within 0.3 s (DESIGN 7.10); otherwise the walking speed is lowered in proportion, down to a quarter |
| After a lost link | What A does | With a stick over, nothing; with the sticks centred, the link is back. The triggers rest at zero |
| The new program against the seller's: both on the Pi, the same made-up observations | The ten leg goals | Within one servo step |
| Free control's step on this Pi | ms, 99th percentile | At most 10 ms (call). Otherwise free control stays off and the stored motions do everything |
| The Pi for a minute with the policy running | 5 V on the voltmeter; free memory; temperature; the throttling flag | 4.75 to 5.30 V ([WIRING.md](WIRING.md)'s 5 V budget); at least 60 MB (call); at most 80 °C; not slowed down. The Pi's under-voltage flag cannot replace the meter: [no Pi of the Zero range has the circuit](https://github.com/raspberrypi/documentation/blob/master/documentation/asciidoc/computers/raspberry-pi/power-supplies.adoc) |

## Stage 2: the arm on the robot, on its stand

The robot is on its stand, the soles in their outlines on the blocks. The arm runs from its own [7.5 V supply](WIRING.md#power-for-stage-2) through the follower's board, and the stop is in that supply. The board's USB goes to the Pi. The Pi runs from the Duck's battery as always, and the stop's lead stays unplugged from the Duck, so the legs have no power.

Guarded motion uses [the stage 2 fixture conditions](OWNER_TASKS.md#5-bring-up) and [the seven-servo runner](robot/INSTALL.md#5-running). The study trajectories are rechecked with the legs fixed. In simulation 27 paths pass, including overhead. Target 66 fails the shoulder load check in this fixture and is left to stage 3. The load comparison here uses the lowest, middle and highest available shoulder loads for the fixed stance. The pad, Walk and stance changes are unavailable here.

For the shipped fixture paths, the predicted empty shoulder pitch torques at the lowest, median and highest endpoints are respectively 20 (0.003 N m), 29 (0.270 N m) and 34 (0.490 N m). These are target IDs and simulated magnitudes with the jaw closed. They describe endpoints only. The paths do not certify either approach direction outside the checked motion.

| Step | Reading | Pass |
| --- | --- | --- |
| The arm's servos and their supply | Which answer; volts | All seven, and no leg's; 6.6 to 8.8 V |
| The settings table | Every register | As the preparation wrote it |
| Each joint's zero and direction: a hand sets the joint on its mark, then moves it the way the command says | Offset and sign per joint | Within a tooth of the horn, and moving. Stored in `~/duck_config.json` |
| Each servo's own angle limits, worked out from its offset | Read-back | As written; every stored posture stays 2° inside |
| Nothing loose: each link rocked by hand against its horn | A yes or no | No link moves against its horn. The first of [MAINTENANCE.md](MAINTENANCE.md)'s inspections |
| One small step of each joint | Rise, overshoot, where it rests | 0.6 s, 25 % (call), and off its goal by no more than gravity and friction explain |
| **The load reading against the motor model**: three stored postures, from above and from below | The shoulder's load | Inside the band that the model's friction gives |
| A slow sweep of each joint, 15°/s, inside its clear range | Load; distance from the target | At most 1° off at rest with the sag corrected (call); no time at the torque limit |
| The stored postures, each and back | The same | The same |
| The heaviest held for a minute | The warmest servo | 10 °C below its own limit; at most 15 °C warmer (call) |
| **The saturation stop's figures**, from the sweeps and postures just run | Per joint, with an allowance for a 100 g payload | Stored in `~/duck_config.json` as `"saturation"`, replacing the predicted figures |
| The bus | Time of one read; each servo's share | Seventeen servos worked out from it take at most 15 ms |
| The guard at its limits: jogging in six directions | Refusals | Refused before any contact |

## Stage 3: the whole robot on its stand

From here on the robot runs on its own battery and servo board, and the stop is in the servos' supply. The robot stays on the stand: the belly on the front bar, the tail on the shelf, the feet first on the blocks and then, with the blocks pulled out, off the ground.

| Step | Reading | Pass |
| --- | --- | --- |
| **First, the independent stop** | Every servo, pressed and released | All seventeen answer with it released, none with it pressed; none has torque after the power comes on; none answers on an old head ID |
| The ten leg servos, read and filed before anything is written to them: offset, angle limits, return delay | Registers | All ten read. The conversion writes to no leg servo, so these are the values the Duck walked with. Then the return delay is set to its minimum |
| **The legs' zeros, before the arm moves**: the legs without torque, both soles in their outlines on the blocks, which are the study stance's places | Each leg joint against the model's posture | Within 2° (call). In simulation an ankle that is 6° off makes the stock Duck fall. Outside it the command works out new zeros, stores them and asks for the feet to be set in again; a joint more than 15° off is not corrected but stops the stage |
| The foot switches and the trunk | Both switches; the tilt | Both closed; within 5° of level (call) |
| The bus with all seventeen, 120 s at 50 Hz with the recording's pattern, the policy running beside it | Missed answers; loop time | None missed; 15 ms at the 99th percentile with the write. The reads are filed against stage 2's prediction. Otherwise, in this order: return delays at their minimum (7.4), the combined read (7.5), and last the second bus of section 4 |
| The legs hold themselves, the blocks pulled out | Each leg joint | Within 5° (call) |
| The stored postures of the study's stance, each and back | Arm and legs against their targets; the foot switches | 1° and 5° (call); no contact |
| [The gripper's voltage](WIRING.md#recording-under-load), the arm holding study target 66 (its heaviest covered posture) with 100 g on a thread | The voltmeter at the servo board, typed in, against the servos' own reading | The arm's lead drops at most 0.5 V, also with the gripper squeezing, worked out. The same reading checks the battery watch |
| The guard near the body: jogging in six directions | Refusals | Refused before any contact |
| The change to the walking stance, and its stored postures | As above | As above |
| Walk, Arm and Park | What the program allows | Walk is refused in the study's stance and with the jaw closed; it starts paused; the arm comes back to its hub, parks and leaves the pad |
| The servos' delay, from the recordings just made | Each arm joint, ms | Measured. The walking repository's limit applies once it is there |
| Park and off with the gamepad: Y held, then B | Every servo's torque | Parks first; none left on |

## Stage 4: standing on the floor, on a tether

The tether is a 4 mm cord folded round the foot of the arm's mount, led over the roof's right rear edge and held behind the robot to its right, no more than 30° above level, slack while the robot stands. So held it clears the arm by 17 mm or more in every stored posture ([stand](spikes/stand/REPORT.md)). The stop's lead is tied along it.

| Step | Reading | Pass |
| --- | --- | --- |
| Set down on the [floor template](hollow/template/floor_template.svg), its 100 mm bars measured, in the study's stance | Foot switches; the feet from their stored places by the leg joints | Both closed; within 2 mm and 1° |
| Reaching through every stored posture, the largest support margin first | The soles; the trunk; arm and legs against their targets | No sole off the floor for longer than 0.1 s; at most 3° of lean (call); 1° and 5° |
| The same from the walking stance, lifted for the change | The same; the feet within 10 mm and 5° | The same |
| The feet off their place: the readings moved in software past each stance's tolerance | What the program answers | Reaching is refused |
| Parked, back on the stand, off | Torque | None left on |

What the arm does when the robot falls is option 1 of the rules above, unless the owner has changed it ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)).

## Stage 5: walking on a tether

The tether is stage 4's, held short behind the robot as it walks.

**It does not start until the walking repository has cleared a policy for this robot.** Its answer arrives as one file, `robot/soduck/data/walk_gate.json`: the policy by its checksum, the training contract, each command with its time, and the limits that its simulation gives for the tilt, the arm's lag, the time at the torque limit, the servos' delay and the stop. Without the file, with a part of it missing, or with another policy on the Pi, the command stops before anything moves. The file is written only when every entry condition of BUILD_PLAN stage 5 holds: section 10's items settled; the transfer tests repeated with the measured values, stage 3's delay among them; recorded inputs replayed offline with stale-data handling and the stop path verified; the arm's centre of mass on the robot agreeing with the simulation's.

Then, in order:

1. The delay from stage 3 against the policy's limit.
2. A stand by the policy, ten seconds, the tether held short.
3. Slow walks with the arm in the carry posture and the jaw open and empty (DESIGN 7.8), one for each cleared command, each with its stop. Not with the arm parked: park is not proven clear of the moving legs ([spikes/handoff](spikes/handoff/REPORT.md)).
4. From Walk to Arm and back, on the floor.
5. Parked, back on the stand, off.

| Reading, for each | Pass |
| --- | --- |
| The trunk's tilt; each arm joint behind its target; its time at the torque limit | The file's limits |
| The time to stand still after the sticks are let go | The file's limit |
| The loop's period, 99th percentile | 25 ms |
| Every servo, every cycle | Answered |

Moving between carry postures while walking waits for decision 3. Between the steps the stop rules above apply as always: a slip, an unexpected contact or a loss of balance is the operator's stop.

## Stage 6: the floor pickup

With the legs held and the policy off, gated by the study's checks and DESIGN 7.8. The stored study motion follows the [21 mm far-face approach](spikes/accuracy/REPORT.md). The clearance below 0.05 mm belongs to the earlier viewer clip. The [path search](spikes/stored_motions/REPORT.md) omits the held cube. Sideways placement error and physical clearance remain unverified.

Before the jaw closes, the program reads the joints at rest and solves the arm again, so that the tool is where the model has it; each corrected posture passes the guard, or the pickup stops ([robot/README.md](robot/README.md#the-pickups-correction)).

| Step | Reading | Pass |
| --- | --- | --- |
| Set down on the template in the study's stance, as at stage 4 | The feet's places | Within 2 mm and 1° |
| The pickup of a 20 mm cube from its square, five times (call) | The correction; the jaw on the cube; the legs | Corrected each time; the jaw stopped at least 2° open by the cube, at the floor and again at the hub, so the cube is held and not lost on the way |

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
