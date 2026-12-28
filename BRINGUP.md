# The SO-Duck bring-up checklist

**Nothing in this checklist has been run.** The SO-Duck does not exist yet. This is the checklist of [DESIGN.md](DESIGN.md) package 7.8, written before the hardware, as [BUILD_PLAN.md](BUILD_PLAN.md) section 4 asks. It covers the stages of BUILD_PLAN section 8, in the same order.

The [offline review](docs/STAGE_REVIEW.md) separates the program checks from the physical evidence still missing at each stage.

## Rules for every stage

- **Entry.** A stage starts only after the one before has passed and its record is filed. A result with the robot supported does not count as unsupported.
- **The stop.**
  - It is one push button on a lead, the independent switch of decision 9 ([WIRING.md](WIRING.md#the-independent-stop)). In the arm's preparation and stage 2 it is in the arm's own supply, at stage 1 and from stage 3 on in the servos' supply. It does not depend on the Pi. To release it, its lever is pushed back in.
  - Cutting the power drops the arm from wherever it is. Whenever the stop may be used, hands and face stay clear of the arm's reach and the robot is held by its stand or tether. Glasses on, and no child, pet or visitor in the room while the servos have power. (Once stage 5 has passed, adults may [watch a walk](MAINTENANCE.md#taking-it-elsewhere), told what to do.)
  - **While the servos have power you stay with the robot.** They go on holding when the Pi, the PC or the link stops answering, and then nothing watches their temperature: hold the arm, or the robot if it hangs or stands, and press the stop. While the Duck is only switched on, or charges, stay in the room.
- **Smoke, a sharp smell, or a cell, wire or plug too hot to touch.** The stop pressed, and the 7.5 V supply's mains plug pulled. If it is not from the tail, the power switch off too. **The tail is hot, with no smoke and no hissing:** the switch off, the tail left closed, everybody away from it, and watched from the door until it is cold; then the cells go outside. **Smoke or hissing from the tail is a cell:** do not reach for the switch there, do not open the tail and do not carry the robot. Out of the room with everybody, the door shut behind you, and 119 from outside. **Never go near while smoke, sparks or flame come out:** the smoke is poisonous, and the cell can burst into flame in your face. The full bucket by the door at every powered stage is for afterwards, when it has died down, the mains plug is pulled and the way out is behind you: then all of it over the tail, for a cell burns without air, only much water cools it, and it can light again. A cell that is dented, swollen or was hot is not used again: its ends taped, it waits outside, away from anything that burns, and your city office says who takes it. It never goes into the household rubbish.
- **Hands.** No wiring is changed and no connector is pulled while anything is powered, on the robot or on the bench. Inside the body, that means the battery disconnected. The few plugs outside it that a stage's command asks to move are moved with the stop pressed, the Duck's switch off and the 7.5 V supply's mains plug pulled. Only the preparation of the servos, on the bench, changes them one by one with the stop pressed alone: it cuts the supply's + wire. What a lost servo does is tested against the simulated bus (`robot/tests`), not by unplugging one.
- **Lifting the robot.** Lift it by the body with both hands, never by the arm: the arm is not a handle and the head is gone. The places come from the model ([spike](spikes/handling/REPORT.md)) and are tried whenever the robot is put on its stand:
  - **One grip for every lift,** the arm on its pad or off it: both hands high up on the sides, close behind the arm's mount (20 to 60 mm behind it), the thumbs over the roof's edge. That is over the centre of mass, so the robot hangs level. The legs hold still while hands are there, and then stay 14 mm or more from them, for the hands are above the middle of the sides: lower down the hips sit just inside. The arm stays 14 mm or more away on its pad and 25 mm off it.
  - The legs change their stance on the stand, never in your hands.
- **Power-off.** In normal use, the arm is parked before the main power switch is touched. Shutdown, from the gamepad or typed, is taken only then: anywhere else it is refused.
- **What the arm does when the robot falls.** Option 1 is the rule; the owner may change it ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)). The two options:
  1. The arm holds its posture at a lowered torque limit, so that an impact back-drives the joints rather than stripping gears.
  2. The arm goes limp.

  Either way no new motion starts, and the operator uses the stop. The simulated falls favour option 1 ([spikes/falls](spikes/falls/REPORT.md)); the arm's servo settings found in stage 2 are checked against it.

  **Working assumption until then: option 1**, from simulation ([spike](spikes/falls/REPORT.md)):
  - **Limp is the worst option by speed, and by gear torque with the default contacts.** In falls in four directions from the walking and the reaching stance, a limp arm swings at up to 5.0 rad/s before it lands, a held one at up to 4.3. It puts the largest torque through the gears in 7 of 8 falls with the default contacts and in 4 of 8 with the stiffer ones.
  - **The lowered limit barely changes the impact.** Most of the impact is the rotor being stopped, which no motor setting changes. The lowered limit stops the arm pushing at full torque while the robot lies on it.
  - **The program's side.** When the trunk has tilted 35°, the walking policy stops, the legs and the arm hold where they are, and all seven arm servos including the gripper have `Torque_Limit` capped at 15 % of full duty or their lower startup limit. The 35° and 15 % are assumed figures.
- **After a repair** the next command asks what was touched, where the stop sent somebody to a servo, a horn, the arm's lead or the inside of the body, and after `changed` for a new part. A servo replaced, a horn loose or tightened, a plug of a foot switch pulled: a "no" takes the stages back that measure it. In a hip nothing that is read later would show a zero that has moved. After a crack found at the end of stage 5 the stages come again that the change undoes: from stage 1 for the mount, its screws and its brackets, from stage 2 for the forearm link or the shoulder part. The walking program itself walks only after stages 1 to 5 have passed with this version of the program, none of this is open and nothing that the last inspection found still waits to be mended, and a fall in it takes stage 2 back, as one in a stage does.
- **After any fall.** Every option puts several times the stall torque through the arm's gears, and no figure for their strength is known. So a fall stops the stage. The robot goes back onto its stand and is inspected as [MAINTENANCE.md](MAINTENANCE.md#inspection) says, each link rocked against its horn. For the look at the mount the arm comes off its horn, so stage 2 is run again first (stage 1 before it, while the arm is off, if a foot switch's plug was pulled, the IMU moved or the mount taken out; stage 2 asks): the shoulder yaw's zero is a new one. The commands keep to that: after a fall no stage from 3 on starts before stage 2 has passed anew. The program sees a fall only while it runs, and a hand on the stop, a dead IMU or a lost supply ends that first. So when a stage stopped with the robot on the floor, the next command asks whether it came back onto its stand without a fall or a drop. Then stage 3: it takes every arm joint through the stored postures against its error and torque limits, and is listened to for a gear sound. Its pass takes back those of the later stages, which follow again.
- **The saturation stop's figures, and how a load reading compares with a torque limit.**
  - **Comparing a reading with a limit.** A servo's load reading (`Present_Load`) is the duty cycle driving its motor, in 0.1 %. Its `Torque_Limit` caps that duty in the same unit (Waveshare's ST servo memory table). So a reading is compared with the servo's own limit directly, as the program's saturation watch does.
  - **Comparing a reading with a simulation's torque.** A torque *T* (N·m) at speed *ω* (rad/s) on a bus at *V* volts reads `1000 × ((|T| + friction) R / (kt V) + kt |ω| / V)`, with Rhoban's BAM m6 figures for the STS3215 (kt 1.275, R 2.753 Ω; friction as in `robot/tools/saturation.py`). At rest, before friction, that is about 0.56 of the share of the datasheet's stall torque, which the simulated bus and `torque_limits.json` use. Moving at the program's 30°/s adds about 90 to the reading at 7.4 V, and 100 at 6.6 V.
  - **The predicted figures.** `saturation.py` predicts both figures from every stored posture at the 6.6 V stop, moving at 30°/s with the payload. No stored motion reaches 95 % of its servo's limit. The wrist flex comes closest: 25.8 % duty moving to `fold_waypoint` at 6.6 V, against its limit of 30 %. The largest position errors are those of P 16 under gravity: the shoulder pitch sags 10.6° holding a stored posture and errs 14.4° moving into the overhead reach. The error figures are the predicted moving error times 1.5, at least 3°. Stage 2's own figures replace them, kept in `~/duck_config.json` as `"saturation"`, and the start check says which set is in use.
  - **Walk mode (stage 5).** The arm holds a carry posture while the policy walks, and the walking repository's simulation scores those moves. There the arm sits at its simulated torque limit for much of each move (BUILD_PLAN section 4), so a fixed time at the limit cannot be the rule. For each move the policy file has passed, the [simulation](spikes/walking/REPORT.md#arm-moves-while-walking) gives the time at its limit and the largest position error. Its torque limit converts to a reading by the formula above. A move on the robot that stays above that reading longer than the simulation's time, or lags further, by more than half as much again, stops progression. The figures for the first walk's policy, moving at the program's own speed limits:

    | Move while walking | Takes | Longest at the limit | Largest error |
    | --- | --- | --- | --- |
    | `fold_waypoint` to `overhead` | 2.83 s | 1.12 s | 5.3° |
    | `overhead` to `fold_waypoint` | 2.83 s | 1.90 s | 3.6° |
    | `fold_waypoint` to `park` | 1.95 s | 1.30 s | 2.6° |
    | `park` to `fold_waypoint` | 1.95 s | 0.54 s | 6.2° |

    The program offers none of these in Walk yet (decision 3): it holds `fold_waypoint`.
- **Stop rules for every powered stage.** Any one of these stops the stage and is recorded:
  - a servo's temperature within **10 °C of its own protection limit**, the limit read from each servo at start (the program's temperature watch, [WIRING.md](WIRING.md)); an arm servo's at 55 °C at the latest, from where the printed plastic around it softens;
  - battery voltage below **6.6 V at the bus**, 3.3 V a cell, as the median of the servos' readings ([WIRING.md](WIRING.md)'s second threshold);
  - an arm joint's position error above **its figure**. Stage 2's measurements set it. Until then the program uses the predicted figures (above, "The saturation stop's figures"): 12.5°, 22°, 15.5°, 11°, 9° and 6°, from the shoulder yaw to the wrist roll;
  - an arm servo at its torque limit for longer than **0.2 s**: any sustained time at the limit, since no stored motion is predicted to reach it. "At its limit" is a load reading of 95 % of the servo's own `Torque_Limit`, as the program reads it from the servo at start;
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
| The Pi's supply | Stage 1 | Stage 1: every core busy at once, which is more than the program asks. The load does not rise with the conversion |
| Offsets, limits and return delay of the ten leg servos | The legs' zeros and the bus timing | Stage 3, read and filed before the return delay is written. The zeros are checked there too, before the arm moves |
| The same of the four head servos | Only a head servo used in the arm | The arm's preparation reads every servo before writing |
| Bus timing | Whether 17 servos fit one bus | Predicted from the arm's seven at stage 2, measured with all 17 at stage 3 before anything moves |
| Loop overruns and temperatures while walking | Stage 5 | Stage 5: the loop's period, at most 25 ms at the 95th percentile and 40 ms at the 99th. The temperatures are held against the stop rules by the program's watch all the while |
| A walk of the Duck as it was | A comparison at stage 5 | **Not recoverable, and optional** ([what is lost](OWNER_TASKS.md#decisions-that-wait-on-no-one)) |

Commands on the Duck are single ssh commands, never an interactive login, which starts the walking program.

## How a stage is run

One command on the owner's PC runs a stage ([OWNER_TASKS.md](OWNER_TASKS.md#5-bring-up)):

```
bash robot/stage.sh 1        # then 2, 3, 4, 5 and 6
```

- It says what to do by hand and waits for Enter. It then takes the readings, holds each against its limit in the tables below, and ends in **PASS** or **STOP**. A STOP says in one line what to do, and the same command goes on from the step that stopped, or from an earlier one that the repair touched. Nobody reads a log.
- **From stage 4 on the stand stands on the floor,** without its clamps, wholly beside the mat, its middle 1.3 m from where the robot will stand, and the PC behind that place and to its right. The stop lies between the two: before each lift it goes to where the robot will be, for its lead is 2 m. From a table the stop's 2 m lead would not reach the mat. The robot's weight stays 86 mm inside the feet of the stand's board, and nobody pushes the arm there.
- The Pi is switched off before its power is: each command offers it at the end, after a STOP too, and `bash robot/stage.sh off` does it at any time, once you have a hand on the robot and the stop is pressed, for the servos let go. Then a repair, or the night.
- After stage 5, `bash robot/stage.sh walk` is every walk that is no stage: [a walk](robot/OPERATOR.md#a-walk), in nine steps.
- What is done with plugs, it asks for before the power comes on. No plug inside the closed body is touched after the conversion.
- Stage 2 runs on the PC itself, with the arm's own board at its USB. The others run on the Duck, over ssh. What stage 2 found goes onto the Duck when stage 3 starts.
- The steps that make the robot safe or put it in its place are taken again at every start. The others are not repeated once they have passed, unless the program has changed since. A pass of stage 3 or a later one counts only for the program and the stored motions it was made with: after a change of either, stage 3 comes first again, then the others. After a new `walk_gate.json` alone the passes of stages 3 and 4 stay; stages 5 and 6 come anew, and a stage left half way starts from its beginning. Stages 1 and 2 measured the hardware, and their passes stay.
- A stage starts only when the one before it has passed. A stage that is begun again has not passed until it passes anew, and neither has any stage after it.
- When the stage itself stops a walk, or Ctrl-C does, the walking command goes to zero and the robot comes to a stand before the program ends, within some four seconds. A second Ctrl-C does not hurry it. When the connection to the PC is lost, the PC says so within about 20 seconds, but the program on the Duck can go on for minutes and keeps obeying the gamepad: let the stick go, hold the robot by its body, then press the stop. The next command ends whatever still runs there. A lost gamepad or a dead IMU brings the robot to a stand the same way, and then the legs are held. With a dead IMU it can still fall ([walking simulation](spikes/walking/REPORT.md#what-the-program-does-differently-now)): keep the tether in hand.
- An answer that is missing, not a number, or of the wrong kind is a STOP, never a pass.
- The results are on the PC, in `~/so-duck-record`, readable by its user alone. A STOP at a reading also leaves `for_a_session.zip` there and prints where: the one file to give to a session, if the STOP says to start one. It is at most some 12 MB, and holds readings and settings, no password, no network's name and no user's. After a fall in a later walk the file to give is the walk's own recording, which `stage.sh walk` names at its end.

**How long each takes, and on what.** The program's own time, by the real clock with simulated servos ([how](spikes/rehearsal/REPORT.md)). The work by hand comes on top, and nobody has timed that:

| Stage | The program runs | Supply |
| --- | --- | --- |
| `prepare` and stage 1 | A few minutes. The first time, stage 1 copies the Duck's card before, up to an hour in which nothing is to be done | The 7.5 V supply; the Duck's battery |
| 2 | 25 min | The 7.5 V supply |
| 3 | 70 min, most of it the stored postures of both stances, one after the other | The Duck's battery |
| 4 | 62 min, the same postures standing | The Duck's battery |
| 5, 6 | 4 min each | The Duck's battery |

Whether one charge lasts for stage 3 or 4 is not known. If the battery runs low the stage says so and stops, and after charging the same command goes on from the posture it had reached.

The stages are [`robot/soduck/stage_pi.py`](robot/soduck/stage_pi.py), [`stage_arm.py`](robot/soduck/stage_arm.py) and [`stage_robot.py`](robot/soduck/stage_robot.py). Every one has run on the simulated bus, to its PASS and into failures of many kinds. Each of their pass criteria has also been seen to fail in a test. Most fail there on a fault of the simulated robot or a slip of the person, a few on a fault put into the program, because no fault of a robot reaches them. The suite [keeps count](robot/tests/criteria.py), and the [list of those that never failed](robot/tests/criteria_never_seen_failing.txt) is empty. All six have also been [rehearsed](spikes/rehearsal/REPORT.md) one after the other through `stage.sh`, as they are typed. **None has run on hardware.** Limits marked (call) are the author's, without a measurement behind them.

## The arm, prepared off the robot

On the follower arm's own bus board and its [7.5 V supply](WIRING.md#power-for-stage-2), never on the Duck's bus. The board's USB goes to the owner's PC. All seven servos are prepared in one go before the conversion, by one command. The follower arm is taken apart first: each servo out of any part, with nothing on its shaft.

```
bash robot/stage.sh prepare
```

It finds the board. The new seventh servo goes first, alone: the [adapter](WIRING.md#the-independent-stop) that you made has been measured by then, and should it still have + and − turned round, that ends one servo, and perhaps the board, and not seven. Then the six of the follower arm in one chain when each answers on its own ID, otherwise one at a time. Only one servo moves at once.

**This is the first power through your own wiring,** so the rules above count already: the full bucket by the door, and if a servo or the board gets hot, smells or smokes, press the stop, pull the supply's mains plug, and hands off it.

| Step | Reading | Pass |
| --- | --- | --- |
| Read every setting of the servo before writing anything, including offsets, limits and the protection registers | The full register dump, filed | Read |
| Set the ID: shoulder yaw 40, shoulder pitch 41, elbow 42, forearm roll 43, wrist flex 44, wrist roll 45, gripper 46 | ID | Answers on its new ID only |
| Clear old offsets and limits, centre at 2048 | Position | 2048 |
| Write the [settings table](robot/README.md#the-arm-servos-settings): P 16, I 0, D 32, the protection registers, the return delay at its minimum, the torque limit for that joint | Read-back | Read-back equals the table, every register |

The rest of the arm is built on the table, `hollow/BUILD.md` steps 4 to 9, indexing each horn. It goes onto the mount **after stage 1 has passed and before stage 2**, with the robot on its stand and nothing powered (steps 10 and 11). Stage 1 may have to turn the robot over every side to calibrate the IMU, which the fitted arm forbids.

## Stage 1: the Pi in the body

**The first time on the stand,** the tape's backing stays on: it grips at the first touch, and [the robot's place](spikes/stand/REPORT.md#where-the-robot-goes) is good to 3 mm. Set it down, measure from the closed shell, draw the plate's edges on the belly in pencil, lift it, peel the backing, and set it down on the marks.

Nothing is powered but the Pi. The robot is on its [stand](spikes/stand/REPORT.md), the arm not yet built on its mount, the independent stop pressed, so no servo has power.

The first half is about the card. **Nothing on it is changed until the copy on the PC has been read to its end.**

| Step | Reading | Pass |
| --- | --- | --- |
| Stop the seller's walking program; copy the Pi's card to the PC | The archive | Complete, and it reads to its end. Without the right to read the whole card, the copy is an archive of the home folder with the system's settings and package lists: it holds the seller's program, configuration and calibration, which going back needs, but it is not an image of the card. Restoring from either is unverified |
| List the Pi's system and what starts by itself (`duck_capture.py`, without the servos) | File | Filed |
| Put the program beside the seller's copy; switch off the line that starts the old program at login; restart the Pi | What runs in the half minute after a restart, and after a login | Nothing walks. Stages 3 to 6 look again before they run anything, and each time before the servos get their power |
| A second Wi-Fi network, if one is typed in ([INSTALL.md](robot/INSTALL.md#a-second-network)) | The stored connection | It is stored and joins by itself. Going on without is not a STOP |

The second half runs on the Pi.

| Step | Reading | Pass |
| --- | --- | --- |
| The stop is pressed | Servos answering | None |
| The program's start checks: policy file, gait file, stored motions, guard data, I2C, servo board | One line per check | Every one reports. (`soduck check` by itself has a nonzero exit here, because no servo answers. That clears no powered start.) |
| The IMU | Its status and error registers | Works, no error. Without the seller's calibration file, the IMU is calibrated here first; its compass, which the program does not read, need not be content |
| The IMU's directions: the robot tipped nose down, onto its left side, and turned left, by hand | Accelerometer and gyro | Each reads as what it is; level, 8.8 to 10.8 m/s² down, and no axis of the gyro over 0.1 rad/s (call) at rest. In both tips the gyro, added up, tells half to one and a half times (call) of what the accelerometer does |
| A dead and a frozen IMU, both made up in software | The watch | Noticed within 1 s, and the real one is not taken for dead |
| The foot switches, each sole pressed with a finger | Each switch | Left reads left, right reads right, neither when untouched |
| The gamepad, each control once | Its index | Matches the mapping, or the program's mapping is written to match |
| **The lost link**: a stick held still, then the batteries taken out while it moves | How long a steady stick keeps one value; when the loss shows | Noticed within 0.6 s (call), for a radio has gaps of 0.3 to 0.4 s with nothing wrong, or within twice as long as the thumb held the stick to one value, and at the latest within 1.2 s (call): the robot walks some 15 cm in that time. It walks no slower for a late link, for on a small command the policy [stands still](spikes/walking/REPORT.md#why-sideways-and-turning-are-slower). A stick against its rim reads one value with the link and without, so there the speed is lowered by what the system alone takes to report the loss |
| After a lost link | What A does | With a stick over, nothing; with the sticks centred, the link is back. The triggers rest at zero |
| The new program against the seller's: both on the Pi, the same made-up observations | The ten leg goals | Within one servo step |
| **One turn of the whole program on this Pi**, on made-up servos whose time is taken out, and the policy's | ms, 99th percentile | At most 18 ms: with the 7 ms at most of reading and writing it is stage 5's 25 ms. Nothing before stage 5 would show a program that is too slow |
| Free control's step on this Pi | ms, 99th percentile | At most 10 ms (call), and at the median at most 18 together with the program's own turn. Otherwise free control stays off and the stored motions do everything |
| The Pi for a minute with the policy, and free control's guard where that is on, running every 20 ms, and with the memory taken that two minutes of telemetry need | How many of those cycles it kept; free memory; temperature; the throttling flag | At least half, the loading included (call); at least 60 MB (call); at most 80 °C; not slowed down |
| **The Pi's own supply:** every core busy for 20 s, more than the program ever asks | Whether the IMU keeps answering and the Pi stays on the network | No reading missed. No voltage is measured: a Pi of the Zero range [has no circuit that reports a low one](https://github.com/raspberrypi/documentation/blob/master/documentation/asciidoc/computers/raspberry-pi/power-supplies.adoc), and a meter would need two wires brought out of the body |

## Stage 2: the arm on the robot, on its stand

The Duck is switched off and on its stand, the soles in their outlines on the blocks, and the stand's [cord](spikes/stand/REPORT.md#a-cord-holds-it-down) round the foot of the arm's mount holds it down. The arm runs from its own [7.5 V supply](WIRING.md#power-for-stage-2) through the follower's board, and the stop is in that supply. The board's USB goes to the owner's PC, where this stage's program runs. So nothing inside the closed body has to be reached, and no leg can have power.

Guarded motion uses [the stage 2 fixture conditions](OWNER_TASKS.md#5-bring-up) and [the seven-servo runner](robot/INSTALL.md#5-running). The study trajectories are rechecked with the legs fixed. In simulation 21 paths pass, including overhead. Target 66 fails the shoulder load check in this fixture and is left to stage 3. The load comparison here uses the lowest, middle and highest available shoulder loads for the fixed stance. The pad, Walk and stance changes are unavailable here.

For the shipped fixture paths, the predicted empty shoulder pitch torques at the lowest, median and highest endpoints are respectively 20 (0.003 N m), 85 (0.279 N m) and 77 (0.753 N m). These are target IDs and simulated magnitudes with the jaw closed. They describe endpoints only. The paths do not certify either approach direction outside the checked motion.

| Step | Reading | Pass |
| --- | --- | --- |
| The arm's servos and their supply | Which answer; volts | All seven, and no leg's; 7.0 to 8.0 V. The supply is a regulated one, so this also tests the voltage readings that stage 3 relies on |
| The settings table | Every register | As the preparation wrote it |
| Each joint's zero and direction: a hand swings the joint the way the command says and sets it on its mark. Then, hands off, the joint turns itself 8° that way and back. **A second look, with both hands free:** the gauge once more, or the thread and a ruler for the shoulder yaw and the forearm roll, which then turn themselves onto their line | Offset and sign per joint; a yes or no whether it went that way first; what the gauge or the ruler shows | Within 8.2°, half a tooth of the horn and a degree, and moving; yes. What the joints below give under the arm's weight, one to two degrees, is taken out of a zero by the program. The second look within 0.5° (call); a joint that the hand set up to 2.5° off turns itself to its mark, and as the gauge does not say to which side it leans, the first turn may be the wrong one, and it goes back. The gauge, set to zero anew, confirms the place it went to: nothing later would show a zero that is some degrees off before the pickup misses by [up to 6.6 mm a degree](spikes/accuracy/REPORT.md#the-zeros-set-by-hand). The jaw's mark, its tips touching, is 11.4° short of its zero, which the program counts in: the jaw then opens to its zero, and a ruler has to find 14.5 to 17 mm between the tips. After a no the joint is swung again. Stored in `~/duck_config.json` |
| Each servo's own angle limits, worked out from its offset | Read-back | As written; every stored posture stays 2° inside |
| Nothing loose: each link rocked by hand against its horn | A yes or no | No link moves against its horn. The first of [MAINTENANCE.md](MAINTENANCE.md)'s inspections |
| One small step of each joint | Rise, overshoot, where it rests | 0.6 s, 25 % (call), and off its goal by no more than gravity and friction explain |
| **The load reading against the motor model**: three stored postures, from above and from below | The shoulder's load, the middle of the two; and the gears' friction, half of what is between them | The load is the model's, by 35 % either way. Upwards a little more than half of the model's friction comes on top (call), because gears that stick and break loose do not rest as far off one way as the other. The friction is at most twice the model's, and at least 0.3 of it in one posture (call). In the heaviest posture no reading is so low that something else must carry the arm. Where the model's load turns the other way, so does the reading |
| A slow sweep of each joint, 15°/s, inside its clear range | Load; distance from the target | At most 1° off at rest with the sag corrected (call); the program's own watches do not trip, among them 0.2 s at the torque limit |
| The stored postures, each and back | The same | The same; a reach that the program refuses, for a low supply or anything else, stops the stage |
| The heaviest held for a minute | The warmest servo | 55 °C, or 10 °C below its own limit if that is less; at most 15 °C warmer (call) |
| **The saturation stop's figures**, from the sweeps and postures just run | Per joint, with an allowance for a 100 g payload | Stored in `~/duck_config.json` as `"saturation"`, replacing the predicted figures |
| The bus | Time of one read; each servo's share | Filed, no limit: the servos' return delay is held against the table above, and what is slow here is the PC's own USB. Stage 3 times the Duck's |
| The guard at its limits: jogging in six directions, and down in front | Refusals | Refused before any contact; to the right and up because the arm comes near itself, and down in front because it comes near the body or the legs |
| The arm down and off, one hand under the forearm | Every arm servo's torque | None left on |

## Stage 3: the whole robot on its stand

From here on the robot runs on its own battery and servo board, and the stop is in the servos' supply. The robot stays on the stand, held down by its cord: the belly on the plate, the tail on the shelf, the feet first on the blocks and then, with the blocks pulled out, off the ground.

| Step | Reading | Pass |
| --- | --- | --- |
| **First, the independent stop** | Every servo, pressed and released | All seventeen answer with it released, none with it pressed; none has torque after the power comes on; none answers on an old head ID |
| The servos' voltage readings with nothing drawing current | All seventeen, half a second | Within 0.5 V of each other (call; each may read a step or so off by itself, which is taken out of every later reading), so the legs' readings are as good as the arm's, which stage 2 held against a regulated supply; the battery at 7.0 V or more. And no servo colder than 5 °C (call): a broken temperature reading shows 0, and with it nothing would stop that servo from burning |
| The ten leg servos, read and filed before anything is written to them: offset, angle limits, return delay | Registers | All ten read. The conversion writes to no leg servo, so these are the values the Duck walked with. Then the return delay is set to its minimum |
| **The legs' zeros, before the arm moves**: the legs without torque, both soles in their outlines on the blocks, which are the study stance's places | Each leg joint against its twin in the other leg, and against the model's posture | Within 4° of its twin and 8° of the posture, and both feet turned the same way by 4° at the most. The trunk's place on the stand is good to some millimetres, which moves both legs alike by [up to 7.4°](spikes/stand/REPORT.md#the-legs-zeros), so the twin is the close test: it finds the 6° ankle that makes the stock Duck fall in simulation, a hip yaw servo that went back askew at the conversion, and two hips that are off in opposite ways. If one pair alone is apart and you say in which leg the servo is new or its horn was off, that joint's zero is stored as its twin's, good to about 2°, in the hips' yaw and roll to about 1°. The question comes after a second seating. The readings cannot say which leg it is. More than 11° from the servo's middle, half a tooth and those 4°, is a horn on the wrong tooth, and nothing is stored; where all ten are set it is 9°. **If more is apart, and reads the same at a second seating,** the Duck's legs were never trimmed: then the command offers to set all ten zeros from the stand, most of them within 2° and nearly all within 4°, once you have typed what the gauge reads on the stand's post and plate and looked that the trunk lies in its place. They stay only if the legs agree with them at one more seating ([why](spikes/stand/REPORT.md#the-legs-zeros)). The same readings give the tilt of one sole against the other. Over 1° nose up and down, up to 3.5°, they are read a second time, since a heel that stands up reads the same, and every twist is read once more with both feet pressed down: all within 1° (call), or once more. A leg joint that stands more than 2.5° (call) otherwise against its twin then than before, as a hip does that turned on its servo, stops the stage: the twist does not show it. Half of that last reading goes out of each ankle's zero, for the reaches were tried with 1°, and with 2° the robot [fell in simulation](spikes/walking/REPORT.md#the-whole-program). The Duck's configuration keeps that as an entry of its own, `soles_untwist_deg`; the zeros the Duck walked with stay as they are, unless you said yes to new ones. Outside, the stand is checked with the angle gauge and the feet are set in once more; then the stage stops. **Every later start on the blocks, stages 4 to 6 included, reads both again before anything has torque:** the twist within 1° of what stage 3 read, and each joint against its twin within 4° of that (call), after up to two more tries at the seat. If not, a horn has slipped, and stage 3 is run again |
| The foot switches and the trunk | Both switches; the tilt | Both closed; within 3° of level (call) |
| The bus with all seventeen, 120 s at 50 Hz with the recording's pattern, the policy running beside it | Missed answers; loop time | No servo misses two running, and at most one loop in a thousand misses any (call): the program asks once more in the same cycle, and the stored postures and the pickup are held to one cycle in a hundred, as the walks are; 15 ms at the 99th percentile with the write. The reads are filed against stage 2's prediction. Otherwise, in this order: return delays at their minimum (7.4), the combined read (7.5), and last the second bus of section 4 |
| The legs hold themselves; then the blocks are pulled out, and with the feet hanging free the legs go the last few degrees to the study's stance | Each leg joint, before and after | Within 5° (call) |
| The stored postures of the study's stance, each and back | Arm and legs against their targets; the foot switches | 1° and 5° (call); no contact |
| [The arm's lead and the battery](WIRING.md#recording-under-load), the arm lifting 100 g on a thread out of study target 66 (its heaviest covered posture) | Each servo's own voltage against its readings before the load. The legs hang and draw next to nothing: what they lose is the battery's sag, and what the gripper loses beyond it is the lead's. A yes or no whether the weight hangs free | The battery sags at most 0.3 V (call), and after the load it stands at most 0.15 V lower than before (call): a sound one loses some hundredths in that minute. The stage works out what that comes to at walking's peaks, 6.6 A, and stage 5 walks only on a battery that stays above 6.2 V then (call), for the Pi's regulator. The sag is of what the arm draws more than at the hub, and that current is measured too: in the simulation it is 0.8 A more than at the hub, over the two seconds of the way back in which the arm draws the most; at less than 0.15 A more (call) the stage stops, for the sag says nothing then. With that, 0.2 V of sag means a walk from 7.8 V on. If it comes to more than 8.1 V (call), which a full battery hardly has, the stage stops: that battery holds the arm, and no walk. Cold cells sag more, sound ones too, twice as much at 10 °C as at 25: below 18 °C (call) the stage asks for a warm room before it blames the battery, and where the robot is colder at a walk than it was here, the walk asks for more by 3 % of the sag a degree (call). The lead drops at most 0.45 V, where good plugs give 0.2 to 0.35 V by calculation |
| The guard near the body: jogging in six directions, and down in front | Refusals | Refused before any contact; to the right and up because the arm comes near itself, and down in front because it comes near the body or the legs. So the guard sees the trunk, the arm itself, the support and the load. The jogs come near no leg, no floor and no joint's limit, and do not show that it sees those: [the guard's own check](spikes/ik_guard/REPORT.md) does, on postures in simulation. The guard is a model and feels nothing: a joint that something holds back stops the stage only once it is behind its goal by more than its figure |
| The change to the walking stance, and its stored postures | As above | As above |
| Walk, Arm and Park | What the program allows | Walk is refused in the study's stance and with the jaw closed; it starts paused; the arm comes back to its hub, parks and leaves the pad |
| The servos' delay, from the recordings just made | Each joint, ms | Every arm joint measured, none more than 80 ms (call) later than the middle one, and that one at most 60 ms later than a sound servo by itself: its own lag of 57 ms and its friction are taken out. In the walking simulation up to 60 ms were added to the servos' own lag, to readings and goals together, and beyond that the policy fell in [simulation](spikes/walking/REPORT.md#what-this-does-not-show) |
| Park and off with the gamepad: Y held, then B | Every servo's torque | Parks first; none left on |

## Stage 4: standing on the floor, on a tether

The hold-down's cord comes off before the robot is lifted.

**The floor.** A folding play mat, 180 × 200 cm and 4 cm thick, opened on a level floor with a metre free all round it; on its middle a board of 300 × 420 mm, 12 mm thick; and the floor template taped onto the board. The robot stands on the board as on a hard floor, and falls onto the mat. In the simulated falls the landing arm is what breaks the neck mount, and on a hard floor it does so in most of them. On this mat, by a rough model of its foam, the mount can still crack in about one hard fall in seven, as with the harder of the two contacts that the [strength study](hollow/STRENGTH.md) judges the mount for (30 of 215). So the mount is looked at after every fall ([what to look for](MAINTENANCE.md#inspection)). A joint mat of 1 or 2 cm is too thin, and a mattress lets the robot sink and topple.

**The tether does not keep the robot off the floor.** A fall lasts 0.3 to 0.7 s, and a cord held slack behind it turns the fall at best. It is for taking hold of the robot, and for the stop's lead.

The tether is a 5 mm cord folded round the foot of the arm's mount, led over the roof's right rear edge and held behind the robot to its right, no more than 30° above level, slack while the robot stands. In every stored posture the arm then stays 21 mm or more from the taut cord, and 11 mm from the cord round the mount's foot ([stand](spikes/stand/REPORT.md)). The stop's lead is tied along it, and held up with it: the robot is not to carry its weight ([why](WIRING.md#the-independent-stop)).

| Step | Reading | Pass |
| --- | --- | --- |
| Set down on the [floor template](hollow/template/floor_template.svg), both its 100 mm bars measured, in the study's stance | Foot switches; the feet from their stored places by the leg joints | Both closed; within 2 mm and 1°. Otherwise it is set down anew in place, up to twice |
| As it was set down, here and at stage 6, and once more before the first reach and before each pickup: how far the floor under it slopes, from the leg joints and the IMU | One number | At most 3.5°. The reaches are held against how the trunk stands at the start, so a robot that leans on a cord under one foot is found here |
| Reaching through every stored posture, the largest support margin first | The soles; the trunk; arm and legs against their targets | No sole off the floor for longer than 0.1 s. A switch that opens for up to 10 s is only said, if the other sole stays down and the trunk within 2° (call) of where its legs have it: that sole pressed lightly. The trunk at most 3° (call) from where its legs have it on flat soles (far reaches lean it on purpose, by up to 55°). An IMU board that sits turned about the vertical, by up to 8° (call), is told from a lean by the first reaches, and kept; 1° and 5°. One switch open for more than 3 s to the end, the other sole down and the trunk in place, is told as a dead switch; one that opens for single cycles, 20 times or more, is only said |
| The same from the walking stance; for the change the robot goes back onto its stand | The same; the feet within 10 mm and 5° | The same |
| The feet off their place, in software alone: the legs' own readings, then the same with one joint turned past the stance's tolerance | Which stance the program reads | The walking stance as they stand; neither with the joint turned. A foot that stands so far off that a leg joint is held more than 5° from its goal stops every reach, which its tests cover. Nearer, the program takes the difference for sag and reaches: the soles belong in their outlines. No foot is moved |
| Parked, back on the stand, off | The foot switches; torque | Both feet hang free, the hands off, before the legs let go; no torque left on |

What the arm does when the robot falls is option 1 of the rules above, unless the owner has changed it ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)).

## Stage 5: walking on a tether

The tether is stage 4's. One hand holds it close behind the robot and no higher than its roof, **the cord in a loose bow,** with the stop's lead and the stop; the other holds the gamepad. Never steer or slow the robot by the cord: in the simulation a steady pull of 2 N, the weight of 200 g, ended 24 of 120 walks in a fall ([pulls](spikes/walking/REPORT.md#beside-the-stock-duck)).

**Where to be.** Behind the robot, bent down, the hand with the cord a hand's breadth from its body. *Backward* it comes towards the person: they stand well back at the start and step back before it, the PC and the leads moved aside first and two metres behind them clear. *Sideways* they go along to that side. *In a turn* they go round with it, or the cord winds round the arm.

**What to do when it falls.** It leans 15° to its left all the time. If it leans further, or when the command says to take hold of it, let the stick go, which brings it to a stand, and take it by its body. A on the gamepad then holds its legs. Never reach for the arm. Most falls are too quick for that: then press the stop and let it lie. **Everything is loose then:** before you lift it, fold the arm by its forearm onto the roof and hold it there with one hand, the other round the body, your face away from the arm and no finger between two links or at the hips. Then [check the robot](MAINTENANCE.md#inspection) as after every fall, the neck mount first.

**The first stand is on stage 4's mat and board, and the walks are on another floor: hard, level and bare,** with two metres clear and the play mat taken up. The first seconds under the policy are the least sure ones, and on the board a fall still lands on foam. Under so stiff and wide a plate the foam gives next to nothing, so the robot stands there as on the floor.

Bare for the walks, because in the [simulation](spikes/walking/REPORT.md) the sound robot falls as it walks on the play mat, in 6 of 24 walks, and with its foam taken twice as stiff in 2 of 24. The program does not notice a soft floor: its look at the soles passes there too. On firm joint mats of 2 cm the sound robot fell in one of 12 walks, and two of the four robots with every fault at once tipped over backwards before they walked. On the hard floor the sound robot fell in none of 24, and none of the five in 120, against 55 of 120 on the play mat. **It is the worst floor to fall on, though:** on the hardest of the [strength study](hollow/STRENGTH.md)'s contacts more than four falls in five crack the neck mount, against one in seven on the mat. So the bare floor is the better one only while the robot falls there less than about a sixth as often as on the mat, and only the simulation says that it does. The second printed mount is therefore at hand before the first walk. After a fall the stop, and then the look at the mount ([what to look for](MAINTENANCE.md#inspection)); for a cracked one the second goes in ([how](hollow/BUILD.md#changing-the-mount)), and the next is printed.

**It does not start until a policy has been cleared for this robot in simulation.** The answer is one file, `robot/soduck/data/walk_gate.json`: the policy, its contract and the parts it was tried on by their checksums, each command with its time, and the limits that its simulation gives for the tilt, the arm's lag, the time at the torque limit, the servos' delay and the stop. Without the file, with a part of it missing, or with another policy on the Pi, the command stops before anything moves. The file there is of 2026-12-27: the owner's policy file, walked by the whole program in the [simulation](spikes/walking/REPORT.md#the-whole-program) on the parts of that day. A change of the policy file or of the parts means a new one ([how](spikes/walking/REPORT.md#another-policy-file)). It gives the simulation's word and no more. The other entry conditions of [BUILD_PLAN](BUILD_PLAN.md#8-bring-up) stage 5 wait on no one, and nothing is sent in for them. The command holds stage 3's delay against the file's limit. Before the policy first has the legs, it runs for three seconds on what this robot's own sensors read, on the floor with the legs held, and nothing it asks for is sent: an answer that is missing, is no number or leaves the legs' posture altogether stops the stage. Stale readings, a silent servo and the stop are run through the same program on the simulated bus ([robot/tests](robot/tests)), and the arm's centre of mass, which the policy is told, is the simulation's to a hundredth of a millimetre ([test](hollow/tests/test_arm_com.py)).

The policy file and its contract are the owner's and not in this repository. The command finds them by the policy's checksum anywhere in the PC's home folder, and sends them along.

Then, in order:

1. The policy file on the Duck, by its checksum, with its contract and its clearance; the delay from stage 3 against the policy's limit.
2. The legs go to the walking stance while the robot hangs on its stand, as in stage 3. Then it is lifted off and set down on the board on the mat. Then a stand by the policy, ten seconds. In the simulation this policy stands and walks **leaning 15° to the left**. That is not a fault.
3. Off the mat, onto the bare floor. **That floor is measured before the robot leaves its stand for the first time,** and the place marked with tape, clear of the mat: on a slope the robot can fall before its first step: in the simulation 12 times in 120 on 4° and 42 times in 120 on 6°. Stage 4's board is laid on it and the angle gauge on the board. The gauge is set to zero and turned end for end, and then shows twice the slope: 2° at the most, along the walk and across it, so 1° of slope, or 17 mm over a metre. No sill and no cable in the way. The robot is lifted from the board straight to that place, and stands there on held legs while the mat is taken up.
4. Slow walks with the arm in the carry posture and the jaw open and empty (DESIGN 7.8), one for each cleared command, each with its stop. The stick is pushed well over in that direction alone, not against its rim; less than about 80 % of the way does not count as walked, because the simulation's limits come from no slower walk. The cleared policy also stands still on a small command: sideways it walks from about three quarters of the stick's way, forward and back from about two thirds. Not with the arm parked: park is not proven clear of the moving legs ([spikes/handoff](spikes/handoff/REPORT.md)).
5. From Walk to Arm and back, on the floor: the arm reaches to three stored places without load, with nobody near it. The legs first move from the lean to the level hub, at 6°/s, and in the simulation the feet slide by up to 9 mm as they do.
6. Parked, back on the stand, off.
7. A look at the neck mount, which the command asks for: from behind, the opening that the shoulder servo went in through, above all its two upper corners ([picture](hollow/mount_look.png)), and the edge above the servo. Each step rocks the arm sideways, and in the simulation that uses up the mount's design life within about six hours of walking, or one hour on the worst robot tried, by a cautious curve for printed PLA. A white line or a crack: the robot does not walk on, the second mount goes in ([how](hollow/BUILD.md#changing-the-mount)), and the second plate is printed again. Then the bar over that opening is pressed with a thumb, a fingernail across each corner, since a crack there is closed at rest: nothing may move. Last the mount is rocked gently by hand: it may give, but not knock, or the brackets, their screws and the four neck screws are looked at before any other walk. Then the forearm link and the shoulder part above the mount, which walking tires too: from the front and above, the short wall between the two arms of the link's fork, at the round end on the elbow servo's horn; from the front and below, the lower arm's inner side and the foot of its cable clip; from behind and below, where that arm leaves the round end; and from the right into the round end's holes. The paint lines there are whole. Then the two inner corners where the arms of the link's fork meet the servo's holder, the lower one while a thumb pushes the end of the lower arm towards the servo, and the shoulder part from above and behind, at the flat top of its upper round end, round the screws into the shoulder yaw servo's horn, with the paint line in front of their wells. A crack or a white line: that part is changed before any other walk ([how](hollow/BUILD.md#changing-the-forearm-link-and-the-shoulder-part)). A stage 5 that stopped after its walks begins with this look the next time. The same look belongs before every later walk, after the first three minutes on a new part and then after every five, and to its end ([maintenance](MAINTENANCE.md#inspection)).

| Reading, for each | Pass |
| --- | --- |
| The trunk's tilt; each arm joint behind its target; its time at the torque limit | The file's limits. The tilt may be half way from the file's to the 35° of a fall: more sway than in the simulation is said, and has no fault that a hand could find. For a joint 2° more, or 1° more than stiff new gears can hold it off by their friction (up to 3° at the elbow); from 1° less on it is said, for gears with play trail like that. The tilt is worked out from the gyro and the accelerometer together: the accelerometer alone reads the steps as tilt |
| While the stick was over far enough: how long the legs stood still; how often each foot left the floor; how fast the trunk turned to and fro about each axis; in a turn, how far it turned that way | At most 2 s; at least three times in four seconds; at least 0.05 rad/s, or an axis of the gyro is dead; at least 12° a second (all call). It has to walk, not only be told to. Nothing on the robot sees where it goes, or that it steps on its spot: the person behind it does, and is asked after each straight walk whether it went that way by the length of its foot |
| After the stand and each walk: every leg servo's torque, and each leg joint whose goal swings by 6° or more in a second | On; and in every second the joint itself moved by 6 % of that at least (call): sound joints with the stiffest gears tried moved by 10 % in simulation, and one that stands still reads up to 3 %. Only a walk with all its readings inside is kept, and it is not asked for again if the stage stops later |
| Standing on the policy: by how much a leg joint moves to and fro | No limit, a hint. The gears' play shows in it: 1.4° with 1° of play in [simulation](spikes/walking/REPORT.md#servos-with-play-in-their-gears), 2.6° with 2°. From 2° on the command names the servo |
| The time to stand still after the sticks are let go, seen standing still for half a second | The file's limit |
| The legs' servos against the arm's, by their own voltage readings, over each walk. The arm's lead leaves the supply before the board's two tails, so what the legs lose beyond it they lose in their own feed; hanging at stage 3 they draw nothing. And each leg servo against its twin in the other leg: one plug that gives way moves the mean by a tenth | 0.6 V lower at the most (call): some 0.3 V along sound cables, 1.5 with half an ohm in a joint. One servo 0.8 V lower than its twin at the most (call) |
| The loop's period, 95th and 99th percentile; and its longest wait for a cycle | 25 ms, 40 ms; 0.1 s (call) |
| In the ten-second stand, and again where the robot stops after each walk: how far each sole reads off level, nose up or down, and the two against each other; and how far the floor under both slopes | At most 4.5°, and 4°; the floor 3.5° ([why](spikes/walking/floor.txt)). The two against each other within 2° (call) of what stage 3 read, at the stand, after each walk and after the reach, or a leg's horn has slipped: then stage 3 is run again. From 1° on, or beyond those limits, they are read once more on another spot first, for a foot on the cord reads alike. It shows a horn that slips nose up or down in one leg. Both legs alike, or a hip sideways or in yaw, does not show there; a hip that has slipped sideways by some 3° or more stops the change to Arm; the program asks for two more seconds of walking to another spot, and if it stops there too, stage 3 is run again ([what the simulation walks on](spikes/walking/REPORT.md#what-the-program-does-differently-now)). More is a leg's zero that is off, and the program does not walk then |
| Every servo, every cycle | Answered. At most one cycle in a hundred (call) needs a second question, and at most three in a thousand need it for most servos at once. If one leg's servo falls silent in a walk, the robot steps on for three seconds and the command says to take hold of it: in the simulation a stop at once fells it before a hand is there, and the stop that ends the steps fells it if nobody holds it |
| The IMU | No gap longer than 0.1 s; the program's own watch stops the walk, and only A starts it again |

Moving between carry postures while walking waits for decision 3. Between the steps the stop rules above apply as always: a slip, an unexpected contact or a loss of balance is the operator's stop.

## Stage 6: the floor pickup

With the legs held and the policy off, gated by the study's checks and DESIGN 7.8. The stored study motion follows the [21 mm far-face approach](spikes/accuracy/REPORT.md). The clearance below 0.05 mm belongs to the earlier viewer clip. The [path search](spikes/stored_motions/REPORT.md) omits the held cube. Sideways placement error and physical clearance remain unverified.

Before the jaw closes, the program reads the joints at rest and solves the arm again, so that the tool is where the model has it; each corrected posture passes the guard, or the pickup stops ([robot/README.md](robot/README.md#the-pickups-correction)).

| Step | Reading | Pass |
| --- | --- | --- |
| On the mat and the board as at stage 4, set down on the template in the study's stance | The feet's places | Within 2 mm and 1° |
| The pickup of a 20 mm cube from its square, five times (call) | The correction; the jaw on the cube; the legs | Corrected each time; the jaw stopped between 1.7° and 5° open by the cube, at the floor and again at the hub, so the cube is held and not lost on the way. The legs within 5° of their goals, no sole off the floor for longer than 0.1 s, the trunk at most 3° from where its legs have it (call). A yes that the cube is held and that nothing else was touched |

No stage comes after this one to read the soles again. In simulation an ankle that slips by 3.5° in a pickup stops the stage, and one that slips by 2.5° does not. The program finds it at the next walk, for it reads the soles each time the robot has stood on the policy.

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
| 7.11 Parity | The IMU's frame and the foot switches, read through upstream's own classes | Stage 1 |
| 7.12 The Duck as it is | The capture; the legs' registers; the legs' zeros | Stages 1 and 3 |
