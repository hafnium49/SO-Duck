# The SO-Duck bring-up checklist

**Nothing in this checklist has been run.** The SO-Duck does not exist yet. This is the checklist of [DESIGN.md](DESIGN.md) package 7.8, written before the hardware, as [BUILD_PLAN.md](BUILD_PLAN.md) section 4 asks. It covers the stages of BUILD_PLAN section 8, in the same order.

Some limits cannot be known yet: they come from the power budget, from the servos' own settings, or from what an earlier stage measures. Each such limit is written as **[set by …]**, naming the step that supplies it. A stage does not start while any of its own limits is still open. Fill each in, with its source, before the stage starts.

## Rules for every stage

- **Entry.** A stage starts only after the one before has passed and its record is filed. A result with the robot supported does not count as unsupported.
- **The stop.**
  - In stage 2 the arm runs from the follower arm's own supply. A switch within reach on that supply is the stop.
  - From stage 3 on, the stop is the independent switch or relay of decision 9, in the servos' supply. It does not depend on the Pi.
  - Cutting the power drops the arm from wherever it is. Whenever the stop may be used, hands stay clear of the arm and the robot is held by its stand or tether.
- **Hands.** No wiring is changed and no connector is pulled on the robot while it is powered. The one powered unplugging test is in stage 2, on the bench supply, with the arm off the robot.
- **Lifting the robot.** Lift it by the body with both hands, never by the arm: the arm is not a handle and the head is gone. Where exactly the hands go is fixed in stage 1, from the body as converted, and written here. Until then, the model's places are the working assumption ([spike](spikes/handling/REPORT.md)):
  - **To lift and carry it**, with the arm parked and the legs still: both hands on the upper half of the sides, 20 to 60 mm behind the arm's mount, over the centre of mass. That keeps them 54 mm from the parked arm. The hip assemblies sit just inside the sides there, so the legs must not move while the hands are there. Never lift from above on the left, where the parked arm overhangs by up to 97 mm.
  - **To change stance**, when the legs move with the robot lifted: hold it at the tail, on the upper half of the sides over the rearmost 40 mm. That is at least 33 mm from the legs in every stored stance and 38 mm from the arm.
- **Power-off.** In normal use, the arm is parked before the main power switch is touched. Shutdown from the gamepad or the command line parks first.
- **What the arm does when the robot falls.** It must be decided before stage 4. Two options:
  1. The arm holds its posture at a lowered torque limit, so that an impact back-drives the joints rather than stripping gears.
  2. The arm goes limp.

  Either way no new motion starts, and the operator uses the stop. The choice is the owner's, from the arm's servo settings found in stage 2.

  **Working assumption until then: option 1**, from simulation ([spike](spikes/falls/REPORT.md)):
  - **Limp is the worst option.** In falls in four directions from the walking and the reaching stance, a limp arm swings up to twice as fast before it lands. It puts the largest torque through the gears in 7 or 8 of the 8 falls.
  - **The lowered limit barely changes the impact.** Most of the impact is the rotor being stopped, which no motor setting changes. The lowered limit stops the arm pushing at full torque while the robot lies on it.
  - **The program's side.** When the trunk has tilted 35°, the walking policy stops, the legs and the arm hold where they are, and every arm servo's `Torque_Limit` drops to 15 %. The 35° and 15 % are assumed figures.
- **After any fall.** Every option puts several times the stall torque through the arm's gears, and no figure for their strength is known. So a fall stops the stage. The robot is lifted, and each arm servo then gets stage 2's step test and is listened to for a gear sound, and each joint's backlash is checked by hand with the servo off. Only then does the stage go on.
- **Stop rules for every powered stage.** Any one of these stops the stage and is recorded:
  - a servo's temperature within **10 °C of its own protection limit**, the limit read from each servo in the arm's preparation (the program's temperature watch, [WIRING.md](WIRING.md));
  - battery voltage below **6.6 V at the bus**, 3.3 V a cell, as the median of the servos' readings ([WIRING.md](WIRING.md)'s second threshold);
  - a joint's position error above **[set by stage 2's measurements]**;
  - an arm servo at its torque limit for longer than **[set by stage 2's measurements; in stage 2 itself, any sustained time at the limit]**;
  - any contact that was not planned;
  - a servo that does not answer, or one that lets go by itself;
  - an IMU fault, or the gamepad link lost while anything moves;
  - a smell, smoke, or a sound from a gear.

## Before the conversion: the Duck as it is

BUILD_PLAN section 2. Nothing is changed before this record exists. Commands on the Duck are single ssh commands, never an interactive login, which starts the walking program.

| Record | Pass |
| --- | --- |
| Copies of the SD card, `~/duck_config.json` and the IMU's calibration file | All three copied and readable on another machine |
| The capture of [`duck_capture.py`](spikes/ready-to-build/duck_capture.py), with and without `--bus` | Written and read before it is passed on |
| The sheet: cells, protection board, regulator, servo board, which port carries which chain; photographs of the inside of the body | Filled in |
| The IMU board: held down; the BNO055 reports no system error | Both true |
| Walking as it is: loop overruns, battery voltage, drift over a measured distance, servo and Pi temperatures | Recorded. This is what stage 5 is compared with. |
| The bus as it is: [`bus_probe.py`](spikes/bus_timing/bus_probe.py) with `--preset duck14 --sweep`, then with `--backend raw --registers`, the walking program stopped | Both files written; each leg servo's return delay read |
| The legs' calibration: the offset and limit registers of all fourteen leg servos, read before anything is written | Read and recorded. Calibrate only if nothing is there, and then record the walk again. |
| The whole Duck's weight | Weighed |

## Stage 1: the Pi in the body

Nothing is powered but the Pi. The robot is on its stand.

| Step | Reading | Pass |
| --- | --- | --- |
| Install the program beside the seller's copy; switch off the automatic login and the line in `~/.bashrc` that starts the old program | What starts at boot | Nothing moves at boot; the program starts idle |
| The program's start checks: policy file, gait file, the IMU's calibration file where the program loads it, I2C on, servo board present | One message per check | Every check reports. Missing servos are expected here and are reported, not fatal. |
| Peak memory of the program, idle and replaying recorded observations | MB | Fits in 512 MB with margin |
| The Pi's temperature in the closed body, idle and during replay, and the throttling flag | °C, flag | No throttling (the Pi has reached 82 °C in the Duck as it is) |
| The 5 V supply at the Pi under load, and the current drawn from it | V, A | At or above 4.75 V, the under-voltage flag never set, and the current within the regulator's rating ([WIRING.md](WIRING.md)'s 5 V budget) |
| Gamepad: pairing and `identify` | Every control's index | Matches the mapping table, or the table is corrected |
| Rumble and, if a speaker is fitted, sound | Which channels exist | Written on the operator's card |
| **The lost link**: switch the controller off; take it out of range; and hold a stick still, to see whether a frozen link can be told from a steady stick | How each shows through pygame, and the time to detect it | Detected within 0.3 s (DESIGN 7.10), or the measured time is stated and the walking speed limited to suit it |
| Sticks centred: after a lost link, nothing resumes until both sticks are centred and A is pressed; triggers count only after each has been seen at rest | Program log | Both rules hold |
| The IMU: status at start, its frame (upstream's `imu_server.py` and `imu_client.py`), and the watch for all-zero or frozen readings, tested by injecting such readings in software (not by unplugging anything) | Frame signs; watch output | Frame correct; the watch fires; with a dead IMU the program refuses to walk |
| Calibrate the IMU if it needs it, now, with the head off and the arm not yet on | Calibration status | Calibrated, or kept as it was |
| The foot switches (`fc_test.py`) | Each switch | Both read correctly |
| Where the hands go to lift the converted robot, and where the sling and the tether hold it: the rules' places from the model, checked on the body (a grip, an edge for each line) | Photographs | Confirmed or corrected in the rules above and in stages 3 to 5 |

## The arm, prepared off the robot

On the follower arm's own bus board and supply, never on the Duck's bus, one servo at a time. Its switch is within reach.

| Step | Reading | Pass |
| --- | --- | --- |
| Read every setting of the servo before writing anything, including offsets, limits and the protection registers | The full register dump, filed | Read |
| Set the ID: shoulder yaw 40, shoulder pitch 41, elbow 42, forearm roll 43, wrist flex 44, wrist roll 45, gripper 46 | ID | Answers on its new ID only |
| Clear old offsets and limits, centre at 2048 | Position | 2048 |
| Write the settings table (7.4): P 16, I 0, D 32, LeRobot's three gripper limits, the protection registers set explicitly, the return delay at its minimum, the torque limit from the study's largest static torque for that joint with margin | Read-back | Read-back equals the table, every register |
| Build the arm on the mount, clamped to the bench: `hollow/BUILD.md` steps 2 and 4 to 9, indexing each horn | — | Every step done |

The temperature limit for the stop rules is set here, from the protection limit just read.

## Stage 2: the arm on the bench

The mount is clamped to the bench. Power comes from the follower arm's supply, and its switch within reach is the stop.

| Step | Reading | Pass |
| --- | --- | --- |
| Indexing check with all servos at 2048 | The checks of `hollow/BUILD.md` | Every check within one tooth's table entry |
| Offsets, one joint at a time, the arm supported by hand. Not upstream's `find_soft_offsets.py`, which moves every joint at once | Offset per joint | Stored in `~/duck_config.json` |
| Angle limits written into each servo, worked out from its offset, at the ends of the study's ranges | Read-back | Every stored posture stays 2° inside |
| Direction of each joint against the model's signs, before any limit that is not symmetric | Sign per joint | Matches, or the table is corrected |
| Step test per joint (`record_data.py`), to settle the gains | Response per joint | Gains chosen and the reason written |
| Slow sweep of each joint through its range; watch wrist roll between −117.5° and −115°, where the meshes cross | Load and position error along the sweep | No contact. Any sustained time at the torque limit stops the move. |
| The arm's part of the stored postures, and holding the worst one | Load, position error, temperature after holding | Within the limits written in the arm's preparation |
| **The figures for the saturation stop.** From the sweeps and the stored postures: each servo's load and position error, against the torque limit written into it | Per joint | Written into the stop rules above, with how a real servo's load reading compares with the simulation's torque limit |
| Unplug one servo under power, on the bench supply. This is the one powered test that pulls a connector. | Program log | The program names the servo; the others hold; nothing releases by itself |
| The bus timing of the seven, on the Pi through the follower's board: `bus_probe.py --preset arm7 --sweep`, then `--backend raw --registers` | Cost of one more servo; each return delay | Recorded; `model.py --from-probe` with the record before the conversion predicts the seventeen |
| The guard at its limits: free jogging into each joint limit and into the arm's own links | Refusals | The guard refuses before any contact |

## Mounting the arm on the robot

The battery is disconnected. `hollow/BUILD.md` steps 3 and 10, in the order section 4 of BUILD_PLAN found: the mount into the neck socket (four M2 × 10), the pad glued to the roof, and the arm's chain on its own lead from the servo board, not hung off a leg's chain ([WIRING.md](WIRING.md): through a leg's chain, the drop at the gripper servo is two to three times larger). The rear pair of screws needs the hip yaw servos out, and the front pair the shell off or lifted ([spike](spikes/mount_access/REPORT.md)). After the legs go back in, each leg's zero is checked against the record made before the conversion; nothing walks until it matches.

## Stage 3: the robot hanging, feet off the floor

The robot hangs from a two-line sling ([spike](spikes/handling/REPORT.md)), placed as stage 1 confirmed:
- each line runs from the top edge of a side over the centre of mass (40 mm behind the arm's mount), out at 60° from vertical to a frame's two posts or a spreader bar;
- the lines clear the arm by 37 mm and the legs by 26 mm in every stored posture;
- lines straight up, or nearer vertical than 60°, are crossed by the arm's stored postures;
- a post under the belly is crossed by the legs.

| Step | Reading | Pass |
| --- | --- | --- |
| **First, the independent stop**: with the arm low and hands clear, the switch must cut every servo | Every servo unpowered | All seventeen cut |
| Bus timing: `bus_probe.py --preset soduck17 --sweep --seconds 120 --onnx <policy>`, a read-only probe of all seventeen servos at 50 Hz, in the pattern the program uses | Loop time distribution, missed answers | No missed answer in the 120 s; the 99th percentile of loop plus modelled write at or below 15 ms; the median within 2 ms of `model.py --from-probe`'s prediction. Otherwise, in this order: return delays at their minimum (7.4), the combined read (7.5), and last the second bus of section 4 |
| Voltage at the gripper servo against the board, with the arm holding target 66 (its heaviest covered posture) with 100 g and the gripper squeezing | V | Drop at most 0.5 V. More, and the arm's own lead is made heavier ([WIRING.md](WIRING.md)). |
| Stored postures, from the hub and back | Position error, load | Within the limits; no contact |
| Free jogging near the body | Refusals | The guard refuses before any contact |
| Mode switches: Walk, Arm, Park and back, with the legs unloaded | Program log | Each switch only where its conditions hold |
| Park and shutdown from the gamepad | — | Parks first, then releases torque with the finger on the pad, then halts |
| The battery watch reads the voltage once a second | Readings | Matches a meter |
| Record what stage 5 needs: zeros and signs of every joint as built, timestamped telemetry with command against actual, foot contacts, the servos' limits, and the loop's latency | Files | Filed |

## Stage 4: standing on the floor, on a tether

The tether is one line from the top of the tail, leading up and back at 45° to 60° from vertical, slack while the robot stands. It clears the arm by 30 to 43 mm in every stored posture and the legs by 121 mm ([spike](spikes/handling/REPORT.md)).

| Step | Reading | Pass |
| --- | --- | --- |
| Set down on the floor template in the study's stance; reaching, starting with the postures with the largest support margin | Position error, foot switches, load | Both feet stay planted; no contact; errors within the limits |
| The walking set from its hub, the robot placed by hand at the walking stance | The same | The same |
| The feet's tolerance for reaching after walking (7.6) | How far the feet sit from the walking set's anchors | The program refuses to reach outside the tolerance |
| Recording, as in stage 3 | Files | Filed |

The rule for what the arm does when the robot falls is decided before this stage starts. Until the owner decides, it is option 1 (the rules above).

## Stage 5: walking on a tether

The tether is stage 4's, held behind the robot as it walks.

Entered only when every entry condition of BUILD_PLAN stage 5 holds: section 10's items settled; the as-built masses checked in the walking repository; recorded inputs replayed offline with stale-data handling and the stop path verified; the arm's centre of mass on the robot agreeing with the simulation's; and the walking repository's transfer tests repeated with the measured values, latency among them.

Then, in order:

1. A supported stand.
2. A stop and unload check.
3. A slow walk with the arm parked and the jaw empty.
4. Slow arm motion, without load.
5. Moving between carry postures while walking, only as decision 3 allows.
6. The switch from Walk to Arm and back, on the floor.

**Progression stops** on a slip, an unexpected contact, a servo at its limit as defined above, a dropout of telemetry, or a loss of balance. Each step is compared with the record of the Duck as it was.

## Stage 6: the floor pickup

With the legs held and the policy off, gated by the study's checks and DESIGN 7.8. The pickup approaches the cube with clearance, not with the study's clip, which passes it with under 0.05 mm.

| Step | Reading | Pass |
| --- | --- | --- |
| The pickup, repeated | Tool-point error against the accuracy budget, contacts | The cube is lifted with no contact other than the planned one |

Walking with a load is a separate gate. It waits until the walking repository has cleared a load.

## Where each design package's hardware checks are

| Package | Confirmed on hardware | Where |
| --- | --- | --- |
| 7.1 Mechanics | The seat's fit; the order of shell, mount and arm | BUILD_PLAN section 3; mounting the arm |
| 7.2 Cables | Where the head's cables entered the trunk; the cable route | The record of the Duck; mounting the arm |
| 7.3 Electrical | Bus timing; voltage drop along the arm; the Pi's place and temperature; the 5 V supply | Stages 3 and 1 |
| 7.4 Servos | The settings table, offsets, limits, gains, protection registers, torque limits; the legs' calibration read first | The arm's preparation; stage 2; the record of the Duck |
| 7.5 Pi software | Start checks, memory, time per cycle, feedback channels, the IMU check, idle at boot, park before power-off, the battery watch | Stages 1 and 3 |
| 7.6 Motion | The feet's tolerance; the park; stored motions and their speeds | Stages 3 and 4 |
| 7.7 Walking | Whether simulation carries over | Stage 5 |
| 7.10 Gamepad | `identify`; rumble; the lost link; centred sticks | Stage 1 |
| 7.11 Parity | The IMU's frame and the foot switches by upstream's scripts | Stage 1 |
| 7.12 The Duck as it is | The capture and the sheet | The record of the Duck |
