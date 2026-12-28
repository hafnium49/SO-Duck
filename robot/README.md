# robot/: the SO-Duck's program

No SO-Duck has been built. Everything here is tested against a simulated servo bus and simulated controls, never against hardware. Bring-up ([BRINGUP.md](../BRINGUP.md)) is where it first meets servos.

This is the program of [BUILD_PLAN.md](../BUILD_PLAN.md) section 5 and [DESIGN.md](../DESIGN.md) 7.5, 7.6 and 7.10. It came in three parts:

- **Part 1:** the servo protocol and bus, the hardware layer with upstream's interface, a simulated bus, stored-motion playback, the gamepad driver, the modes and their switches, and the watches.
- **Part 2:** the arm's guard and free control (from `spikes/ik_guard`), two stances with their own stored sets, the jaw's ranges, the arm's centre of mass for the policy's inputs, the main loop, the command line and the tools, and the install steps for the Pi ([INSTALL.md](INSTALL.md)).
- **Part 3:** the walking script and the fork it runs in, telemetry of command against actual, and the latency it gives.

Each is tested without hardware. The stored motions themselves (`soduck/data/motions.json`) come from the stored-motion search of DESIGN 7.6, [`spikes/stored_motions`](../spikes/stored_motions/README.md), run in full on 2026-12-10 ([report](../spikes/stored_motions/REPORT.md)). Without the file, or with a file in which a stance states no feet tolerance, `run` stops at start and says so.

## Layout

| File | What it does |
| --- | --- |
| `soduck/feetech.py` | The STS3215 protocol: packets, checksums, sync read and write, the register table (LeRobot v0.3.3's, with its sign bits), and the state read of 8 bytes from address 56. |
| `soduck/bus.py` | One serial bus. A read waits for the answers' bytes plus a margin (milliseconds, not rustypot's 1 s), and names any servo that did not answer. |
| `soduck/simbus.py` | A fake serial port in front of simulated servos: register files, the EEPROM lock (a locked write takes effect but is not saved), motion at the no-load speed and with a servo's own lag (its damping over its stiffness), sag under load by the P gain's stiffness, the overload let-go, a mute servo, and the wire time. |
| `soduck/config.py` | IDs, joint order, arm limits and gains, protection settings. |
| `soduck/hwi.py` | Upstream's HWI interface for 17 servos: the legs as upstream sees them, head joints that report their targets, and the arm read in the same transaction. Offsets and the arm's signs come from `duck_config.json`. |
| `soduck/motions.py` | Stored motions as paths of 16 joints (10 legs, 6 arm), timed so no joint exceeds the speed and acceleration limits, played without jumps, with the jaw's range or its own path. The player slows to a stop instead of stopping dead. |
| `soduck/gamepad.py` | The four layers of DESIGN 7.10: device (pygame, with rumble), conditioning, intents, link watch. `identify` prints each control's index. |
| `soduck/modes.py` | Idle, Walk, Arm and Park, two stances, free control and every switch between them, as a pure state machine. |
| `soduck/watches.py` | Battery, temperature, saturation and lag, a servo letting go, a dead or frozen IMU. |
| `tools/read_record.py` | What the record of a stage says, for the session that a STOP is brought to |
| `soduck/guard.py`, `data/guard_data.json` | The guard and jog solver of `spikes/ik_guard`, with one addition: the acceleration limit while jogging. |
| `soduck/arm.py` | Free control around the jog solver, its way back, and where the feet are (which stance, and how far from a hub). |
| `soduck/com.py` | The arm's centre of mass, and the four head-command inputs as the policy's contract says (zeros for the public policy). |
| `soduck/policy.py`, `data/contracts`, `data/cleared` | What the program must know of a policy file before it runs it: its contract and its clearance from the [walking simulation](../spikes/walking/REPORT.md). Without both it is refused. |
| `soduck/library.py` | Loads `data/motions.json`: each stance's hub, park, motions with their jaw ranges or the pickup's jaw path, its feet tolerance, and the motions between the hubs. |
| `soduck/commands.py` | Every action as a typed command, through the same mode machine. |
| `soduck/controller.py` | One cycle: read, gamepad and terminal, status, modes, watches, writes, and the Step for the walking script. The start checks. |
| `soduck/walk.py` | The walking script: upstream's `v2_rl_walk_mujoco.py` at `c1876c5`, checked and unchanged, with this hardware layer and the controller around it, and the changes the policy's contract asks for. |
| `fork/soduck_walk.py` | The one file the fork adds to upstream's `scripts/`: it runs `soduck/walk.py` on that folder's script. |
| `soduck/cli.py` | `python -m soduck stage` (one bring-up stage), `prepare`, `legs`, `offsets`, `limits`, `figures`, `identify`, `check`, `dump`, `setup` (one arm servo), `status`, `on`, `off`, `step`, `run` (the arm without the policy, or `--sim`), and `hours` and `inspected` (MAINTENANCE.md's count and summary). |
| `soduck/upkeep.py` | The hours walked between inspections and what those runs showed, in `~/soduck_hours.json`, and the start-up message that one is due (MAINTENANCE.md). |
| `soduck/settle.py` | The arm where its targets say it is: gravity's sag taken out of the goals, and the pickup solved again for what the joints read ([below](#the-pickups-correction)). |
| `soduck/armprep.py` | The arm's servos prepared: `prepare`, `legs`, `offsets`, `limits` and `figures` ([below](#the-arm-servos-settings)). |
| `soduck/stage.py`, `drive.py`, `stage_pi.py`, `stage_arm.py`, `stage_robot.py` | The six bring-up stages: one command for each, with a prompt for each step by hand, a limit for each reading, and PASS or STOP ([BRINGUP.md](../BRINGUP.md#how-a-stage-is-run)). |
| `soduck/boot.py` | The seller's program at boot, switched off, and shown to be off after a restart. |
| `soduck/handover.py` | Stage 2 runs on the owner's PC: what it needs from the Pi, and what the Pi takes over from it before stage 3. |
| `stage.sh`, `duck_ssh.sh` | The stages from the owner's PC: the card copied, the program put on the Pi, the stage run, its record fetched. Stage 2 and the servos' preparation run on the PC itself. |
| `soduck/servotools.py` | Upstream's servo scripts for seventeen servos: `status` (check_voltage.py, and every servo's offset, limits, gains and torque state), `on` and `off` (turn_on.py, turn_off.py), and `step`, stage 2's step test of one arm servo (record_data.py). |
| [`OPERATOR.md`](OPERATOR.md) | The operator's card: the controls by mode, the commands, and every message with what to do. `tests/test_operator.py` fails if the program says a message the card lacks. |
| `tools/speed_check.py` | The reason for the speed limits, below. |
| `tools/export_mount.py` | `data/mount.json`, the mount's mass and centre, from the final model. |
| `tools/check_stance.py` | Where a simulated stop leaves the feet, beside the walking hub that is shipped. |
| `soduck/bench.py` | Stage 2 by hand (`run --bench-study-fixture`): the arm alone, the legs held at the study's hub. |
| `tools/torque_limits.py` | Each arm servo's torque limit from the static torques of the stored postures (`data/torque_limits.json`). |
| `tools/export_motions.py` | Turns the search's `stored.json` into `data/motions.json`, and refuses a quick run's file. |
| `tools/saturation.py` | The saturation stop's figures, predicted from a model of the servo over the stored postures (`data/saturation.json`). |
| `tools/compare_legs.py` | The ten leg goals of the seller's, upstream's and the fork's walking programs on the same recorded observations (DESIGN 7.5). |
| `tools/make_fork.py` | The fork, on a branch of a local clone of upstream's runtime: `c1876c5` plus `scripts/soduck_walk.py`. It never pushes. |
| `tools/latency.py` | From a recording: each joint's whole delay, goal against reading; what is left of the arm joints' once a sound servo's lag, its friction and its sag are taken out; and the loop's and bus's timing (section 10's action delay). |
| `tests/` | `python -m pytest robot/tests` needs what [requirements-test.txt](requirements-test.txt) names. With `SODUCK_UPSTREAM_RUNTIME` naming a clone of upstream's runtime, the tests that run upstream's own walking script run too (CI clones it). |

## Decisions and their sources

**The bus** (spikes/bus_timing). Return delay 0 on every servo, so a read of all 17 takes about 2.6 ms of wire time instead of 11 ms. One sync read of 8 bytes from address 56 gives position, speed, load, voltage and temperature together. A missing servo costs milliseconds and is named. A missing leg servo makes the read return None, which upstream's walking loop already handles; a missing arm servo does not stop the legs.

**Speed limits: 30°/s and 60°/s² per joint.** The checks of every stored posture are static: support margin, shoulder load, collisions. They are a fair model only while the arm's inertial forces are small against gravity. At these limits, over 40 random motions between postures within the guard's joint limits, timed as `motions.py` times them and sampled every 2 ms:

- The zero-moment point moves at most 0.81 mm from the centre of mass's ground projection (cart-table model, legs held, centre of mass up to 270 mm above the floor). That is 16 % of the 5 mm support margin every stored posture keeps.
- The dynamic torque on the shoulder pitch servo is at most 0.021 N·m, 2.4 % of the 0.864 N·m load limit the study uses.
- Stopped halfway with B, as the player stops (below): 1.40 mm, 28 % of the margin, and 0.024 N·m.

The arm weighs 0.566 kg of the robot's 2.183 kg in the model. The links are point masses, so their own rotational inertia is left out; it would have to be several times larger than the point-mass figure to matter. The shift grows with acceleration, so doubling the limits would take about a third of the margin. `python robot/tools/speed_check.py` gives these figures.

**The reaches, the parks and free control turn no joint faster than 12°/s.** That is not for the arm but for the legs, which the figures above take as rigid. They give way under the reaching arm, and the trim of their goals (`soduck/settle.py`) follows with a time constant of 0.7 s. In the [walking simulation](../spikes/walking/REPORT.md#reaching) the trunk leans about half as far at 12°/s as at 30°/s, and fewer reaches tip the robot over. For the same reason free control keeps 34 mm of support to the front edge of the soles and 16 mm to the other sides, where the guard's rule is 5, and starts only where the legs lean the trunk by 10° at most: at a hub, not at a far reach ([why](../spikes/walking/REPORT.md#free-control)). One exception: where the program holds the arm off every checked way back, a jog is the only way out but the stop, which drops the arm. There free control starts at any lean, and where it has less support than that it keeps what it starts with. A minute of random jogs there still tipped some of the simulated robots over, so the operator holds the robot by its body. On stage 2's stand, and for stage 3's jogs up to the guard's limits, it keeps the guard's 5 mm: there the stand carries the robot.

**No dead stops.** A stop within one 20 ms cycle from 30°/s would be 25 times the acceleration limit, and the limit is there for balance. So:

- B, and a lost link, slow a stored motion to a stop along its own path. The rate falls to zero over 2v / 60°/s² for the speed v it has, which adds at most half the limit. After a lost link, A resumes it. Without the link a motion paused so stays where it is at a critical battery too, and says so. With the link back, a critical battery stops a motion on its way out along its path and parks the arm, and one on its way home goes on. A paused one says so and waits for A or for Y held. B still ends any motion, and the park follows 10 s later. After B or a watch's trip the program remembers the motion: A in stored motions, Walk and Park go back to the hub along it, and a park stopped so goes on to the pad at the next Park (an unpark, back to the pad). Back from after the pickup's grasp is the pickup's own way back, the jaw held on the cube as the search checked it. A way back that ends at the carry posture with the legs off the hub goes no further than the settle allows, and never into Walk. Park pressed while B still slows the arm waits until it holds.
- A watch's trip (a servo too hot, at its torque limit, lagging, silent or letting go) holds the arm where it is at once, since the arm may no longer follow its path. The hold is taken from the reading once, when a trip first stops a moving arm, or the arm in free control, where a jog's goal may run ahead of an arm that is blocked. The legs of a robot on its feet are held where they were last sent: one that has given way would give way as far again from its reading. A trip is sent every cycle while it lasts, and the let-go check trips once a second, so later trips, and B at rest, keep that hold until the arm moves again: a hold that followed the readings would sag with a weak joint. A stick held into a refusal does not count as moving. If a servo is silent as the trip comes, the hold is the pose last sent, never an older hold the arm has left. A trip holds the jaw where it was last sent: in free control the guard's angle, not the one asked for, and while a park waits for the jaw, the closing one. RB from free control into stored motions, or a typed `stored`, keeps the jaw where the guard left it, or in the hub's range at the hub, since only free control's guard checks the jaw away from a stored path. Free control hands over at rest: its way back along the jog is kept as a path, A and Park retrace each jog, the latest first, and when free control comes back it starts from where the arm and the jaw then are, never from its old speed or jaw. A trip hands over the same way. A lost link holds the jaw where it was last sent, and a set-down between the stances keeps the move's jaw range. The jaw keeps to the range of the path the arm stopped on, as after B.
- Free control brakes too. A joint slows before a limit (the wrist-roll band is one). A step is taken only if the arm could still brake to a stop on postures the guard accepts. A refused step brakes along the last one when that is clear. Where it is not, the goal stops within one cycle: so do about one in six straight jogs from the two hubs that end at a refusal. The simulated jogs have these stops in them. Letting go of the stick brakes where the arm is, and so does Park, or the park of a critical battery, in the middle of a jog. A typed jog ends with whatever ends or refuses a jog, and does not go on afterwards. Over 1500 cycles of random sticks no joint exceeded its limits.

**Gamepad.** Upstream's indices, signs, trigger threshold, walking ranges and 20 Hz thread, with four additions: a dead zone of 0.08, press-on-release for A and Y (each also has a meaning when held for a second), triggers that count only after being seen at rest (some drivers report a trigger as half pulled until it is first moved), and the link watch. A lost link is no fresh sample for 0.3 s; it zeroes the walking command, holds the legs once the robot stands, and holds a moving arm. Centred sticks and A restore it. That A only brings the link back; what was paused goes on with the next one.

A stick against its rim reads one value with the link and without. There the walking speed is lowered by what stage 1 found the system to take to report a lost gamepad (`rim_share`).

**Modes.** As the module's docstring lists them. Four points are worth knowing before reading the code:

- Every stored posture moves the legs too, because the study solves legs and arm together with the feet planted. Stored motions are therefore paths of 16 joints.
- From Walk to Arm the robot settles from where the policy stopped to the hub, at 6°/s: the trunk rights itself by 15° on legs that give way, and at 30°/s it swung on and fell in the [walking simulation](../spikes/walking/REPORT.md#the-whole-program) with readings and goals 20 ms late. The feet tolerance of DESIGN 7.6 is what covers that settle; bring-up confirms it. A settle goes to the hub of the stance the feet read, the one the search checked it for. If the set in use is the other stance's, the program changes to the read stance's set and says so; a selected target that the set does not have is named at the next A, before anything moves.
- Parking uses the stored path when the joints are near its start or end. Otherwise the program holds the measured leg angles and checks the closed-jaw park at those angles with all eleven [equipment cases](../spikes/handoff/REPORT.md). It refuses a substituted path below 12 mm of simulated static support, and goes to the hub first. At the study's stance the parked arm needs the legs that its stored park ends with: they lean the trunk forward. On the pad, with both feet in the air, the program brings the legs there before the arm leaves it.
- The jaw is closed from the start of a park until the arm is back at the hub.
  - The study checked the park path with the jaw closed, and at the pad a jaw opened by 10° to 75° runs into the shoulder mount ([hand-off spike](../spikes/handoff/REPORT.md)).
  - So parking closes the jaw (from Walk, once standing still) and starts the path only when the jaw's servo reads it closed, at most 1.7° open: half way to the 3.3° of the 20 mm cube. With something in the gripper the park waits, and B cancels it.
  - A start in Park needs the jaw read closed. `Status.jaw` carries that reading.
  - Every stored motion carries the jaw's range it was checked over, for the path and for its two ends (`library.py`). The jaw command is held inside it. A motion starts only when the jaw reads inside its start range, within 3°, or 1.7° where the range ends at closed: otherwise the start waits and B cancels it. A park motion with no range of its own gets the closed jaw.
- Two stances, each with its own set and hub (DESIGN 7.6). The set in use follows the stance the legs are in whenever the arm rests at a hub. The legs move from one hub to the other only with the robot lifted (both foot switches open). The legs stop where they are if the robot is set down during the move. A move stopped before its end, by B, a watch or a set-down, goes on or back along its own checked path, again only lifted: `stance` with the other stance's name goes on to that hub; Park, `stance` with this one's name and, in stored motions, A go back to the hub it left. Walk is refused there. On arrival the set is the new hub's, whatever the feet read. After a restart with the legs at neither stance, Start takes the arm on its pad only. Leaving Park then moves the legs first: up to 10° off a hub and with both feet in the air, they go there at 5° a second, the arm still on its pad, and the way off the pad is asked again. Further off it is refused until the legs are set at a hub by hand.
- **The policy stops before the legs are held.** A pause, a lost link or a dead IMU commands zero and leaves the policy on until every leg has stood still for half a second. In the [walking simulation](../spikes/walking/REPORT.md) holding the legs at once made the robot fall in 214 of 480 pauses, and stopping first in none. With a dead IMU the policy is given gravity as the robot last stood and the turning that the stance leg's joints show, and the legs are held after 1.5 s in any case.
- **A leg's servo alone, silent in a walk, does not stop it at once.** The robot steps on slowly for up to ten seconds, until A: in the simulation a stop at once fells it before a hand can be there, and the stop that ends the steps fells it too if no hand is ([report](../spikes/walking/REPORT.md#what-the-program-does-differently-now)).
- **It walks only on soles that read level,** within 4.5° each and 4° of each other, on a floor that slopes by no more than 3.5° as both soles read it, with and without what stage 3 found the IMU's board to lean (`stage_3_up` in the configuration file), and it takes a small twist between them out of the ankles' zeros while it stands. Both are read once it has stood on the policy for two and a half seconds, so a stick held from the start walks off only then, and Y and the park wait for it too. It starts with what stage 3 or 5 found, `soles_untwist_deg` in the configuration file, and what it finds later lasts until it is switched off. The Duck's own `joints_offsets` are never changed.
- **A joint that sags is where its goal is.** The program compares each reading with the goal in force, and takes the goal while every joint is within its figure: 5° for the legs, and for the arm its predicted error at rest and 1° more. A motion then starts from the goals, so nothing jumps. In Arm the sag is taken out as well ([below](#the-pickups-correction)); in Walk it is not.
- Free control (decision 2): the sticks jog the gripper through the guard, and the jaw moves through the same check. The way back is the jog's own path in reverse, the jaw included, then the stored motion's path back.

**The terminal.** Every action is also a typed command (`help` lists them), through the same mode machine and refusals. The controller takes one line a cycle, in the order typed, so a pasted list of commands acts as if typed one by one.

**Setting up an arm servo** (`python -m soduck setup`, BRINGUP.md, the arm's preparation). It refuses unless the servo is alone on the bus. It files every register before writing anything and shows the plan. With `--write` it writes the new ID, clears offsets and limits, writes the settings table unlocked (so it survives a power cycle), centres the servo at 2048 and reads every register back. The Waveshare ST memory table says a write with the lock on takes effect but is not saved, and the simulated servo now does the same. Upstream's start-up relies on this when it lowers P.

### The arm servos' settings

Written by `prepare` (or `setup`), after every register has been read and filed, and read back. The values are in [`soduck/config.py`](soduck/config.py).

| Register | Value | Source |
| --- | --- | --- |
| P, I, D | 16, 0, 32 | LeRobot's SO follower |
| Return delay | 0 | [spikes/bus_timing](../spikes/bus_timing/REPORT.md): at 500 µs seventeen servos do not fit 20 ms |
| `Torque_Limit`, `Max_Torque_Limit` | Per joint | `tools/torque_limits.py` |
| `Max_Temperature_Limit` | 70 °C | Waveshare's ST servo memory table, its standard value |
| `Max_Voltage_Limit` | 9.0 V | This project's: above a full pack's 8.4 V, below a 12 V supply |
| `Min_Voltage_Limit` | 4.0 V | Waveshare's standard value. The program's own limit, 6.6 V, acts first |
| `Unloading_Condition` | 44: overload, current, heat | This project's: not on voltage, because a sag of the battery must not drop the arm |
| `Protection_Current`, `Over_Current_Protection_Time` | 3.25 A for 2 s | Waveshare's standard values |
| `Overload_Torque`, `Protection_Time`, `Protective_Torque` | 80 % for 2 s, then 20 % | Waveshare's standard values |
| The gripper's `Torque_Limit`, `Protection_Current`, `Overload_Torque` | 50 %, 1.6 A, 25 % | LeRobot's SO follower |
| Angle limits | Each joint's range from its offset | Stage 2, `limits` |

The offsets and directions stay in `~/duck_config.json`. The legs keep what the Duck has. Only their return delay is written, by `legs`, after their registers have been filed.

### The pickup's correction

A servo with a P gain alone rests away from its goal: up to 8° at the shoulder pitch in a stored posture. The arm then does not follow the path that was checked, and once it sags by more than 2° it may not start a motion at all. On the simulated bus, at P 16, 27 of the 81 stored motions ended so. `soduck/settle.py` answers in three parts:

- **Everywhere but in Walk,** the goals sent are the targets plus the model's gravity torque over the servo's stiffness, plus a trim that moves each goal until its reading is on the target. The trim is bounded for each joint. A joint still off at its bound is held by something, and that stops the arm. In Walk the servos are plain, as the policy was trained with them.
- **The held legs** get a trim too, without the gravity term: how two planted feet share the load is not known. It is whole where ten joints can move with both soles planted, and held back where one leg works against the other, because there it would answer a zero that is a degree off by lifting a sole's edge. Without it the trunk leans after the arm, by more than the balance has to spare: in the [walking simulation](../spikes/walking/REPORT.md#reaching) the robot tipped over in 45 of 61 and 39 of 62 of the motions then offered at the two stances. It starts from the goals in force when the program takes the legs over, waits until they are stiff, and ends with a fall.
- **In the pickup,** at each rest from the hover over the cube on, the arm is solved again so that the gripper stands where it was stored, seen from the soles as the legs then read. The whole rest of the path, moved by that correction, passes the guard before the arm takes it. Otherwise the pickup stops. The stored path lies just under the shoulder's load limit and 0.3° from its end, so for a corrected posture the guard allows 8 % more load and asks 3 mm of clearance in place of 5, and a joint that would pass its end stays at it. No joint is moved by more than 12°: the forearm's roll and the wrist's roll stand almost in line there, and the gripper rather stays turned by a degree or two. In simulation legs that read up to 1° off then stop one pickup in sixty. If the legs still read otherwise after three rounds, by more than 2.5 mm at the gripper, the pickup stops: they do not keep still.

With simulated sag of arm and legs the gripper then meets the cube within 3.5 mm. Without it the miss is over 12 mm ([`tests/test_settle.py`](tests/test_settle.py)). What no reading shows stays: where the feet stand, the gears' play, the flex of the printed parts (about 0.75 mm), and the zeros' own error, which a hand sets to 0.1° to 0.5°.

**The jaw's closed is not shut.** The program's angles are the model's. At 0, its closed, the tips stand 15.8 mm apart: every stored motion was checked there. The 20 mm cube is met at 3.3°, and the tips touch at −11.4° ([test](../hollow/tests/test_zero_marks.py)). A jaw that a hand has shut counts as closed at a start, and is then opened to 0. A reading of up to 1.7° counts as closed too: half way to the cube, so that a zero that is a degree off neither lets the arm park with a cube nor refuses an empty jaw. Stage 2 checks the zero with a ruler between the tips. So nothing thinner than 15.8 mm is held between the tips.

**The jaw squeezes.** The stored pickup closes the jaw to the angle at which it meets the cube, and a servo that has reached its goal does not push. So once the jaw has closed, its goal goes 2.5° further (call): about 0.4 N·m, 14 % of full duty, below what the gripper's own protection takes for an overload. It stays until the jaw is asked elsewhere.

**Upstream's servo scripts, for seventeen servos** (`soduck/servotools.py`). Upstream's `check_voltage.py`, `turn_on.py`, `turn_off.py` and `record_data.py` address the Duck's fourteen servos, head included, so they cannot run on the converted robot. Their counterparts differ on purpose:

- `on` moves nothing. Upstream's `turn_on` drives the legs to their initial posture at low stiffness. Here each goal is set to where the servo is, torque goes on at low stiffness, and each servo's own P comes back after a second. Going to a posture is the program's work.
- `off` refuses without `--supported`: the arm falls and a standing robot folds.
- `step` steps one arm servo by up to 15° and back, on the follower arm's board. It refuses a step that would leave the joint's range in either direction, since the servo's direction is found only in stage 2. It records position, speed, load and current as fast as the bus allows, and files the record with its rise time, overshoot and final error. Upstream's script steps servo 1 at fixed gains through another library.
- Gains written by `on` go in with the lock on, so they are not saved through a power cycle.

**Torque limits** (`tools/torque_limits.py`). The largest static torque the stored postures ask of each arm joint, with 100 g at the tool, times 2, with a floor of 30 % of stall; the margin and the floor are assumptions that stage 2 checks. For the shoulder pitch, twice its 1.166 N·m exceeds the stall torque, so its limit is the full 1.912 N·m, a margin of 1.6.

**Watches.** The battery thresholds (3.5 V and 3.3 V a cell) are marked as assumptions until DESIGN 7.3's power budget sets them. The level is that of the middle one of the last five readings, one a second: a dip of a second or two neither parks the arm nor ends a walk. Walk starts only above the voltage that stage 3 filed for this battery (`~/so_duck_record/stage3/battery.json`), since at a walk's peaks the Pi goes down with it.

- **A held leg.** One that stands more than 10° off its goal for half a second stops the arm on its way out, and lets it go on to its pad on the way home. No reach and no jog starts until the leg is back.
- **A servo without its torque.** No motion starts while one is known.
- **The jaw.** Once something stops it, its goal stays 2.5° beyond where it stands. The gripper would otherwise let go by itself after two seconds, for good.
- **The fall watch** leaves out a gyro reading above 12 rad/s, which no robot of this height shows as it tips over, and works with one foot switch stuck open.

- **Limits read at start.** At start the controller reads each servo's temperature limit and each arm servo's `Torque_Limit` from the servos themselves. A servo whose limits can't be read fails the start checks. Until 2026-12-09 nothing passed these limits to the controller, so the temperature and saturation watches watched nothing.
- **The load reading.** A servo's load reading (`Present_Load`) is the duty cycle driving its motor, in 0.1 %, and `Torque_Limit` caps that duty in the same unit (Waveshare's ST servo memory table). So the watch compares the two directly.
- **Predicted figures** (`tools/saturation.py`). The program uses these until stage 2 measures its own, which go into `~/duck_config.json` as `"saturation"` and take precedence. The tool turns each stored posture's gravity and acceleration torques into readings through Rhoban's BAM m6 model of the servo (the accuracy spike's figures): `duty = (torque + friction) R / (kt V) + kt speed / V`. It does this at 7.4 V and at the 6.6 V stop, moving at the program's 30°/s. What it found:
  - No stored motion reaches 95 % of its servo's `Torque_Limit`. The smallest headroom is the wrist flex's: 4.2 % of duty at 6.6 V, at 30°/s.
  - At P 16, the shoulder pitch sags a predicted 10.6° holding the overhead posture with the payload, and errs by 14.4° while moving. So the program takes the sag out ([the pickup's correction](#the-pickups-correction)), and the figures allow for what is left.
  - The per-joint error stops are therefore the predicted moving error times 1.5, at least 3°: 6° (wrist roll) to 22° (shoulder pitch). The time at the limit stays 0.2 s, because no planned motion reaches it.
- **Readings against the simulation.** At rest a real servo reads about 0.56 of what the simulated bus and `torque_limits.json` call the same torque, before friction. Those count in shares of the datasheet's 1.91 N·m stall, which is lower than the motor model's full duty. Moving at 30°/s adds about 9 % of duty for the back-EMF, so a low `Torque_Limit` saturates sooner moving than holding.
- **The fall watch** (BRINGUP.md's falls rule, working assumption option 1; [spikes/falls](../spikes/falls/REPORT.md)). It takes gravity's direction from the IMU's gyro and accelerometer together. The accelerometer alone, low-passed over 50 ms, read up to 28° in a walk whose trunk moved by a few degrees ([spikes/walking](../spikes/walking/REPORT.md)).
  - **Reference.** The reference is the direction while the robot stands still on both feet. It follows slow changes at 2°/s at most, so a robot tipping over with its feet still down can't carry it along. When the held legs' goals lean the trunk, the reference leans with them: far reaches do, by up to 55°. As the policy is switched on, the reference moves to the lean it was cleared with. After a second off its feet the watch disarms until the robot stands again.
  - **Trip.** When the trunk has turned 35° from the reference:
    - the mode becomes *fallen* and the policy stops;
    - the legs, the arm and the jaw hold where they are;
    - every arm servo's `Torque_Limit` drops to 15 %, written to its RAM, so a power-up restores its own;
    - every command is refused, even after the robot is set upright, until the stop and a restart.
  - **Assumed figures.** The 35° and the 15 % are assumptions from the spike.

## What upstream's program gets

`hwi.HWI` keeps the interface of upstream's `rustypot_position_hwi.HWI` at `c1876c5`. The fork changes no file of upstream's: it adds `scripts/soduck_walk.py`, which runs upstream's walking script through `soduck/walk.py` ([INSTALL.md](INSTALL.md) section 4). That gives the script this HWI under the name it creates its own from, the controller in place of upstream's gamepad class, one read a cycle, and the Step's commands and events. The policy, its observation and the leg targets stay upstream's code, run from upstream's file. The head's four joints still appear in the policy's inputs: they report their last targets with zero speed.

So decision 7's question changes. A GitHub fork of upstream's runtime would hold upstream's files unmodified and one new file of this repository's, instead of modified copies of upstream's files. The same files on the Pi, without a GitHub fork, work the same way. Publishing is still the owner's decision, and nothing waits on it ([OWNER_TASKS.md](../OWNER_TASKS.md#decisions-that-wait-on-no-one)).

Two details matter for parity:

- Upstream's `DuckConfig` holds the leg offsets as `joints_offset` and keeps only the keys it knows. The HWI reads the offsets by that name and the arm's offsets and signs from the JSON it read. Part 1 read the wrong name, which would have dropped the robot's leg offsets.
- `tools/compare_legs.py` checks the result. It runs each program's own walking script in replay, with only the layer below its HWI replaced, and compares the leg goals each would send. On small runtimes in upstream's layout it finds equal goals equal (within one servo step), and a changed initial posture different. On upstream's own runtime the fork gives upstream's goals within half a servo step, with the official policy and with a small test policy, with and without upstream's low-pass filter. With another policy's contract the goals differ, as they should.
- Running it on upstream's runtime found a fault of its own, now fixed: its stand-in clock never reached the walking script itself, so with the low-pass filter upstream's script switched to filtered goals after one real second, not one simulated one.

## Not yet

What the program still needs before the build is on the one roadmap, [ROADMAP.md](../ROADMAP.md#builder). The notes here give the detail of some of it.

- Torque limits and saturation figures over the stored motions themselves. `tools/torque_limits.py` and `tools/saturation.py` compute them over the study's postures (`hollow/targets.csv` and its clips), not over `data/motions.json`. Over the file's postures, by the same rules, four joints ask more (worked out with the parts of 2026-12-23): `Torque_Limit` 854 for the forearm pitch against the 744 set, 526 for the shoulder yaw against 473, 412 for the forearm roll against 399, and the shoulder pitch 1250 where the register stops at the 1000 set (the study's postures already ask 1220 there, so it keeps about 1.6 times its largest static torque rather than 2); and error stops 0.5° to 1.5° wider at the shoulder yaw, forearm pitch and wrist flex. No posture of the file reaches 95 % of its servo's limit. The limits stay as set ([OWNER_TASKS.md](../OWNER_TASKS.md#decisions-that-wait-on-no-one)); stage 2 checks each against the servo's own reading.
- Known limits of free control, accepted as they are, with no work planned: RB is ignored while a start waits for the jaw. The guard takes the jaw to be where its goal is. An object that holds it 45° open while its goal is shut let the gripper come 3 mm into the robot's own body in simulation, so with something large in the jaw open it first (X), or keep away from the body. From the pickup no jog goes, since the support to the front is 29 mm there: RB, then A goes back to the hub. A jog out of a dead end keeps no way back, since that would lead into it again. And at about half of the far reaches the guard refuses every jog, because the arm is closer to itself there than the guard's rule: something that stops the arm beside its path there leaves only the stop, with the arm held by hand.
- Parking while a servo watch's trip lasts. The trip is sent every cycle while it lasts, and each one stops the arm and cancels a park, so with a servo that stays too hot the program can neither park nor shut down; only the independent stop ends it, and that drops the arm. A park could go on through a lasting trip instead ([OWNER_TASKS.md](../OWNER_TASKS.md#decisions-that-wait-on-no-one)).
- Publishing the fork (decision 7), and the comparison with the seller's program, which stage 1 runs on the Pi.
- Values that only hardware gives: the joints' directions and offsets, the gains from step tests, the protection limits, the battery thresholds. Each is a parameter with its source named, and BRINGUP.md says where it is measured.
