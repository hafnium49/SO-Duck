# robot/: the SO-Duck's program

No SO-Duck has been built. Everything here is tested against a simulated servo bus and simulated controls, never against hardware. Bring-up ([BRINGUP.md](../BRINGUP.md)) is where it first meets servos.

This is the program of [BUILD_PLAN.md](../BUILD_PLAN.md) section 5 and [DESIGN.md](../DESIGN.md) 7.5, 7.6 and 7.10. It came in two parts:

- **Part 1:** the servo protocol and bus, the hardware layer with upstream's interface, a simulated bus, stored-motion playback, the gamepad driver, the modes and their switches, and the watches.
- **Part 2:** the arm's guard and free control (from `spikes/ik_guard`), two stances with their own stored sets, the jaw's ranges, the arm's centre of mass for the policy's inputs, the main loop, the command line and the tools, and the install steps for the Pi ([INSTALL.md](INSTALL.md)).

Each is tested without hardware. The stored motions themselves (`soduck/data/motions.json`) come from the stored-motion search of DESIGN 7.6, [`spikes/stored_motions`](../spikes/stored_motions/README.md), run in full on 2026-12-09 ([report](../spikes/stored_motions/REPORT.md)). Without the file, or with a file in which a stance states no feet tolerance, `run` stops at start and says so.

## Layout

| File | What it does |
| --- | --- |
| `soduck/feetech.py` | The STS3215 protocol: packets, checksums, sync read and write, the register table (LeRobot v0.3.3's, with its sign bits), and the state read of 8 bytes from address 56. |
| `soduck/bus.py` | One serial bus. A read waits for the answers' bytes plus a margin (milliseconds, not rustypot's 1 s), and names any servo that did not answer. |
| `soduck/simbus.py` | A fake serial port in front of simulated servos: register files, the EEPROM lock (a locked write takes effect but is not saved), motion at the no-load speed, sag under load by the P gain's stiffness, the overload let-go, a mute servo, and the wire time. |
| `soduck/config.py` | IDs, joint order, arm limits and gains, protection settings. |
| `soduck/hwi.py` | Upstream's HWI interface for 17 servos: the legs as upstream sees them, head joints that report their targets, and the arm read in the same transaction. Offsets and the arm's signs come from `duck_config.json`. |
| `soduck/motions.py` | Stored motions as paths of 16 joints (10 legs, 6 arm), timed so no joint exceeds the speed and acceleration limits, played without jumps, with the jaw's range or its own path. The player slows to a stop instead of stopping dead. |
| `soduck/gamepad.py` | The four layers of DESIGN 7.10: device (pygame, with rumble), conditioning, intents, link watch. `identify` prints each control's index. |
| `soduck/modes.py` | Idle, Walk, Arm and Park, two stances, free control and every switch between them, as a pure state machine. |
| `soduck/watches.py` | Battery, temperature, saturation and lag, a servo letting go, a dead or frozen IMU. |
| `soduck/guard.py`, `data/guard_data.json` | The guard and jog solver of `spikes/ik_guard`, with one addition: the acceleration limit while jogging. |
| `soduck/arm.py` | Free control around the jog solver, its way back, and where the feet are (which stance, and how far from a hub). |
| `soduck/com.py` | The arm's centre of mass, and the four head-command inputs from a contract file (zeros without one). |
| `soduck/library.py` | Loads `data/motions.json`: each stance's hub, park, motions with their jaw ranges or the pickup's jaw path, its feet tolerance, and the motions between the hubs. |
| `soduck/commands.py` | Every action as a typed command, through the same mode machine. |
| `soduck/controller.py` | One cycle: read, gamepad and terminal, status, modes, watches, writes, and the Step for the walking script. The start checks. |
| `soduck/cli.py` | `python -m soduck identify`, `check`, `dump`, `setup` (one arm servo at a time) and `run` (the arm without the policy, or `--sim`). |
| `tools/speed_check.py` | The reason for the speed limits, below. |
| `tools/torque_limits.py` | Each arm servo's torque limit from the static torques of the stored postures (`data/torque_limits.json`). |
| `tools/export_motions.py` | Turns the search's `stored.json` into `data/motions.json`, and refuses a quick run's file. |
| `tools/compare_legs.py` | The ten leg goals of the seller's, upstream's and the fork's walking programs on the same recorded observations (DESIGN 7.5). |
| `tests/` | `python -m pytest robot/tests` needs numpy and pytest. |

## Decisions and their sources

**The bus** (spikes/bus_timing). Return delay 0 on every servo, so a read of all 17 takes about 2.6 ms of wire time instead of 11 ms. One sync read of 8 bytes from address 56 gives position, speed, load, voltage and temperature together. A missing servo costs milliseconds and is named. A missing leg servo makes the read return None, which upstream's walking loop already handles; a missing arm servo does not stop the legs.

**Speed limits: 30°/s and 60°/s² per joint.** The checks of every stored posture are static: support margin, shoulder load, collisions. They are a fair model only while the arm's inertial forces are small against gravity. At these limits, over 40 random motions between postures within the guard's joint limits, timed as `motions.py` times them and sampled every 2 ms:

- The zero-moment point moves at most 0.82 mm from the centre of mass's ground projection (cart-table model, legs held, centre of mass up to 270 mm above the floor). That is 16 % of the 5 mm support margin every stored posture keeps.
- The dynamic torque on the shoulder pitch servo is at most 0.021 N·m, 2.4 % of the 0.864 N·m load limit the study uses.
- Stopped halfway with B, as the player stops (below): 1.42 mm, 28 % of the margin, and 0.024 N·m.

The arm weighs 0.567 kg of the robot's 2.153 kg in the model. The links are point masses, so their own rotational inertia is left out; it would have to be several times larger than the point-mass figure to matter. The shift grows with acceleration, so doubling the limits would take about a third of the margin. `python robot/tools/speed_check.py` gives these figures.

**No dead stops.** A stop within one 20 ms cycle from 30°/s would be 25 times the acceleration limit, and the limit is there for balance. So:

- B, and a lost link, slow a stored motion to a stop along its own path. The rate falls to zero over 2v / 60°/s² for the speed v it has, which adds at most half the limit. A resumes the same way.
- A watch's trip (a servo too hot, at its torque limit, lagging, silent or letting go) holds the arm where it is at once, since the arm may no longer follow its path.
- Free control brakes too. A joint slows before a limit (the wrist-roll band is one). A step is taken only if the arm could still brake to a stop on postures the guard accepts. A refused step brakes along the last one when that is clear. Letting go of the stick brakes where the arm is. Over 1500 cycles of random sticks no joint exceeded 30°/s or 60°/s².

**Gamepad.** Upstream's indices, signs, trigger threshold, walking ranges and 20 Hz thread, with four additions: a dead zone of 0.08, press-on-release for A and Y (each also has a meaning when held for a second), triggers that count only after being seen at rest (some drivers report a trigger as half pulled until it is first moved), and the link watch. A lost link is no fresh sample for 0.3 s; it zeroes the walking command, pauses, and holds a moving arm. Centred sticks and A restore it, and that A acts as A does in the mode.

**Modes.** As the module's docstring lists them. Four points are worth knowing before reading the code:

- Every stored posture moves the legs too, because the study solves legs and arm together with the feet planted. Stored motions are therefore paths of 16 joints.
- From Walk to Arm the robot settles from where the policy stopped to the hub. The feet tolerance of DESIGN 7.6 is what covers that settle; bring-up confirms it. A settle goes to the hub of the stance the feet read, the one the search checked it for. If the set in use is the other stance's, the program changes to the read stance's set and says so; a selected target that the set does not have is named at the next A, before anything moves.
- Parking from Walk keeps the legs where they stopped and runs the park motion's arm path. DESIGN 7.6 asks for one park motion checked over the whole spread of stopping positions, and this is the motion it means.
- The jaw is closed from the start of a park until the arm is back at the hub.
  - The study checked the park path with the jaw closed, and at the pad a jaw opened by 5° to 75° runs into the shoulder mount ([hand-off spike](../spikes/handoff/REPORT.md)).
  - So parking closes the jaw (from Walk, once standing still) and starts the path only when the jaw's servo reads it closed, within 3°. With something in the gripper the park waits, and B cancels it.
  - A start in Park needs the jaw read closed. `Status.jaw` carries that reading.
  - Every stored motion carries the jaw's range it was checked over, for the path and for its two ends (`library.py`). The jaw command is held inside it. A motion starts only when the jaw reads inside its start range, within 3°: otherwise the start waits and B cancels it. A park motion with no range of its own gets the closed jaw.
- Two stances, each with its own set and hub (DESIGN 7.6). The set in use follows the stance the legs are in whenever the arm rests at a hub. The legs move from one hub to the other only with the robot lifted (both foot switches open).
- Free control (decision 2): the sticks jog the gripper through the guard, and the jaw moves through the same check. The way back is the jog's own path in reverse, the jaw included, then the stored motion's path back.

**The terminal.** Every action is also a typed command (`help` lists them), through the same mode machine and refusals. The controller takes one line a cycle, in the order typed, so a pasted list of commands acts as if typed one by one.

**Setting up an arm servo** (`python -m soduck setup`, BRINGUP.md, the arm's preparation). It refuses unless the servo is alone on the bus. It files every register before writing anything and shows the plan. With `--write` it writes the new ID, clears offsets and limits, writes the settings table unlocked (so it survives a power cycle), centres the servo at 2048 and reads every register back. The Waveshare ST memory table says a write with the lock on takes effect but is not saved, and the simulated servo now does the same. Upstream's start-up relies on this when it lowers P.

**Torque limits** (`tools/torque_limits.py`). The largest static torque the stored postures ask of each arm joint, with 100 g at the tool, times 2, with a floor of 30 % of stall; the margin and the floor are assumptions that stage 2 checks. For the shoulder pitch, twice its 1.173 N·m exceeds the stall torque, so its limit is the full 1.912 N·m, a margin of 1.6.

**Watches.** The battery thresholds (3.5 V and 3.3 V a cell), the saturation time (0.2 s) and the lag (5°) are marked as assumptions until DESIGN 7.3's power budget and bring-up stage 2 set them. Temperature limits are read from each servo.

## What upstream's program gets

`hwi.HWI` keeps the interface of upstream's `rustypot_position_hwi.HWI` at `c1876c5`. The fork changes the walking script as [INSTALL.md](INSTALL.md) lists: the import, the controller in place of upstream's gamepad class, one read a cycle, and the Step's commands and events. The policy, its observation and the leg targets stay upstream's code. The head's four joints still appear in the policy's inputs: they report their last targets with zero speed.

Two details matter for parity:

- Upstream's `DuckConfig` holds the leg offsets as `joints_offset` and keeps only the keys it knows. The HWI reads the offsets by that name and the arm's offsets and signs from the JSON it read. Part 1 read the wrong name, which would have dropped the robot's leg offsets.
- `tools/compare_legs.py` checks the result. It runs each program's own walking script in replay, with only the layer below its HWI replaced, and compares the leg goals each would send. On small runtimes in upstream's layout it finds equal goals equal (within one servo step), and a changed initial posture different.

## Not yet

- A walking hub that the policy's stance settles to. `data/motions.json` now holds both stances' stored motions from the search of 2026-12-09 ([report](../spikes/stored_motions/REPORT.md)): 78 targets at the study's stance and 75 at the walking stance, each stance with its feet tolerance. Upstream's standing posture reads 21.0 mm and 6.8° from the walking hub, outside that stance's 10 mm and 5°, so the program would refuse to leave Walk there. `soduck run` refuses a file in which a stance states no tolerance: none is assumed in its place.
- A way on from a move between the stances that was stopped half way. Stopped there, the feet read neither stance for most of the way, and the program then has no checked path to either hub: A, Walk and `stance` are all refused, and Park leaves the legs where they are. Today `run` cannot start that move at all, since it gives the controller no foot switches and the move needs the robot lifted. It has to be closed before foot switches are wired in: the move should go on, or back, along its own path.
- The fork itself, made from INSTALL.md's list, and the comparison on recordings from the robot.
- Values that only hardware gives: the joints' directions and offsets, the gains from step tests, the protection limits, the battery thresholds. Each is a parameter with its source named, and BRINGUP.md says where it is measured.
