# robot/: the SO-Duck's program

No SO-Duck has been built. Everything here is tested against a simulated servo bus and simulated controls, never against hardware. Bring-up ([BRINGUP.md](../BRINGUP.md)) is where it first meets servos.

This is the program of [BUILD_PLAN.md](../BUILD_PLAN.md) section 5 and [DESIGN.md](../DESIGN.md) 7.5, 7.6 and 7.10. It comes in two parts:

- **Part 1, here:** the servo protocol and bus, the hardware layer with upstream's interface, a simulated bus, stored-motion playback, the gamepad driver, the modes and their switches, and the watches. Each is tested without hardware.
- **Part 2, next:** the arm's guard and free control (from `spikes/ik_guard`), the data export from the hollow model, the arm's centre of mass for the policy's inputs, the main loop and the command line, and the install steps for the Pi.

## Layout

| File | What it does |
| --- | --- |
| `soduck/feetech.py` | The STS3215 protocol: packets, checksums, sync read and write, the register table (LeRobot v0.3.3's, with its sign bits), and the state read of 8 bytes from address 56. |
| `soduck/bus.py` | One serial bus. A read waits for the answers' bytes plus a margin (milliseconds, not rustypot's 1 s), and names any servo that did not answer. |
| `soduck/simbus.py` | A fake serial port in front of simulated servos: register files, the EEPROM lock, motion at the no-load speed, sag under load by the P gain's stiffness, the overload let-go, a mute servo, and the wire time. |
| `soduck/config.py` | IDs, joint order, arm limits and gains, protection settings. |
| `soduck/hwi.py` | Upstream's HWI interface for 17 servos: the legs as upstream sees them, head joints that report their targets, and the arm read in the same transaction. |
| `soduck/motions.py` | Stored motions as paths of 16 joints (10 legs, 6 arm), timed so no joint exceeds the speed and acceleration limits, played without jumps. |
| `soduck/gamepad.py` | The four layers of DESIGN 7.10: device (pygame), conditioning, intents, link watch. `identify` prints each control's index. |
| `soduck/modes.py` | Idle, Walk, Arm and Park, and every switch between them, as a pure state machine. |
| `soduck/watches.py` | Battery, temperature, saturation and lag, a servo letting go, a dead or frozen IMU. |
| `tests/` | `python -m pytest robot/tests` needs only numpy and pytest. |

## Decisions and their sources

**The bus** (spikes/bus_timing). Return delay 0 on every servo, so a read of all 17 takes about 2.6 ms of wire time instead of 11 ms. One sync read of 8 bytes from address 56 gives position, speed, load, voltage and temperature together. A missing servo costs milliseconds and is named. A missing leg servo makes the read return None, which upstream's walking loop already handles; a missing arm servo does not stop the legs.

**Speed limits: 30°/s and 60°/s² per joint.** The checks of every stored posture are static: support margin, shoulder load, collisions. They are a fair model only while the arm's inertial forces are small against gravity. At these limits, over 40 random motions between postures within the guard's joint limits, timed as `motions.py` times them and sampled every 2 ms:

- The zero-moment point moves at most 0.82 mm from the centre of mass's ground projection (cart-table model, legs held, centre of mass up to 270 mm above the floor). That is 16 % of the 5 mm support margin every stored posture keeps.
- The dynamic torque on the shoulder pitch servo is at most 0.021 N·m, 2.4 % of the 0.864 N·m load limit the study uses.

The arm weighs 0.567 kg of the robot's 2.153 kg in the model. The links are point masses, so their own rotational inertia is left out; it would have to be several times larger than the point-mass figure to matter. The shift grows with acceleration, so doubling the limits would take about a third of the margin. The script moves into `robot/tools/` with the guard in part 2.

**Gamepad.** Upstream's indices, signs, trigger threshold, walking ranges and 20 Hz thread, with four additions: a dead zone of 0.08, press-on-release for A and Y (each also has a meaning when held for a second), triggers that count only after being seen at rest (some drivers report a trigger as half pulled until it is first moved), and the link watch. A lost link is no fresh sample for 0.3 s; it zeroes the walking command, pauses, and holds a moving arm. Centred sticks and A restore it, and that A acts as A does in the mode.

**Modes.** As the module's docstring lists them. Four points are worth knowing before reading the code:

- Every stored posture moves the legs too, because the study solves legs and arm together with the feet planted. Stored motions are therefore paths of 16 joints.
- From Walk to Arm the robot settles from where the policy stopped to the hub. The feet tolerance of DESIGN 7.6 is what covers that settle; bring-up confirms it.
- Parking from Walk keeps the legs where they stopped and runs the park motion's arm path. DESIGN 7.6 asks for one park motion checked over the whole spread of stopping positions, and this is the motion it means.
- The jaw is closed from the start of a park until the arm is back at the hub.
  - The study checked the park path with the jaw closed, and at the pad a jaw opened by 5° to 75° runs into the shoulder mount ([hand-off spike](../spikes/handoff/REPORT.md)).
  - So parking closes the jaw (from Walk, once standing still) and starts the path only when the jaw's servo reads it closed, within 3°. With something in the gripper the park waits, and B cancels it.
  - A start in Park needs the jaw read closed. `Status.jaw` carries that reading.
  - The other stored paths were also checked with the jaw closed. Their export (part 2) carries the jaw angle they were checked with.

**Watches.** The battery thresholds (3.5 V and 3.3 V a cell), the saturation time (0.2 s) and the lag (5°) are marked as assumptions until DESIGN 7.3's power budget and bring-up stage 2 set them. Temperature limits are read from each servo.

## What upstream's program gets

`hwi.HWI` keeps the interface of upstream's `rustypot_position_hwi.HWI` at `c1876c5`. The fork changes one import in the walking script and leaves the legs' path alone. The head's four joints still appear in the policy's inputs: they report their last targets with zero speed.

## Not yet

- Part 2 (above).
- Values that only hardware gives: the joints' directions and offsets, the gains from step tests, the protection limits, the battery thresholds. Each is a parameter with its source named, and BRINGUP.md says where it is measured.
