# Spike: can one servo bus serve 17 servos inside the 20 ms loop?

Written 2026-12-07 for package 7.3 of [DESIGN.md](../../DESIGN.md) ("One bus" and its timing estimate). **Nothing here has touched a robot.** The numbers come from reading source code and protocol documents, and from a model. The bench probe has run only against simulated buses on a Windows PC.

## The question

The Duck runs 14 servos at 50 Hz from a Raspberry Pi Zero 2 W through one USB servo board at 1 Mbaud. The SO-Duck would have 17 servos on the same bus: the 10 leg servos and the arm's 7 (IDs 40 to 46). Does the bus traffic of one loop, with everything else the loop does, still fit in 20 ms?

## The answer

**Yes, if every servo answers with its return delay at the minimum.** The model then gives about 10 ms a loop for 17 servos (6.5 to 15.7 ms over the range of assumptions), which leaves 10 ms of the 20 ms (4.3 to 13.6 ms). **No, if the leg servos still have the 500 µs return delay that LeRobot's driver says Feetech servos leave the factory with.** Each of the 34 answers in a loop then waits half a millisecond, and the loop takes about 26 ms (23 to 32 ms).

The deciding number is the time each servo waits before it answers. Seventeen servos fit while it stays below about 310 µs (140 to 410 µs, depending on the other assumptions). The return delay is not settled by any source read here. `bus_probe.py` measures it, and so do the capture script of 7.12 and the Duck's own walking record.

## Method

1. Read upstream's walking loop and hardware layer at `c1876c5`, the commit the owner's robot runs (DESIGN §5). List every bus transaction per step.
2. Read the pinned bus library, `rustypot` 0.1.0, from its source distribution on PyPI. Its `Cargo.lock` pins the Rust crate it wraps to commit `c8b8223`, which was also read. From these, take how each transaction is framed, sent and answered.
3. Check the frame formats against Waveshare's protocol page and against rustypot's own unit tests.
4. Look for the servo's return delay, the servo board's USB-serial chip and the USB timing in public documents. Where no source gives a value, use a range.
5. Write `model.py`, which adds up wire time and off-wire time per loop, for any parameter values.
6. Write `bus_probe.py`, a read-only bench test. Check it against simulated buses, and check that it cannot write to a servo.

Sources were read on 2026-12-07 and are listed at the end.

## 1. What upstream does each loop

All line numbers are in apirrone/Open_Duck_Mini_Runtime at `c1876c5`, unless they name rustypot.

| Step | Code | Bus transaction |
| --- | --- | --- |
| IMU | `scripts/v2_rl_walk_mujoco.py:125` takes the last sample from a queue. A thread fills the queue over I2C (`raw_imu.py:98-99, 123-148`). | none on the servo bus |
| Positions | `v2_rl_walk_mujoco.py:127-132` → `rustypot_position_hwi.py:134-136` `self.io.read_present_position(all 14 IDs)` → rustypot 0.1.0 `src/lib.rs:20-29` `sync_read_present_position` | **one SYNC READ**, 2 bytes from address 56, all 14 servos |
| Speeds | `v2_rl_walk_mujoco.py:134-139` → `rustypot_position_hwi.py:153-155` `read_present_velocity` → rustypot `src/lib.rs:32-43` `sync_read_present_speed` | **one SYNC READ**, 2 bytes from address 58, all 14 servos |
| Foot switches | `v2_rl_walk_mujoco.py:154`, GPIO | none |
| Policy | `v2_rl_walk_mujoco.py:282` `self.policy.infer(obs)` | none |
| Goals | `v2_rl_walk_mujoco.py:317` → `rustypot_position_hwi.py:124-126` `write_goal_position(all 14 IDs)` → rustypot `src/lib.rs:45-60` `sync_write_goal_position` | **one SYNC WRITE**, 2 bytes to address 42, all 14 servos, no answer |
| Timing | `v2_rl_walk_mujoco.py:321-328`: measures the whole loop, prints "Policy control budget exceeded by …" when it is over 20 ms, then sleeps for the rest of the period | none |

So each loop makes **three transactions: two sync reads and one sync write**. It reads nothing else in the loop: no voltage, load or temperature. Voltage is read by a separate script through the `pypot` fork (`scripts/check_voltage.py`). Gains and torque are written only at start (`v2_rl_walk_mujoco.py:174-185`). Note that rustypot's `set_kps` also makes a sync read of the D gains before it writes (rustypot `src/lib.rs:74-93`).

How rustypot does these transactions (crate at `c8b8223`):

- A sync read is a real Feetech SYNC READ, instruction 0x82 to the broadcast ID 0xFE (`src/protocol/feetech.rs:46-56, 232-241`). The program then reads one status packet per servo, in the order of the ID list (`feetech.rs:247-265`). Each status packet is read as a 4-byte header and then its payload (`src/protocol/mod.rs:86-105`).
- A sync write is sent, and nothing is awaited (`mod.rs:55-64`). The call returns once the bytes are handed to the port.
- Before each instruction, rustypot throws away any bytes left in the input buffer (`mod.rs:66-85`).
- The Python binding opens the port with a **1000 ms timeout** (rustypot 0.1.0 `src/lib.rs:318-322`).
- **No call releases Python's GIL.** rustypot 0.1.0's `src/lib.rs` contains no `allow_threads`, so each blocking read holds the interpreter for its whole duration.

**What a missing answer costs.** If one servo does not answer, the read fails after up to 1 s (the timeout). It may fail sooner if the next servo's packet arrives in its place, because rustypot then reports a wrong ID. On a failure, upstream's layer prints the error and returns `None` (`rustypot_position_hwi.py:137-139, 156-158`). The loop then skips both the write and the sleep (`v2_rl_walk_mujoco.py:141-142, 253-255`).

So one missed answer freezes the goals for up to a second. A servo that has gone away costs up to 2 s a loop, because both reads time out. Meanwhile the legs hold their last goals. This matches DESIGN §5's "one servo that does not answer voids a whole read", and adds the time it costs.

## 2. The time on the wire

**Frame lengths.** These are from the protocol as rustypot builds it (`feetech.rs:116-127`). They are checked against rustypot's tests (`feetech.rs:305-323`) and against Waveshare's examples.

- An instruction is `FF FF ID LEN INSTR params… CHECKSUM`, so params + 6 bytes.
- A SYNC READ has params of address, length and the N IDs, so **N + 8 bytes**.
- Each servo's answer is `FF FF ID LEN ERROR data… CHECKSUM`, so **data + 6 bytes**: 8 bytes for 2 bytes of data.
- A SYNC WRITE has params of address, length and (ID, data) for each servo, so **N·(data+1) + 8 bytes**.

At 1 Mbaud with 8N1 framing (10 bits a byte; Waveshare's protocol page), a byte takes 10 µs. The numbers below are computed.

| Servos | SYNC READ out | Answers | SYNC WRITE | One read, without gaps | Write |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 14 | 22 B | 14 × 8 B | 50 B | 1.34 ms | 0.50 ms |
| 17 | 25 B | 17 × 8 B | 59 B | 1.61 ms | 0.59 ms |

**The return delay.** Each answer waits a gap before it starts. The gap is the servo's return delay plus its own reaction time. The sources disagree about the delay:

| Source | What it says about address 7 |
| --- | --- |
| LeRobot's Feetech driver (v0.3.3 and the owner's commit `1572482`, `feetech.py:222-226`) | "By default, Feetech motors have a 500µs delay response time (corresponding to a value of 250 …). We ensure this is reduced to the minimum of 2µs (value of 0)." It writes 0 every time an SO follower connects (`so_follower.py:106, 157-159` at `1572482`). |
| Feetech SMS table (AIFITLAB wiki) | "Response Return Delay", initial 0, unit 2 µs, range 0/50 to 253. "0 indicates the minimum return delay." A setting below 50 counts as 50 (100 µs). |
| Feetech STS table (AIFITLAB wiki) and Waveshare's ST table | Address 7 is "reserved". |
| rustypot crate `c8b8223`, `feetech_sts3215.rs:9` | `return_delay_time` at address 7, with no default given. |

Upstream's setup script never writes address 7 (`scripts/configure_motor.py:63-70`). Nor do the two setup scripts on the owner's Duck, read on 2026-12-07: the rewritten one sets lock, mode, acceleration, P, I, D and the goal, and the one the seller added sets lock, acceleration and D. So the Duck's leg servos have whatever value they left the factory with, unless they were set some other way.

The SO-101 arm has had 0 written to that register if it has been connected through LeRobot. Whether the STS firmware honours the register at all is not known.

The reaction time beyond the delay is in no source read. The model uses 10 µs for "delay at minimum". **The model also assumes the gap is paid by every answer**, not once per sync read. No source says how a Feetech servo times its turn in a sync read. Waveshare says only that the answers come "in the order of the IDs in the command packet".

**On the wire per loop** (computed; two reads and one write):

| Gap per answer | 14 servos | 17 servos |
| --- | ---: | ---: |
| 10 µs (delay 0) | 3.46 ms | 4.15 ms |
| 100 µs (SMS floor) | 5.98 ms | 7.21 ms |
| 500 µs (LeRobot's factory value) | 17.18 ms | **20.81 ms** |

At 500 µs, the wire alone takes more than the whole 20 ms budget for 17 servos.

## 3. The time off the wire

None of these is in a source read for this spike, so each is a range.

| Item | Range used (best, nominal, worst) | Basis |
| --- | --- | --- |
| USB and serial-chip latency per request-response | 0.25, 1, 2 ms | USB full speed runs in 1 ms frames ("every 1ms ± 500ns"), and bulk transfers carry "no guarantee of latency" (beyondlogic, *USB in a NutShell*, chapters 3 and 4). The servo board's chip is not named in Waveshare's documents or in its schematic's text. Upstream opens `/dev/ttyACM0`, so the board is a USB CDC-ACM device. Upstream's README sets a latency timer for the FTDI driver (`README.md:51-59`). My inference is that this rule does nothing for a `ttyACM` device, which the `cdc_acm` driver serves. |
| Python, pyo3 and rustypot per read call | 0.1, 0.2, 0.5 ms | Assumed. It covers the list building, the conversion and the rounding in upstream's wrapper, on a 1 GHz Cortex-A53. |
| The write call | 0.1, 0.2, 0.5 ms | Assumed. It returns once the bytes are queued. Its wire time is still counted, because those bytes occupy the bus before the next read. |
| Policy inference | 1, 2, 4 ms | Computed from the file: `BEST_WALK_ONNX_2.onnx` at `b23317a` (its SHA-256 matches DESIGN appendix A) is a 101→512→256→128→28 network. That is **219,136 multiply-adds and 220,262 parameters (0.88 MB as float32)** a call. The time on the Pi is assumed. **Upstream does not time inference in the loop.** It times only the whole loop (`v2_rl_walk_mujoco.py:321-328`; the per-loop print at line 322 is commented out). `onnx_infer.py:33-43` has a stand-alone benchmark whose results are not recorded anywhere. The worst case allows for the owner's Pi slowing its clock at 82 °C (DESIGN §5). |
| The rest of the loop's Python | 0.5, 1, 2 ms | Assumed: building the observation, the phase, filters and dicts. The SO-Duck's own program came later and does more: 1 ms a turn on a cloud computer (2026-12-26), so 5 to 10 ms may be nearer on the Pi. [Stage 1](../../BRINGUP.md#stage-1-the-pi-in-the-body) times it there. |

## 4. The verdict for 17 servos

These are computed by `model.py` (full output in `model_output.txt`). Each cell gives the loop time and, in brackets, the margin to 20 ms.

| Gap per answer | best | nominal | worst |
| --- | ---: | ---: | ---: |
| 10 µs (delay 0) | 6.45 (+13.6) | **9.75 (+10.2)** | 15.65 (+4.3) |
| 100 µs | 9.51 (+10.5) | 12.81 (+7.2) | 18.71 (+1.3) |
| 500 µs | 23.11 (−3.1) | **26.41 (−6.4)** | 32.31 (−12.3) |

The same for 14 servos, the Duck as it is: 9.06 / 11.58 / 22.78 ms (nominal, for gaps of 10, 100 and 500 µs).

**Inside what is left after inference.** The nominal case leaves 17 ms for the bus (20 − 2 ms inference − 1 ms other Python). The worst case leaves 14 ms. Against that:

- With the delay at minimum, the bus takes 6.75 ms (nominal) or 9.65 ms (worst). That leaves 10.2 or 4.3 ms.
- At 500 µs, the bus takes 23.4 ms (nominal), more than the whole period.

**The break-even gap per answer**, above which the loop goes over 20 ms:

| Servos | best | nominal | worst |
| ---: | ---: | ---: | ---: |
| 14 | 519 µs | 401 µs | 190 µs |
| 17 | 409 µs | 311 µs | 138 µs |

**What dominates.**

- With the delay at minimum, no single item dominates. In the nominal case the bytes on the wire take 4.15 ms, of which the answers are 2.72 ms. The two USB turnarounds take 2 ms (assumed), inference 2 ms (assumed) and Python about 1.6 ms (assumed).
- With a 500 µs delay, the delay dominates: 17 of the 26 ms.

**The arm's three extra servos** cost 0.69 ms a loop at a 10 µs gap and 3.63 ms at 500 µs.

**What would change it** (17 servos, nominal off-wire case, total ms):

| Change | Gap 10 µs | Gap 500 µs | Notes |
| --- | ---: | ---: | --- |
| Upstream's pattern: two sync reads and one sync write | 9.75 | 26.41 | |
| Return delay set to its minimum on all servos | 9.75 | → 9.75 | This writes address 7 of the leg servos. 7.4 already plans to read and then write every setting. LeRobot does it for the arm. |
| One sync read of 4 bytes from 56 (position and speed together) | 7.11 | 15.44 | It removes one turnaround and halves the gaps. The observation is unchanged. rustypot 0.1.0's Python API cannot do it. 1.16.0 offers only `sync_read_register` by name to Python. It needs a few lines of the fork's own code, like `bus_probe.py --backend raw`. |
| One sync read of 8 bytes from 56 (adds load, voltage and temperature) | 7.79 | 16.12 | This is Waveshare's own example read. It gives 7.5's watches without another transaction. |
| Positions only (speed not read) | 6.77 | 15.10 | This changes the policy's observation. Not without replay tests. |
| A second board behind a USB hub, with rustypot 0.1.0 | 14.59 | 31.25 | **Worse.** The GIL makes the two buses take turns, and the hub adds latency (assumed +0.5 ms per turnaround). |
| A second board behind a hub, with the reads overlapped | 9.14 | 18.94 | This needs a library that releases the GIL, or two processes. Small gain for extra hardware. |
| The gap paid once per sync read, not per answer | | 10.41 | This is a property of the firmware, not a change one can make. It is listed because it would remove the 500 µs problem by itself. |

**A cheap first reading from the Duck as it is.** At a 500 µs gap, the 14-servo Duck would itself overrun in the nominal case (22.8 ms). It would then print "Policy control budget exceeded" on most loops. The optional check before the conversion records loop overruns. If its walking log shows none, the Duck's gap is below about 400 µs (190 to 520 µs), or the delay is paid once per read.

## 5. The bench test: `bus_probe.py`

**What it does.** It reads present position and present speed from a list of IDs at 50 Hz, as upstream's loop does. It reads both every loop, even after a failed read, as upstream does. It reports:

- the time of each read and of each loop, as median, p90, p99 and max;
- loops over 20 ms;
- every failed read, with the missing IDs when it can name them;
- the spread of each servo's position during the run, which shows nothing moved.

With `--sweep` it times reads of 1, 2, … N servos and fits t(k) = a + b·k. Here b is the cost of one more servo: 90 µs of bytes plus the gap. So the per-answer gap is measured directly, and so is whether it is paid per answer. With `--onnx <policy>` it also runs the policy on a zero observation each loop. That loads the CPU as walking does and times the inference.

**It cannot write to a servo.**

- The default backend uses rustypot, as the walking program does. A wrapper exposes only `read_present_position` and `read_present_velocity`. The probe never creates rustypot's `FeetechController`, whose constructor writes a mode.
- The raw backend (`--backend raw`, which needs pyserial) builds SYNC READ (0x82) packets only. A gate checks every packet byte by byte before it is sent. This backend names each servo that does not answer, uses a short timeout (20 ms) instead of rustypot's 1 s, and with `--registers` reads addresses 3 to 12, 31 and 32 of each servo once: model, ID, baud, **return delay**, status level, both angle limits and the position offset, as stored.
- A self-test scans the file's own syntax tree for any call to a writing method. An injected `write_goal_position` or `disable_torque` call was caught, which shows the scan can fail.
- The probe refuses to start, on Linux, while the walking program runs or another process holds the port.
- It records no host name. It masks `/dev/serial/by-id` paths, which carry serial numbers.

**How it is run.** At stages 2 and 3 of [BRINGUP.md](../../BRINGUP.md), and in the [optional check](../../BRINGUP.md#before-the-conversion-the-duck-as-it-is) before the conversion: one ssh command with the runtime's virtualenv python, never from an interactive login. On the owner's Duck an interactive login starts the walking program (DESIGN §5). The JSON files come back to this PC, and the builder runs `python spikes/bus_timing/model.py --from-probe <file>`.

1. **Before the conversion, optional since 2026-12-23.** Without it, step 3 alone predicts the seventeen, since the servos are of the same kind, and step 4 measures them. This is the only time the real bus can be measured with 14 servos, the robot's own board, cable and Pi. Put the robot on its stand and stop the walking program with one ssh command; the servos keep holding the pose. Then:
   ```bash
   scp spikes/bus_timing/bus_probe.py <duck>:
   ssh <duck> '<runtime venv>/bin/python bus_probe.py --preset duck14 --sweep --seconds 60'
   ssh <duck> '<runtime venv>/bin/python bus_probe.py --preset duck14 --backend raw --registers --sweep --seconds 0'
   ```
   The second line needs pyserial in that environment. Whether it is installed is not known; `pypot` normally brings it. Add `--onnx <path to BEST_WALK_ONNX_2.onnx>` to the first line to time inference under bus load.
2. **Not asked any more** (since 2026-12-23: no plug inside the closed body is moved). It was: one servo on the follower's board, plugged into the Pi:
   ```bash
   ssh <duck> '<runtime venv>/bin/python bus_probe.py --ids <id> --backend raw --registers --sweep --seconds 30'
   ```
   This gives the fixed cost of one read on the Pi's own USB path, and that servo's return delay register.
3. **Stage 2** takes the same reading by its own command, on the owner's PC since 2026-12-23, so the PC's USB takes the Pi's place in it, and stage 3 measures the real loop. By hand it would be:
   ```bash
   ssh <duck> '<runtime venv>/bin/python bus_probe.py --port /dev/ttyACM0 --preset arm7 --sweep --seconds 60'
   ssh <duck> '<runtime venv>/bin/python bus_probe.py --preset arm7 --backend raw --registers --sweep --seconds 0'
   ```
   This gives the gap of the arm's servos. Together with step 1, `model.py` then predicts 17 servos on one bus.
4. **The confirmation**, at stage 3 (the arm on the robot, the robot on its stand) and before anything moves:
   ```bash
   ssh <duck> '<runtime venv>/bin/python bus_probe.py --preset soduck17 --sweep --seconds 120 --onnx <policy>'
   ```
   **Proposed pass criterion (call):**
   - no missed answer in 120 s (6000 loops);
   - the p99 of "loop + modelled write" at or below 15 ms, which keeps a quarter of the budget;
   - the median within 2 ms of what `model.py --from-probe` predicted from steps 1 and 3.

   If it fails, change the gap first (return delay to minimum, 7.4), then use one combined read. A second board comes last.

What the probe does not measure:

- The write. It sends none; the write is added from the frame length plus an assumed 0.2 ms.
- The IMU and gamepad threads competing for the GIL.
- The rest of the walking program's Python.

## How to run this again

From the workspace root, with this spike's environment:

```bash
python spikes/bus_timing/model.py                       # the tables above; same as model_output.txt
python spikes/bus_timing/model.py --json                # machine-readable
python spikes/bus_timing/model.py --gap-us 40 --usb-ms 0.6 --infer-ms 1.8   # any other values
python spikes/bus_timing/model.py --delay-once --gap-us 500                 # gap paid once per read
python spikes/bus_timing/bus_probe.py --self-test       # 13 checks against simulated buses
python spikes/bus_timing/bus_probe.py --fake --backend raw --preset soduck17 --registers --sweep --seconds 3 --fake-gap-us 60 --fake-usb-ms 0.8 --out fake.json
python spikes/bus_timing/model.py --from-probe fake.json
```

The rustypot 0.1.0 source was read from its PyPI source distribution, `rustypot-0.1.0.tar.gz`, SHA-256 `e35e41ee…fa1a8d`. It was streamed and not saved.

## What is assumed, estimated or not verified

- **The return delay of the Duck's leg servos is not known.** The sources conflict (section 2). It decides the verdict.
- **Whether the gap is paid per answer or once per sync read is not known.** The model assumes per answer. `--delay-once` shows the other case. The probe's sweep tells them apart: per answer, b is about 90 µs plus the delay.
- The servo's reaction time beyond its delay is assumed to be 10 µs.
- **The servo board's USB-serial chip was not identified**, and its receive-flush timing was not found. The parts list, a Google Sheet linked from the Open_Duck_Mini README at `b23317a`, did not load from this network today. The board is taken to be the Waveshare Bus Servo Adapter (A), as DESIGN §5 read it on 2026-12-04. The owner's Duck may have a different board (DESIGN §5: "A bought Duck need not match upstream's parts list"); the sheet of 7.12 records it.
- All off-wire times are assumed ranges (section 3). This includes inference on the Pi. Only the policy's size is computed.
- The second-board figures assume a 0.5 ms hub penalty per turnaround. A full-speed board behind a hub on the Pi's OTG port was not studied.
- Not modelled:
  - Linux scheduling jitter;
  - the Pi slowing its clock beyond the worst case;
  - the IMU thread or gamepad thread holding the GIL while the main loop waits.

  The probe's p99 and max show these on the robot.
- `bus_probe.py` has not run on hardware. It ran on this Windows PC only:
  - against a simulated serial bus (the raw backend);
  - against a stand-in for the rustypot object (the default backend), not the real library;
  - its 13 self-checks pass, and its main paths ran (missing servo, `--drop-missing`, both backends, the round trip into `model.py`).

  Not exercised: the Linux check for a held port, the `--onnx` option (onnxruntime is not installed here), and the real rustypot and pyserial.
- The claims about rustypot are from source, not from running it.

## What the design should do next

The spike's advice of 2026-12-07, kept as written. What is still open is in the [roadmap](../../ROADMAP.md).

1. **Add address 7 (return delay) to 7.4's settings table for all 17 servos**, read first and then written to the minimum. That one setting is the difference between a 10 ms loop and a 26 ms loop. `duck_capture.py --bus` already reads `return_delay_time` through pypot, so 7.12's capture gives the Duck's value before anything is written.
2. **Use the Duck's own record first** (BUILD_PLAN §2). Overrun messages while walking, and `bus_probe.py` run before the conversion, settle the gap on the real bus.
3. **In the fork's hardware layer (7.5)**:
   - read position and speed in one sync read, or 8 bytes to include load, voltage and temperature, which 7.5's watches need anyway;
   - use a short timeout (a few ms over the expected answer time) instead of rustypot 0.1.0's 1 s;
   - name the servo that did not answer.

   This needs a library other than rustypot 0.1.0's Python API, or a few lines of the fork's own code. The "not forked" rule of 7.5 allows this when a needed reading is missing.
4. **Keep the second bus board as the last fallback, and do not plan it with rustypot 0.1.0.** With that library it makes the loop slower, not faster.
5. **Add the probe's stage-3 run, with its pass criterion, to the bring-up checklist (7.8)** as the hardware confirmation that 7.3 asks for.

## Sources read (2026-12-07)

- apirrone/Open_Duck_Mini_Runtime at `c1876c5`, from a local read-only clone, through `git show`: `scripts/v2_rl_walk_mujoco.py`, `mini_bdx_runtime/mini_bdx_runtime/rustypot_position_hwi.py`, `raw_imu.py`, `onnx_infer.py`, `feet_contacts.py`, `scripts/configure_motor.py`, `scripts/check_voltage.py`, `scripts/record_data.py`, `setup.cfg` (`rustypot==0.1.0`) and `README.md`.
- rustypot 0.1.0 source distribution: <https://pypi.org/simple/rustypot/> (the file `rustypot-0.1.0.tar.gz`), released 2025-03-17 (<https://pypi.org/project/rustypot/#history>). Read: `src/lib.rs`, `Cargo.toml`, `Cargo.lock`.
- The rustypot crate at `c8b8223c4174fb1b5539200c4e0c306953512cbe`: <https://github.com/pollen-robotics/rustypot/tree/c8b8223c4174fb1b5539200c4e0c306953512cbe>. Read: `src/protocol/feetech.rs`, `src/protocol/mod.rs`, `src/device/feetech_sts3215.rs`, `src/device/mod.rs`, `src/lib.rs`.
- rustypot v1.16.0, for what newer releases offer: `src/servo/servo_macro.rs` and `examples/feetech_sinus.py` at <https://github.com/pollen-robotics/rustypot/tree/v1.16.0>.
- Waveshare, servo communication protocol: <https://docs.waveshare.com/Servo_Communication_Protocol>. Read: frame formats, checksum, SYNC READ answer order and example, broadcast answers.
- Waveshare, ST servo memory table: <https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation>.
- AIFITLAB wiki, Feetech STS and SMS memory tables: <https://wiki.aifitlab.com/feetech-servo-motor-docs/feetech-sts-servo-memory-table-analysis> and <https://wiki.aifitlab.com/feetech-servo-motor-docs/feetech-sms-servo-memory-table-analysis>. These are a third party's tables; they do not cite Feetech.
- LeRobot: `src/lerobot/motors/feetech/feetech.py` and `tables.py` at v0.3.3 (<https://github.com/huggingface/lerobot/tree/v0.3.3>); `feetech.py` and `robots/so_follower/so_follower.py` at `15724826dd5b18c18656151a02a24ce5fd690c46`.
- Waveshare Bus Servo Adapter (A): <https://docs.waveshare.com/Bus_Servo_Adapter_A>, and the schematic <https://files.waveshare.com/wiki/Bus-Servo-Adapter-(A)/Bus%20Servo%20Adapter%20(A)-Sch.pdf>. The schematic was read only through its text layer.
  - The text shows the nets `CH0RXD`, `CH0TXD`, `TXEN`, `DTR` and `RTS`, and a U1 with 16 pins plus a pad.
  - It does not name the chip.
  - The Waveshare wiki and product pages refused automated access (HTTP 403).
- apirrone/Open_Duck_Mini at `b23317a`: `README.md` (it links the parts list), `docs/assembly_guide.md`, and `BEST_WALK_ONNX_2.onnx`. The policy file was streamed to read its layer shapes and was not saved. The parts list itself (a Google Sheet) did not load.
- beyondlogic, *USB in a NutShell*, chapters 3 and 4: <https://www.beyondlogic.org/usbnutshell/usb3.shtml> and <https://www.beyondlogic.org/usbnutshell/usb4.shtml>.
- Within this repository: DESIGN.md (sections 4, 5, 7 and appendix A), BUILD_PLAN.md, and `spikes/ready-to-build/duck_capture.py`.

## Checked by the main session (2026-12-07)

Re-checked against the sources before this report was kept: upstream's per-loop reads, write and failure path at `c1876c5`; that `configure_motor.py` never writes address 7; LeRobot v0.3.3 `feetech.py:224-226`; rustypot 0.1.0 `src/lib.rs` (1000 ms timeout at line 320, no `allow_threads`, `feetech()` opens the port and writes nothing, while `FeetechController`'s constructor writes a mode). `model.py` reproduces `model_output.txt` exactly, and `bus_probe.py --self-test` passes 13 of 13. The raw backend's gate (`check_read_only`) lets only a well-formed SYNC READ to the broadcast ID reach the port.
