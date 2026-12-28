# Installing the SO-Duck's program on the Duck's Pi

No SO-Duck has been built, and none of this has been done on a Pi. It is what stage 1's command does ([BRINGUP.md](../BRINGUP.md#stage-1-the-pi-in-the-body)), written from [DESIGN.md](../DESIGN.md) 7.5 and 7.12 and upstream's runtime (`Open_Duck_Mini_Runtime` at `c1876c5`). Each step says how to check it.

**Nobody follows this by hand.** `bash robot/stage.sh 1` on the owner's PC does all of it, with its checks ([OWNER_TASKS.md](../OWNER_TASKS.md#5-bring-up)), and the command of every stage from 3 on brings the program on the Pi up to date first. The steps are here for whoever changes the command, and for the way back.

## What is installed, and what is left alone

- **Left alone:** the seller's copy of the walking program, its policy files and the IMU's calibration file. Going back to the old robot means starting that copy again ([below](#going-back-to-the-sellers-program)).
- **Added to, never taken from:** `~/duck_config.json`, which both programs read. The bring-up adds keys of its own (`stage_1`, `arm_signs`, `arm_offsets`, `saturation`, `soles_untwist_deg`, `soles_alike_deg`, `hips_alike_deg`, `left_out`) and changes none of the seller's but one: the zero of a leg joint whose servo or horn was changed, or all ten where the legs read apart, if you say yes to it in stage 3. The file as it was is kept beside it as `duck_config.json.before_arm` before the first key goes in.
- **Copied first:** the SD card, whole, before the first change (DESIGN 7.12). Where the Duck's user may not read the whole card, its home folder and the lists of what is installed.
- **Installed beside it:**
  - this repository's `robot/` folder, as the Python package `soduck`;
  - the fork of upstream's runtime: upstream's at `c1876c5` with one file added, `scripts/soduck_walk.py` ([below](#4-the-fork-and-its-walking-script)). It lives in a folder of its own, not in the seller's copy.

On the Pi these are `~/so_duck/robot` and `~/so_duck/runtime`, with pyserial in `~/so_duck_lib`: nothing is installed into the seller's Python environment. The bring-up's record is `~/so_duck_record`.

The system on the Pi (Debian 12 on a Raspberry Pi Zero 2 W, DESIGN section 5) is not reinstalled, and its Python is used as it is.

## 1. Stop the old program starting at boot

On the owner's Duck the walking program starts from the console's automatic login and a line in `~/.bashrc` (DESIGN 7.12). It drives the head's servos, 30 to 33, which the conversion removes, and knows nothing of the arm, so it must not start once the arm is on.

1. `python3 -m soduck.boot off` puts a `:` in front of every line of the login files that starts it, so that the shell does nothing there. It keeps each file as it was beside it (`~/.bashrc.before-soduck`), and changes nothing if the file would no longer read as a shell file.
2. The automatic login may stay: it then starts nothing.
3. Restart. **Check:** `python3 -m soduck.boot check` waits until the console has logged in, watches for half a minute that nothing walks, logs in once itself and looks again. Whatever else might start the program is found so, and stops stage 1. Stages 3 to 6 look again (`python3 -m soduck.boot look`), until the Duck has been on for 70 seconds, for what was switched on since. For what starts later still they look once more each time before the servos get their power.

### A second network

The Pi knows the network at home. With no other it cannot be reached anywhere else (DESIGN 7.5), so stage 1's command asks for a second one, such as a phone's hotspot. Pressing Enter goes on without. By hand it is one ssh command, with the network's own name in its place, and the Duck's address: `<the Duck>` is what stands in `~/.so-duck/sitting.env` behind `SODUCK_TARGET=`, the first of the two if there are two (the user's name, an @ and the address), without the < >. If a line `SODUCK_KEY=` stands there, put `-i` and that path before it. It asks for the password, which so stands neither in the PC's history nor in the Pi's log:

```
ssh -t <the Duck> 'sudo bash -c "IFS= read -rsp Password: p; echo; if ! command -v nmcli >/dev/null; then echo no NetworkManager; elif nmcli connection add type wifi con-name so-duck-new ssid \"<name>\" connection.autoconnect yes connection.autoconnect-priority -10 wifi-sec.key-mgmt wpa-psk wifi-sec.psk \"\$p\" >/dev/null 2>&1; then nmcli connection delete so-duck-second; nmcli connection modify so-duck-new connection.id so-duck-second; echo stored; else echo refused; fi"'
```

The lower priority makes the Pi take the network at home when both are there. It ends with `stored`, or with `refused` for a password of less than 8 characters, and then what the Duck knew before stays. A name with an apostrophe or a `$` in it goes through stage 1's question and not through this line. That it finds no `so-duck-second` to delete the first time does no harm. Nobody notices a mistyped password at home: [the trial with the hotspot](../MAINTENANCE.md#taking-it-elsewhere) does. The name and the password go to the Pi and into no file of this repository or of the record. On a system without NetworkManager nothing is added, and the command says so.

## 2. The package

Only `robot/` is needed. It runs from its folder, in the Python environment of the seller's runtime, which already has numpy, pygame and onnxruntime; pyserial is the one addition:

```
cd ~/so_duck/robot && PYTHONPATH=~/so_duck/robot:~/so_duck_lib ~/.virtualenvs/open-duck-mini-runtime/bin/python -m soduck --help
```

Elsewhere, for work on the program: `python3 -m pip install -e robot[gamepad,test]` and `python3 -m pytest robot/tests`, against the simulated bus. **Check:** the tests pass.

The program's own files are in `robot/soduck/data`:

- `guard_data.json`: the guard's model, from `spikes/ik_guard`; `mount.json` and `park_masses.json`: the mount's mass, and the other bodies' for the check that the parked robot stands on its feet.
- `walk_gate.json`, `cleared/` and `contracts/`: what the walking simulation clears, and what a policy file is told.
- `torque_limits.json`: the torque limit for each arm servo, from `robot/tools/torque_limits.py`.
- `saturation.json`: the saturation stop's predicted figures, from `robot/tools/saturation.py`, used until stage 2's own go into `~/duck_config.json` as `"saturation"`.
- `motions.json`: the stored motions of both stances, from `robot/tools/export_motions.py` (DESIGN 7.6). It is written from the stored-motion search's result ([when it ran](../spikes/stored_motions/REPORT.md)).

## 3. The start checks

```
python3 -m soduck check --policy <policy file> [--gait <gait file>] [--imu-calibration <file>]
```

Each check prints one line: the policy file, the gait file (`polynomial_coefficients.pkl`), the IMU's calibration, the stored motions, the guard's data, the servo board (`/dev/ttyACM0`), I2C (`/dev/i2c-1`), then all seventeen servos and the old head IDs.

The defaults for the gait and calibration files are upstream's: the runtime's `scripts/` folder. Upstream's IMU class loads `imu_calib_data.pkl` from the folder the walking script is started in, so the fork is started from its own `scripts/` folder, with a copy of the seller's calibration file there. In stage 1 missing servos are expected and are reported, not fatal.

## 4. The fork and its walking script

The fork is upstream's runtime at `c1876c5` with **one file added and none changed**: `scripts/soduck_walk.py`, from [`fork/soduck_walk.py`](fork/soduck_walk.py). It runs upstream's own `scripts/v2_rl_walk_mujoco.py` through [`soduck/walk.py`](soduck/walk.py), which checks that the script is upstream's at `c1876c5`, puts the SO-Duck's hardware layer where the script's is, and subclasses its `RLWalk`. The policy, its observation, the action scale and the low-pass filter stay upstream's code (DESIGN 7.5).

Making it, in a clone of upstream's runtime (the tool never pushes):

```
git clone https://github.com/apirrone/Open_Duck_Mini_Runtime
python robot/tools/make_fork.py --clone Open_Duck_Mini_Runtime     # branch soduck: c1876c5 plus scripts/soduck_walk.py
```

Whether the branch is published as a GitHub fork, and whether upstream is first asked for a licence, is decision 7. A copy of the branch on the Pi works the same either way. The copy goes in a folder of its own, beside the seller's. It is not installed with pip: `soduck/walk.py` puts the copy's own `mini_bdx_runtime` first on the path, ahead of the seller's installed one, and the start checks name the one in use. Upstream's libraries (rustypot, the IMU's and the GPIO's, onnxruntime, pygame) are those already installed for the seller's copy.

What the walking script does, against upstream's:

1. **The hardware layer.** Upstream's script creates its HWI by name; `soduck/walk.py` gives it `soduck.hwi.HWI` under that name. Its interface is upstream's. It reads all seventeen servos in one transaction, reports the head's four joints at their targets, and reads `joints_offsets` (and the arm's `arm_offsets` and `arm_signs`) from the same `duck_config.json`.
2. **Start.** Upstream's `start()` sets the gains and moves the legs to their initial pose. Here it sets the gains only: the legs stay off until the controller leaves Idle (DESIGN 7.5).
3. **The controller instead of upstream's gamepad class.** `XBoxController` is not created. One `soduck.controller.Controller` is:
   - with the HWI;
   - with the stored sets from `soduck.library.load()`;
   - with `soduck.arm.FreeControl`, the gamepad (`soduck.gamepad.Device`) and the terminal (`soduck.commands.Terminal(sys.stdin)`);
   - with the head inputs of `soduck.com.HeadInputs` from the policy's contract file (zeros for the public policy, decision 1);
   - with upstream's IMU reader and foot switches.

   Its start checks run once: those of step 3, the BNO055's system status and error registers (fusion running and no error, or the robot does not start), and which `mini_bdx_runtime` is in use.
4. **Every cycle, at 50 Hz, paused or not.**
   - `self.hwi.read()`, once: all seventeen servos in one transaction.
   - Then `step = controller.cycle(read=False)`, on that read. Upstream's script sleeps 0.1 s while paused; this one does not, because the arm and the watches run every cycle.
   - `step.policy` False: no inference and no leg targets this cycle. The controller holds the legs, or they are off in Idle.
   - `step.policy` True: `self.last_commands = step.commands` (walking x, y, yaw, then the four head inputs), then `get_obs()`, which uses the same read, as upstream sets the commands before the observation. Then inference and the leg targets as upstream, written with `set_position_all`. The head's targets go nowhere, and the four head inputs are not added to them: they are inputs only. Each time the policy is switched on it starts afresh, as at start-up. While the IMU is dead, `step.imu` replaces its reading. The leg goals go into the telemetry.
   - `step.fast` sets the phase frequency factor to 1.3, as LB does in upstream's script.
   - `step.events`:
     - `("gait_trim", +1 or -1)` changes `phase_frequency_factor_offset` by ±0.05, as upstream's d-pad up and down, between 0 and 0.3; it stays 0 where the policy's clearance allows no fast gait, as the first walk's;
     - `("projector",)` and `("sound",)` act as upstream's X and B.
   - `step.halt`: torque is already off. Leave the loop and halt the Pi (`sudo shutdown -h now`).
   - A read that misses a leg servo: upstream's loop tries again at once; this one waits for the next cycle. No leg goal changes by it.
5. **Unchanged:** `--save_obs`, `--replay_obs` and `--cutoff_frequency`. With `--replay_obs` the script runs the policy on the recorded observations and creates no controller, so replay compares the legs' path alone.
6. **The policy's two files** ([`soduck/policy.py`](soduck/policy.py)). A live run is refused for a policy file without them, or with those of another checksum:
   - **its contract**, `<policy>.contract.json` beside the policy file, or the file `--contract FILE` names: when the gait phase is advanced, how fast a goal may move, and how the arm's centre of mass goes into the four head inputs. The past actions are given newest first, as upstream does. The program knows the public policy's contract by itself;
   - **its clearance**, `<policy>.cleared.json` beside it, or the program's own in `soduck/data/cleared`: how fast it may walk, whether with the faster gait, and with which arm posture, as the [walking simulation](../spikes/walking/REPORT.md) found.

   The policy file for the first walk is named there by its checksum. It and its contract are the owner's and are not in this public repository. They go into one folder on the Pi, the two names alike up to the ending. The public policy has no clearance, so it does not walk the SO-Duck.

**Check, on a PC or on the Pi at stage 1** ([DESIGN 7.5](../DESIGN.md), "same output as the program on the robot"):

```
python robot/tools/compare_legs.py --obs robot_saved_obs.pkl --policy <policy file> --duck-config duck_config.json \
    --program seller=<copy of the seller's runtime> --program upstream=<upstream at c1876c5> --program fork=<the fork> \
    --script-for fork=soduck_walk.py
```

At stage 1 the comparison runs on the Pi, where the seller's copy and the fork both are, with made-up observations, which stage 1's command supplies. Observations saved by the seller's program with `--save_obs` serve as well, if the optional check before the conversion was done. The tool runs each program's own walking script in replay with its hardware stubbed, and records the ten leg goals each would send. The fork must give the seller's goals within one servo step. Upstream's are listed to show where the seller's copy differs. `--contract-for fork=FILE` shows what a policy's own contract does to the legs.

On synthetic observations with the official policy (`BEST_WALK_ONNX_2.onnx`, SHA-256 `3c606f93…3a1067`), the fork gives upstream's goals within half a servo step, with and without the low-pass filter; `robot/tests/test_walk.py` checks the same with a small policy in CI.

## 5. Running

Both live programs validate the saved JSON before opening the serial port. The default is `~/duck_config.json` (`run --config FILE` or the fork's `--duck_config_path FILE`). The keys `arm_signs` (+1 or −1) and `arm_offsets` (radians) cover all seven names including `gripper`. The ten legs use `joints_offsets` in radians (legacy spelling `joints_offset`). Explicit zeros count. The measured `saturation` object contains positive `max_time_s` and positive `max_error_deg` by name for all six arm axes. See [the stage 2 checklist](../BRINGUP.md#stage-2-the-arm-on-the-robot-on-its-stand) and [the owner list](../OWNER_TASKS.md).

Standalone operation has no IMU or foot switches. Stage 3 sensor, mode and walking checks use the fork. The simulation option ignores the live configuration.

The stages need nothing typed here. For anything else on the Pi, `python3` in the lines below stands for `SDL_VIDEODRIVER=dummy PYTHONPATH=~/so_duck/robot:~/so_duck_lib ~/.virtualenvs/open-duck-mini-runtime/bin/python`, since nothing is installed into the Duck's own Python. On the PC, for the arm's own board at stage 2, it stands for `~/.so-duck/venv/bin/python`, typed in the folder `robot`.

- **On the robot:** `bash robot/stage.sh walk` on the PC ([a walk](OPERATOR.md#a-walk)). It runs, from the fork's `scripts/` folder, `~/so_duck/runtime/scripts`, `python3 soduck_walk.py --onnx_model_path ~/so_duck/policy.onnx [--record run.jsonl]`, with upstream's other options. It walks only a robot whose stage 5 has passed and that nothing has happened to since, and says what is missing. It starts idle; nothing moves until A is held (or `start` is typed) with the arm on its pad or the robot at a hub. `--record` keeps the last two minutes of telemetry: every joint's goal against its reading, each servo's load and temperature, [voltage and raw current by ID](../WIRING.md#recording-under-load), the foot switches, the IMU, and the bus and cycle times. `python robot/tools/latency.py run.jsonl` gives each joint's delay and the loop's timing from it (BUILD_PLAN section 10, the action delay).
- **A bring-up stage:** `python3 -m soduck stage N`, which `robot/stage.sh` runs, on the Pi for all but stage 2, which it runs on the PC. Everything below is what the stages are made of.
- **Stage 2 on the follower board** uses `python3 -m soduck run --port PORT --bench-study-fixture --config ~/so-duck-record/arm/duck_config.json` on the PC under the [fixture conditions](../OWNER_TASKS.md#5-bring-up). This mode requires the seven arm calibrations. It uses predicted saturation limits until measurements exist. The startup list contains just the closed-jaw study paths that pass the guard again with the legs fixed. The fixture supplies the first ten posture entries. The recording labels them `fixture=study` and leaves leg goals null. The program cannot sense fixture alignment. A rehearsal uses `python3 -m soduck run --sim --bench-study-fixture --no-pad`.
- **The arm without the policy on the full bus** (supported tests only): `python3 -m soduck run --port /dev/ttyACM0 [--record run.jsonl]`. The legs are held; Walk mode does nothing.
- **Trying the commands without hardware:** `python3 -m soduck run --sim --no-pad`, then type `help`.
- **All seventeen at once:** `python3 -m soduck status --port /dev/ttyACM0` reads every servo's position, voltage, temperature, load, torque state, offset, limits, gains, torque and temperature limits and return delay, and whether an old head ID answers. It writes nothing. `on` puts torque on without moving anything; `off --supported` takes it off. Each takes `--servos legs|arm|all`.
- **The step test** (stage 2, on the follower arm's board): `python3 -m soduck step --port <port> --id 42 --config ~/so-duck-record/arm/duck_config.json --deg 10` steps one arm servo and back and files the record in `~/soduck_servos`. The default step is 5° for the gripper and 10° for other joints, in servo coordinates. Without `--config` the test is only for a centred servo with zero offset and checks both possible signs. The step test checks joint travel only.
- **The arm's servos, one at a time, off the robot:** `python3 -m soduck dump` and `python3 -m soduck setup` (BRINGUP.md, the arm's preparation). `setup` refuses unless the servo is alone on the bus, files every register before writing, and shows what it would write unless given `--write`.

## Going back to the seller's program

1. On the PC, one command (`<the Duck>` as [above](#a-second-network)): `ssh -t <the Duck> 'cd ~/so_duck/robot && python3 -m soduck.boot on'`. It puts the login files back as they were.
2. The legs' zeros. The seller's program ignores the added keys of `~/duck_config.json`, but it walks with the zeros in it.
   - No leg servo or horn was changed since stage 1: the file from before the arm goes back, `ssh -t <the Duck> 'cp ~/duck_config.json ~/duck_config.json.so-duck && cp ~/duck_config.json.before_arm ~/duck_config.json'`.
   - One was changed: leave the file as it is. The old one is wrong for that leg.
3. Only if the IMU's board was changed since stage 1: the new board's calibration goes to the seller's program too, which would otherwise lean by the old one's: `ssh -t <the Duck> 'for o in ~/Open_Duck_Mini_Runtime/scripts/imu_calib_data.pkl ~/Open_Duck_Mini_Runtime/imu_calib_data.pkl; do if [ -s $o ]; then cp $o $o.old-board; cp ~/so_duck/runtime/scripts/imu_calib_data.pkl $o; fi; done'`.
4. **Not on the stand:** its blocks and its cord are for the robot with the arm, and the seller's program moves the legs and the head at once. The gamepad off. `ssh -t <the Duck> 'sudo reboot'`, then hold the Duck by its body, its soles on the floor, your fingers away from the hips, the knees and the neck. After a minute or two the legs and the head go to their standing pose and hold. If a joint goes anywhere else, the power switch off, and look at its horn's line. If all is right: the program has ended by itself, for it found no gamepad, and the servos go on holding. The Duck still held by its body, switch the gamepad on and give the same command once more: after a minute or two it stands up again, and walks as before.

The seller's copy of the program was never changed. With the arm fitted, the old program must not run: it drives servos 30 to 33, which no longer exist, and it knows nothing of the arm. Going back is for a Duck with its head refitted.
