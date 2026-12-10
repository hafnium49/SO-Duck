# Installing the SO-Duck's program on the Duck's Pi

No SO-Duck has been built, and none of this has been done on a Pi. It is the procedure for stage 1 of [BRINGUP.md](../BRINGUP.md), written from [DESIGN.md](../DESIGN.md) 7.5 and 7.12 and upstream's runtime (`Open_Duck_Mini_Runtime` at `c1876c5`). Each step says how to check it.

## What is installed, and what is left alone

- **Left alone:** the seller's copy of the walking program, its `duck_config.json`, its policy files and the IMU's calibration file. Going back to the old robot means starting that copy again ([below](#going-back-to-the-sellers-program)).
- **Copied first:** the SD card, whole, before the first change (DESIGN 7.12).
- **Installed beside it:**
  - this repository's `robot/` folder, as the Python package `soduck`;
  - the fork of upstream's runtime: a copy of the runtime with the walking script changed as [below](#the-forks-walking-script). It lives in a folder of its own, not in the seller's copy.

The system on the Pi (Debian 12 on a Raspberry Pi Zero 2 W, DESIGN section 5) is not reinstalled, and its Python is used as it is.

## 1. Stop the old program starting at boot

On the owner's Duck the walking program starts from the console's automatic login and a line in `~/.bashrc` (DESIGN 7.12). It drives the head's servos, 30 to 33, which the conversion removes, and knows nothing of the arm, so it must not start once the arm is on.

1. Note the line in `~/.bashrc` that starts the walking program, then put `#` in front of it. Keep a copy of the file as it was.
2. Switch the automatic login off: `sudo raspi-config`, *System Options*, *Boot / Auto Login*, *Console* (login required).
3. Reboot. **Check:** nothing moves and no program starts; `ps -ef | grep -i walk` shows nothing.

## 2. The package

From a copy of this repository on the Pi (only `robot/` is needed):

```
python3 -m pip install -e robot[gamepad]
python3 -m pytest robot/tests        # needs pytest; runs against the simulated bus, no hardware
```

Use the same Python environment as the runtime, which already has numpy, pygame and onnxruntime; pyserial is the one addition. **Check:** the tests pass, and `python3 -m soduck --help` lists the commands.

The program's own files are in `robot/soduck/data`:

- `guard_data.json`: the guard's model, from `spikes/ik_guard`.
- `torque_limits.json`: the torque limit for each arm servo, from `robot/tools/torque_limits.py`.
- `motions.json`: the stored motions of both stances, from `robot/tools/export_motions.py` (DESIGN 7.6). It is written from the stored-motion search's result, and this version holds the one of 2026-12-09.

## 3. The start checks

```
python3 -m soduck check --policy <policy file> [--gait <gait file>] [--imu-calibration <file>]
```

Each check prints one line: the policy file, the gait file (`polynomial_coefficients.pkl`), the IMU's calibration, the stored motions, the guard's data, the servo board (`/dev/ttyACM0`), I2C (`/dev/i2c-1`), then all seventeen servos and the old head IDs.

The defaults for the gait and calibration files are upstream's: the runtime's `scripts/` folder. Upstream's IMU class loads `imu_calib_data.pkl` from the folder the walking script is started in, so the fork is started from its own `scripts/` folder, with a copy of the seller's calibration file there. In stage 1 missing servos are expected and are reported, not fatal.

## 4. The fork's walking script

The fork is upstream's runtime with one script changed, `scripts/v2_rl_walk_mujoco.py`, in these ways and no others. The policy, its observation, the action scale and the low-pass filter stay upstream's code (DESIGN 7.5).

1. **The hardware layer.** `from mini_bdx_runtime.rustypot_position_hwi import HWI` becomes `from soduck.hwi import HWI`. Its interface is upstream's. It reads all seventeen servos in one transaction, reports the head's four joints at their targets, and reads `joints_offsets` (and the arm's `arm_offsets` and `arm_signs`) from the same `duck_config.json`.
2. **The controller instead of upstream's gamepad class.** `XBoxController` is not created. Instead the script creates one `soduck.controller.Controller`:
   - with the HWI;
   - with the stored sets from `soduck.library.load()`;
   - with `soduck.arm.FreeControl`, the gamepad (`soduck.gamepad.Device`) and the terminal (`soduck.commands.Terminal(sys.stdin)`);
   - with the head inputs of `soduck.com.HeadInputs` (zeros unless a contract file is given, decision 1);
   - with two callables, one returning the IMU's reading and one the two foot switches.

   It calls `start_checks()` once, with the files and devices of step 3.
3. **Every cycle, at 50 Hz, paused or not.**
   - `self.hwi.read()`, once: all seventeen servos in one transaction.
   - Then `step = controller.cycle(read=False)`, on that read. Upstream's script sleeps 0.1 s while paused; the fork does not, because the arm and the watches run every cycle.
   - `step.policy` False: no inference and no leg targets this cycle. The controller holds the legs, or they are off in Idle.
   - `step.policy` True: `self.last_commands = step.commands` (walking x, y, yaw, then the four head inputs), then `get_obs()`, which uses the same read, as upstream sets the commands before the observation. Then inference and the leg targets exactly as upstream, written with `set_position_all`. The head's targets go nowhere.
   - `step.fast` sets the phase frequency factor to 1.3, as LB does in upstream's script.
   - `step.events`:
     - `("gait_trim", +1 or -1)` changes `phase_frequency_factor_offset` by ±0.05, as upstream's d-pad up and down;
     - `("projector",)` and `("sound",)` act as upstream's X and B.
   - `step.halt`: torque is already off. Leave the loop and halt the Pi (`sudo shutdown -h now`).
4. **Unchanged:** `--save_obs`, `--replay_obs` and `--cutoff_frequency`. With `--replay_obs` the script runs the policy on the recorded observations and creates no controller, so replay compares the legs' path alone.

**Check, on a PC before the Pi** ([DESIGN 7.5](../DESIGN.md), "same output as the program on the robot"):

```
python robot/tools/compare_legs.py --obs robot_saved_obs.pkl --policy <policy file> --duck-config duck_config.json \
    --program seller=<copy of the seller's runtime> --program upstream=<upstream at c1876c5> --program fork=<the fork>
```

The observations are recorded on the robot with the seller's program and `--save_obs`, before the conversion. The tool runs each program's own walking script in replay with its hardware stubbed, and records the ten leg goals each would send. The fork must give the seller's goals within one servo step. Upstream's are listed to show where the seller's copy differs.

## 5. Running

- **On the robot:** from the fork's `scripts/` folder, the walking script as upstream starts it, e.g. `python3 v2_rl_walk_mujoco.py --onnx_model_path <policy>`. It starts idle; nothing moves until A is held (or `start` is typed) with the arm on its pad or the robot at a hub.
- **The arm without the policy** (stages 2 and 3): `python3 -m soduck run --port /dev/ttyACM0 [--record run.jsonl]`. The legs are held; Walk mode does nothing.
- **Trying the commands without hardware:** `python3 -m soduck run --sim --no-pad`, then type `help`.
- **The arm's servos, one at a time, off the robot:** `python3 -m soduck dump` and `python3 -m soduck setup` (BRINGUP.md, the arm's preparation). `setup` refuses unless the servo is alone on the bus, files every register before writing, and shows what it would write unless given `--write`.

## Going back to the seller's program

1. Remove the `#` from the line in `~/.bashrc`.
2. Switch the automatic login back on (`raspi-config`, *Console Autologin*).
3. Reboot.

The seller's copy and its files were never changed. With the arm fitted, the old program must not run: it drives servos 30 to 33, which no longer exist, and it knows nothing of the arm. Going back is for a Duck with its head refitted.
