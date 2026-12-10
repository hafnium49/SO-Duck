# Spikes for the ready-to-build design

Throwaway scripts written on 2026-12-04 to find out what [DESIGN.md](../../DESIGN.md) had to cover. They are kept so that its findings can be run again. They are not part of the study, have no tests, and are not run in CI. Nothing here has touched a robot.

| File | What it answers | Result |
| --- | --- | --- |
| `walk_arm.py` | Does the official walking policy carry the arm's weight? | `walk_arm.txt`. Parked arm: stands, does not walk ahead, falls backward with a dead IMU. Weight over the old head position, as low as possible: walks 1.74 m in 20 s against 1.91 m for the stock Duck; three of four other such postures fall in every run with a dead IMU. Overhead: falls. |
| `carry.py` | Which collision-free arm postures put the weight over the old head position? | `carry.json` |
| `passage.py` | Is there a way for the arm's cable from the yaw servo into the trunk? | `passage.png`. The mount's plug fills the neck socket; no passage is designed. |
| `state.py` and the stance run | How many targets are covered with the feet parallel, as the walking policy leaves them? | `stance.txt`. 79 covered and 88 reached, against 85 and 91 at the study's stance. |
| `pi_space.py` | Is there room in the body shell for the Raspberry Pi's board? | `pi_space.txt`. One pocket in the modelled shell; the Duck's own electronics are not modelled. |
| `duck_capture.py` | What is the owner's Duck, really? | Not run on a robot yet. See below. |

## Running them again

All but `walk_arm.py` and `duck_capture.py` run from the repository's root in the environment of `crosswise/requirements.txt`, after `python scripts/restore_assets.py` and `python collision/build_bvh.py`:

```bash
python spikes/ready-to-build/carry.py /tmp/carry.json
python spikes/ready-to-build/passage.py /tmp/passage.png
python spikes/ready-to-build/pi_space.py
python spikes/ready-to-build/state.py
```

**The stance run.** Work in a copy of the repository, never in the checkout. In the copy, change line 15 of `study/pose_test.py` from `yaw=np.deg2rad(10)` to `yaw=0.0`, then run `python hollow/postures.py --search` (about five minutes; it rewrites `hollow/targets.csv` in the copy) and `python spikes/ready-to-build/state.py`.

**`walk_arm.py`** needs the owner's walking-benchmark repository with its own environment and fetched assets:

```bash
<benchmark environment>/python spikes/ready-to-build/walk_arm.py <walking repository> <this repository> "$(cat spikes/ready-to-build/carry.json)"
```

The third argument adds the postures of `carry.json`, which put the weight over the old head position; `walk_arm.txt` was written this way on 2026-12-07 and repeats the first run's five cases to the digit. On Windows, give both repositories by paths without non-ASCII characters: MuJoCo cannot open a model file under such a path.

It treats the arm as rigid and makes the Duck's head weightless. That repository has since gained a simulation of the SO-Duck with the arm's joints; use that one for anything beyond repeating this spike.

## `duck_capture.py`

A read-only record of an Open Duck Mini v2 as it stands, for package 7.12 of the design. It runs on the Duck's Raspberry Pi with the walking program stopped, in the first command of the owner's sitting ([OWNER_TASKS.md](../../OWNER_TASKS.md#1-one-sitting-with-the-duck-as-it-is)), each run as one ssh command:

```bash
scp spikes/ready-to-build/duck_capture.py <duck>:
ssh <duck> 'python3 duck_capture.py'                                 # system and files
ssh <duck> '<runtime virtualenv>/bin/python duck_capture.py --bus'   # also the servos
```

**Do not log in to the Duck interactively to run it.** A Duck can start the walking program from `~/.bashrc`, and then every interactive login starts the walk: torque comes on and the legs go to the standing pose. The owner's Duck does this. Its `.bashrc` returns early when ssh runs a single command, so the commands above do not start the walk. Stopping the walking program with Ctrl+C leaves the torque on.

It writes `~/so_duck_capture.json`. Besides the system, the programs and the servos, it records the usual ways a program starts at login or at boot (login files, crontabs, systemd units, desktop autostart, automatic login on the console or a serial line; root's crontab only under sudo). When the walking program's copy is not a git checkout of its own, it records the size and checksum of every file in it, hidden folders left out, so that the copy can be compared with upstream's. The copy is the folder above `scripts/` when the walking script sits there, as in upstream, and otherwise the script's own folder; never the home folder. It makes no writing call to a servo and switches no torque. It reads neither the servos nor the IMU while the walking program runs or another process holds the servo port, and says why in the file. It cannot see which files another user's processes hold, so one that looks like a robot program by its command line counts as holding the port; run it with sudo to have every process inspected. It leaves out host name, network names and serial numbers, masks addresses in the text it keeps, and withholds any start-up or process line that looks as if it carries a key or a password. It keeps the names of paired Bluetooth devices, to show the gamepad. **It has been run only without a robot**: on a PC, and under Linux with a stand-in process holding a stand-in port. The first run on the Duck is also its first test on hardware. Read the file it writes before passing it on.

## Sources read

Not copied here. The design cites them at these versions:

- apirrone/Open_Duck_Mini_Runtime at `376de65` (programs; it carries no licence)
- apirrone/Open_Duck_Mini at `b23317a` (parts list, assembly guide, wiring diagram, policy file)
- apirrone/Open_Duck_Playground at `b9be205` (model)
- Raspberry Pi Zero 2 W product brief, April 2024, from datasheets.raspberrypi.com
- LeRobot, the SO follower driver, as installed by the owner (commit `1572482`)
