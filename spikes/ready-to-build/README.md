# Spikes for the ready-to-build design

Throwaway scripts written on 2026-12-04 to find out what [DESIGN.md](../../DESIGN.md) had to cover. The early design experiments below can be replayed separately. CI runs the [baseline stand-in](test_sitting.sh) for the later recording command. Nothing here has touched a robot.

| File | What it answers | Result |
| --- | --- | --- |
| `walk_arm.py` | Does the official walking policy carry the arm's weight? | `walk_arm.txt`. Parked arm: stands, does not walk ahead, falls backward with a dead IMU. Weight over the old head position, as low as possible: walks 1.74 m in 20 s against 1.91 m for the stock Duck; three of four other such postures fall in every run with a dead IMU. Overhead: falls. |
| `carry.py` | Which collision-free arm postures put the weight over the old head position? | `carry.json` |
| `passage.py` | Is there a way for the arm's cable from the yaw servo into the trunk? | `passage.png`. The mount's plug fills the neck socket; no passage is designed. |
| `state.py` and the stance run | How many targets are covered with the feet parallel, as the walking policy leaves them? | `stance.txt`. 79 covered and 88 reached, against 85 and 91 at the study's stance. |
| `pi_space.py` | Is there room in the body shell for the Raspberry Pi's board? | `pi_space.txt`. One pocket in the modelled shell; the Duck's own electronics are not modelled. |
| `pi_room.py` | How high can the Pi and its expansion board stand there, with upstream's own electronics in place? | `pi_room.txt`. 62 mm in upstream's CAD, and 3 mm beside the board. |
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

## `sitting.sh`: the optional check before the conversion

**Nothing waits for this** since 2026-12-23 ([where each reading is taken now](../../BRINGUP.md#before-the-conversion-the-duck-as-it-is)). It takes a record of the Duck as it is, with the Duck charged, switched on and on its box, as one command run in Git Bash on this PC: `bash spikes/ready-to-build/sitting.sh`. It waits up to two minutes for the Duck to start, then runs three steps, stopping for Enter before steps 2 and 3. Each step can also be run alone, as `sitting.sh 1`, `2` or `3`.
- **1**, on the box: stops the walking program, copies `duck_config.json` and the IMU's calibration file, runs the capture below without and with the servos, the bus probe twice ([bus_timing](../bus_timing/REPORT.md)) and the guard's timing ([ik_guard](../ik_guard/REPORT.md)). If it stops early, what it recorded comes back into a `step1-incomplete.*` folder of the record, apart from any complete one. A step that fails for any reason, a lost connection included, ends in a STOP.
- **2**, on the floor: starts the seller's walking program again with `--save_obs`, and logs the Pi's temperature, throttling and load each second. The log's under-voltage bit means nothing on this Pi ([WIRING.md](../../WIRING.md#the-5-v-budget)).
- **3**, back on the box: stops the walk, which writes its observations, reads the servos again, copies everything and the card image or fallback pair back, and requests Pi shutdown.

The Duck's addresses and key are read from `~/.so-duck/sitting.env`, outside the repository; the first address that answers is used. The stage commands write the file themselves, from the address they ask for once. Results go to `~/so-duck-record/<date>`. The copy of the Duck's card there can hold passwords and keys, so on Linux and macOS the script makes the folder readable by its owner alone. In Git Bash on Windows that setting does nothing (tried on 2026-12-10: `chmod` reports success and the folder's permissions stay as they were); there a home folder is already closed to the PC's other users, administrators aside, and the record is in it unless `SODUCK_RECORD` says otherwise.

**Read failures before the walk.** Step 1 now stops the combined command before the floor prompt if a required command fails. [The record check](check_baseline.py) expects the original ten leg and four head IDs, both probes to have all fourteen replies at the start and end, a nonempty timing run with a matching loop count and a return delay byte under each correct register ID. Each servo needs a numeric offset and both angle limits in the capture. The check accepts either offset reader and either the combined limit pair or separate minimum and maximum. It also needs the offset and both limits as the servo stores them, which the raw probe reads. pypot gives these registers in degrees about step 2048, so in the capture a stored offset of 0 reads −180 and one of −100 steps reads +8.84. A zero is a reading. Errors and missing fields stop step 1. Each probe writes a fresh file. Failed reads within the timing run remain evidence for review. This check does not qualify calibration, IMU status or walking. The IMU calibration file remains optional. A separate invocation of step 2 does not run step 1.

On SO-Duck 72a9335 a stand-in probe exiting with status 3 still produced the success message. With the changes here, `bash spikes/ready-to-build/test_sitting.sh` rejects failed commands, a skipped bus capture, empty timing data, a missing final reply, absent or swapped register data and a silent probe after a successful run. The test uses the probe's simulated bus and a stand-in home directory. On d1d006b the calibration was kept only in pypot's degrees, and the test replaced the capture script, so it could not show this. The test now runs the real script on a stand-in for pypot. No physical readings were taken.

**Backup integrity.** A dry run prints the scripts and leaves the record directory alone. On a real run step 3 stages the card image in the private record directory. A failed card read now fails the pipeline even when compression succeeds. The fallback publishes the home archive and system list together by renaming their staging directory to a fresh `fallback-*` directory in the same record. Both files belong to that attempt. Previous pairs remain intact. A file that the Duck's user cannot read, a missing boot configuration or a failed package list is named in `notes.txt` beside them and does not stop the copy. If the transfer itself fails, the part of the home archive that arrived is kept in an `incomplete-fallback-*` directory. Part of a card image is deleted. Failed transfers stop the sequence before remote cleanup and shutdown. A successful transfer does not prove that the card can be restored or booted.

The stand-in test reproduced a dry run overwriting an existing image on SO-Duck 203a3f4. On d1d006b one unreadable file, or a missing `/boot/firmware/config.txt`, discarded the whole home archive. The updated test covers these cases, failed reads with partial output, a transfer cut short, both successful copy paths and local file permissions. No physical card was read.

**Evidence from the walk.** Step 2 records its start time on the Pi. Step 3 checks for a complete list of observations with at least one entry, a Pi monitor log and a servo capture newer than that marker. The capture reads the servos before it lists the software, while they are still warm. The monitor must have at least one sample with both temperature and throttling fields. A traceback or missing temperature for any of the fourteen servos also makes the record incomplete. The check reads the observation file's pickle opcodes and never loads it. File times rely on a consistent Pi clock. They do not prove that the walk was long enough or that the observations can be replayed.

An unsuccessful stop halts the sequence. After a successful stop, a missing record still permits the copy and normal shutdown request. The command reports an incomplete baseline and returns failure. Once the Pi is down it also says to switch the Duck off, since the walk ends with the servos' torque on. Each walk starts with one pending temperature read. Step 3 consumes it before capture so a transfer retry checks the original temperatures and observations while the working directory remains available. A missed or failed first reading stays incomplete even if the servos would answer on retry. After a STOP, leave the Duck as it is unless the command also says to switch it off.

On SO-Duck 78b9fa7 the stand-in accepted a failed temperature read. On d1d006b it accepted the empty list that a walk saves if it never leaves pause. The updated test also exercises that list, a file cut short, a missing walk, an old observation file, a missing monitor log, a transfer retry, and the two distinct stop and backup outcomes. No physical walk has been recorded here.

**Shutdown status.** On SO-Duck 98b7e11 the stand-in refused both shutdown commands and step 3 still printed the completion and switch-off message. On d1d006b a connection lost because the Pi went down was reported as a failure. The request's own status cannot settle it, so the Pi first replies that the request arrived, and step 3 then asks whether it still answers. Three missed answers in a row count as down, within three minutes. A refusal, a request without that reply, or a Pi that still answers after that, reports STOP and leaves the Duck on, with the local backup intact, until the command says otherwise. The test uses stand-ins for both shutdown commands, an accepted request without effect, and a connection lost before the request, by the shutdown and without one. A Pi that received the request, refused it and lost the network in the same moment would look the same as one that is down. The backup is complete by then, and the message still waits for the Pi's green light.

**Two things that would have gone wrong on the Duck**, found by `test_sitting.sh`, which runs the remote parts against a stand-in home folder with a fake walking program, in CI:
- A background job started from a non-interactive shell ignores SIGINT. Python then installs no KeyboardInterrupt handler, so step 3 could not have stopped the walk, and the observations, written only as the walk stops, would have been lost. Step 2 turns job control on (`set -m`) before starting it. With `set -m` removed, the test fails at "the walk step 2 started ignores SIGINT".
- The seller's program reads the gamepad through pygame, whose event loop needs a display driver. Started without a terminal, it is given SDL's display-less one (`SDL_VIDEODRIVER=dummy`), and step 2 stops if the walk's log shows a traceback in its first 8 s. Whether the gamepad answers this way is seen on the Duck, in the walk; if it does not, [OWNER_TASKS.md](../../OWNER_TASKS.md#only-if-something-is-found) says what follows.

## `duck_capture.py`

A read-only record of an Open Duck Mini v2 as it stands, for package 7.12 of the design. It runs on the Duck's Raspberry Pi with the walking program stopped, at [stage 1](../../BRINGUP.md#stage-1-the-pi-in-the-body), or in the optional check above, each run as one ssh command:

```bash
scp spikes/ready-to-build/duck_capture.py <duck>:
ssh <duck> 'python3 duck_capture.py'                                 # system and files
ssh <duck> '<runtime virtualenv>/bin/python duck_capture.py --bus'   # also the servos
```

**Do not log in to the Duck interactively to run it.** A Duck can start the walking program from `~/.bashrc`, and then every interactive login starts the walk: torque comes on and the legs go to the standing pose. The owner's Duck does this. Its `.bashrc` returns early when ssh runs a single command, so the commands above do not start the walk. Stopping the walking program with Ctrl+C leaves the torque on.

It writes `~/so_duck_capture.json`. Besides the system, the programs and the servos, it records the usual ways a program starts at login or at boot (login files, crontabs, systemd units, desktop autostart, automatic login on the console or a serial line; root's crontab only under sudo). When the walking program's copy is not a git checkout of its own, it records the size and checksum of every file in it, hidden folders left out, so that the copy can be compared with upstream's. The copy is the folder above `scripts/` when the walking script sits there, as in upstream, and otherwise the script's own folder; never the home folder. It makes no writing call to a servo and switches no torque. Offsets and angle limits are in pypot's degrees. The registers as stored are in the raw probe's file. It reads neither the servos nor the IMU while the walking program runs or another process holds the servo port, and says why in the file. It cannot see which files another user's processes hold, so one that looks like a robot program by its command line counts as holding the port; run it with sudo to have every process inspected. It leaves out host name, network names and serial numbers, masks addresses in the text it keeps, and withholds any start-up or process line that looks as if it carries a key or a password. It keeps the names of paired Bluetooth devices, to show the gamepad. **It has been run only without a robot**: on a PC, and under Linux with a stand-in process holding a stand-in port. The first run on the Duck is also its first test on hardware. Read the file it writes before passing it on.

## Sources read

Not copied here. The design cites them at these versions:

- apirrone/Open_Duck_Mini_Runtime at `376de65` (programs; it carries no licence)
- apirrone/Open_Duck_Mini at `b23317a` (parts list, assembly guide, wiring diagram, policy file)
- apirrone/Open_Duck_Playground at `b9be205` (model)
- Raspberry Pi Zero 2 W product brief, April 2024, from datasheets.raspberrypi.com
- LeRobot, the SO follower driver, as installed by the owner (commit `1572482`)
