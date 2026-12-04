# Spikes for the ready-to-build design

Throwaway scripts written on 2026-12-04 to find out what [DESIGN.md](../../DESIGN.md) had to cover. They are kept so that its findings can be run again. They are not part of the study, have no tests, and are not run in CI. Nothing here has touched a robot.

| File | What it answers | Result |
| --- | --- | --- |
| `walk_arm.py` | Does the official walking policy carry the arm's weight? | `walk_arm.txt`. Parked arm: stands, does not walk ahead, falls backward with a dead IMU. Weight over the old head position: walks 1.74 m in 20 s against 1.91 m for the stock Duck. Overhead: falls. |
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
<benchmark environment>/python spikes/ready-to-build/walk_arm.py <walking repository> <this repository>
```

It treats the arm as rigid and makes the Duck's head weightless. That repository has since gained a simulation of the SO-Duck with the arm's joints; use that one for anything beyond repeating this spike.

## `duck_capture.py`

A read-only record of an Open Duck Mini v2 as it stands, for package 7.12 of the design. The owner runs it on the Duck's Raspberry Pi with the walking program stopped:

```bash
python3 duck_capture.py          # system and files
python3 duck_capture.py --bus    # also the servos; run inside the walking program's Python environment
```

It writes `~/so_duck_capture.json`. It makes no writing call to a servo, switches no torque, and leaves out host name, network names, addresses and serial numbers. **It has been run only on a PC with no robot attached**, where every hardware reading reports "not available". The first run on the Duck is also the first test of the script. Read the file it writes before passing it on.

## Sources read

Not copied here. The design cites them at these versions:

- apirrone/Open_Duck_Mini_Runtime at `376de65` (programs; it carries no licence)
- apirrone/Open_Duck_Mini at `b23317a` (parts list, assembly guide, wiring diagram, policy file)
- apirrone/Open_Duck_Playground at `b9be205` (model)
- Raspberry Pi Zero 2 W product brief, April 2024, from datasheets.raspberrypi.com
- LeRobot, the SO follower driver, as installed by the owner (commit `1572482`)
