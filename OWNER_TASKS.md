# What the owner does

This is the whole list of what a person must do for the SO-Duck. Everything else is the builder's: computing, CAD, the program, and preparing every command the robot runs.

**The rule** (the owner's, 2026-12-09): no silent human tasks, and as few as possible.
- No other document may give the owner a task, a question or a decision that is not here. Each line that does links the item here. [`scripts/check_owner_tasks.py`](scripts/check_owner_tasks.py) fails CI otherwise.
- Before a task is added, it is designed away if it can be: computed, taken at its worst case, replaced by an option that works either way, or folded into a step the owner takes anyway.
- What is left is told to the owner, not only written down.

Each item says why it cannot be removed. The ones taken off on 2026-12-10, and how, are [at the end](#taken-off-on-2026-12-10).

## 1. One sitting with the Duck as it is

Before anything on the Duck changes. About 20 minutes of yours. Then it waits on the box for up to an hour with nothing for you to do.

Nothing an assistant produces goes onto the robot except by your hand (your rule, HANDOFF.md). So the builder has prepared three commands, and you paste each into Git Bash on this PC, in the SO-Duck folder, when its step comes. (In PowerShell, `bash` is WSL's, which cannot reach the Duck's key.)

```bash
bash spikes/ready-to-build/sitting.sh 1
bash spikes/ready-to-build/sitting.sh 2
bash spikes/ready-to-build/sitting.sh 3
```

Each runs non-interactive ssh commands and brings its results back to this PC, to `so-duck-record` in your home folder. The Duck's address is in a file the builder wrote on this PC, outside the repository. If a command prints **STOP**, leave the Duck as it is and tell the builder. The builder reads the results while you go on.

1. **Weigh it** on a kitchen scale, and tell the builder the figure.
2. **Charge the battery, put the Duck on a box with its feet off the floor, and switch it on.** Paste the first command. It stops the walking program (the servos keep their torque and hold the pose), copies the configuration and the IMU's calibration file, runs the capture with and without the servos, the bus probe twice and the guard's timing on the Pi. About 5 minutes.
3. **Set it standing on the floor and paste the second command.** It starts the seller's walking program again, recording the policy's observations, and logs the Pi's temperature, throttling and load.
4. **Walk it with the gamepad for two minutes,** as usual: forward, turning, stopping. Lift it back onto the box.
5. **Paste the third command.** It stops the walk, reads the servos' temperatures, copies the logs and the SD card, and shuts the Pi down. Up to an hour; switch the Duck off when it says so.

**What the commands run** ([`sitting.sh`](spikes/ready-to-build/sitting.sh); [BUILD_PLAN.md](BUILD_PLAN.md) section 2): [`duck_capture.py`](spikes/ready-to-build/duck_capture.py), which also reads the legs' calibration registers and the IMU's status; [`bus_probe.py`](spikes/bus_timing/bus_probe.py), as its [report](spikes/bus_timing/REPORT.md) gives; `bench_pi.py` ([report](spikes/ik_guard/REPORT.md)); the seller's `--save_obs` ([robot/INSTALL.md](robot/INSTALL.md)). The SD card is copied as an image if `sudo` needs no password, and otherwise as the files that rebuild it. Every command only reads, except stopping and starting the seller's walking program and shutting the Pi down.

**Why it cannot be removed.** Someone has to weigh the Duck, switch it on and walk it. Your rule puts the commands in your hands; see [decisions](#decisions-that-wait-on-no-one) for the one change that would take the pasting off this list.

## 2. Where heavy computing runs

The owner's choice alone (HANDOFF.md, "What the owner has decided", item 7). The builder does not suggest a place.
- **#26's search of the stored motions** for both stances. Its work order is `spikes/stored_motions/README.md` on #26's branch: Linux or WSL2, about 3 GB of free memory, no GPU.
- **The walking repository's runs** ([BUILD_PLAN.md](BUILD_PLAN.md) section 10).

**Why it cannot be removed.** It is the owner's rule that only the owner chooses this.

## 3. Print and buy

After the builder's CAD work ([BUILD_PLAN.md](BUILD_PLAN.md) section 4). The guide is BUILD_PLAN section 6 and [hollow/BUILD.md](hollow/BUILD.md).
1. **Print `forearm_roll_to_wrist` first** and slide a servo into its seat. Tell the builder only if the seat needs more than light filing: the builder then changes the clearance in CAD before the rest is printed.
2. **Print the other two parts and the parking pad. Weigh the three parts** and pass the weights on. The walking repository needs the printed weights.
3. **Buy** the purchase list of [WIRING.md](WIRING.md).

**Why it cannot be removed.** Printing, weighing and buying need hands. The separate test print that used to come first is now the first part of this print. It costs no extra task when the seat fits.

## 4. Convert the body

[CONVERSION.md](CONVERSION.md), battery disconnected. At its step 1, with the body open, also photograph the inside. Read three labels to the builder: the cells, the protection board and the regulator. The builder checks them against [WIRING.md](WIRING.md)'s budget at once.

**Why it cannot be removed.** It is the build itself. The labels and photographs used to be a separate session before anything was bought. They are now read when the body is open anyway, and the stop and the cables are chosen so the purchases do not depend on them.

## 5. Bring-up

[BRINGUP.md](BRINGUP.md), stage by stage, as the operator, with the builder reading the program's output.

**Why it cannot be removed.** A person has to be there, with a hand on the independent stop.

## 6. Maintenance

[MAINTENANCE.md](MAINTENANCE.md): after the first hour of walking, then every 5 hours, and after any fall.

**Why it cannot be removed.** It is a look and a screwdriver.

## Only if something is found

Each happens only if the builder finds the condition, and the builder says so at once.

- **The IMU reports an error** in sitting 1: push the Pi's expansion board back onto its header, with the battery disconnected, before the walk.
- **The Duck does not answer the gamepad** in sitting 1's walk: lift it back onto the box and paste the third command as usual. The builder starts the walk another way for a second try.
- **The legs hold no calibration** in sitting 1: calibrate them with the builder, then walk the Duck again.
- **A rating read at the conversion is short** of WIRING.md's budget: the builder names the part to fit before the conversion's step 7.
- **The Pi with its board does not fit the pocket** at the conversion's step 5: send a photograph. The builder gives another place from the step 1 photographs.
- **The yaw servo's plugs touch `Rotation_Pitch_SO101`** at shoulder yaw's ends, in the build's first hand sweep (`hollow/BUILD.md`, the checklist's item 9): tell the builder, who limits shoulder yaw to ±100°.
- **A part needs a printed holder** because nothing else holds it safely (the Pi's expansion board, or a part kept by decision 5): say yes or no. A fourth printed part is a non-goal of DESIGN section 3, so this stays yours. The builder gives its weight and cost first.
- **The builder moves to a new PC:** give it the privacy hook's term list, which is private and not in the repository (HANDOFF.md, rules).

## Decisions that wait on no one

The work goes on with these as they stand. Say if you want one changed.

- **Decisions 1 to 9** of [BUILD_PLAN.md](BUILD_PLAN.md) section 0: the recommendations.
- **Decision 7, publishing a fork of upstream's runtime and asking upstream for a licence:** yours alone. Until you choose, the program is installed from a local fork that is never pushed ([robot/INSTALL.md](robot/INSTALL.md)). Nothing waits on it.
- **Decision 8, which arm:** any follower of the 7.4 V kind. Its settings, and any LeRobot calibration, are read and recorded before anything is written.
- **What the arm does when the robot falls:** option 1 of [BRINGUP.md](BRINGUP.md), holding where it is at a lowered torque limit, with a check of the arm after any fall.
- **The pickup:** the clip with the fixed jaw on the cube's far face, backed off 21 mm. #26's search uses it.
- **Who runs the sitting's commands:** you, by your rule that nothing an assistant produces goes onto the robot except by your hand. If you let the builder run them over ssh while you are there, the three pastes go away and the sitting is only weighing, switching on and walking.
- **The order of the past actions in the policy's input:** open with you in the walking repository. The program keeps upstream's order until it is settled.

## Taken off on 2026-12-10

| Was the owner's | Now |
| --- | --- |
| Take the SD card out and copy it; copy `duck_config.json` and the IMU's calibration file | Copied over ssh by the sitting's commands, no card taken out |
| Run the capture and the bus probe, each its own step | Inside the sitting's first command |
| Read the legs' calibration registers | The capture with `--bus`, in the first command |
| Hold the expansion board down before the conversion; check the BNO055 | The capture reads the IMU's status. The board is held down at the conversion's step 5, as it already was |
| Time the guard on the Pi (`bench_pi.py`) | Inside the sitting's first command |
| Drift over a measured distance in the walk record | Dropped. Stage 5 compares what the program records |
| Fill in a sheet of cells, protection board, regulator, servo board and ports, with photographs | Three labels and photographs at the conversion's step 1, when the body is open anyway |
| Which port carries which chain | Not needed: the arm's lead goes on a three-way lead at any board port, which works either way |
| The stop's rating from the sheet | It is bought for the worst case (WIRING.md) |
| Weigh one kit cable | Not needed: the six arm cables are bought at 26 AWG, about 5 g a metre, under the 6.5 g at which a posture is lost |
| Look whether the shell lifts 12 mm in place with the mount through it | The builder settles the order in CAD ([BUILD_PLAN.md](BUILD_PLAN.md) section 4) |
| Confirm that the front of the body is free for the arm's cable | Seen at the conversion with the shell off. If it is blocked, the cable takes the rear gap, the designed fallback |
| The separate test print and its report | The first part of task 3. Report only a tight seat |
| Whether a spare Pi is at hand for bench work | Not needed: stage 2 runs on the Duck's own Pi, through the follower's board |
| Whether the horns, servo cases and shafts are metal | Not needed: one thread-locker that is safe on plastics goes on every screw into a servo or a horn (MAINTENANCE.md) |
| Turn an SO-101's base to its yaw ends to see whether the plugs touch | Watched in the build's first hand sweep, which turns it there anyway |
| Unplug a servo under power at stage 2 | Removed. The simulated bus tests what a lost servo does (`robot/tests`) |
| The fall rule and the pickup clip | Decided as above, and changeable |
| Wording fixes and a stale comment offered for an answer | The builder does them |
| Deleting merged branches, removing two mesh folders | Dropped: nothing waits on them |
