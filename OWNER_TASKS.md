# What the owner does

This is the whole list of what a person must do for the SO-Duck. Everything else is the builder's: computing, CAD, the program, and preparing every command the robot runs.

**The rule** (the owner's, 2026-12-09): no silent human tasks, and as few as possible.
- No other document may give the owner a task, a question or a decision that is not here. Each line that does links the item here. [`scripts/check_owner_tasks.py`](scripts/check_owner_tasks.py) fails CI otherwise.
- Before a task is added, it is designed away if it can be: computed, taken at its worst case, replaced by an option that works either way, measured by the robot anyway, or folded into a step the owner takes anyway. Nothing is weighed, read off a label or measured by hand for the builder.
- What is left is told to the owner, not only written down.

Each item says why it cannot be removed. The ones taken off on 2026-12-10, and how, are [at the end](#taken-off-on-2026-12-10).

## 1. One sitting with the Duck as it is

Before anything on the Duck changes. About 15 minutes of yours; then it copies for up to an hour with nothing for you to do.

1. **Charge the battery, put the Duck on its box with its feet off the floor, and switch it on.**
2. **Paste one command into Git Bash on this PC** (in PowerShell, `bash` is WSL's, which cannot reach the Duck's key):
   ```bash
   bash <the SO-Duck folder>/spikes/ready-to-build/sitting.sh
   ```
3. **Do what it says, pressing Enter after each:** set the Duck standing on the floor; walk it with the gamepad for about two minutes, as usual; lift it back onto its box.
4. **Switch the Duck off when it says so.**

If it prints **STOP**, tell the builder, and leave the Duck as it is unless it also says to switch it off. Results go to `so-duck-record` in your home folder, and the builder reads them while you go on. The Duck's address is in a file the builder wrote on this PC, outside the repository.

**What the command runs** ([`sitting.sh`](spikes/ready-to-build/sitting.sh); [BUILD_PLAN.md](BUILD_PLAN.md) section 2): [`duck_capture.py`](spikes/ready-to-build/duck_capture.py), which also reads the legs' calibration registers and the IMU's status; [`bus_probe.py`](spikes/bus_timing/bus_probe.py), as its [report](spikes/bus_timing/REPORT.md) gives; `bench_pi.py` ([report](spikes/ik_guard/REPORT.md)); the seller's walking program with `--save_obs` ([robot/INSTALL.md](robot/INSTALL.md)), with the Pi's temperature, throttling and under-voltage flag logged each second. The backup is a card image or a fallback pair of files. The command reports an incomplete walk, or a Pi that did not shut down, even if the backup finished. It says to switch the Duck off only once the Pi has stopped answering. It only reads, except stopping and starting the seller's walking program and shutting the Pi down.

**Why it cannot be removed.** Someone has to switch the Duck on, set it down and walk it. Your rule puts the command in your hands; see [decisions](#decisions-that-wait-on-no-one) for the one change that would take the paste off this list.

## 2. Where heavy computing runs

The owner's choice alone (HANDOFF.md, "What the owner has decided", item 7). The builder does not suggest a place.
- **#26's search of the stored motions** for both stances. It ran in full on 2026-12-10, on the code as reviewed in #38, in 1 hour 21 minutes on one thread and 2.8 GB at its peak, so nothing waited on this choice for it then. A change to the search, or another walking hub, needs it again, and the walking hub may move ([B13](BUILD_PLAN.md#builder)). Its work order is `spikes/stored_motions/README.md`: Linux or WSL2, about 3 GB of free memory, no GPU.
- **The walking repository's runs** ([BUILD_PLAN.md](BUILD_PLAN.md) section 10).

**Why it cannot be removed.** It is the owner's rule that only the owner chooses this.

## 3. Print and buy

Step 1 can be done now. Steps 2 and 3 come after the builder's work that [What is left](BUILD_PLAN.md#what-is-left) names for each, and the builder says when. The guide is BUILD_PLAN section 6 and [hollow/BUILD.md](hollow/BUILD.md).
1. **Print `forearm_roll_to_wrist` first** and slide a servo into its seat. This one can be printed now, and is printed again only if its settings change. Tell the builder only if the seat needs more than light filing: the builder then changes the clearance in CAD before the rest is printed.
2. **Print the other two parts and the parking pad,** with the settings the builder then names. The [roadmap](HANDOFF.md#what-comes-next-in-order) reopens the neck mount design for strength and balance checks under §4. The three-wall mount (#64) is the current CAD baseline.
3. **Buy** the purchase list of [WIRING.md](WIRING.md).

**Why it cannot be removed.** Printing and buying need hands. Nothing printed is weighed: see [the end](#taken-off-on-2026-12-10).

## 4. Convert the body

[CONVERSION.md](CONVERSION.md), battery disconnected. Before unplugging anything, take one phone photograph of the inside: the way back follows it.

At step 5, check fit, wire reach and clearance for the [chosen layout](WIRING.md#the-pis-place). The support simulation allows the original rear location and the two optional front positions. For a different arrangement, leave the system unpowered and report the change for a new support check.

**Why it cannot be removed.** It is the build itself. Nothing is read, weighed or measured for the builder on the way.

## 5. Bring-up

[BRINGUP.md](BRINGUP.md), stage by stage, as the operator, with the builder reading the program's output.

For stage 2 guarded motion only, with both supplies disconnected, secure the unpowered legs on the stand in the study hub geometry. In degrees, left then right in hip yaw, roll, pitch, knee, ankle order, the model gives (10, 0, −22.92, 71.62, −48.70) and (−10, 0, 22.92, 71.62, −48.70). The arm starts supported at its study hub (−42.11, 13.09, −30.21, −8.68, −4.60, 30.78) with jaw closed. Keep the stand and restraints outside the arm sweep. If the arrangement cannot be secured and verified, stop there. The fixture flag confirms these conditions. Only the follower board powers up for this test. Support the arm before cutting power. The park pad goes on later.

For the stage 3 voltage comparison, connect the independent board meter with power disconnected. Record its reading over the same steady hold as the gripper samples in the [electrical record](WIRING.md#recording-under-load).

**Why it cannot be removed.** A person has to be there, with a hand on the independent stop.

## 6. Maintenance

[MAINTENANCE.md](MAINTENANCE.md): when the program says an inspection is due, and after a fall or a transport. The builder reads the program's recordings.

**Why it cannot be removed.** It is a look and a screwdriver.

## Only if something is found

Each happens only if the builder finds the condition, and the builder says so at once.

- **The IMU reports an error** in the sitting: push the Pi's expansion board back onto its header, with the battery disconnected, before the walk.
- **The Duck does not answer the gamepad** in the sitting's walk: lift it back onto its box and press Enter as usual. The builder starts the walk another way for a second try.
- **The legs hold no calibration** in the sitting: calibrate them with the builder, then walk the Duck again.
- **A part of the supply is short:** the protection board trips or the battery sags past [WIRING.md](WIRING.md)'s thresholds at bring-up stage 3 or 4, with the robot hanging, or the Pi's under-voltage flag is set in the sitting or at stage 1. Fit the board, cells or regulator of the next rating that the builder names.
- **The Pi with its board does not fit the pocket** at the conversion's step 5: send a photograph. The builder gives another place from it and the step 1 photograph.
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
- **The arm's torque limits:** as set, from the study's postures. The stored motions ask for more at four joints by the same rules, but none reaches 95 % of its servo's limit, and stage 2 checks each ([robot/README.md](robot/README.md), "Not yet"). Raising them lets the arm push harder, also against something in its way.
- **A park while a servo watch's trip lasts:** refused. With a servo that stays too hot, the program can then neither park nor shut down; the independent stop ends it, and the arm drops. The other way lets the park go on, moving a servo that the watch has just stopped.
- **RB in the middle of a jog:** the stick jogs no more, the arm brakes to a stop within the limit that keeps the balance, and then goes to stored motions. The other way stops it dead, past that limit.
- **The stored targets:** 78 of the study's 85 at the study's stance, and 75 at the walking stance ([spikes/stored_motions](spikes/stored_motions/README.md)). The other seven, 3, 12, 63, 81, 83, 91 and 95, have no posture there that passes every rule of the search, such as 5 mm between the arm's own bodies and a checked path from the hub. Four of them, 3, 12, 81 and 83, are stored at the walking stance. The other way relaxes a rule for those seven and runs the search again.
- **The baseline walk in the sitting:** kept. Dropping it leaves switch on, paste, switch off, but stage 5 then compares the program with simulation only, and a worn or miscalibrated Duck can no longer be told from a worse program.
- **Who prints the three parts and the parking pad:** you. Ordering them from a printing service with the purchase list takes the printing off. The service must print PLA at the guide's settings (two walls, three on the mount, 15 % infill) or the weight margin no longer holds, and a tight seat shows only at assembly.
- **Who runs the sitting's command:** you, by your rule that nothing an assistant produces goes onto the robot except by your hand. If you let the builder run it over ssh while you are there, the paste and the Enter presses go away: the builder starts each step when you say the Duck is in place.
- **The order of the past actions in the policy's input:** open with you in the walking repository. The program keeps upstream's order until it is settled.

## Taken off on 2026-12-10

| Was the owner's | Now |
| --- | --- |
| Take the SD card out and copy it; copy `duck_config.json` and the IMU's calibration file | Copied over ssh by the sitting's command, no card taken out |
| Run the capture and the bus probe, each its own step | Inside the sitting's command |
| Paste three commands in turn | One command, which waits for the Duck to start and says when to press Enter |
| Read the legs' calibration registers | The capture with `--bus`, in the sitting's command |
| Hold the expansion board down before the conversion; check the BNO055 | The capture reads the IMU's status. The board is held down at the conversion's step 5, as it already was |
| Time the guard on the Pi (`bench_pi.py`) | Inside the sitting's command |
| Drift over a measured distance in the walk record | Dropped. Stage 5 compares what the program records |
| Weigh the Duck; weigh the head and neck once off | Not needed. The SO-Duck walking training scales every body's mass by 0.9 to 1.1, the arm's included, and adds −0.05 to +0.1 kg to the trunk ([BUILD_PLAN.md](BUILD_PLAN.md) section 10), so it takes the model's masses; the head is not in that model. If the Duck is outside those ranges, stage 5 shows it and the policy is trained again with wider ones. The seller's offer was not needed either |
| Weigh the three printed parts | Not needed. Printed with the guide's settings they stay within the margin of [hollow/BUILD.md](hollow/BUILD.md). A link heavier than it shows at stage 2 as a reach that stops on its position error, and the builder drops that posture |
| Fill in a sheet of cells, protection board, regulator, servo board and ports; later, read three labels and photograph the inside at the conversion | Not needed. Stage 3's recording shows whether the protection board and cells hold the arm's load. The sitting's log of the Pi's under-voltage flag shows whether the regulator holds the Pi, whose load the conversion does not raise. The stop is bought for the worst case ([WIRING.md](WIRING.md)) |
| Which port carries which chain; a label on every plug | Not needed: the servo board's ports are interchangeable and every plug is keyed. One phone photograph before unplugging is what the way back follows |
| Measure each cable in the body along its new route, and fit new ones | Not needed: the originals reach, since the Pi's new place is nearer than the head was. They are rerouted uncut and their slack tied |
| Count the hours walked between inspections; read the recordings at each | The program counts the hours and says when an inspection is due; the builder reads the recordings |
| Weigh one kit cable | Not needed: the six arm cables are bought at 26 AWG, about 5 g a metre, under the 6.5 g at which a posture is lost |
| Look whether the shell lifts 12 mm in place with the mount through it | Not needed: the builder trimmed the mount in CAD so that the shell goes over it, and the mount goes on at the conversion ([BUILD_PLAN.md](BUILD_PLAN.md) section 4) |
| Confirm that the front of the body is free for the arm's cable | Seen at the conversion with the shell off. If it is blocked, the cable takes the rear gap, the designed fallback |
| The separate test print and its report | The first part of task 3. Report only a tight seat |
| Whether a spare Pi is at hand for bench work | Not needed: stage 2 runs on the Duck's own Pi, through the follower's board |
| Whether the horns, servo cases and shafts are metal | Not needed: one thread-locker that is safe on plastics goes on every screw into a servo or a horn (MAINTENANCE.md) |
| Turn an SO-101's base to its yaw ends to see whether the plugs touch | Watched in the build's first hand sweep, which turns it there anyway |
| Unplug a servo under power at stage 2 | Removed. The simulated bus tests what a lost servo does (`robot/tests`) |
| The fall rule and the pickup clip | Decided as above, and changeable |
| Wording fixes and a stale comment offered for an answer | The builder does them |
| Deleting merged branches, removing two mesh folders | Dropped: nothing waits on them |
