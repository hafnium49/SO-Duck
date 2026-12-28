# What the owner does

This is the whole list of what a person must do for the SO-Duck. Everything else is the builder's, which is Claude in its sessions on this repository: computing, CAD, the program, and preparing every command the robot runs.

**Where to begin:** [print and buy](#3-print-and-buy). First the two looks at the Duck, a quarter of an hour. Then both can start, in either order. How this list is kept is [at its end](#how-this-list-is-kept).

**How long it takes.** The program's times are measured with simulated servos. The hours of work by hand are guesses, for nobody has done it yet:

| What | Your hands | Waiting |
| --- | --- | --- |
| The two looks, the orders, the room measured | An evening | The servo cables up to three weeks, the rest mostly within ten days |
| The two plates | A quarter of an hour each, and the supports out | About a day each |
| The stand | An afternoon | A night for the glue |
| The stop's lead, the seven servos prepared | An evening | |
| The arm built on the table | Two evenings | |
| The body converted | A weekend. You can stop for the night after any step | The Duck charged the day before |
| Stages 1 to 4 | Three evenings: the program alone runs [25, 70 and 62 minutes](BRINGUP.md#how-a-stage-is-run) in stages 2, 3 and 4 | A charge between two stages |
| Stages 5 and 6 | An evening each | |

So the first steps on the floor come some four to five weeks after the order, and the parcels are the longest part of it.

## 3. Print and buy

One print job, one list to buy, a wooden stand, and the stop's lead. The files and the list are final. **First bring this repository up to date on your PC (in its folder: `git switch main`, then `git pull`; if git speaks of changes of your own, `git stash -u` puts them aside, and the two come again)** and look at one servo of the follower arm: it has to be a 7.4 V one ([why](WIRING.md#when-the-parcels-come)). After the two looks below nothing has to be tried or reported in between.

**Before anything is printed or ordered, two looks at the Duck,** a quarter of an hour, with this repository's folder open on the PC, on Windows in the Git Bash window of [Git for Windows](#5-bring-up), and the drivers for the Duck's own screws ([upstream's guide](https://github.com/apirrone/Open_Duck_Mini/blob/v2/docs/assembly_guide.md) names them; if they are not at hand, these alone are bought first). It was bought, and what is not as in upstream's drawings would else show with its head off, after two days of printing:
- **Its computer.** **The gamepad stays off:** without it the walking program ends by itself, and the legs hold still. Hold the Duck by its body, its soles on the floor and your fingers away from its hips and knees, and switch it on. Once its computer has started, the legs jerk into their standing pose and hold; then let go. Two minutes after the switch: `bash robot/stage.sh off`. It asks for the Duck's user name and address once, and names the two commands that make a key if your PC has none for the Duck yet; they want the password that came with the Duck. The second one then offers to try a login: do not, for each login starts the seller's walking program once more. It reads what stage 1 will need and changes nothing. **Only the line "The Duck's computer, as the plan expects it" means go on.** If it could not be looked at, once more. If it still says so, or that the computer differs, or if none of these lines comes, nothing is printed or ordered until a session has seen its lines. If it ends in a STOP that you cannot mend at once, the Duck is still on: one hand on its body, and its power switch off, as you always did. Otherwise it waits for Enter before it switches the Pi off. The legs stay stiff then. When it says to switch the power off, one hand on the body and the other at the switch: there the legs give way. The stop that it speaks of does not exist yet.
- **Its inside.** The power switch off, the Duck on its side on a folded towel. The tail and the front cover off, slowly, for wires may run to them, each cover's screws in a cup of their own; the cells stay in, a lamp, nothing else touched. **The cells' ends, the small board beside them, the charger's socket and their wires up to the switch are live although it is off: no driver, screw, ring or finger there.** Along the plate under the roof, from behind: the mount and its brackets fit upstream's plate, one piece without a seam across it. **With a plate of two pieces, or if you cannot see its whole width, print no mount and no bracket:** delete them from both plates in the slicer, send a photograph, and print the rest, which fits any Duck. The order waits until a session has answered. Then the cells, the servo board with its two supply wires, and the space behind the hips where the Pi will lie, 67 × 32 mm and 12 mm high with its board; a few thin wires in it do not matter: a photograph of each, so that the print on the cells can be read. If it is a pack without a plug instead of two loose cells, or something fills that space, start a session with the photographs before you buy. Then both covers go on again with their own screws, no wire between the edges.

The guide is BUILD_PLAN section 6 and [hollow/BUILD.md](hollow/BUILD.md).
1. **Print two plates,** about a day each: open the [two project files](hollow/BUILD.md#printing) one after the other in PrusaSlicer 2.7 or later, choose the printer and plain PLA (dark, dry, no silk or matte kind; some 520 g for the two, [which kind](WIRING.md#purchase-list), bought first if it is not at hand), and print. The settings are in them, but for one that you set yourself, and no weight shows it if it is forgotten: **in the tab *Filaments*, the nozzle's temperature, *First layer* and *Other layers*, both at the upper end of the range printed on the spool.** The slicer has to show about 251 g and 264 g: with about 222 g or 228 g it has lost the solid zones, so [do not print](hollow/BUILD.md#printing). Another slicer or a printing service has to be given the files and that page.
   - **The first plate:** `neck_socket_mount`, `elbow_to_forearm_roll`, `forearm_roll_to_wrist`, the two small brackets `trunk_bracket_left` and `trunk_bracket_right`, and the parking pad.
   - **The second plate:** the arm's shoulder part `Rotation_Pitch_SO101`, which takes the place of the follower arm's own, and the spares: the mount, its two brackets and the forearm link once more. The shoulder part is needed to build the arm. The spares are there because walking tires these parts within hours, and because stage 5 walks on a bare hard floor, where in the simulation a fall most likely cracks the mount and about one in seven of even the softer falls the forearm link. With spares at hand that costs [the change](hollow/BUILD.md#changing-the-mount) and not a print as well.
2. **Buy** the [purchase list](WIRING.md#purchase-list): one list: five orders, the XT60 plugs and ArmDojo's cables first, which take longest, a play mat to fall on (the room measured before, and not needed until stage 4), a trip to a home centre, a print on A3, and from anywhere the filament and a 20 mm cube, since no shop has it all. The two A3 sheets are on it. As the parcels come, [one look at each](WIRING.md#when-the-parcels-come), on the day: a wrong servo or supply found a week later costs that week. The same page says what can be done before the last one is there.
3. **Make the [stand](spikes/stand/REPORT.md#to-make-it):** a board, a post, a beam with a plate and a shelf on it, and two loose blocks. Before the outlines are glued on, one foot of the Duck, switched off, is set on its outline on the paper: the sole fills it, or a photograph is sent and the blocks wait. Seven cuts besides the board and its plate, which a home centre makes, sixteen screws, and a cord that holds the robot down. A strip of paper levels it if a cut is not square. The conversion's Duck is set down on it, and stages 1 to 3 run there. Stages 4 to 6 start and end on it, so it stays together.
4. **Make the stop's lead** and its short adapter for stage 2: wire, plugs and lever connectors, a crimp on the breaker's two studs, no soldering ([WIRING.md](WIRING.md#the-independent-stop): only its step 7 and the paragraph on stage 2; the other steps are done in the Duck, at the conversion). The arm's servos are prepared through it, so it comes first. The adapter's plug is measured before the first servo goes on it.

Slide a bare servo, one of the follower's or the new one, into both links' seats, into the shoulder part and into the mount before anything is assembled. A tight seat is eased with a file, never forced; where in the mount says [step 2](hollow/BUILD.md#assembly). Only if one cracks, or still does not take the servo, see [below](#only-if-something-is-found).

**Why it cannot be removed.** Printing and buying need hands and a payment. Nothing printed is weighed: see [the end](#taken-off-on-2026-12-10).

## 4. Convert the body

[CONVERSION.md](CONVERSION.md), battery disconnected. First, away from the Duck: take the follower arm apart, each servo with nothing on its shaft, and keep every screw, horn and cable. Then prepare the arm's seven servos with one command, `bash robot/stage.sh prepare`, on the follower arm's own board ([BRINGUP.md](BRINGUP.md#the-arm-prepared-off-the-robot)). The cells go in twice while the body is open, so that a wrong wire is found there: at step 7, to measure + and − before anything hangs on them, and at step 9, for some minutes of the Pi and the arm's lead. Before unplugging anything, take one phone photograph of each place that is opened, the tail, the head and the body: the way back follows them.

At step 3, while the Duck can still go back together, and at step 5, check fit, wire reach and clearance for the [chosen layout](WIRING.md#the-pis-place). The support simulation allows the rear location, with the regulator there or at its optional place in front. For a different arrangement, leave the system unpowered and report the change for a new support check.

**Why it cannot be removed.** It is the build itself. Nothing is read, weighed or measured for the builder on the way.

## 5. Bring-up

**Build the arm** on the table, at any time after its servos are prepared: [hollow/BUILD.md](hollow/BUILD.md) steps 4 to 9. **It goes onto the Duck** after stage 1 has passed and before stage 2, with everything switched off: steps 10 and 11.

The rest is [BRINGUP.md](BRINGUP.md), stage by stage, as the operator. Each stage is one command on your PC, `bash robot/stage.sh 1` to `6`: do what it says and press Enter. The PC needs a copy of this repository and Python 3.10 or later; on Windows also Git for Windows, whose Git Bash window takes these commands. The Duck's address and key are known since the [first look](#3-print-and-buy). WSL does not see the arm's board at the USB. It runs the stage's readings, compares them with the pass criteria, keeps the results on your PC and ends in PASS or STOP. You read no log and send nothing. A STOP says in one line what to do.

After stage 5 you walk it with `bash robot/stage.sh walk`, whenever you like ([a walk](robot/OPERATOR.md#a-walk)).

Stage 1's command first copies the Pi's card to your PC, before it changes anything. That takes up to an hour with nothing to do but to stay in the room: the battery feeds the Pi. **After stage 1, copy the folder `so-duck-record` out of your home folder onto a USB disk,** and see that the copy is good ([how](MAINTENANCE.md#the-pi-another-address-another-pc-a-dead-card)): it is the only way back if the Duck's card and your PC fail.

From stage 3 on, the program runs your own walking policy file. Save it and its contract file anywhere in your home folder on the PC, but not in this repository's folder, which is public. The contract comes from the builder in private, since both are yours and this repository is public. The command finds them by the policy's checksum and sends them to the Duck.

Stage 2 runs on your PC with the Duck switched off, the arm's own board at the PC's USB. For it the unpowered legs stand on the [stand's](spikes/stand/REPORT.md) two blocks, each sole in its outline. That puts them in the study hub geometry by itself. The arm goes to its own starting posture, the jaw closed, by itself. If a sole does not lie in its outline, stop there. Only the follower's board powers servos in this stage. Support the arm before cutting its power.

**Why it cannot be removed.** A person has to be there, with a hand on the independent stop. Nothing is read off an instrument except the angle gauge, which levels the stand and sets four of stage 2's zeros, and a ruler, on the A3 sheets' bars, twice along a thread for two more zeros, and once between the jaw's tips.

## 6. Maintenance

[MAINTENANCE.md](MAINTENANCE.md): when the program says an inspection is due, and after a fall or a transport. `bash robot/stage.sh inspection` sums up the runs since the last one. The neck mount gets a look of a minute before each walk, after every five minutes of one and at its end, and is changed after two hours of walking ([in eight steps](hollow/BUILD.md#changing-the-mount)), and the shoulder part with it: walking tires them, and on the worst robot tried in simulation either would last its design life for about one hour only. One second plate holds one of each, so it is printed again before the two hours are over. The forearm link has four hours. The program names each part as it comes due ([how](hollow/BUILD.md#changing-the-forearm-link-and-the-shoulder-part)).

**Why it cannot be removed.** It is a look, a thumb and a screwdriver.

## Only if something is found

Each happens only if the builder finds the condition, and the builder says so at once.

- **The IMU reports an error** at stage 1: push the Pi's expansion board back onto its header, with the battery disconnected, and run the stage again. At stage 1 the arm is not built yet, so the shell comes off. Later, anything inside the body is reached [this way](MAINTENANCE.md#inside-the-body).
- **A leg's zero is off** at stage 3, by more than 4° against the other leg with the feet set in twice, though the angle gauge finds the belly's place in line with the stand's board: the stage names the joint and asks whether its servo is new or its horn has been off. If so, it stores the zero itself. If not, it stops: say so to the builder.
- **A part of the supply is short:** the protection board trips or the battery sags past [WIRING.md](WIRING.md)'s thresholds at bring-up stage 3 or 4, or the Pi drops out with every core busy at stage 1. Fit the board, cells or regulator of the next rating that the builder names.
- **A servo does not go into a printed link or into the mount after filing, or the seat cracks:** tell the builder, who opens the seat in CAD. Then print both links again, 84 g together, or the mount, 94 g, or the shoulder part, 39 g.
- **The mount's saddle does not lie on the trunk's block** once the hook's two ribs are filed ([hollow/BUILD.md](hollow/BUILD.md#assembly), step 3): stop there and send a photograph. The builder changes the saddle in CAD, and the mount is printed again, 94 g. Without the saddle a fall would overload the neck screws.
- **The mount, a link or the shoulder part is cracked,** after a fall ([where to look](MAINTENANCE.md#inspection)) or in the look that ends stage 5's walks: the spare goes in, the mount [in eight steps](hollow/BUILD.md#changing-the-mount) and with its own two brackets, and the second plate is printed again. Of the wrist link and of the shoulder part there is no spare: print that part and fit it. In simulation the mount held all 213 ordinary falls tried, the worst with 14 % to spare, less than one fall's loads scatter, and a hard floor can crack it, and walking tires it within hours. The forearm link cracks in about one ordinary fall in seven. With the spares of the second plate a cracked mount or forearm link costs no day of waiting for a print.
- **A leg, a foot, a hip or the shell of the Duck is cracked** after a fall: the robot does not walk; send a photograph. These are upstream's parts, and the builder says how each is printed.
- **The Duck's own neck socket is cracked, or the trunk's plate round the brackets' screws,** seen at the [conversion](CONVERSION.md#steps) or when the [mount is changed](hollow/BUILD.md#changing-the-mount): send a photograph. It is a part of upstream's `trunk_top`, and the builder says from it whether it can stay.
- **The Pi with its board does not fit the pocket** at the conversion's step 3: send a photograph. The builder gives another place from it and the conversion's photographs.
- **The yaw servo's plugs touch `Rotation_Pitch_SO101`** at shoulder yaw's ends, in the build's first hand sweep (`hollow/BUILD.md`, the checklist's item 9): tell the builder, who limits shoulder yaw to ±100°.
- **A part needs a printed holder** because nothing else holds it safely (the Pi's expansion board, or a part kept by decision 5): say yes or no. One more printed part is a non-goal of DESIGN section 3, so this stays yours. The builder gives its weight and cost first.

## Decisions that wait on no one

The work goes on with these as they stand. Say if you want one changed.

- **Decisions 1 to 9** of [BUILD_PLAN.md](BUILD_PLAN.md) section 0: the recommendations.
- **Decision 7, publishing a fork of upstream's runtime and asking upstream for a licence:** yours alone. Until you choose, the program is installed from a local fork that is never pushed ([robot/INSTALL.md](robot/INSTALL.md)). Nothing waits on it.
- **Decision 8, which arm:** any follower of the 7.4 V kind. Its settings, and any LeRobot calibration, are read and recorded before anything is written.
- **What the arm does when the robot falls:** option 1 of [BRINGUP.md](BRINGUP.md), holding where it is at a lowered torque limit, with a check of the arm after any fall.
- **The pickup:** the clip with the fixed jaw on the cube's far face, backed off 21 mm. #26's search uses it.
- **The arm's torque limits:** as set, from the study's postures. The stored motions ask for more at four joints by the same rules, but none reaches 95 % of its servo's limit, and stage 2 checks each ([robot/README.md](robot/README.md), "Not yet"). Raising them lets the arm push harder, also against something in its way.
- **A park while a servo watch's trip lasts:** refused, but for a servo that is only too hot: then the arm goes home and parks by itself, for held out it would get warmer still. With a servo that is at its torque limit, behind its target or silent, the independent stop ends it, and the arm drops. The other way lets the park go on there too, moving a servo that something holds.
- **RB in the middle of a jog:** the stick jogs no more, the arm brakes to a stop within the limit that keeps the balance, and then goes to stored motions. The other way stops it dead, past that limit.
- **Where free control starts:** only with the trunk within 10° of level, as at the hub, and not at a stored target that leans it further. Of the targets offered only 19 leans it less, so a jog in practice starts at the hub or overhead and goes on from there. In simulation a jog from a target that leans it further could tip the robot over, although the guard found enough support ([walking report](spikes/walking/REPORT.md#free-control)). One exception: where something stopped the arm off its checked path, a jog may start all the same, since the only other way out is the stop, which drops the arm. The other way lets a jog start at any target and accepts such falls on the tether.
- **The stored targets:** 58 of the study's 85 at the study's stance, and 57 at the walking stance ([spikes/stored_motions](spikes/stored_motions/REPORT.md)). Seven of the 85, 3, 12, 63, 81, 83, 91 and 95, have no posture at the study's stance that passes every rule of the search, such as 5 mm between the arm's own bodies and a checked path from the hub. Two of them, 3 and 12, are offered at the walking stance. The rest of the 85 tip the robot over in simulation and are left out. The other way relaxes a rule for those seven and runs the search again.
- **The Duck as it is, before the conversion:** the two looks of [section 3](#3-print-and-buy), and nothing more. If you want a before-and-after comparison, [one command](spikes/ready-to-build/README.md#sittingsh-the-optional-check-before-the-conversion) still does it. Three things are lost without it, and none is a safety check:
  - **No walk to compare with.** If the finished robot walks badly, stage 5 compares it with simulation only. A leg that was already worn is then harder to tell from a fault of the new program.
  - **A gap in the backup.** The card is copied at stage 1, before anything on it changes. If it breaks during the conversion itself, the seller's exact installation is lost. The program can be rebuilt from upstream's version and the known differences ([DESIGN.md](DESIGN.md#the-owners-duck)), and the IMU is calibrated again.
  - **Surprises come later.** If your Duck differs from upstream's design in its servos' settings or in what its battery can give, that shows at stage 1 or 3, after the parts are bought and the body is converted. The stage then stops, and the fix is made there.
- **A stronger forearm link and shoulder part,** 9 g and 7 g heavier. The ones before would have cracked within minutes of walking, in simulation ([LINK_STRENGTH.md](hollow/LINK_STRENGTH.md)). The price: with every cable aboard two of the 85 targets, 65 and 83, load the shoulder about 1 % beyond the limit that the study set itself, and 66 stands just at it. Of the three the program offers only 66. The other way is a walk with the arm off.
- **Two brackets for the trunk,** printed with the three parts: 14 g more, twelve more screws and a few minutes at the conversion. DESIGN once allowed no fourth part of its own. Without them the arm cracks the Duck's neck socket within minutes of walking, in simulation ([TRUNK_BRACKETS.md](hollow/TRUNK_BRACKETS.md)). The other way is a new `trunk_top`, solid at the socket: about 90 g to print, 31 to 46 g heavier than the Duck's own, and most of the body comes apart for it.
- **Who prints the parts and the parking pad:** you. Ordering them from a printing service with the purchase list takes the printing off. The service must print PLA at the settings the builder names or the weight margin no longer holds, and a tight seat shows only at assembly.
- **Who runs commands on the Duck:** you, always. Settled on 2026-12-11: the builder gets no access to the Duck.
- **Where heavy computing runs:** yours alone to choose, and no place is recommended here. Until you say otherwise, nothing moves: the search of the stored motions runs where it ran on 2026-12-10 (1 hour 21 minutes on one thread, 2.8 GB, no GPU; work order in [spikes/stored_motions](spikes/stored_motions/README.md)), and the walking repository's runs stay where that repository already runs them.
- **Which policy walks first:** your own, by the checksum in the [walking report](spikes/walking/REPORT.md). It is decision 1's recommendation, and in simulation it fell in none of the 871 trials that clear it, at the one gait that the program offers. In walks at the sticks' ends on robots with every fault at once it did fall now and then, 1 in 2,400 at 0.15 m/s, 1 in 221 in a longer trial of walking back, and 4 in 640 with the 1° of play that a servo's gears may have when new ([which](robot/OPERATOR.md)). Another file can take its place: the report says what is run again.

## How this list is kept

**The rule** (the owner's, 2026-12-09): no silent human tasks, and as few as possible.
- No other document may give the owner a task, a question or a decision that is not here. Each line that does links the item here. [`scripts/check_owner_tasks.py`](scripts/check_owner_tasks.py) fails CI otherwise.
- Before a task is added, it is designed away if it can be: computed, taken at its worst case, replaced by an option that works either way, measured by the robot anyway, or folded into a step the owner takes anyway. Nothing is weighed, read off a label or measured by hand for the builder.
- What is left is told to the owner, not only written down.

**Nothing here comes before building.** Every task is a part of the build itself, and none is needed for the design, the program or the print files to go on. Each item says why it cannot be removed. The ones taken off, and how, are below: [on 2026-12-24](#taken-off-on-2026-12-24), [on 2026-12-23](#taken-off-on-2026-12-23) and [on 2026-12-10](#taken-off-on-2026-12-10). The numbers stay as they were, because other documents link to them; 1 and 2 are off the list.

## Taken off on 2026-12-24

| Was the owner's | Now |
| --- | --- |
| Give the builder the private term list of the privacy hook on each new PC | Not needed. `scripts/push_branch.py` looks for general patterns of private details in every clone. The hook with your own terms stays on the PC that has it, and is run there too |

## Taken off on 2026-12-23

| Was the owner's | Now |
| --- | --- |
| The check of the Duck before the conversion ("the sitting"): switch it on, paste a command, walk it for two minutes, switch it off | Not needed. Each thing it collected comes from a build step that you take anyway ([the table](BRINGUP.md#before-the-conversion-the-duck-as-it-is)). What is lost is under [decisions](#decisions-that-wait-on-no-one) |
| Print `forearm_roll_to_wrist` first, try it on a servo, report, then print the rest | One print job. The first print would have been thrown away: the print profile of all three parts was still open, and it changed. Both seats are opened in CAD by the up to 0.40 mm that the servo overlapped them in the model. What remains is the printer's own tolerance. A seat that is still tight is filed. At worst the two links are printed a second time, 84 g together |
| Say where heavy computing runs | A [default](#decisions-that-wait-on-no-one) that you can change. Nothing waits on it |
| Run the commands of each bring-up stage one by one and note the readings | One command for each stage, which asks for each step by hand and files the readings |
| Prepare the arm's servos one at a time, plugging in seven in turn | One command and two connections: the new seventh alone, then the six of the follower arm in one chain, if each answers on its own ID. All of it is done once, before the conversion |
| Four readings from a meter: the Pi's 5 V, the current into it, the servo board under load, the battery watch | None of the four: a multimeter is only for + and − before first power, and for the cells ([WIRING.md](WIRING.md#the-multimeter)). The servos read their own voltage, with and without load, checked against stage 2's regulated supply. The Pi's regulator is loaded harder than the program ever does, and has to hold |
| Move the USB plug at the Pi from the Duck's servo board to the arm's and back, inside the closed body | Not needed: stage 2 runs on your PC, with the Duck off |
| Photographs of where the hands, the sling and the tether go | Not needed: the robot stands on the stand, and the places for the hands come from the model. Say only if one cannot be held |
| The floor template, printed or drawn by hand and measured. It was in the build plan and missing here | On the purchase list, as an A3 print at 100 %. The two scale bars are still measured at stage 4, before its first use |

## Taken off on 2026-12-10

| Was the owner's | Now |
| --- | --- |
| Take the SD card out and copy it; copy `duck_config.json` and the IMU's calibration file | Copied over ssh by stage 1's command, no card taken out |
| Run the capture and the bus probe, each its own step | Read by the commands of stages 1 and 3 |
| Paste three commands in turn | One command, which waits for the Duck to start and says when to press Enter |
| Read the legs' calibration registers | Read by stage 3's command, before anything is written |
| Hold the expansion board down before the conversion; check the BNO055 | The capture reads the IMU's status. The board is held down at the conversion's step 5, as it already was |
| Time the guard on the Pi (`bench_pi.py`) | Run by stage 1's command |
| Drift over a measured distance in the walk record | Dropped. Stage 5 compares what the program records |
| Weigh the Duck; weigh the head and neck once off | Not needed. The SO-Duck walking training scales every body's mass by 0.9 to 1.1, the arm's included, and adds −0.05 to +0.1 kg to the trunk ([BUILD_PLAN.md](BUILD_PLAN.md) section 10), so it takes the model's masses; the head is not in that model. If the Duck is outside those ranges, stage 5 shows it and the policy is trained again with wider ones. The seller's offer was not needed either |
| Weigh the three printed parts | Not needed. Printed with the guide's settings they stay within the margin of [hollow/BUILD.md](hollow/BUILD.md). A link heavier than it shows at stage 2 as a reach that stops on its position error, and the builder drops that posture |
| Fill in a sheet of cells, protection board, regulator, servo board and ports; later, read three labels and photograph the inside at the conversion | Not needed. Stage 3's recording shows whether the protection board and cells hold the arm's load. The regulator's load does not rise with the conversion, and stage 1 loads the Pi harder than the program does. The stop is bought for the worst case ([WIRING.md](WIRING.md)) |
| Which port carries which chain; a label on every plug | Not needed: the servo board's ports are interchangeable and every plug is keyed. One phone photograph before unplugging is what the way back follows |
| Measure each cable in the body along its new route, and fit new ones | Not needed: the originals reach, since the Pi's new place is nearer than the head was. They are rerouted uncut and their slack tied |
| Count the hours walked between inspections; read the recordings at each | The program counts the hours, says when an inspection is due and sums up its recordings |
| Weigh one kit cable | Not needed: the arm's cables are bought at 26 AWG, about 5 g a metre, under the 6.5 g at which a posture is lost |
| Look whether the shell lifts 12 mm in place with the mount through it | Not needed: the builder trimmed the mount in CAD so that the shell goes over it, and the mount goes on at the conversion ([BUILD_PLAN.md](BUILD_PLAN.md) section 4) |
| Confirm that the front of the body is free for the arm's cable | Seen at the conversion with the shell off. If it is blocked, the cable takes the rear gap, the designed fallback |
| The separate test print and its report | Folded into task 3, and gone since [2026-12-23](#taken-off-on-2026-12-23) |
| Whether a spare Pi is at hand for bench work | Not needed: stage 2 runs on the owner's PC, through the follower's board |
| Whether the horns, servo cases and shafts are metal | Not needed: one thread-locker that is safe on plastics goes on every screw into a servo or a horn (MAINTENANCE.md) |
| Turn an SO-101's base to its yaw ends to see whether the plugs touch | Watched in the build's first hand sweep, which turns it there anyway |
| Unplug a servo under power at stage 2 | Removed. The simulated bus tests what a lost servo does (`robot/tests`) |
| The fall rule and the pickup clip | Decided as above, and changeable |
| Wording fixes and a stale comment offered for an answer | The builder does them |
| Deleting merged branches, removing two mesh folders | Dropped: nothing waits on them |
