# The SO-Duck roadmap

This is the only roadmap: every open item, the order of work, and the gates from the first print to the first pickup. Other documents link here and keep the detail, the evidence and the history. **Nothing has been built.** The SO-Duck does not exist yet, and every figure about it comes from simulation, CAD or reading code.

**0 items are left before the SO-Duck is ready to build: 0 for the builder (B) and 0 for the walking repository (W). None is the owner's.** The list was checked on 2026-12-23 against the code, the documents and the merged pull requests of `main` at `23aea4a`, and finished by #104, #105 and #106 ([below](#codes-taken-off)). #107 then closed seven gaps in the stage commands, and #108 corrected the strength records. #111 and #112 gave free control limits with which no jog from a level trunk tipped the simulated robot over, and #112 took two reaches out. On 2026-12-25 the three printed parts took over the [original's structure](hollow/README.md#the-originals-structure-carried-over), and everything that depends on them was run again, the walking trials included. That run also found B16, a leg against the stand's front post, and the [stand](spikes/stand/REPORT.md#why-it-has-no-front-post) has none any more. The mount was then made stronger for falls, and its yaw servo, which had stood clear of the plastic, now lies on it. On 2026-12-27 brackets in the trunk, a solid forearm link and shoulder part, and a gait of quicker, shorter steps followed, for walking tires the parts. What comes next is the [gates](#gates), and the first are the owner's: print, and buy.

**Ready to build** means what [DESIGN.md](DESIGN.md#2-what-ready-to-build-means) section 2 says. Everything that can be settled without the SO-Duck's hardware is settled and checked, and everything else is on the [bring-up checklist](BRINGUP.md) with a pass criterion and a stop rule. No step by hand counts as preparation.

## Order of work

Nothing is open before the build. The order of the build itself is that of the [gates](#gates).

## Open items

A new item goes into one of these two tables, with what it waits for and when it is finished.

### Builder

None.

### Walking repository

None. Its questions were settled in simulation on 2026-12-23 ([report](spikes/walking/REPORT.md)). That repository is private: the policy, its contract and its training are not here. Another policy file, or a change of the printed parts, means the [runs named there](spikes/walking/REPORT.md#another-policy-file) again.

## Gates

Each gate is a step of the build. It opens when its items are finished and the gate before it has passed. Printing and buying can go in either order. The steps by hand are described in [OWNER_TASKS.md](OWNER_TASKS.md), and the readings, pass criteria and stop rules in [BRINGUP.md](BRINGUP.md).

| Gate | Who | Opens after | State | Passed when |
| --- | --- | --- | --- | --- |
| Print the parts of the build and their spares, on two plates | [owner](OWNER_TASKS.md#3-print-and-buy) | Nothing: the files are final, with #123 | No part is printed. [Two project files](hollow/BUILD.md#printing) hold the parts and their settings. In simulation they pass the checks of stiffness, balance and fit. **Walking wears them:** the mount and the shoulder part are changed after two hours of it, the mount looked at after every five minutes, and the forearm link after four hours, that link and the shoulder part looked at after each walk ([links](hollow/LINK_STRENGTH.md), [mount](hollow/STRENGTH.md#walking-tires-it)). An ordinary fall cracks the forearm link about one time in seven. The mount keeps a factor of at least 1.14 in all 213 ordinary falls from standing, onto a floor that gives 5 to 23 mm. In 30 of 215 harder falls, onto one that gives 2 to 13 mm, it goes under 1, and nothing is claimed for wood or tile. Even a default fall can overload the yaw servo's four screws and stretch the neck screws' holes ([strength](hollow/STRENGTH.md), [screws](hollow/SOCKET_LOADS.md)) | The parts pass the first four lines of the [print and fit checklist](hollow/BUILD.md#print-and-fit-checklist), with a bare servo and, for the wrist link's, four M3 × 6 and the driver of the MonotaRO order. The others are ticked as the build comes to them |
| Buy the parts, and make the [stand](spikes/stand/REPORT.md#to-make-it) | [owner](OWNER_TASKS.md#3-print-and-buy) | Nothing: the list is final | Every item has a part number or an exact specification | Everything on the [purchase list](WIRING.md#purchase-list) is there. Most steps need less ([which](WIRING.md#when-the-parcels-come)) |
| Prepare the arm's seven servos, then [convert the body](CONVERSION.md) | [owner](OWNER_TASKS.md#4-convert-the-body) | Print, buy | The guide is written and checked in CAD. The program passes its tests on the simulated bus, which must hold before the head comes off: after that the Duck no longer walks on its old program | CONVERSION.md steps 1 to 9 are done, and the Pi fits its place, which is provisional until then |
| [Stage 1](BRINGUP.md#stage-1-the-pi-in-the-body), the Pi in the body | [owner](OWNER_TASKS.md#5-bring-up) with the builder | The conversion | Its command passes against a stand-in Duck | Stage 1 passes |
| [Stage 2](BRINGUP.md#stage-2-the-arm-on-the-robot-on-its-stand), the arm fitted and run on its stand | [owner](OWNER_TASKS.md#5-bring-up) with the builder | Stage 1 | Its command passes on the simulated bus at 7.5 V | Stage 2 passes; offsets, limits, gains and stop figures are measured |
| [Stage 3](BRINGUP.md#stage-3-the-whole-robot-on-its-stand), the whole robot on its stand | [owner](OWNER_TASKS.md#5-bring-up) with the builder | Stage 2 | Its command passes on the simulated bus. The walking hub is where the first walk's policy stops, and the whole program changes from Walk to Arm in simulation | Stage 3 passes: the stop cuts all 17 servos, and the supply holds |
| [Stage 4](BRINGUP.md#stage-4-standing-on-the-floor-on-a-tether), standing on a tether | [owner](OWNER_TASKS.md#5-bring-up) with the builder | Stage 3 | Its command passes on the simulated bus; the reaches stay up on legs that give way ([report](spikes/walking/REPORT.md#reaching)) | Stage 4 passes |
| [Stage 5](BRINGUP.md#stage-5-walking-on-a-tether), walking on a tether | [owner](OWNER_TASKS.md#5-bring-up) with the builder | Stage 4. The rest its own command checks: the measured latency against what the walks were cleared with, and the policy on the robot's own readings while the legs are still held | Its command passes on the simulated bus. One policy file is [named by its checksum](spikes/walking/REPORT.md#the-answer), cleared in simulation on the parts of 2026-12-27 | Stage 5 passes |
| [Stage 6](BRINGUP.md#stage-6-the-floor-pickup), the floor pickup | [owner](OWNER_TASKS.md#5-bring-up) with the builder | Stage 5 | The stored motion, the correction for sag and the squeeze pass in simulation | Stage 6 passes |

[STAGE_REVIEW.md](docs/STAGE_REVIEW.md) records which stages have passed on hardware: none so far. Walking with a load is a later gate of its own.

**Only hardware can settle these,** so they are on the checklist and not among the items:
- the Pi's fit in the body, and its supply;
- the servo directions, offsets and gains, and the legs' own settings, read before anything is written;
- the action delay, and the time to notice a lost gamepad link;
- the real current, and whether the battery and its protection board hold;
- the new program's leg goals against the seller's, compared on the Pi;
- how the printed parts really behave.

## Codes taken off

A finished or dropped item keeps its code here, and codes are never used again.

| Code | What it was | Off since |
| --- | --- | --- |
| B1 | The forearm's stiffness. The cautious model of the printed skin is adopted, and a forearm with stiffer corners passes it ([study](hollow/LINK_STIFFNESS.md)) | 2026-12-23, #105 |
| B2 | The neck screws in a fall. The joint is changed: a saddle on the mount passes the load to the trunk ([study](hollow/SOCKET_LOADS.md)) | 2026-12-23, #105 |
| B3 | One print profile for the three parts, both servo seats opened in CAD, and one print project with the parking pad ([settings](hollow/BUILD.md#printing)) | 2026-12-23, #105 |
| B4 | Power for stage 2. A 7.5 V supply for the arm, the stage run at it on the owner's PC, and the Duck switched off ([WIRING.md](WIRING.md#power-for-stage-2)) | 2026-12-23, #104 |
| B5 | The [stand](spikes/stand/REPORT.md), the feet's blocks and the tether | 2026-12-23, #104 |
| B16 | The stand's front post, which a leg met on the way to two targets of the walking stance. The [stand](spikes/stand/REPORT.md#why-it-has-no-front-post) stands on one post behind the robot now, and every stored motion keeps the legs 15 mm or more from it | 2026-12-25, #114 |
| B6 | [The independent stop's wiring](WIRING.md#the-independent-stop) | 2026-12-23, #104 |
| B7 | A place for the speaker; the eyes and the projector [stay in the head](WIRING.md#the-speaker-the-eyes-and-the-projector) | 2026-12-23, #104 |
| B8 | A [purchase list](WIRING.md#purchase-list) that can be ordered from. One list | 2026-12-23, #104 |
| B9 | The [missing servo commands](robot/README.md#the-arm-servos-settings), and one that prepares all seven | 2026-12-23, #104 |
| B10 | The [pickup's correction](robot/README.md#the-pickups-correction), and the jaw's squeeze, which was missing too | 2026-12-23, #104 |
| B11 | A [second known network](robot/INSTALL.md#a-second-network) on the Pi | 2026-12-23, #104 |
| B15 | [One guided command](BRINGUP.md#how-a-stage-is-run) for each bring-up stage | 2026-12-23, #104 |
| B13 | The walking hub: it is where the first walk's policy stops, with the motions [searched and replayed](spikes/stored_motions/REPORT.md) from there. The search ran on the parts before the final ones, and the replay on those of 2026-12-27. 58 targets are offered at the study's stance and 57 at the walking stance: the other 20 and 21 with a posture tip the robot over on legs that give way. #106 | 2026-12-23 |
| B14 | The program follows the walking answers: a policy is refused without its contract and clearance, the legs are never frozen in stride, and [the whole program](spikes/walking/REPORT.md#the-whole-program) runs in the walking simulation. #106 | 2026-12-23 |
| W1 to W6 | The policy's inputs, its score on today's body, the carry posture, where it stops, the missing trials, and [the file for the first walk](spikes/walking/REPORT.md#the-answer). #106 | 2026-12-23 |
| W7 | The walking trials, the stored motions' exact check and the whole program [on the parts of the day](spikes/walking/REPORT.md). #106, and again on the parts of 2026-12-26 | 2026-12-23 |
| W8 | The same on the parts of 2026-12-27, which are 33 g heavier, with steps 1.1 times as quick, for the sake of the neck mount's [hours](hollow/STRENGTH.md#walking-tires-it). Every trial that the first walk needs passes, and every stored reach stays up ([report](spikes/walking/REPORT.md)) | 2026-12-27, #124 |
| B17 | The neck mount's yaw servo stood clear of the plastic at its four screws. The lower two pull it onto the shelf now, and the bridge is at most 0.2 mm above it; a [test](hollow/tests/test_neck_mount.py) measures that, and the mount was made stronger for falls at the same time ([study](hollow/STRENGTH.md)) | 2026-12-25, #117 |
| B18 | What a fault in mid-walk does: a servo that lets go or goes silent, a fall, a dead USB port, a critical battery, Ctrl-C and a lost terminal each end in a stand with the legs held, or say to take hold ([tests](robot/tests/test_walk_faults.py)) | 2026-12-25, #115 |
| B19 | The arm's lead has a [fuse of its own](WIRING.md#the-arms-lead), the Pi gets some minutes of power before the body is closed, and the stages on the floor have a [mat](BRINGUP.md#stage-4-standing-on-the-floor-on-a-tether) that a fall can land on | 2026-12-25, #115 |
| B20 | What a fault does while the arm moves or holds: a servo that lets go, a jaw that is blocked, a lost gamepad, a low battery, a leg that slips, a garbage reading of the IMU ([tests](robot/tests/test_arm_faults.py)), and in any stage a memory card that is full or has made itself read-only ([tests](robot/tests/test_full_card.py)). [Random stories](robot/tests/random_faults.py) of commands and faults look for what two of them do together, and [others](robot/tests/random_stages.py) break one thing at a random moment of a bring-up stage or of the [servos' preparation](robot/tests/random_prepare.py), or [cut the link](robot/tests/test_cut_connection.py) between PC and Duck | 2026-12-26, #115 |
| B21 | The time and the memory that the program takes on the Pi. The time of one turn had never been counted: the timing model assumed 1 ms, and on the Pi it would have been about ten. The same goals are worked out in half the time now, Python's own search for unused memory (a tenth of a second on a cloud computer, about a second on the Pi) no longer interrupts a walk, and [stage 1](BRINGUP.md#stage-1-the-pi-in-the-body) times the whole program on the Pi. Its memory too: the end of stage 3 read a hundred recordings at once, more than the Pi has, and reads them one by one now ([tests](robot/tests/test_speed.py)) | 2026-12-26, #115 |
| B22 | What walking wears besides the mount. The forearm link and the arm's shoulder part would have cracked within minutes, and so would the Duck's neck socket. The link is stronger and solid at its round end, the shoulder part is printed with a solid neck ([study](hollow/LINK_STRENGTH.md)), and two brackets carry the arm's load past the socket ([study](hollow/TRUNK_BRACKETS.md)) | 2026-12-27, #122, #123 |
| O1 and B12 | A check of the Duck before the conversion, and the reading of its record. Its readings moved into [steps that the build has anyway](BRINGUP.md#before-the-conversion-the-duck-as-it-is) | 2026-12-23 |
| O2 | A first printed part tried on a servo. One print job instead | 2026-12-23 |
| O3 | Where heavy runs go. Each stays where it already runs | 2026-12-23 |

[OWNER_TASKS.md](OWNER_TASKS.md#taken-off-on-2026-12-23) says how, and what is lost.

## Keeping it one roadmap

- An open item, its order or a gate is written here and nowhere else. `python scripts/check_handoff.py` fails if another document grows its own list, or if the tables, the order, the gates and the count above disagree.
- A finished item leaves its table, the order and the gates, and goes into the table above with its pull request, in that same pull request.
- New work gets the next free number.
