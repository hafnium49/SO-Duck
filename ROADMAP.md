# The SO-Duck roadmap

This is the only roadmap: every open item, the order of work, and the gates from the first print to the first pickup. Other documents link here and keep the detail, the evidence and the history. **Nothing has been built.** The SO-Duck does not exist yet, and every figure about it comes from simulation, CAD or reading code.

**13 items are left before the SO-Duck is ready to build: 12 for the builder (B) and 1 for the walking repository (W). None is the owner's.** They were checked on 2026-12-23 against the code, the documents and the merged pull requests of `main` at `23aea4a`, and the walking items again when they were settled the same day.

**Ready to build** means what [DESIGN.md](DESIGN.md#2-what-ready-to-build-means) section 2 says. Everything that can be settled without the SO-Duck's hardware is settled and checked, and everything else is on the [bring-up checklist](BRINGUP.md) with a pass criterion and a stop rule. No step by hand counts as preparation.

## Order of work

1. **Now, side by side:** B1, B2, B4, B5, B6, B7, B9, B10, B11, and B15 for stage 1.
2. **Then:** B3 after B1 and B2. B8 after B4 to B7. B15 for each later stage, once the items that its stage runs are finished.
3. **Last:** W7 after B1, B2 and B3.

The build can start in parts: printing, buying and the conversion do not wait for step 3. The [gates](#gates) say what each waits for.

## Open items

*Open* can be worked on now. *Waiting* needs the items named first.

### Builder

| # | What has to be done | State and waits on | Finished when |
| --- | --- | --- | --- |
| B1 | **Forearm stiffness.** Two models of the printed skin disagree. With end layers counted separately, no forearm profile tried passes its checks: the best by the first model moves the tool 0.777 mm against a limit of 0.71 mm ([study](hollow/LINK_PROFILES.md#sensitivity-to-end-layers)). | Open | Both models agree on a finer grid, or the cautious one is adopted, and a forearm passes it |
| B2 | **The neck screws in a fall.** The four neck screws need about 1.9 times their assumed allowance in default simulated falls, even with the socket's faces helping ([study](hollow/SOCKET_LOADS.md)). | Open | The demand is within the allowance with friction and preload counted, or the joint is changed, or the risk is stated with the rule that covers it |
| B3 | **One print profile for the three parts.** The reference mount still yields in a default fall (factor 0.72 across the layers, target 1.0). Candidates that reach 1.0 fail B1 or B2, and need solid zones that no print file carries yet ([bands](hollow/SHELF_BANDS.md)). | Waiting: B1, B2 | The [work order's targets](docs/PHYSICAL_ENGINEERING_BUILD_WORK_ORDER.md#1-neck-mount-and-balance) are met for all three parts together, and [hollow/BUILD.md](hollow/BUILD.md#printing) has the files and settings to print. The stiffer falls stay a reported risk, as the work order has them. |
| B4 | **Power for stage 2.** Two faults, on no list before. The program stops the arm below 6.6 V, and the [SO-101's documents](https://github.com/TheRobotStudio/SO-ARM100) imply a 5 V supply for the 7.4 V arm: at 5.0 V on the simulated bus the stage 2 runner never leaves idle. And the Pi that runs the stage has no supply while the Duck's battery is disconnected. | Open | The supplies for the arm and the Pi are named, the voltage limit and the predicted figures are set for that voltage, and a test runs the stage at it |
| B5 | **The stand.** Only the lines' angles exist ([spike](spikes/handling/REPORT.md)). Nothing says what holds the robot, or how the unpowered legs are held at stage 2's ten angles. On no list before. | Open | A drawing and a parts list for the stand, the leg fixture, the sling's frame and the tether, clear of the arm in the model |
| B6 | **The independent stop's wiring.** The rating is set. The switch, the wire size, the plugs and how it goes in without cutting an original lead are not. | Open | [WIRING.md](WIRING.md) gives each, for the 18.7 A budget and the 40 A switch |
| B7 | **A place for the eyes, projector and speaker.** The model gives them weight inside the closed shell. How they are held, how the light gets out and how long their wires are is not worked out. | Open | Each has a place, a fixing and a wire length without a fourth printed part, or stays unplugged with the head |
| B8 | **A purchase list that can be ordered from.** It has no part numbers. It also lacks things the checklist uses: a 100 g weight, a 20 mm cube, glue for the parking pad, and what B4 to B7 add. | Waiting: B4 to B7 | Every item has a part number or an exact specification, and [WIRING.md](WIRING.md#purchase-list) and section 6 agree |
| B9 | **The missing servo commands.** The program has none that finds the arm's offsets and directions, writes the angle limits, or stores stage 2's stop figures. None sets the legs' return delay, without which 17 servos may not fit the 20 ms loop. Apart from two on the gripper, the protection registers are read and kept, where the [checklist](BRINGUP.md#the-arm-prepared-off-the-robot) wants them set. | Open | Each has a command, tested on the simulated bus, and BRINGUP.md names it. The protection values are in the settings table with their source. |
| B10 | **The pickup's correction.** The [accuracy budget](spikes/accuracy/REPORT.md) covers the pickup only if the program reads the joints once settled and solves the arm again. The program does not do this. Without it the pickup misses by up to 84.9 mm. | Open | The program corrects the pickup, each corrected posture passes the guard, and it is tested with simulated sag |
| B11 | **A second known network on the Pi.** DESIGN 7.5 asks for it, and the [install steps](robot/INSTALL.md) lack it. | Open | The step and its check are written |
| B15 | **One guided command for each bring-up stage.** Today the [checklist](BRINGUP.md) has over 40 rows for the stages, each with its own command, reading or look. | Open for stage 1. The later stages wait for the program parts they run: B4, B9, B10 | Each stage has one command that says what to do by hand, waits for Enter, runs the readings, compares them with the pass criteria and ends in PASS or STOP on the owner's PC, so nobody has to read a record. Stages 1 and 3 include the [readings moved from before the conversion](BRINGUP.md#before-the-conversion-the-duck-as-it-is), built from the tested parts of `sitting.sh`. The inspection's summary of the recordings is included. Each has run on the simulated bus, with a failure of each kind. |

### Walking repository

Its questions were settled in simulation on 2026-12-23 ([report](spikes/walking/REPORT.md)). That repository is private, and nothing of it is copied here. One item came out of the work:

| # | What has to be done | State and waits on | Finished when |
| --- | --- | --- | --- |
| W7 | **Repeat the walking trials and the search of the stored motions on the final parts.** Both ran on the 75.1 g mount and today's links. The trials covered an arm and a trunk 10 % lighter and heavier. The search checks the exact shapes, so it has to see the final ones. | Waiting: B1, B2, B3 | The [three steps](spikes/walking/REPORT.md#another-policy-file) have run on the final parts: no fall in the trials a clearance asks for, every stored motion passes in all seven mass cases, and the whole program walks, stops, reaches and parks |

### Fewer steps by hand

What the builder's items must also deliver, so that the build asks less of the owner. No safety check is dropped for it.

| Item | Also delivers | Saves |
| --- | --- | --- |
| B3 | Both links' seats opened in CAD by the up to 0.40 mm that the servo overlaps them in the model, with the seat, stiffness and mass checks run again. One print project with all three parts, the pad, their orientations and settings. | The first print and its trial (O2), and the slicer settings |
| B8 | One list that can go out as one order | Separate errands |
| B9 | One command that prepares all seven servos. The follower arm's six are done in one chain when a scan finds each on its own ID; otherwise, and for the new seventh, one servo at a time as now. Only one servo moves at once. | Five of seven connections |
| B7 | Where two places are equal, the one with fewer steps at the conversion | Steps at the conversion |
| B15 | A prompt for each step by hand, a verdict without the owner noting anything but two voltages, and new leg zeros found by command if stage 3 finds them off | Pasting and noting each reading |

## Gates

Each gate is a step of the build. It opens when its items are finished and the gate before it has passed. Printing and buying can go in either order. The steps by hand are described in [OWNER_TASKS.md](OWNER_TASKS.md), and the readings, pass criteria and stop rules in [BRINGUP.md](BRINGUP.md).

| Gate | Who | Opens after | State at `23aea4a` | Passed when |
| --- | --- | --- | --- | --- |
| Print the three parts and the parking pad in one job | [owner](OWNER_TASKS.md#3-print-and-buy) | B1, B2, B3 | No part is printed. The 75.1 g three-wall mount is the reference. Two stiffness models disagree on the forearm, and the neck screws are overloaded in simulated falls | The parts pass the [print and fit checklist](hollow/BUILD.md#print-and-fit-checklist) |
| Buy the parts | [owner](OWNER_TASKS.md#3-print-and-buy) | B4, B5, B6, B7, B8 | The parts and ratings are listed. Part numbers, the stand, the stop's wiring and stage 2's supplies are not | Everything on the [purchase list](WIRING.md#purchase-list) is there |
| Prepare the arm's seven servos, then [convert the body](CONVERSION.md) | [owner](OWNER_TASKS.md#4-convert-the-body) | Print, buy, B7, B9 | The guide is written and checked in CAD. The program passes its tests on the simulated bus, which must hold before the head comes off: after that the Duck no longer walks on its old program | CONVERSION.md steps 1 to 9 are done, and the Pi fits its place, which is provisional until then |
| [Stage 1](BRINGUP.md#stage-1-the-pi-in-the-body), the Pi in the body | [owner](OWNER_TASKS.md#5-bring-up) with the builder | The conversion, B5, B11, B15 | Reviewed against the program in #83. Its one guided command does not exist yet | Stage 1 passes |
| [Stage 2](BRINGUP.md#stage-2-the-arm-on-the-robot-on-its-stand), the arm built and run on its stand | [owner](OWNER_TASKS.md#5-bring-up) with the builder | Stage 1, B4, B9, B15 | The program runs it on the simulated bus at 7.4 V, not at 5 V | Stage 2 passes; offsets, limits, gains and stop figures are measured |
| [Stage 3](BRINGUP.md#stage-3-the-robot-hanging-feet-off-the-floor), hanging | [owner](OWNER_TASKS.md#5-bring-up) with the builder | Stage 2, W7, B15 | The walking hub is where the first walk's policy stops, and the whole program changes from Walk to Arm in simulation | Stage 3 passes: the stop cuts all 17 servos, and the supply holds |
| [Stage 4](BRINGUP.md#stage-4-standing-on-the-floor-on-a-tether), standing on a tether | [owner](OWNER_TASKS.md#5-bring-up) with the builder | Stage 3, B15 | Static replay only | Stage 4 passes |
| [Stage 5](BRINGUP.md#stage-5-walking-on-a-tether), walking on a tether | [owner](OWNER_TASKS.md#5-bring-up) with the builder | Stage 4, W7, B15. Also: the walking checks repeated with the measured latency and masses, recorded inputs replayed offline with stale-data handling and the stop path verified, and the arm's centre of mass on the robot agreeing with the simulation's | One policy file is [named by its checksum](spikes/walking/REPORT.md#the-answer), cleared in simulation on today's parts | Stage 5 passes |
| [Stage 6](BRINGUP.md#stage-6-the-floor-pickup), the floor pickup | [owner](OWNER_TASKS.md#5-bring-up) with the builder | Stage 5, B10, B15 | The stored motion passes in simulation. The program does not yet correct for sag | Stage 6 passes |

That command is made for one stage at a time, so its item is finished stage by stage. [STAGE_REVIEW.md](docs/STAGE_REVIEW.md) records which stages have passed on hardware: none so far. Walking with a load is a later gate of its own.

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
| B13 | The walking hub: it is where the first walk's policy stops, with the motions [searched and replayed](spikes/stored_motions/REPORT.md) from there. #PRNUM | 2026-12-23 |
| B14 | The program follows the walking answers: a policy is refused without its contract and clearance, the legs are never frozen in stride, and [the whole program](spikes/walking/REPORT.md#the-whole-program) runs in the walking simulation. #PRNUM | 2026-12-23 |
| W1 to W6 | The policy's inputs, its score on today's body, the carry posture, where it stops, the missing trials, and [the file for the first walk](spikes/walking/REPORT.md#the-answer). #PRNUM | 2026-12-23 |
| O1 and B12 | A check of the Duck before the conversion, and the reading of its record. Its readings moved into [steps that the build has anyway](BRINGUP.md#before-the-conversion-the-duck-as-it-is) | 2026-12-23 |
| O2 | A first printed part tried on a servo. One print job instead | 2026-12-23 |
| O3 | Where heavy runs go. Each stays where it already runs | 2026-12-23 |

[OWNER_TASKS.md](OWNER_TASKS.md#taken-off-on-2026-12-23) says how, and what is lost.

## Keeping it one roadmap

- An open item, its order or a gate is written here and nowhere else. `python scripts/check_handoff.py` fails if another document grows its own list, or if the tables, the order, the gates and the count above disagree.
- A finished item leaves its table, the order and the gates, and goes into the table above with its pull request, in that same pull request.
- New work gets the next free number.
