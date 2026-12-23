# The SO-Duck roadmap

This is the only roadmap: every open item, the order of work, and the gates from the first print to the first pickup. Other documents link here and keep the detail, the evidence and the history. **Nothing has been built.** The SO-Duck does not exist yet, and every figure about it comes from simulation, CAD or reading code.

**11 items are left before the SO-Duck is ready to build: 5 for the builder (B) and 6 for the walking repository (W). None is the owner's.** They were checked on 2026-12-23 against the code, the documents and the merged pull requests of `main` at `23aea4a`. Nine more were finished the same day, on `96ac6f1` ([below](#codes-taken-off)).

**Ready to build** means what [DESIGN.md](DESIGN.md#2-what-ready-to-build-means) section 2 says. Everything that can be settled without the SO-Duck's hardware is settled and checked, and everything else is on the [bring-up checklist](BRINGUP.md) with a pass criterion and a stop rule. No step by hand counts as preparation.

## Order of work

1. **Now, side by side:** B1 and B2. In the walking repository, W1 and W2.
2. **Then:** B3 after B1 and B2. W3 after W2.
3. **Then:** W4 and W5 after W3, and B13 after W4.
4. **Last:** W6 after W1 to W5, and B14 as those answers arrive.

The build can start in parts: printing, buying and the conversion do not wait for steps 3 and 4. The [gates](#gates) say what each waits for.

## Open items

*Open* can be worked on now. *Waiting* needs the items named first.

### Builder

| # | What has to be done | State and waits on | Finished when |
| --- | --- | --- | --- |
| B1 | **Forearm stiffness.** Two models of the printed skin disagree. With end layers counted separately, no forearm profile tried passes its checks: the best by the first model moves the tool 0.777 mm against a limit of 0.71 mm ([study](hollow/LINK_PROFILES.md#sensitivity-to-end-layers)). | Open | Both models agree on a finer grid, or the cautious one is adopted, and a forearm passes it |
| B2 | **The neck screws in a fall.** The four neck screws need about 1.9 times their assumed allowance in default simulated falls, even with the socket's faces helping ([study](hollow/SOCKET_LOADS.md)). | Open | The demand is within the allowance with friction and preload counted, or the joint is changed, or the risk is stated with the rule that covers it |
| B3 | **One print profile for the three parts.** The reference mount still yields in a default fall (factor 0.72 across the layers, target 1.0). Candidates that reach 1.0 fail B1 or B2, and need solid zones that no print file carries yet ([bands](hollow/SHELF_BANDS.md)). | Waiting: B1, B2 | The [work order's targets](docs/PHYSICAL_ENGINEERING_BUILD_WORK_ORDER.md#1-neck-mount-and-balance) are met for all three parts together, and [hollow/BUILD.md](hollow/BUILD.md#printing) has the files and settings to print. The stiffer falls stay a reported risk, as the work order has them. |
| B13 | **The walking hub.** Upstream's standing pose reads 21.0 mm and 6.8° from the hub, against limits of 10 mm and 5°, so the program refuses to go from Walk to Arm ([report](spikes/stored_motions/REPORT.md#where-the-policy-stands)). | Waiting: W3, W4 | The hub is where the chosen policy stops. The motions are searched, exported and replayed in all seven mass cases, and the torque limits and stop figures are checked against them. |
| B14 | **The program follows the walking repository's answers.** The training contract is an option and the arm's centre of mass is computed. Still missing: that repository's contract file, a refusal to start its policy without the file (stage 5's command refuses already, until [`walk_gate.json`](BRINGUP.md#stage-5-walking-on-a-tether) names a cleared policy and its limits), the narrowed gamepad ranges, and what the robot does if the IMU dies while walking (today the policy pauses and the legs hold). | Waiting: W1 to W6 | Each answer is in the program with a test, and the whole program walks, stops, reaches and parks in the walking simulation |

### Walking repository

That repository is private and was not read for this check. The states are what this repository records. [BUILD_PLAN.md](BUILD_PLAN.md#10-what-the-walking-repository-still-has-to-settle) section 10 has the reasons.

| # | What has to be done | State and waits on | Finished when |
| --- | --- | --- | --- |
| W1 | **Define the policy's inputs:** how the arm's centre of mass goes into the four head inputs, and the order of the past actions. | Open | The contract file is written in the form [`com.py`](robot/soduck/com.py) reads, and the order is stated |
| W2 | **Check the proposed policy on today's arm.** What this list says of it dates from 2026-12-09. Since 2026-12-15 the arm and mount weigh 0.697 kg, 15 g more, and [`handoff.json`](spikes/handoff/handoff.json) adds 72.1 g of cables and electronics. | Open | The policy is scored on the current model with those masses |
| W3 | **Clear a carry posture for walking.** `fold_waypoint` is proposed. | Waiting: W2 | The policy passes the walk with it, and each cleared move has its time at the torque limit and its largest error for [BRINGUP.md](BRINGUP.md) |
| W4 | **Measure where the policy stands after a stop,** for each kind of command. | Waiting: W2, W3 | The ten leg angles and their spread are handed over |
| W5 | **Run the missing trials:** a dead and a frozen IMU; backward, sideways and turning walks and the faster gait; the arm touching the body; joint sag, flex of the printed parts, sensor lag and battery sag. Record the leg angles, which also settle whether the parked arm is clear of the moving legs ([report](spikes/handoff/REPORT.md)). | Waiting: W2, W3 | Each has a result, and each command has a range the policy survives |
| W6 | **Name the policy file to use.** | Waiting: W1 to W5 | One file, by its checksum, is approved for the tethered walk |

### Fewer steps by hand

What the builder's items must also deliver, so that the build asks less of the owner. No safety check is dropped for it.

| Item | Also delivers | Saves |
| --- | --- | --- |
| B3 | Both links' seats opened in CAD by the up to 0.40 mm that the servo overlaps them in the model, with the seat, stiffness and mass checks run again. One print project with all three parts, the pad, their orientations and settings. | The first print and its trial (O2), and the slicer settings |

## Gates

Each gate is a step of the build. It opens when its items are finished and the gate before it has passed. Printing and buying can go in either order. The steps by hand are described in [OWNER_TASKS.md](OWNER_TASKS.md), and the readings, pass criteria and stop rules in [BRINGUP.md](BRINGUP.md).

| Gate | Who | Opens after | State | Passed when |
| --- | --- | --- | --- | --- |
| Print the three parts and the parking pad in one job | [owner](OWNER_TASKS.md#3-print-and-buy) | B1, B2, B3 | No part is printed. The 75.1 g three-wall mount is the reference. Two stiffness models disagree on the forearm, and the neck screws are overloaded in simulated falls | The parts pass the [print and fit checklist](hollow/BUILD.md#print-and-fit-checklist) |
| Buy the parts, and make the [stand](spikes/stand/REPORT.md#to-make-it) | [owner](OWNER_TASKS.md#3-print-and-buy) | Nothing of the builder's. B1 to B3 can still change the printed parts and so the screws, which are the only things on the list that depend on them | Every item has a part number or an exact specification | Everything on the [purchase list](WIRING.md#purchase-list) is there |
| Prepare the arm's seven servos, then [convert the body](CONVERSION.md) | [owner](OWNER_TASKS.md#4-convert-the-body) | Print, buy | The guide is written and checked in CAD. The program passes its tests on the simulated bus, which must hold before the head comes off: after that the Duck no longer walks on its old program | CONVERSION.md steps 1 to 9 are done, and the Pi fits its place, which is provisional until then |
| [Stage 1](BRINGUP.md#stage-1-the-pi-in-the-body), the Pi in the body | [owner](OWNER_TASKS.md#5-bring-up) with the builder | The conversion | Its command passes against a stand-in Duck | Stage 1 passes |
| [Stage 2](BRINGUP.md#stage-2-the-arm-on-the-robot-on-its-stand), the arm built and run on its stand | [owner](OWNER_TASKS.md#5-bring-up) with the builder | Stage 1 | Its command passes on the simulated bus at 7.5 V | Stage 2 passes; offsets, limits, gains and stop figures are measured |
| [Stage 3](BRINGUP.md#stage-3-the-whole-robot-on-its-stand), the whole robot on its stand | [owner](OWNER_TASKS.md#5-bring-up) with the builder | Stage 2, W2, W3, W4, B13 | Its command passes on the simulated bus. The policy's standing pose misses the walking hub, so the program refuses to go from Walk to Arm | Stage 3 passes: the stop cuts all 17 servos, and the supply holds |
| [Stage 4](BRINGUP.md#stage-4-standing-on-the-floor-on-a-tether), standing on a tether | [owner](OWNER_TASKS.md#5-bring-up) with the builder | Stage 3 | Its command passes on the simulated bus; static replay | Stage 4 passes |
| [Stage 5](BRINGUP.md#stage-5-walking-on-a-tether), walking on a tether | [owner](OWNER_TASKS.md#5-bring-up) with the builder | Stage 4, W1, W5, W6, B14. Also: the walking checks repeated with the measured latency and masses, recorded inputs replayed offline with stale-data handling and the stop path verified, and the arm's centre of mass on the robot agreeing with the simulation's | Its command passes on the simulated bus with a made-up clearance, and stops without one. No policy file is approved for this robot | Stage 5 passes |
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
| B4 | Power for stage 2. A 7.5 V supply for the arm, the stage run at it on the owner's PC, and the Duck switched off ([WIRING.md](WIRING.md#power-for-stage-2)) | 2026-12-23, #104 |
| B5 | The [stand](spikes/stand/REPORT.md), the feet's blocks and the tether | 2026-12-23, #104 |
| B6 | [The independent stop's wiring](WIRING.md#the-independent-stop) | 2026-12-23, #104 |
| B7 | A place for the speaker; the eyes and the projector [stay in the head](WIRING.md#the-speaker-the-eyes-and-the-projector) | 2026-12-23, #104 |
| B8 | A [purchase list](WIRING.md#purchase-list) that can be ordered from. One list, in five orders | 2026-12-23, #104 |
| B9 | The [missing servo commands](robot/README.md#the-arm-servos-settings), and one that prepares all seven | 2026-12-23, #104 |
| B10 | The [pickup's correction](robot/README.md#the-pickups-correction), and the jaw's squeeze, which was missing too | 2026-12-23, #104 |
| B11 | A [second known network](robot/INSTALL.md#a-second-network) on the Pi | 2026-12-23, #104 |
| B15 | [One guided command](BRINGUP.md#how-a-stage-is-run) for each bring-up stage | 2026-12-23, #104 |
| O1 and B12 | A check of the Duck before the conversion, and the reading of its record. Its readings moved into [steps that the build has anyway](BRINGUP.md#before-the-conversion-the-duck-as-it-is) | 2026-12-23 |
| O2 | A first printed part tried on a servo. One print job instead | 2026-12-23 |
| O3 | Where heavy runs go. Each stays where it already runs | 2026-12-23 |

[OWNER_TASKS.md](OWNER_TASKS.md#taken-off-on-2026-12-23) says how, and what is lost.

## Keeping it one roadmap

- An open item, its order or a gate is written here and nowhere else. `python scripts/check_handoff.py` fails if another document grows its own list, or if the tables, the order, the gates and the count above disagree.
- A finished item leaves its table, the order and the gates, and goes into the table above with its pull request, in that same pull request.
- New work gets the next free number.
