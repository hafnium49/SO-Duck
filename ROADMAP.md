# The SO-Duck roadmap

This is the only roadmap: every open item, the order of work, and the gates from the first print to the first pickup. Other documents link here and keep the detail, the evidence and the history. **Nothing has been built.** The SO-Duck does not exist yet, and every figure about it comes from simulation, CAD or reading code.

**4 items are left before the SO-Duck is ready to build: 3 for the builder (B) and 1 for the walking repository (W). None is the owner's.** They were checked on 2026-12-23 against the code, the documents and the merged pull requests of `main` at `23aea4a`. The others were finished the same day, on `96ac6f1` ([below](#codes-taken-off)).

**Ready to build** means what [DESIGN.md](DESIGN.md#2-what-ready-to-build-means) section 2 says. Everything that can be settled without the SO-Duck's hardware is settled and checked, and everything else is on the [bring-up checklist](BRINGUP.md) with a pass criterion and a stop rule. No step by hand counts as preparation.

## Order of work

1. **Now, side by side:** B1 and B2.
2. **Then:** B3 after B1 and B2.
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

### Walking repository

Its questions were settled in simulation on 2026-12-23 ([report](spikes/walking/REPORT.md)). That repository is private, and nothing of it is copied here. One item came out of the work:

| # | What has to be done | State and waits on | Finished when |
| --- | --- | --- | --- |
| W7 | **Repeat the walking trials and the search of the stored motions on the final parts.** Both ran on the 75.1 g mount and today's links. The trials covered an arm and a trunk 10 % lighter and heavier. The search checks the exact shapes, so it has to see the final ones. | Waiting: B1, B2, B3 | The [three steps](spikes/walking/REPORT.md#another-policy-file) have run on the final parts: no fall in the trials a clearance asks for, every stored motion passes in every mass case, and the whole program walks, stops, reaches and parks |

### Fewer steps by hand

What the builder's items must also deliver, so that the build asks less of the owner. No safety check is dropped for it.

| Item | Also delivers | Saves |
| --- | --- | --- |
| B3 | Both links' seats opened in CAD by the up to 0.40 mm that the servo overlaps them in the model, with the seat, stiffness and mass checks run again. One print project with all three parts, the pad, their orientations and settings. | The first print and its trial (O2), and the slicer settings |

## Gates

Each gate is a step of the build. It opens when its items are finished and the gate before it has passed. Printing and buying can go in either order. The steps by hand are described in [OWNER_TASKS.md](OWNER_TASKS.md), and the readings, pass criteria and stop rules in [BRINGUP.md](BRINGUP.md).

| Gate | Who | Opens after | State | Passed when |
| --- | --- | --- | --- | --- |
| Print the three parts and the parking pad in one job | [owner](OWNER_TASKS.md#3-print-and-buy) | Nothing: the files are final | No part is printed. [One project file](hollow/BUILD.md#printing) holds the parts and their settings. They pass their checks in simulation; a fall harder than the default ones can still crack them, and any fall can overload the two screws under the yaw servo ([strength](hollow/STRENGTH.md)) | The parts pass the [print and fit checklist](hollow/BUILD.md#print-and-fit-checklist) |
| Buy the parts, and make the [stand](spikes/stand/REPORT.md#to-make-it) | [owner](OWNER_TASKS.md#3-print-and-buy) | Nothing of the builder's. B1 to B3 can still change the printed parts and so the screws, which are the only things on the list that depend on them | Every item has a part number or an exact specification | Everything on the [purchase list](WIRING.md#purchase-list) is there |
| Prepare the arm's seven servos, then [convert the body](CONVERSION.md) | [owner](OWNER_TASKS.md#4-convert-the-body) | Print, buy | The guide is written and checked in CAD. The program passes its tests on the simulated bus, which must hold before the head comes off: after that the Duck no longer walks on its old program | CONVERSION.md steps 1 to 9 are done, and the Pi fits its place, which is provisional until then |
| [Stage 1](BRINGUP.md#stage-1-the-pi-in-the-body), the Pi in the body | [owner](OWNER_TASKS.md#5-bring-up) with the builder | The conversion | Its command passes against a stand-in Duck | Stage 1 passes |
| [Stage 2](BRINGUP.md#stage-2-the-arm-on-the-robot-on-its-stand), the arm built and run on its stand | [owner](OWNER_TASKS.md#5-bring-up) with the builder | Stage 1 | Its command passes on the simulated bus at 7.5 V | Stage 2 passes; offsets, limits, gains and stop figures are measured |
| [Stage 3](BRINGUP.md#stage-3-the-whole-robot-on-its-stand), the whole robot on its stand | [owner](OWNER_TASKS.md#5-bring-up) with the builder | Stage 2, W7 | Its command passes on the simulated bus. The walking hub is where the first walk's policy stops, and the whole program changes from Walk to Arm in simulation | Stage 3 passes: the stop cuts all 17 servos, and the supply holds |
| [Stage 4](BRINGUP.md#stage-4-standing-on-the-floor-on-a-tether), standing on a tether | [owner](OWNER_TASKS.md#5-bring-up) with the builder | Stage 3 | Its command passes on the simulated bus; static replay | Stage 4 passes |
| [Stage 5](BRINGUP.md#stage-5-walking-on-a-tether), walking on a tether | [owner](OWNER_TASKS.md#5-bring-up) with the builder | Stage 4, W7. Also: the walking checks repeated with the measured latency and masses, recorded inputs replayed offline with stale-data handling and the stop path verified, and the arm's centre of mass on the robot agreeing with the simulation's | Its command passes on the simulated bus. One policy file is [named by its checksum](spikes/walking/REPORT.md#the-answer), cleared in simulation on today's parts | Stage 5 passes |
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
| B6 | [The independent stop's wiring](WIRING.md#the-independent-stop) | 2026-12-23, #104 |
| B7 | A place for the speaker; the eyes and the projector [stay in the head](WIRING.md#the-speaker-the-eyes-and-the-projector) | 2026-12-23, #104 |
| B8 | A [purchase list](WIRING.md#purchase-list) that can be ordered from. One list, in five orders | 2026-12-23, #104 |
| B9 | The [missing servo commands](robot/README.md#the-arm-servos-settings), and one that prepares all seven | 2026-12-23, #104 |
| B10 | The [pickup's correction](robot/README.md#the-pickups-correction), and the jaw's squeeze, which was missing too | 2026-12-23, #104 |
| B11 | A [second known network](robot/INSTALL.md#a-second-network) on the Pi | 2026-12-23, #104 |
| B15 | [One guided command](BRINGUP.md#how-a-stage-is-run) for each bring-up stage | 2026-12-23, #104 |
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
