# The pull requests

What each merged pull request did. Where the work stands is in [HANDOFF.md](../HANDOFF.md), and what is open in [ROADMAP.md](../ROADMAP.md). A new one gets its row here, in its own changes or in the next handoff; `python scripts/state.py` names those that are missing.

## The pull requests merged since 2026-12-11

All changes below landed with explicit authorization. #65 and #66 were closed after their changes landed as single commits. #103, the first progress report, was closed on 2026-12-24, opened again on 2026-12-25 and landed on 2026-12-28. Engineering figures come from CAD and simulation.

| PR | What | Merged |
| --- | --- | --- |
| #46 | `scripts/check_merge.py` and `scripts/push_branch.py`: check a branch against `main` before calling it ready, push only after the privacy check | 2026-12-11 |
| #47 | The sitting's record is readable by its owner only | 2026-12-11 |
| #17 | Stage 5's first tethered walk has the arm in the carry posture, not parked. Landed as one commit, `ada3760` | 2026-12-11 |
| #48 | The mount's holder wall trimmed by 1.3 mm, so the bare mount passes the roof opening | 2026-12-11 |
| #49 | I_walk and I_stand from the walking simulation | 2026-12-11 |
| #50 | The program counts the hours walked and says when an inspection is due | 2026-12-11 |
| #51 | RB in the middle of a jog waits until the arm has braked | 2026-12-11 |
| #52 | Wording fixes in `stow/`, `stock/` and `hollow/cad/params.py` | 2026-12-11 |
| #53 | The limits section of `hollow/README.md` | 2026-12-11 |
| #54 | Each CI workflow's running time | 2026-12-11 |
| #55 | The parity table of BUILD_PLAN §11 against the program | 2026-12-11 |
| #56 | This roadmap brought up to date | 2026-12-11 |
| #57 | The pickup keeps the cube when it stops just after its grasp | 2026-12-11 |
| #58 | The README leads with the render | 2026-12-11 |
| #59 | The wrist bridge tapered into the SO-101 servo seat ([hollow/README.md](../hollow/README.md#stiffness)). Landed as `15d2ebc` | 2026-12-13 |
| #60 | The neck's print profiles and the straight against the tapered wrist ([hollow/NECK_WRIST_REVIEW.md](../hollow/NECK_WRIST_REVIEW.md)). Landed as `fd12d71` | 2026-12-13 |
| #61 | The forearm's plates carried to the roll servo's seat, at nearly the same weight (47.8 g); 85 of 85 targets within the load limit. Landed as `7fb2169`, rebuilt on #59 and #60 | 2026-12-13 |
| #62 | The mount's strength check, and its three most stressed inside corners rounded: the plastic now holds the arm pushing at full torque, by a small margin; a fall can still crack it ([hollow/STRENGTH.md](../hollow/STRENGTH.md)). 60.4 g, seat 0.370° per N m | 2026-12-14 |
| #63 | This roadmap brought up to date through #62, and the accuracy budget run again with the revised parts | 2026-12-14 |
| #64 | Three-wall [neck mount](../hollow/STRENGTH.md). The simulated default fall factor across the layers rose from 0.53 to 0.72 | 2026-12-15 |
| #65 | [CAD density comparison](../hollow/NECK_MOUNT_DENSITY.md) with the SO-101 donor and links (`46c0375`) | 2026-12-17 |
| #66 | [Physical Engineering work order](../docs/PHYSICAL_ENGINEERING_BUILD_WORK_ORDER.md) and simulated bus acceptance criteria (`27ac004`) | 2026-12-17 |
| #67–69 | Validate saved calibration, check wrist steps for interference and isolate the seven-servo stand test | 2026-12-17 |
| #70–72 | Stop arm motion on lost feedback, include the gripper in the fall limit and record current and voltage per servo | 2026-12-17 |
| #73–74 | Replay seven mass cases and revise five reaches and study park to keep at least 5 mm of unloaded static support in simulation | 2026-12-17 |
| #75 | Order of engineering checks for the build | 2026-12-18 |
| #76–84 | Neck and support comparison, stance, wiring, assembly, faults, manufacturing, stage review and roadmap | 2026-12-21 |
| #85–90 | Sliced mass replay, hub impacts, socket bearing, corrected meshes, shelf bands and full impact histories | 2026-12-21 |
| #91 | Stop before the floor prompt on incomplete replies, calibration fields or timing | 2026-12-22 |
| #92 | Preserve prior images and publish each fallback archive and system list together | 2026-12-22 |
| #94 | Check fresh observations and retain the first post-walk temperatures on retry | 2026-12-22 |
| #93 | Test independent print mass changes and keep close input values distinct | 2026-12-22 |
| #95 | Compare seven profiles under nominal impacts, static variation and two stiffness models | 2026-12-22 |
| #96 | Report refusal or loss of connection during shutdown without a switch-off prompt | 2026-12-22 |
| #97 | Save this handoff for Claude Code, with a check of the review and stage tables | 2026-12-22 |
| #98 | Read the Duck's servo calibration as stored, and reject an empty walk record | 2026-12-23 |
| #99 | Keep the evidence and give the right switch-off order when the command for the original Duck fails | 2026-12-23 |
| #100 | Keep the study's CSV files byte for byte | 2026-12-23 |
| #101 | Count only finished reviews, check every local link, and set up CAD on 64-bit ARM | 2026-12-23 |
| #102 | [ROADMAP.md](../ROADMAP.md) is the one roadmap, and nothing is left for the owner before the build | 2026-12-23 |
| #104 | Power, stand, stop, purchase list, the servo commands and one command for each bring-up stage (B4 to B11, B15). Landed inside #106 | 2026-12-24 |
| #105 | The printed parts made final: a stiffer forearm, a saddle for the neck mount, one print project (B1 to B3). Landed inside #106 | 2026-12-24 |
| #106 | The walking policy, its stops, the stored motions and the whole program on the final parts (W1 to W7, B13, B14) | 2026-12-24 |
| #107 | Seven gaps in the stage commands of #104, found by a review that finished after it had landed, and the smaller faults of the fixes | 2026-12-24 |
| #108 | The strength figures of #105 held against saved outputs, and the wording made to say how thin the margins are | 2026-12-24 |
| #109 | The lessons of #102 to #107 as checks, tools, a hook and skills, with this handoff | 2026-12-24 |
| #110 | The whole robot drawn as one blueprint: a 3D page, six sheets and a parts list | 2026-12-24 |
| #111 | The walking record held against saved outputs, a policy held to its whole clearance, limits that keep the robot up under free control, and stage 3's jogs made to test the guard again | 2026-12-24 |
| #112 | Free control keeps more room to the front, a jog leads out of a dead end, a typed jog ends with every stop, a critical battery's park starts again where a way has come back, stages 2 and 3 test that the guard sees the body, and reaches 50 and 53 are taken out at the walking stance | 2026-12-25 |
| #113 | The three printed parts carry over the structure of the SO-101's own: the forearm's thick hollow Y fork with its web, rounded shape and cable clip, a shaped wrist link, and a neck mount with all four yaw servo screws and the whole holder. Walking sideways is held to 0.15 m/s and turning to 0.8 rad/s | 2026-12-28 |
| #114 | The stand without a front post: its belly plate sits on a beam from one post behind the robot, clear of every leg (B16). Strips of paper level it, two clamps hold it, and a cord holds the robot down on it. Builds on #117 | 2026-12-28 |
| #115 | Every pass criterion of the stages has failed in a test. The whole bring-up, `prepare` to stage 6, runs on a simulated robot through the owner's own commands, and what it and three readers found is fixed: the gripper's zero, letting go only off the floor, prompts for one person alone, two wrong order codes and the order in which the Duck comes apart. What breaks in mid-walk ends in a stand or a warning, and the arm's lead has a fuse. The program keeps to the Pi's time and memory, and a STOP leaves one file that says what happened. Carries #113, #114, #116 and #117 | 2026-12-28 |
| #116 | Fewer falls while walking: a dead IMU's turning read from the legs, slow steps on with a silent leg servo, no walk on soles that read off level, and a small twist between the soles taken out of the ankles' zeros. Stacked on #117 | Inside #115, 2026-12-28 |
| #117 | A stronger neck mount for falls: thicker and rounder where the stress was, its yaw servo on plastic at all four screws, and every fall read at its own weakest places. On #113, with its final forearm and wrist link | 2026-12-28 |
| #118 | The stock Duck beside the SO-Duck in the same walking simulation, with slopes, uneven floors, pulls, pushes and foam mats, and what came of it: no walk on a floor that slopes by more than 3.5°, a longer look at the soles before the arm reaches, and a stage 5 that reads the tilt with the gyro and asks that the legs step. Stacked on #115 | 2026-12-28 |
| #119 | What walking and a fall from a walk do to the neck mount: the loads, the hours until they tire it, what those hours hang on, and a look at the mount that the walking script asks for after every five minutes, and a new mount after two hours. Stacked on #118 | 2026-12-28 |
| #120 | What walking asks of the leg servos and the battery on this robot's own policy: 2.8 A on average in place of 2.0, peaks of 6.5 A, and legs that run warmer than the stock Duck's. The power budget and stage 3's forecast for the battery go by it. Stacked on #119 | 2026-12-28 |
| #121 | After a walk the robot stands upright before its arm goes back to the pad, and the soles are read only while it balances: the way back had tipped some of the four worst robots over. Stacked on #120 | 2026-12-28 |
| #122 | Parts that last while the robot walks. The forearm link and the arm's own shoulder part would have cracked within minutes: both are solid inside where they work, the link's corners are rounder, and the shoulder part is printed anew. Two printed brackets carry the arm's load past the Duck's neck socket. Two printing plates, one of them with the spares, and the program asks for a look at all three after a walk. Stacked on #121 | 2026-12-28 |
| #123 | The forearm link solid at its round end on the elbow servo too, where walking cracked it first, with 6.5 % infill in place of 8 so that it weighs the same. Both printing plates anew, and the link is changed with every second mount, like the shoulder part, and no longer with each. Stacked on #122 | 2026-12-28 |
| #124 | Steps 1.1 times as quick, which gives the neck mount 1.3 times the hours as designed and twice as many on the worst robot. Every walking record, the clearance, the walks for stage 5 and the reaches on the last parts; the mount, the forearm link and the shoulder part each counted by its own hours; the first walks three minutes long, for the knees' heat. With what followed #115: stage 3 sets the legs' zeros from the stand, `stage.sh gamepad` learns another gamepad without a stage, no repair and no old copy of the card leaves an old zero behind, and the rules for people stand on the page of an everyday walk. A pressed stop ends the walking program, a released one moves no leg, and the advice at a stop goes by the named servo's readings. Pages for a pickup, for the day on which parts or a servo are changed, and for a day in another building. A finger caught in a leg joint is let go within a second, no walk starts or goes on in somebody's hands, the legs' cables have a fuse of their own, and two looks at the Duck come before anything is printed or ordered. Stacked on #123 | 2026-12-28 |
| #125 | The two printing plates hold the settings of their supports too, and the speed of everything inside a part, the solid zones included: a fast printer's profile had 200 mm/s there. The supports are the open kind of Prusa's own profiles, 20 g lighter a plate and easier to take off. Before, the supports came from the printer's own profile: with those of common printers the right file weighed 25 to 42 g less, as much as one that has lost its solid zones, and the guide said not to print it. `print_project.py --slice` now holds the whole plate to the guide's weight and the lines to their speed, under an MK4's settings as well. And what was missing for making the [stand](../spikes/stand/REPORT.md). No printed part, drawing or line of the robot's program changed. Stacked on #124 | 2026-12-28 |
| #126 | The first look at the Duck's computer: how it is switched on, the body held until the power switch is off, the gamepad off and no test login | 2026-12-28 |
| #103 | The first progress report, 2026-11-22 to 2026-12-23 | 2026-12-28 |
| #127 | What GitHub's own runs showed after #103 to #126 had landed: two lines that Python 3.11 cannot read, a stand-in Duck without NumPy or, on Windows, without a Python, and this list and the handoff brought to the landing. `run_checks.py` runs each workflow with the Python that it names | 2026-12-28 |
| #128 | The robot stands firmer as it reaches: the held legs lean against a tilt that only the IMU sees and damp the trunk's slow swing over play in the gears, and four targets have postures with more support. The stages' pages and prompts mended after readers followed them literally, from the servos' preparation to a second neck mount | 2026-12-28 |
| #129 | The trunk's swing is damped from the first moment off the hub, also when a reach is asked for at once after a walk. On a flat battery the press that takes a paused arm to its pad does that: it sent the arm on outward, and B did not stop it. `stage.sh` deletes, overwrites and shows nothing of the owner's unseen, and the privacy scan knows the walking policy under any name. Tests for lines that none had run | 2026-12-28 |
| #130 | Fifteen cases in which the robot could push, jump or go on without a word, each behind an exception that one of its watches makes: an arm at rest that presses on what holds it, a plug that is out for a moment, a flat battery beside another fault, a computer that comes late, a foot switch that sticks | 2026-12-28 |
| #131 | With a flat battery or a hot servo the arm goes home by itself, and nobody presses. Another servo that missed two answers a second stopped it each time, and after a minute and a half it was still out. A missed answer no longer stops it on that way, and every watch goes on with the last reading. A servo that is known to be limp is asked again in the next turn when the question got lost. The handoff and this list brought to the landing of #127 to #130 | 2026-12-29 |
| #132 | The commit ids that the handoff and the rehearsal name, after the commits from 2026-12-23 on got new ones; the files did not change with that | Open when written |

On 2026-12-14 the accuracy spike was also run again with the three revised parts (`spikes/accuracy/REPORT.md`): no sum of the budget moved by more than 0.1 mm, and the proposed pickup came out the same.

Two earlier results matter for revisions. The [access study](../spikes/mount_access/REPORT.md) found 1.00 mm clearance for the shell over the bare mount after the trim in #48. The [power budget](../WIRING.md) uses the simulated walking current from #49. Recheck the affected results when the geometry or loads change.

## The pull requests merged on 2026-12-09

- Both lines went into `main` oldest first, each with a merge commit, as #15 did.
- First, `main` was merged into the robot line. Only the generated inventory conflicted, and CI passed again on each of its PRs.
- The tables say which PR covers what.

**The spike line** (plan, spikes, documents):

| PR | What | Build list |
| --- | --- | --- |
| #16 | The draft bring-up checklist, [BRINGUP.md](../BRINGUP.md) | §4 checklist, §8 |
| #18 | Bus timing and mount access, folded into the design | §2, §4 order of parts |
| #20 | Accuracy budget for the tool point, and a pickup that keeps clearance | §4 |
| #21 | Guard and jog solver for free arm control, checked and timed | §4, decision 2 |
| #22 | Cable hops for the arm: lengths, routes, weight | §4 cable route |
| #23 | Wiring and power, the Pi's place, the independent stop ([WIRING.md](../WIRING.md)) | §4, decision 9 |
| #24 | The walking model's hand-off, carry candidates, the jaw at park | §4 walking model |
| #30 | What the arm does when the robot falls (simulated) | §4, §5 safety |
| #32 | Where the robot is held when lifted, hung and tethered | §8 |
| #33 | The saturation stop's figures in the checklist | §4 checklist |
| #34 | The floor template for the study's stance | §4, DESIGN 7.9 |
| #35 | CI: the arm guard against the exact meshes | §5 tests in CI |
| #36 | `hollow/BUILD.md`: IDs 40 to 46, cables, print and fit checklist | DESIGN 7.9 |
| #37 | The conversion guide, [CONVERSION.md](../CONVERSION.md) | §7, DESIGN 7.9 |
| #40 | The maintenance page, [MAINTENANCE.md](../MAINTENANCE.md) | §6, DESIGN 7.9 |
| #41 | This handoff, the working rules for assistants, the inventory scripts on Windows. Merged on 2026-12-10 | |

**The robot line** (the robot's program, `robot/`). It branched from #18:

| PR | What | Build list |
| --- | --- | --- |
| #19 | Program part 1: bus, hardware layer, gamepad, modes, watches | §5 |
| #25 | Program part 2: free control, two stances, the main loop, tools, install steps | §5 |
| #27 | Program part 3: the walking script, a fork that changes no upstream file, telemetry and latency | §5, decision 7 |
| #28 | Status, on, off and the step test for seventeen servos | §5 tools |
| #29 | The watches' limits read from the servos; the saturation stop's predicted figures | §5 safety |
| #31 | The fall watch | §5 safety |
| #39 | The operator's card, `robot/OPERATOR.md`, held to the program's messages by a test | DESIGN 7.9 |

**Not part of either line:**
- **#26 and #38** delivered the search, its review fixes and the full results for both stances on 2026-12-10. See [Stored motions](../HANDOFF.md#stored-motions-where-the-search-stands) for subsequent revisions.
- **#17:** the first tethered walk has the arm in the carry posture, not parked. The program's Walk mode holds the arm at the hub's carry posture, and park is not proven clear of the moving legs. The walking repository's own hardware order does walk with the arm parked first, and its training includes that pose; BUILD_PLAN stage 5 states the difference. Brought into `main` on 2026-12-11 as one commit, since four of its commits had an author address that is not GitHub's no-reply one.


**Review.**
- On 2026-12-09, the session that wrote #35, #36, #37, #39 and #40 reviewed them against the code, the CAD and the spikes.
- What it found is fixed in new commits on each, named "Review: …". The PR descriptions were not rewritten.
- Each fixed branch of the spike line is merged into the one above it, so the line stays stacked.
- No independent review has been done.

**CI.** The `hollow` workflow took 25 minutes on #34. #35 adds the guard check (about 4 minutes and 3.1 GB of memory in a trial run). On #35 the whole job passed on 2026-12-09 in 27 minutes, against its limit of 40. Every workflow's running time is under [Setting up on another PC](../HANDOFF.md#setting-up-on-another-pc).
