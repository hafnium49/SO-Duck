# Handoff: getting the SO-Duck ready to build

## Resume in Claude Code

**Offline reviews 7/7. Physical stages passed 0/6.** Snapshot of `main` at `42f2f16` on 2026-12-28, with everything up to #130 in it. The [stand](spikes/stand/REPORT.md) is that of 2026-12-26. The printed parts are those of 2026-12-27, from #122 and #123. The roadmap has [nothing left](ROADMAP.md) before the build. The next steps are the first two [gates](ROADMAP.md#gates), printing and buying, and they are done by hand ([OWNER_TASKS.md](OWNER_TASKS.md#3-print-and-buy)).

**What is open, its order and its gates are in [ROADMAP.md](ROADMAP.md), and only there.** What each pull request did is in [docs/PULL_REQUESTS.md](docs/PULL_REQUESTS.md). This file has where the work stands, the owner's decisions and rules, and the lessons.

1. Read the [shared rules](AGENTS.md). Then run `python scripts/state.py`: it says where `main` is now, what has landed since this snapshot and which pull requests are open. A Claude Code session on this repository gets it at its start. Read what has landed before reusing a conclusion.
   **A clone made before 2026-12-31 has to be renewed.** The commits from 2026-12-23 on got new ids that day; the files on `main` did not change. Clone again, and carry work of your own over with `git cherry-pick`. Never merge or push a branch from such a clone.
2. Run `python scripts/check_handoff.py`. Use the [seven results](#the-seven-offline-reviews) and the [physical stage review](docs/STAGE_REVIEW.md) to distinguish measured results from predictions.
3. Use the skill that fits: [review](.claude/skills/so-duck-review/SKILL.md) for a claim or a pull request, [ship](.claude/skills/so-duck-ship/SKILL.md) from a finished change to `main`, [handoff](.claude/skills/so-duck-handoff/SKILL.md) for the lessons and this file.
4. **What landed last is #113 to #130 and #103,** on 2026-12-28 (#116 is inside #115). They belong together:
   - #113 and #117: new shapes of all three printed parts. The forearm and the wrist link carry the structure of the SO-101's own parts, the yaw servo lies on its shelf at all four screws, and the mount is stronger in a fall.
   - #114: the stand has no front post, and a cord holds the robot down while the arm moves.
   - #116: the program's answers to an IMU that dies, a leg servo that goes silent and feet that stand twisted.
   - #115: every stage criterion has been seen to fail, all six stages were [rehearsed](spikes/rehearsal/REPORT.md) from the PC's own commands, and the [build guide](hollow/BUILD.md) puts the arm together on the table, for one person.
   - #118: the stock Duck beside the SO-Duck in the walking simulation, and what the floor, the soles and the first walks need after it.
   - #119: the hours of walking that tire the neck mount, what they hang on, and the walking script asking for a look at it.
   - #120: the legs' current and heat on this robot's own walking policy, in the power budget and in stage 3's forecast for the battery.
   - #121: the robot stands upright before the arm goes back after a walk.
   - #122: parts that last while the robot walks: a stronger forearm link, the arm's shoulder part printed anew with a solid neck, and two brackets that take the arm's load past the Duck's neck socket. Nothing printed before it fits this program and its records.
   - #123: the forearm link solid at its round end too, at the same weight, so that it outlasts the neck mount. The print files of #122 are not used any more.
   - #124: steps 1.1 times as quick, for the neck mount's sake, every walking record on the last parts, and each printed part's own hours in the program.
   - #125: the two print files hold their supports' settings too, so that the weight check is right with every printer's profile, and six things that were missing for making the stand. **Print and glue with these.**
   - #126: how the Duck's computer is looked at before it is taken apart, and what holds the body until the power is off.
   - #103: the first [progress report](docs/Progress_Report_2026-12-23.md).
   - #127: what GitHub's own runs showed after the others had landed, two lines that Python 3.11 cannot read among it.
   - #128: the legs lean against a tilt that only the IMU sees and [damp the trunk's swing](spikes/walking/REPORT.md#reaching), four targets have new postures, and the pages and prompts of all stages are mended after readers followed them literally.
   - #129: the trunk's swing is damped before the robot knows how it stands upright, a paused arm goes to its pad on a flat battery and never out, and `stage.sh` loses nothing of the owner's. Its faults were in lines that no test had run, and in what [the random stories](robot/tests/random_faults.py) had left out.
   - #130: the watches look where they made an exception. [Its tests](robot/tests/test_rules_with_exceptions.py) name each case: an arm at rest, a plug that is out for a moment, a flat battery beside another fault, a slow computer, a foot switch that sticks.
   - #131, if it has landed: with a flat battery or a hot servo the arm comes home by itself though another servo misses an answer now and then.
5. Apart from that nothing waits on the builder. What can come next:
   - **A question from the printing, buying or conversion.** The answers are in [BUILD.md](hollow/BUILD.md), [WIRING.md](WIRING.md) and [CONVERSION.md](CONVERSION.md), and what to do if something does not fit in [OWNER_TASKS.md](OWNER_TASKS.md#only-if-something-is-found).
   - **A stage that ended in STOP.** Its record names the stage, the reading and the limit ([how a stage is run](BRINGUP.md#how-a-stage-is-run)). `python robot/tools/read_record.py for_a_session.zip` (or a walk's `.jsonl`), the one file that a STOP leaves beside its results, reads it: every try, what stopped the last one and the line of the program that judged it, each reading beside a sound robot's, and what the servos did in the last recordings. **The program's "What to do" goes by the stop's words and a few readings, so check it against the block on the servo that the stop names before you pass it on.** A stop at the gauge, the thread or a ruler has no reading: what was typed is in `said.txt`. **At a servo:** a load at its limit is a joint that something holds; a load of 0 is a servo that let go; the same answer again and again is one that hangs; one silent turn, after which it answers, is a lost answer and no dead servo.
   - **A change to a part, a mass or the policy file.** Each has [runs that come again](#what-a-change-brings-with-it).

## Where things stand

- **Goal, set by the owner on 2026-12-04:** prepare the SO-Duck so that it is ready to build in the real world, as an update of the owner's existing Open Duck Mini v2, covering all bases.
- **Nothing has been built, printed, wired or run on a robot. The SO-Duck does not exist.** Every figure about it comes from simulation, CAD or reading code, and every result says so.
- **Finished in simulation and CAD on 2026-12-23 to 27:**
  - the parts to print: a 93.6 g mount with a saddle on the trunk, two solid 7.0 g brackets that carry its load round the Duck's neck socket ([why](hollow/TRUNK_BRACKETS.md)), a 56.9 g forearm and a 27.2 g wrist link, with the structure of the SO-101's own parts, and the SO-101's own shoulder part with a solid neck, 38.5 g ([why](hollow/LINK_STRENGTH.md)), on [two plates](hollow/BUILD.md#printing) with their settings and a spare of what walking wears out;
  - the arm's supply, the stand, the independent stop and [one purchase list](WIRING.md#purchase-list);
  - [one command for each bring-up stage](BRINGUP.md#how-a-stage-is-run), which ends in PASS or STOP;
  - one walking policy cleared by its checksum on the parts of 2026-12-27, at steps 1.1 times as quick as upstream's, with walking ahead and back held to 0.12 m/s, sideways to 0.15 m/s and turning to 0.8 rad/s, the hub where it stops, and 58 stored targets at the study's stance and 57 at the walking stance ([walking report](spikes/walking/REPORT.md), [motions](spikes/stored_motions/REPORT.md)).
- **What the simulation says can still go wrong,** so that nobody has to find it again:
  - a hard fall can crack the mount. In simulation the mount keeps a factor of at least 1.14 in all 213 ordinary falls from standing, onto a floor that gives 5 to 23 mm. In 30 of 215 harder falls, onto one that gives 2 to 13 mm, it goes under 1, and nothing is claimed for wood or tile. Even a default fall can overload the yaw servo's four screws and stretch the neck screws' holes ([strength](hollow/STRENGTH.md), [screws](hollow/SOCKET_LOADS.md));
  - walking tires the neck mount too: its design life is about six hours of walking, good to a factor of two, and one hour on the worst robot ([strength](hollow/STRENGTH.md#walking-tires-it)). So a second one is printed before stage 5, the [change](hollow/BUILD.md#changing-the-mount) is written down, and the walking script asks for a look at it before a walk, after every five minutes and at the end, and for a new mount and a new shoulder part after two hours. Stage 5 walks on a bare floor all the same, since on the play mat the robot falls ([why](BRINGUP.md#stage-5-walking-on-a-tether));
  - the robot can still fall with an IMU that dies in mid-walk (8 of 384 on the four worst robots, none of 288 on the nominal one) or a leg servo that goes silent in mid-step (127 of 480, and 21 of 120, unless a hand takes hold of it: the program steps on for that, and only 41 and 6 fall in the first three seconds, where a stop at once fells 85 and 16). The tether and the hand are there for them. Ankle zeros 6° off and soles twisted 2° against each other made it fall too; the program now refuses to walk on the first and corrects the second ([report](spikes/walking/REPORT.md#what-the-program-does-differently-now)).
- **If a stage stops and nobody finds a fault, look at these limits first.** They came from simulation, a sound real robot might touch them, and they stay tight because a real fault would read the same. The stage's own record says by how much to widen one:
  - standing still after a walk: every leg joint within 4.6° for half a second (`controller.STILL_RANGE`). With 2° of play in the gears a simulated leg hunts by 2.6°, and a worn one may do more;
  - the trunk within 3° of where its legs have it, in the furthest reaches (`stage_robot.LEAN_DEG`): printed legs bend;
  - the soles' twist on the blocks within 1° of stage 3's (`SEATED_DEG`);
  - the pickup's 0.4° before it corrects itself (`settle.ON_TARGET`), if gears stick half as much again as they slide;
  - 45 °C of a leg's servo before a walk (`watches.WARM`), on a hot day; and the battery that a walk needs, worked out from a small load.
- **Where public tables of the STS3215 disagree** the program is safe either way, and nobody knows yet which is true: whether an overloaded servo lets go or holds on with a fifth of its torque (its status byte counts, and its torque register), whether its lock is open after power-on (it is closed before the soft start), and whether a position below zero carries a sign (it is read with one). The first `dump` of a real servo shows the firmware too.
- **Not tried anywhere:** anything on hardware. On Windows the commands that run on the PC alone have passed on one of GitHub's computers, with simulated servos ([rehearsal](spikes/rehearsal/REPORT.md)).

### What a change brings with it

| Changed | Runs that come again |
| --- | --- |
| A printed part's shape, mass or print settings | Stiffness, strength, screws, support, the guard (`fit_guard.py`, then `near_pairs.py`), torque limits, the mount's mass for the policy (`robot/tools/export_mount.py`), falls, the stand's clearances, the stored motions' replay, the accuracy budget and the blueprint ([BUILD.md](hollow/BUILD.md#printing)). Then the walking trials, the whole program and `walk_gate.json` ([which runs](spikes/walking/REPORT.md#another-policy-file)). A gram or more on the neck also brings the arm's own runs, `reach.py` and `free.py` ([step 4 and 5](spikes/stored_motions/README.md#steps)): a test asks for them |
| Equipment or wiring aboard | The support replay in every layout (`python spikes/handoff/check_paths.py`), and the walking trials if it moves the balance |
| The policy file | The [three runs](spikes/walking/REPORT.md#another-policy-file) of the walking report. Where it stops is the walking hub |
| The robot's program or its stored motions | `python scripts/run_checks.py robot`. After new stored motions, or a change of the model or the guard, the [stand's clearances](spikes/stand/REPORT.md#reproducing) too: those of #112 put a leg into its front post, and nothing said so. `hollow/tests/test_stand.py` stops on that now. The [rehearsal](spikes/rehearsal/REPORT.md) of all stages, and from `robot/tests` the chance runs `random_stages.py` and `random_faults.py`. On hardware, stage 3 and those after it are passed again |

## The seven offline reviews

The record of the reviews behind the [roadmap](ROADMAP.md). The codes name the items there that carry each open point.

Use the [Physical Engineering work order](docs/PHYSICAL_ENGINEERING_BUILD_WORK_ORDER.md) for the checks and evidence. Each finished item gets its own PR. When a decision in [BUILD_PLAN §10](BUILD_PLAN.md#10-what-the-walking-repository-still-has-to-settle) is pending, continue independent work. The [owner decisions and defaults](OWNER_TASKS.md#decisions-that-wait-on-no-one) still apply.

These rows follow the work order. A completed review can expose a failed limit. Until a review is done, start its result with **Open**, and `scripts/check_handoff.py` leaves it out of the count. The program and fabrication checks use the parts of the [print project](hollow/BUILD.md#printing), those of 2026-12-27. Reviews dated earlier used other parts, before 2026-12-23 the 75.1 g comparison mount.

| Review | CAD, simulation or program result | Limits found, and the items that carry them |
| --- | --- | --- |
| 1. Neck and balance, #76, #82, #85–90, #93, #95, #105, #113, #117, #122, #123 | The [print project](hollow/BUILD.md#printing) keeps 82 of the 85 targets with everything aboard, with at least [5.05 mm](hollow/print_variation_project.txt) of support while each part is within 1 g. The [cautious model](hollow/LINK_STIFFNESS.md) gives 0.45 mm of tool movement against 0.71 mm. In simulation the mount keeps a factor of at least 1.14 in all 213 ordinary falls from standing, onto a floor that gives 5 to 23 mm. In 30 of 215 harder falls, onto one that gives 2 to 13 mm, it goes under 1, and nothing is claimed for wood or tile ([strength](hollow/STRENGTH.md)). | The support above is with each part 1 g off; at ±1 g the shoulder keeps 11.7 mN·m at target 95. Targets 65 and 83 go about 1 % over the shoulder's limit with everything aboard, and 66 stands at it. A fall [cracks the forearm link](hollow/LINK_STRENGTH.md) about one time in seven. The method behind the factor has not been tried across the layers of a print, so a harder fall can crack the mount. The [saddle](hollow/SOCKET_LOADS.md) holds the neck screws at 0.30 of their allowance only if their holes give by up to 1.15 mm, and the two ribs of its hook are meant to press flat. The yaw servo's four screws are not relieved. The profiles before #105 are in [PRINT_VARIATION](hollow/PRINT_VARIATION.md) and [LINK_PROFILES](hollow/LINK_PROFILES.md). |
| 2. Walking stance, #77 | The reference stance missed the hub by 21.0 mm and 6.8°. Settled on 2026-12-23: the hub is now where the first walk's policy stops ([walking report](spikes/walking/REPORT.md#where-it-stops)). | A changed policy or part needs its trials, reaches and replay again. |
| 3. Wiring, #78 | [Independent register tests](robot/tests/test_wiring.py) cover all 17 destinations, both arm signs, swapped 42 and 43, and missing 22, 42 or 46. | Actual directions, offsets, wiring and electrical measurements. |
| 4. Assembly, #79 | The [installation model](spikes/mount_access/INSTALLATION.md) gives 1.00 mm roof clearance and 1.875 mm shaft clearance after hip removal. The 61 g pocket case retains all 172 CSV postures on its own, by 0.15 mm. | Board stack, wire reach and actual fit at conversion. |
| 5. Faults, #80 | Simulated tests reject a stale acknowledgement and preserve terminal shutdown in Park with the controller disconnected. All 64 fall cases rerun with [revised meshes](spikes/falls/REPORT.md). | Radio timing, independent cut of all servos and actual gear loads. An IMU that dies while walking can still end in a fall ([report](spikes/walking/REPORT.md#what-the-program-does-differently-now)). |
| 6. Manufacturing, #81 | Parts, screws, leads and settings reconciled. The [revised STL exports](hollow/PRINT_MESHES.md) fix the discrepancy found after #81. All three passed the sampled 0.05 mm limit on ARM then; `build_parts.py --check` holds today's exports to the CAD. | Physical strength and the seats' fit in [§6](OWNER_TASKS.md#3-print-and-buy). |
| 7. Physical verification, #83 | The [six-stage checklist](docs/STAGE_REVIEW.md) was reviewed against the program. The simulated pickup follows the 21 mm far-face approach. | Conversion and all six [physical stages](OWNER_TASKS.md#5-bring-up) remain open, including the walk on the tether and the stage 6 physical grasp. Stage 5 has its policy and its limits since 2026-12-23, from simulation, and since 2026-12-27 for the parts of that day. |

The stage commands ([`robot/stage.sh`](robot/stage.sh)) and the optional `spikes/ready-to-build/sitting.sh` read the Duck's address from [local settings](spikes/ready-to-build/README.md) outside the repository. On a PC without them the stage command asks for the address once and keeps it. It changes no login: if the PC has no ssh key that the Duck knows, it stops and names the two commands.

## What the owner has decided

In the owner's words or by an explicit choice:

1. The goal above.
2. The design is written in `DESIGN.md`. The build list in `BUILD_PLAN.md` was merged on 2026-12-07. Since 2026-12-23 there is one roadmap, `ROADMAP.md`, at the owner's word.
3. The robot keeps two sets of stored postures: the 85 targets at the study's stance, used on a floor template, and a second set at the walking stance.
4. The design covers the Raspberry Pi's specification, a gamepad driver, and parity of function with the original Duck.
5. The build is an update of the owner's existing Duck.
6. **Work orders go into this repository.** Heavy computing that the builder hands off (searches, simulation sweeps) is written up here, not in the walking repository.
7. **Where heavy computing runs** is the owner's choice. An assistant does not weigh in on it. Until the owner says otherwise, each run stays where it already runs, and nothing waits ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)).
8. **Publishing the program** as a fork of upstream's runtime, and asking upstream for a licence, is the owner's alone (decision 7). Nothing waits on it. The builder never pushes a fork of upstream and never contacts upstream.

## Findings behind the design

All from simulation, CAD or reading; none from hardware.

1. **Servo IDs clash.** The Duck's program addresses head servos 30 to 33; the old build guide numbered the arm 31 to 37. The arm is now 40 to 46 (#36).
2. **Walking depends on how the arm is held.**
   - Parked, the robot does not walk ahead, and with a dead IMU it falls backward.
   - With the arm's weight over the old head position and as low as possible, it walks 1.74 m in 20 s, against 1.91 m for the stock Duck, with more drift.
   - Of four other postures with the weight over the old head position, three fall in every run with a dead IMU (`spikes/ready-to-build/walk_arm.txt`, rerun on 2026-12-07).
   - These runs chose the posture. The figures for the final parts are in the [walking report](spikes/walking/REPORT.md).
3. **The cable passage into the trunk** is settled in CAD. The mount's plug fills the neck socket, so the arm's lead goes in front of the mount's upright and down through the roof opening, with no cut in the mount (#18). #22 gives each hop's length, and #36 the route.
4. **The reaching stance is not the walking stance**, and no motion with planted feet joins them.
5. **The Duck's computer is in the head**, with its 5 V regulator and every optional light, speaker, antenna and camera. The Pi's provisional place is the pocket behind the hips (#23).
6. **The owner's Duck.**
   - It was bought assembled. It runs upstream's program of April 2025 (commit `c1876c5`), with a few changes by the seller, not as a git checkout, and starts it at every interactive login.
   - Its IMU failed twice:
     - once from the seller's expansion board working loose on the Pi's pin header;
     - once in an error state reading zero on every axis, cause unknown.
   - All 14 joint offsets in its configuration are zero. Whether the servos hold a calibration has not been read.
7. **Falls load the arm's gears beyond stall** in every option simulated (#30). A fall stops the bring-up stage, and the arm's servos are checked before going on.

## Rules the owner has set for this work

These came up over many sessions and are easy to break without knowing them.

**Git and GitHub**
- **Every finished item goes up as its own pull request, without asking,** and complete: no step of it is left open. The [ship skill](.claude/skills/so-duck-ship/SKILL.md) has the commands.
  - Run `python scripts/state.py` first: other sessions work on this repository, and one on another PC shows in no list of sessions.
  - Base each PR on the one it builds on. Add files by name.
- **Never merge without the owner's word for those pull requests.**
  - A question such as "do you want to merge?" is a question: answer with a recommendation and its tested basis. "Save", "finish" and "pr" are not the word either.
  - Work goes on meanwhile. A finding of a review is fixed, not left waiting.
- **Nothing waits on hosted CI** (2026-11-09). `python scripts/run_checks.py` runs the workflows' own commands here, and its table goes into the pull request. Never report a hosted check or its billing as what holds the work up.
- **Before each commit:** `python scripts/study_inventory.py`, then `python scripts/verify_study.py`.
- **One roadmap** (2026-12-23): open work, its order and its gates are in [ROADMAP.md](ROADMAP.md) and nowhere else.
- **Progress reports are kept in `docs/`** (2026-12-28, when the owner had #103 merged; it had been closed on 2026-12-24 for the opposite rule). One is written when the owner asks for it and stands as written; this handoff is what is kept up to date.
- **This repository is public.** No credentials, addresses, host names, order numbers, seller contacts or personal data, and nothing private from the walking repository: not its name, its files, its training or the policy's contract. The policy's checksum is public.
  - `python scripts/push_branch.py` is the only way to push. It looks for general patterns of such details in every new commit, and on the owner's PC for the owner's own terms too, which are private and stay in a hook there. A cloud session has the general patterns alone, so the writer reads the diff for the rest.
  - Never push past it with `--no-verify` without the owner's word.
- **Commits and merges carry a GitHub no-reply address.** GitHub's own merge, by the button or the API, writes the account's personal one. `python scripts/land.py` makes the merge here, tests that commit and pushes it.
- **Never type or store passwords, tokens or keys**, and do not change any login.

**The robot**
- **The builder gets no access to the Duck** (2026-12-11), not to look and not later. Never ask for it or plan on it.
- **Nothing an assistant produces goes onto the robot except by the owner's hand.** Commands for the robot are written as one ssh command each, never for an interactive login: the Duck starts its walking program at every interactive login.
- **The robot is never opened or wired while powered.** All wiring and assembly happen with the battery disconnected. The only exceptions are the plugs outside the body that a stage's command names: the switch off, the stop pressed, the 7.5 V supply's mains plug pulled.

**The design**
- **The joint configuration is fixed.** Joint frames and `params.RANGES_DEG` stay as merged. Geometry is cut and joined within them.
- **Three custom printed parts, no fourth** without asking. Their servo seats are the stock SO-101 seats with all four screws. Two small brackets came in later, because walking would crack the Duck's neck socket without them; that is one of the [decisions that wait on no one](OWNER_TASKS.md#decisions-that-wait-on-no-one). `Rotation_Pitch_SO101` is a stock part printed stronger.
- **Custom and stock parts are weighed by the same rule.** Any change of weight is stated plainly, with the count of covered targets run again. Added plastic counts most on the two links: the count of 85 holds until they weigh about 3 g more together, or the mount about 39 g more (`hollow/BUILD.md`, last worked out on 2026-12-27). With all equipment aboard 82 pass with each part 1 g off; the other three load the shoulder up to about 1 % beyond its limit. Check targets and paths together in every equipment layout and [vary the three masses independently](hollow/PRINT_VARIATION.md).
- **Learn from the stock parts first:** measure how the stock SO-101 parts carry a load before proposing a shape of one's own.

**How to work and report**
- **Build the full request and report what it costs.** Do not shrink a request to fit a check, and do not offer reduced versions as choices.
- **Before calling a list complete, check it item by item against the list it came from,** and name what is not done. The owner has caught a "complete" that was not.
- **No silent human tasks, and as few as possible** (2026-12-09). Before giving a person a task, design it away: compute it, take the worst case, pick the option that works either way, or fold it into a step the person takes anyway. What is left goes into [OWNER_TASKS.md](OWNER_TASKS.md) only, with why it cannot be removed, and is told to the owner in the reply. `python scripts/check_owner_tasks.py` fails on a line elsewhere that gives the owner a task without linking the list.
- **Decisions with nameable options are put as a question form**, not buried in prose.
- **Posture searches:** at most three at a time; each holds about 2.5 GB.
- **Writing:** plain prose, the answer first, no jargon of the process.

## Lessons from the work so far

### A pass that cannot fail

#104 brought the six stage commands. Three independent reviews and the whole green suite let it through, and an automatic review read the same code again in #106 and found nothing. A later review then found seven gaps, closed in #107, and the readers of #107 found more, smaller faults in the fixes. In every one the stage could say PASS, or carry on, over the fault it was there for:

| The gap | Why nothing showed it | What finds its kind now |
| --- | --- | --- |
| A reach that the program refused was taken for one that arrived | At the hub the arm rests just as it does at a target. No test let the program refuse | Asking what else looks like success ([stage breaker](.claude/agents/so-duck-stage-breaker.md)) |
| One swing by hand set a joint's direction | A swing the wrong way mirrors every later reading too, so they all agree | Asking which fault turns the check round with it (same) |
| The Wi-Fi password was an argument of `sudo`, which logs it | The comment beside it spoke of this PC only | Following a secret to every place it is written (same) |
| The check for the old program looked once | What starts later was not there yet | Asking what is true a minute later (same) |
| The load test ran less than the robot does | Its criterion held for what it ran | Comparing a test's load with the real one (same) |
| The moved foot was worked out from the stored posture, not the robot's | Two constants were compared, so it could not fail | `robot/tests/test_zz_criteria.py` |
| A delay was held against a limit that was missing | A reading without a limit passed | `Sheet.reading` refuses it, and the same test |
| The legs let go of a robot that nobody had lifted off the floor (2026-12-25) | The simulated person always did what the prompt said, and the simulated bus does not fall | Letting the person press Enter and do nothing, at every prompt ([stage breaker](.claude/agents/so-duck-stage-breaker.md)) |
| Stage 5, stopped in its last step, could never be finished (2026-12-25) | Every test stopped a stage once and left it there | Running the same command again after each stop (same) |
| Stage 3 would have stopped every sound robot at the servos' delay (2026-12-25) | The simulated servo reached its goal in one cycle, and both tests of the limit moved the limit, not the robot | A simulated servo that lags as the motor model does, and a reader who asked what the 60 ms was measured of |
| A USB cable pulled out in mid-walk ended the program in stride (2026-12-25) | The test raised the error that the code caught, not the one that the port raises | Looking up what the library really throws |

- **See every criterion fail.** The suite now counts, for each pass criterion of the stages, whether any test has seen it fail. A new one that has not fails the suite. Run on `main` as #104 landed in it, the count names the last two gaps and 51 other criteria, out of 103. The [list](robot/tests/criteria_never_seen_failing.txt) had 46 left on 2026-12-25, and each was then given its fault. It is empty now, and a new line in it is a decision that a reviewer can see. Going through them found three more criteria that said yes without looking (Y parks the arm, the foot switches close on the blocks, the pickup is corrected at the cube), and one that BRINGUP.md promised and no stage took: that no servo keeps its torque after stages 4 to 6. Three always stand behind a watch that stops first: the warmest servo, the walk's gap without an IMU, and every servo's answers during a walk. Their tests make the stage deaf to that watch, and the criterion then stops it in its place.
- **Live with it in mind.** Fourteen readers had looked for faults in the stages. Three more were given a person's day in place of a list of files: read the terminal alone with two hands; build it from the pages; walk, change a part, fall, lose a servo. They found what no search for faults had: a dead leg servo was the end of the robot, five servos lacked their second horn, a link went on four ways round, and the stop was to be used on a robot standing free. Another was given eight weeks: a new PC, a pull between two stages, a dead card, a new address. The hours of the parts that walking wears out went with the card, and began again at zero. The next was given the gamepad and told to be clumsy (2026-12-27): an A pressed firmly did not stop the walk, every second quick tap of B went unheard, and a tired stick moved the arm by itself.
- **Rehearse what comes after the last check too.** Six stages had been rehearsed dozens of times, and nobody had tried the walk that they are for. No page gave its command, it refused with the stop still pressed, and the change of stance before it stood nowhere. An outsider who followed the pages as the owner found it.
- **Rehearse it whole.** The tests drive the steps one by one, with an arm whose signs and zeros are the model's. The first [rehearsal](spikes/rehearsal/REPORT.md) of all six stages through `stage.sh`, with an arm put together a few degrees off, stopped a sound robot in stage 3: with the 100 g weight the arm trails its goal by 4° as it arrives, and the stage looked at that very moment.
- **Ask what a mark is in the model.** The guide had the gripper's zero set with its tips touching. In the model they are 15.8 mm apart at zero, 11.4° away, and the rehearsal missed it, because its made-up person put the jaw where the model has it. A mark that a hand sets is measured on the meshes, in a [test](hollow/tests/test_zero_marks.py).
- **Read each prompt as one person alone.** Count the hands: the robot in both of them and then Enter needs a third. Ask what is true at the moment of Enter, not at some time before: a robot lifted and set down on the floor again had been "lifted". And "hands off" is said only once each servo has answered that it holds.
- **The other five it cannot find.** They were missing or too weak, not unable to fail. For those the [stage breaker](.claude/agents/so-duck-stage-breaker.md) asks the five questions and proves each fault with a run.
- **Ask the program, not a copy of its rule.** The first fix of the moved foot judged the stance without the place where the policy stops, which the program itself counts as the stance. Two readers found that on the same day, each on their own, by comparing the call in the stage with the call in the program.
- **A correction of a false stop is where a false pass gets in.** Eleven checks were loosened on 2026-12-25 because they could stop a sound robot. The stage breaker then got seven faults past them: a robot that tips in a far reach was taken for an IMU board that sits turned, and at the second try more easily than at the first. Attack each loosening before it is called done. On 2026-12-27 again: two readers asked of every limit what a sound, worn, real robot reads there, and found 21 that might stop it, among them one lost question counted as seventeen loose plugs, and a warm servo that kept the arm from its pad. Of the mends two attackers got twelve faults through. Two limits had to stay as tight as they were, for a real fault reads the same: they are left to the hardware.
- **Repairs under attack, three rounds (2026-12-25).** Asked what the program does when something breaks in mid-walk, a reader found 13 faults that no test had: a fall with a silent servo snapped ten legs to an old pose, and the A that the program itself asked for walked the robot off. The repairs had 28 tests. The next reader, told that repairs of this kind bring their own faults, found nine in them: a servo that had let go was forgotten after one cycle. A third found two more, and five repairs that could be taken out without a test noticing. So a repair goes to a reader who did not write it, and each line of it is taken out once to see a test fail. The same two rounds on what breaks while the arm moves or holds gave 16, then nine, then eight: a gripper that pushed against an object until it let go by itself, for good, while the program asked for the gripper to be emptied; a gamepad that fell asleep before the start and sent every servo to the hub.
- **When readers keep finding faults one state further on, let chance look.** Three readers gave 16, nine and eight. Then [random stories](robot/tests/random_faults.py) of commands, presses and faults ran under a few rules that must always hold: no servo loses its torque, nothing jumps, no press goes without a word, nobody is left with a flat battery in silence, and there is always a way to the pad or a line that asks for a hand. The first 60 broke a rule 40 times, nearly all by presses that nothing answered. A fourth reader then found the stories themselves too lenient: a program that never parked would have passed, because its excuse named a hand. After every change of the arm's or the walk's program: `python robot/tests/random_faults.py story 0 100`, then `modes 0 500` and `walks 0 100`, with other numbers each time. After a change of a stage command: `python robot/tests/random_stages.py 0 40`, which breaks one thing at a random moment of a stage. There the most telling rule was that a STOP must name what broke: a loose USB cable had been told as seventeen servos' plugs. After a change of `robot/stage.sh`: `STAGES=1,3 CUTS=1-22 python -m pytest robot/tests/test_cut_connection.py`, which cuts the link to the Duck at each of its calls, and never while you edit that script, for bash reads it as it goes. The repairs that the stories led to went to one more reader, who broke three of them the same day: a jog after B had thrown away the way home, a leg held on the stand left no press that led out, and a servo that let go was named rightly with the advice of another fault. A test that looks for a word in the STOP and in its advice together sees none of the last kind: judge the two apart. A third reader found five more in the repairs of that round, the worst of them legs that went on by eight degrees when the robot was set down in the middle of the new way home: whatever moves the legs has to ask in every cycle whether they carry the robot.
- **A made-up part that is kinder than the real one hides a check that is too tight.** The simulated servos carried the arm's whole weight at rest. In real gears friction holds up to half of it. With that friction, from the motor model that was in the repository all along, four checks would have stopped a sound robot: the load reading of stage 2, the battery's in stage 3 (at rest the arm drew a third of what it was thought to), the arm on its pad, up to three degrees above it, and the arm's lag in a walk. With readings that tremble by a step as well, the first pickup of stage 6 ran out of time. Every stage's test runs on [such a robot](robot/tests/stage_rig.py) now. So ask of each made-up part what the real one does that it does not.
- **A simulated servo shares its author's assumptions.** Written from the same table as the program, it can disagree with it nowhere. Held against other people's tables, libraries and build logs (2026-12-27), three facts about the servos were open, and six faults that real builders had met would not have been found: a factory limit on the acceleration, a voltage limit under a full battery's, readings of the IMU that come garbled without an error. The same reading once more, a day later and part by part, found four: a goal that by itself switches a servo's torque on and ends its overload (so a jammed joint pushed again and again, and no check saw it), an IMU answer of nothing but ones, an IMU that does not come back after a dip of its supply, and upgrades that start as the Duck walks.
- **What always stands in for a library hides it.** The suite had 1,500 tests, and none had ever run the serial library or the gamepad's. On the first day on the real ones, with a pseudo-terminal for the cable and SDL's virtual gamepad, three faults showed: a pad that comes back at once was read as there but dead, another pad ended the reading for good, and a pulled cable ended in Python's error text. [Three](robot/tests/test_real_port.py) [files](robot/tests/test_real_pad.py) [run](robot/tests/test_real_robot.py) them now. The same evening a stage was run by the [real clock](robot/tests/by_the_clock.py) for the first time, and blamed a sound hip: in the tests no time passes while a file is saved. Slowed to the Pi's pace it stopped stages 3 and 5 for a turn that took 45 ms once a second. On the second day the same again with upstream's IMU: its reading thread prints every failure and tries again at once, two thousand lines a second over the one that says to take hold of the robot. Every test had put another class in its place. [One test](robot/tests/test_real_robot.py) runs the whole walk with upstream's own classes for the IMU, the soles and the policy now. The link between PC and Duck was tried last: the real ssh to an sshd behind a pipe ([test](robot/tests/test_real_ssh.py)), with Ctrl-C, a closed window and a Wi-Fi that goes silent; there nothing had to be mended.
- **Look at the lines that no test has ever run, and ask of each what it does after ten minutes.** After 1,589 passing tests some 370 places in the robot's program had never run in one. Most were harmless. One ended the program on a typed `nan`. One thinned the list of places that the arm goes back along after steering by hand, whenever it was full: again and again, so that after some minutes the arm would have gone straight from one far posture to the next, and nothing had checked what is between them. A test of a few seconds never gets there. And a line that asks for the same thing again may never have been able to: a joint's zero was read ten times within 15 ms, in which no hand moves.
- **A mend is read by someone else before it is pushed, asked for the harm it does itself.** Six mends of one evening, each with a test that failed without it, had three faults of their own: waiting for a servo's late answer, right at the start checks, could hold the walking loop for a fifth of a second. The question that found them was: who else uses what this changed, and what does it cost in the loop? The mends of those had six more, among them a name that was never imported, in a line that runs only on the day of the fault: the program would have ended in mid-walk ([test](robot/tests/test_names.py)). So it goes on until a round finds nothing. When the bus learned to wait for late answers, stage 3's count of missed answers became patient with it, through the function they share, and passed a servo that it had stopped before: a check that measures says itself how it reads.
- **What a check takes from the robot itself as its zero, a faulty robot gives it wrong.** The reaches on the floor were held against how the trunk stood in their first moment: a robot set down on a cord leaned by 20° and passed. A leg joint had to move as its goal did over a whole walk: one that seized halfway had moved. The arm's lead was told by the gripper's own voltage reading: one that always reads the same hid the lead. So hold the zero itself against something else first, judge second by second, and ask more than one witness.
- **Follow each advice to its end: what does it change, and which stage measures that?** A STOP sent somebody to a loose horn, a dead servo, a cracked part or a plug at the Pi and ended with "run the same command again", and the pass of the stage that had measured it stood. Four readers in a row found another such way, the last one in the questions that now ask for it. The table is `TOUCHED` in [stage.py](robot/soduck/stage.py): a new advice that sends a hand to the robot belongs in there. What the program itself saw go wrong is kept in the cycle that sees it: asked for at the program's end, it was lost with a normal shutdown, a full card and an error.
- **A test that fails once in many runs has a cause too.** One of the gamepad's did, on a busy computer. An earlier test had left a reader of the gamepad running, and it took the news that the gamepad was gone from the new one. The stages did the same with every drive after the first.
- **A new command is run once as it is typed.** An inspection's new questions had four passing tests, each of which handed in the person's hands. Typed, the command crashed after its first line for want of an import, and no walk came after it. One test goes through the program's own entry with a real input.
- **Let somebody type y to everything.** On 2026-12-28 a reader answered each question of the stages with y, tired and with nothing done. Seven times a servo or the IMU could have told, and nobody asked it. The mends had six faults of their own, and one of them had been in plain sight: a note, which no limit judges, said that nobody had rocked the arm, and the whole rehearsal had passed with that line in it. What matters is a check, not a note, and a simulated person who does nothing is one of the tests.
- **What watches after a stop must only read.** To see whether the robot lies, the stages ran their loop on for a second more. In that second the legs went on to their next stance under a caught hand, an A set the policy walking, and a second Ctrl-C lost the fall. A look that sends nothing had none of that, and one fault that its reader found in the seller's own source: that IMU object gives its last reading for ever once its plug is out, so a robot that had just gone over read as standing. The suite's dead IMUs had all been polite, with zeros or an error. Make a stand-in fail as the real thing fails.
- **A test that uses the code's own constant proves little.** The middle of a trunk's swing was tested with a swing of just the 2.2 s that the code averages over. Every other period got none, and a reader who swept them saw it at once. And three of four mends of that control loop broke something next to it: a reader goes over the mend, not only over the fault.
- **Ask which lines have never run, and what the random stories leave out.** On 2026-12-28 every criterion had been seen to fail and 2,600 tests passed. A map of the lines that no test had reached led to eight faults in an hour, and the review of their mends to an arm that went on outward on a flat battery while B was pressed. The random stories had met every piece of it, but asked nothing of a B on a flat battery, and never put a pause, a lost link and the battery together. A rule with an exception ("not while the battery is flat") is where to look.
- **Ask of each watch when it does not look.** A reader went through the rules for the arm, the falls and the battery on 2026-12-28 and asked of each what it leaves out, for good reasons at the time: the torque was watched only on the move, falls only with a foot on the floor, the arm only outside Walk, and a flat battery was told by the machine that a dead IMU keeps quiet. Behind seven such exceptions something could push, jump or go on without a word (`robot/tests/test_rules_with_exceptions.py`). The next reader found the same in time: the watch for falls counted every turn of the loop as 20 ms, however late it came
- **Read the prompts in another language's head.** Forty readers had gone through them. One who was told to read literally, as somebody whose first language is Japanese, found twelve sentences on the same day that can be taken two ways and end in a fall or a dropped arm: "press the stop, then release it" just after "hold the arm", "held" for held in the hands and for held by its own servos, "did the arm touch nothing but the cube". One question asks one thing, says what y and what n mean, and names the thing in place of "it".
- **Follow the way back too.** Nobody had, and the head could have gone back on a quarter turn off.
- **Run the checks with the versions that they are written for.** On 2026-12-28 `main` could not be read by the Python of three workflows, and everything had passed here with a newer one. A stand-in for the robot also borrowed this computer's libraries. `run_checks.py` takes each workflow's own version now.
- **Each trade reads other faults.** After weeks of readers who looked for faults in the stages, one who only checked the shopping list found two order numbers that would have ordered nothing or the wrong thing, though a list of the evening before had one of them. One who only asked what could hurt a person found that the first power through home-made wiring passed no word on smoke. One who lived with the robot for months on paper found no word on cells that lie for weeks. The same night an electrician, a system administrator, an operator, a fitter with the parts' meshes, a carpenter and somebody who changes a worn part read on, one after the other. Each found two to seven places, and none was found twice: a key with a passphrase that stage 1 called unknown, a box that would have carried the trunk by its IMU, warnings that shook no gamepad, a beam whose direction nothing checked.
- **A review that finds nothing says little.** Say what it read and what it tried to break. The tools of this handoff had 27 passing tests when an independent reader, asked to break them, got a personal address and an unanswered review past them within minutes.
- **A check that looks only at what is let through passes when nothing is.** The guard had lost its exact tables and refused nearly every motion. Its check passed, for it accepted no collision. Ask of each check what it says of a program that does nothing.
- **A correction is a reading too.** Stage 3 read the twist between the soles once and wrote it into the configuration, a foot set down askew included, and every later stage was measured against that. It is read twice now, and a later stage that finds another twist takes stage 3's pass back.

### Landing and reviewing

- **Play the last command whole, on a copy, before the day it is needed** (2026-12-27). The trial merge of twelve pull requests had passed again and again. `land.py` itself, run on a bare copy with GitHub only read, does one thing more before it pushes: it reads every commit for private details, and a made-up Bluetooth address in a new test would have stopped it on the day of the owner's word. A detail stays in the commit that brought it in, so it is taken out before that commit is pushed.
- **#104 to #106 landed while a review of them was still running** on another computer. Its fixes were pushed to the landed branch of #104 a minute later, where no open pull request showed them, and needed #107 and those after it. Now:
  - a pull request under review is a draft, and `check_merge.py` and `land.py` stop on a draft ([how](.claude/skills/so-duck-ship/SKILL.md#to-a-pull-request) it is set and taken off);
  - they also stop on a review comment without an answer, and say which commit the last review read and what changed since. On #104, #105 and #107 it was not the last commit;
  - `push_branch.py` stops on a branch that has landed.
- **A branch's own checks do not say that it can merge.** `main` may have gained a check, a commit may carry a personal address, and two branches that each merge may not merge one after the other. `check_merge.py` finds each.
- **"None of its inputs changed" is for a tool to say.** #109 said so of the CAD workflows by judgement and was called ready. A test of `hollow` reads the top README, and failed on a claim in it, on GitHub half an hour later. `run_checks.py` now names, for each workflow left out, the changed files it may read, and that rule for the README also stands in `verify_repository.py`, which needs no CAD package.
- **Every session made the merge by hand,** with the same traps: the identity, the generated inventory, a `main` that moved. `land.py` is that procedure, once.
- **A handoff is old when the next pull request lands.** This one stopped at #102 while #104 to #106 landed. So the state is asked for, by `state.py`, and only what cannot be asked for is written here.
- **A check that is not tied to the next step does not stop it.** A privacy check once said BLOCKED and the push ran anyway. Hence one command for both, and a hook that refuses a bare `git push` in a Claude Code session ([guard.py](.claude/hooks/guard.py)). The merge needs it too: its message carries the pull request's title, which no push has looked at, so `land.py` runs the same checks on what would land.
- **A rule that cannot be followed is passed over.** `push_branch.py` stopped in every cloud session for want of the private term list, so those sessions pushed around it, each with a pattern search of its own. The search is now part of the tool.

### Planning the work

- **Settle what others build on first.** The walking trials, the motions and their exact checks ran before the parts were final, and ran again when they were (W7). Masses, shapes and the equipment aboard come first, and their owner says so with a commit.
- **Take a count from the data.** The print variation checked seven equipment layouts while another branch made them eleven. It passed, on the wrong seven.
- **Try the whole, not only its pieces.** 5 mm of static support did not keep the robot on its feet once the leg servos gave way under the reaching arm. That came out when the whole program ran in the walking simulation, and 38 of 156 reaches went.
- **A file carries its own settings.** A printer's default profile would have made the parts 7 g lighter without a word. The print project now holds every setting.
- **Build it once in the CAD, step by step, as the person who will.** The parts fitted, and the guide could still not be followed: a fork had to go round a servo whose cable was already in, and a driver did not reach. The arm is put together on the table now, in the order in which each screw and plug was tried in the model ([BUILD.md](hollow/BUILD.md)).
- **Try a command on the kind of computer it is for.** The stage commands had passed on Linux alone. On Windows a typed Enter, a path with a space and Ctrl-C each behaved another way ([rehearsal](spikes/rehearsal/REPORT.md)).
- **For a safety part, the published rating comes before the shop.** The stop was once chosen because a Japanese shop had it, with no interrupting capacity stated anywhere, and had to be chosen again.
- **Tasks for the owner piled up silently.** They are kept in one list ([OWNER_TASKS.md](OWNER_TASKS.md)), and most could be designed away: three before the build became none. The check's patterns cannot catch every phrasing: a new task written another way is still the writer's to list.
- **Use words that cannot be taken for something else.** A "recording" of the Duck was read as a video to be watched. It meant servo readings that a command files by itself.

### Evidence

- **Hold a figure in a document against a saved output.** The same review found strength figures in #105's documents that no committed output backed (#108).
- **State the denominator.** The [design replay](README.md#the-current-design-a-hollow-three-part-arm-at-the-original-neck-socket) checks 96 targets, reaches 91 and retains 85 within the shoulder limit. The [stored motions](#stored-motions-where-the-search-stands) cover 58 study and 57 walking targets. None of these counts physical grasps.
- **Make every new check fail once on purpose before trusting it.** The guard's check first missed meshes that touch (a distance of exactly 0). The operator's card test first missed a message fragment that starts with a space.
- **Check what a document tells someone to do against the code that does it.** The operator's card first gave a cure that the gamepad cannot carry out, and the conversion guide an order in which two screws cannot be reached.
- **Read what a check covered before relying on its conclusion.** The mount spike computed a raised shell for the front screws only, yet three documents relied on it for the rear pair.
- **Read the calibration fields.** Presence and a correct ID alone missed failed register reads. Zero is a reading.
- **Keep the first sample.** A retry once replaced a simulated 25 °C reading with 19 °C.
- **Separate stop, transfer and shutdown.** Each fails in its own way, and a shutdown that was asked for is not one that was seen.
- **Keep exact case identities.** Six significant digits once folded 119 mass cases into 63. Use full precision for keys and decisions, and round only for display.
- **Vary the modeling assumptions.** A nominal pass leaves separate questions about print centroids, screw bearing, impact stiffness and end layers. Report the limiting motion, load and model alongside a proposed improvement.
- **Do not guess facts the repository does not hold** (a material, a rating, a weight), and do not ask a person for them first either. Design the need away: a worst case, an option that works either way, or a measurement the robot takes anyway.
- **Fetch another repository before quoting it,** and name the commit read. A local copy seven commits behind once gave this file a wrong statement.
- **A fix to the mode machine brings its own edge cases.** In #38 the third to the ninth reading of `robot/soduck/modes.py` each found something in the fixes of the one before. What ended it: a fresh reader for each change, asked only about that change; each fix broken on purpose; and tests with the real free control instead of a stand-in.

### Tools that behave unlike they look

- **`gh pr` does not work in a cloud session:** the GraphQL behind it is refused. `gh api repos/OWNER/REPO/pulls` does, and the scripts here use only that.
- **A cloud session commits as someone else** until its Git identity is set. `state.py` and the hook give the two commands.
- **The sitting's test needs an ordinary user,** since root can read every file. `run_checks.py` sees to it.
- **Time the whole thing, on the slowest computer it runs on.** The bus, the policy and free control's guard each had a time and a limit, and the program around them had neither. `python robot/tests/test_speed.py` shows where a turn's time goes. The robot's computer is taken for five to ten times slower than a cloud one.
- **And at its real size.** The end of stage 3 passed every test, for the tests file three recordings. The stage files about 117, a gigabyte once read, and the Pi has half of one: it would have been killed there each time, on a card that they had nearly filled. For each list a program keeps, ask how long it is on the day.
- **A test that waits a fixed time fails on a busy computer.** Wait for the event, with a limit far above it.
- **MuJoCo on Windows cannot open a model under a path with non-ASCII characters.** Run those tests under WSL.
- **`spikes/ik_guard` needs `make_assets.py` before `check_guard.py`.** The assets are generated, not committed.
- **Check the inventory's entry count before committing.** A run that fails part-way can leave generated files that git ignores but the inventory lists, such as `spikes/mount_access/build/`.

## Setting up on another PC

```bash
git clone https://github.com/hafnium49/SO-Duck && cd SO-Duck
git checkout main                          # everything merged so far is here
python -m venv .venv && . .venv/bin/activate
pip install -r crosswise/requirements.txt
python scripts/restore_assets.py
python collision/build_bvh.py
export OPENBLAS_NUM_THREADS=1
python hollow/cad/build_parts.py --stock
python hollow/cad/build_parts.py --check
python -m pytest hollow/tests -q
python spikes/ik_guard/make_assets.py && python spikes/ik_guard/check_guard.py --check   # about 4 min, 3.1 GB
```

**On 64-bit ARM Linux** the same commands work. The usual CAD versions have no wheels there, so the requirements choose newer ones, and CI keeps the usual ones. On 2026-12-22 on such a PC the three parts rebuilt the same, the checks of `crosswise`, `coverage`, `stow` and `stock` and the guard check passed, and `hollow/tests` gave 206 passed and 4 failed in 16 minutes. The four are `test_stock_part_matches_its_display_mesh` for the four stock links: with these versions the fitted placements differ from the stored ones by up to 1.4 µm, and the test allows 0.1 µm. The usual versions, on x86, decide on these.

**In a cloud session** NumPy, pytest and ONNX Runtime are enough for the robot program, the handoff and the Git tools: `python scripts/run_checks.py` runs those workflows. Once before that, `python scripts/run_checks.py --pythons` makes an environment for each of the Python versions that they name, from a Python of that version installed here, with what its workflow installs: on 2026-12-28 two lines that 3.11 cannot read landed, since everything had run here with 3.13 alone. The Jacobian check at the end of `checks` needs SciPy too. Only the CAD and mesh workflows (`--all`) need the packages above. A cloud session has no private term list and starts with another Git identity ([lessons](#tools-that-behave-unlike-they-look)).

`python -m pytest robot/tests -q` needs only NumPy and pytest. With `SODUCK_UPSTREAM_RUNTIME` naming a clone of upstream's runtime, the tests of the walking script run too; `run_checks.py robot` clones it by itself. A part of the suite skips the count of criteria seen failing, which needs all of it.

What the workflows run, and for how long, so that a long wait is not read as a stuck job. "Here" is the steps after the installs, on a 4-core Linux machine with 15 GB and one BLAS thread, measured on 2026-12-11 where no other day is named. "GitHub" is a whole job, installs included, where one was recorded.

| Workflow | What it runs | Here | GitHub |
| --- | --- | --- | --- |
| `hollow` | the parts rebuilt and checked, `hollow/tests`, the guard against the exact meshes, the viewer, the postures, the stiffness table | about 33 min: the tests 18 min 38 s, the stiffness check 11 min 31 s, the guard check 1 min, the rest under 2 min | 27 min on #35 (2026-12-09). On 2026-12-28 the tests alone took 30 min there, and the limit of 40 cut it off in its last step, the stiffness check: it is 90 now |
| `coverage` | `coverage/replay.py` | 70 s | not recorded |
| `centered-stow` | `stow/verify.py` and the diff with `stow/results` | 44 s | not recorded |
| `crosswise` | `crosswise/verify.py` and `targets.py` | 44 s | not recorded |
| `stock` | `stock/verify.py` | 33 s | not recorded |
| `checks` | repository, handoff and owner-task checks, Git tooling, stand-in sitting and Jacobian | about 90 s on 2026-12-24, 57 of them the Git tools' test | not recorded |
| `robot` | `robot/tests` with upstream's runtime cloned | 22 min on 2026-12-24 with 1,500 tests. On 2026-12-27 there are about 2,200: about 45 min in one process, 15 to 17 in three | not recorded |
| `smoke`, `study-integrity` | the structure check; restoring the assets and the inventory check | under 1 s each | not recorded |

`hollow` is the one to wait for. Its tests and the stiffness check are most of it, and a job that has run 30 minutes there is still within its limit.

## What stayed on the old PC

Nothing below is needed to continue, but it is gone unless copied.

- **The assistant's notes** about the owner's preferences and this project. The rules above carry what matters from them.
- **A work area outside the repository** with the slicer, the sliced files of the three parts, earlier shape experiments and a bulkier variant of the links kept as a patch. The merged parts and their checks do not depend on any of it.
- **Copies of the upstream sources** read for the design. The spikes' README lists them with their versions.

## Stored motions: where the search stands

One work package, DESIGN 7.6, in #26 and #38. Original search on 2026-12-10, export revised in #74. All from simulation.

- **The search** of the stored postures and their checked paths for both stances is `spikes/stored_motions/search.py`. Its [README](spikes/stored_motions/README.md) is the work order: what the search does, what has been tried, the steps, and the stop rules.
- **Its results** are [REPORT.md](spikes/stored_motions/REPORT.md), `stored.json` and `search.txt` in that folder, and `robot/soduck/data/motions.json`, which the program loads: 58 targets at the study's stance with overhead, park and the pickup, 57 at the walking stance with overhead and park, and a feet tolerance for each stance.
- **Original search before #74:** the full search ran on the 2026-12-10 version of `search.py` (1 hour 21 minutes, 2.8 GB). `spikes/stored_motions/replay.py` then gave the exported file the search's full check again: 41,319 postures, none failing (24 minutes).
- **Nine readings** went before the merge, all in that README (items 1 to 17 of its second review): the first two of the search, its export and the program; the third to the ninth of the program's stopped motions, the servo watches' hold and free control's hand-over. The last found nothing serious.
- **Current limits and checks:**
  1. The walking hub belongs to one policy file: it is where that policy stops, with the trunk level. A policy that stops elsewhere is told so at the program's start and can't leave Walk for the arm.
  2. Seven of the study's 85 targets have no posture at the study's stance that passes this search's further rules: 3, 12, 63, 81, 83, 91 and 95. Two of them, 3 and 12, are offered at the walking stance. A reach on which the robot tips over in the walking simulation is not offered either ([why](spikes/stored_motions/REPORT.md#staying-on-its-feet)).
  3. The way back from the pickup is checked with the jaw at 3.3° and without the cube. A cube that holds the jaw more than 3° wider makes the program wait.
  4. The jog's own way back retraces the jaw too, where the pickup's holds it closed.
  5. The study stance's feet tolerance, 2 mm and 1°, is about the size of the leg servos' reading error: legs read within ±0.5° at each joint read inside it only half the time. Bring-up measures it.
  6. The [support replay](spikes/handoff/REPORT.md) covers every equipment layout, eleven since #104, all at 10.7 mm or more with the final motions and parts. What a heavier print does is in the [print replay](hollow/PRINT_REPLAY.md#the-chosen-profile).
- **RB in the middle of a jog** now waits until the arm has braked (2026-12-11).
- **Three choices have a default and wait on no one:** the arm's torque limits, a park while a servo watch's trip lasts, and which stored targets are offered, item 2 ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)).
- **Before changing the search**, read the README's section of that name. In short: take the quick run to its end, try the file's tests on a quick result, have the change read by someone else, run the full search last, and replay its file.
