# Handoff: getting the SO-Duck ready to build

First written on 2026-12-04, when the work moved to another PC. Brought up to date on 2026-12-14. It is for whoever continues: a person, or an assistant session that remembers nothing of the one before.

## Where things stand

- **Goal, set by the owner on 2026-12-04:** prepare the SO-Duck so that it is ready to build in the real world, as an update of the owner's existing Open Duck Mini v2, covering all bases.
- **Nothing has been built, printed, wired or run on a robot. The SO-Duck does not exist.** Every figure about it comes from simulation, CAD or reading code, and every result says so.
- **On `main`:**
  - the hollow arm's CAD and posture study;
  - the design, [DESIGN.md](DESIGN.md);
  - the build list, [BUILD_PLAN.md](BUILD_PLAN.md) (PR #15, merged on 2026-12-07). It splits the work between the **owner** (hands-on work, everything powered, the decisions) and the **builder** (software, CAD, simulation, documents).
- **The builder's share is drafted** for every item that needs neither hardware, nor the owner ([OWNER_TASKS.md](OWNER_TASKS.md)), nor the walking repository. It is in `main`: the two lines of pull requests below were merged on 2026-12-09, at the owner's word. What was left of it was done and merged on 2026-12-11 (next actions, items 2 and 3), four design changes to the printed parts followed on 2026-12-13 and 2026-12-14, and a fifth, the mount printed with three walls, is open as #64 ([the pull requests merged since 2026-12-11](#the-pull-requests-merged-since-2026-12-11)).

## The roadmap, gate by gate

As of 2026-12-14, checked item by item against [BUILD_PLAN.md](BUILD_PLAN.md). "Done" means done in simulation, CAD or code, since there is no robot. Each of the builder's items was made on a branch of its own and merged into `main` at the owner's word; the pull requests are [listed below](#the-pull-requests-merged-since-2026-12-11).

| Gate | State | What it waits on |
| --- | --- | --- |
| §2 Record the Duck | The command is written and tested against a stand-in; it has not run on the Duck | The owner's sitting ([OWNER_TASKS.md](OWNER_TASKS.md#1-one-sitting-with-the-duck-as-it-is)) |
| §4 CAD, simulation, checklist | All ten packages have results. The mount's trim and the estimate of I_walk were done on 2026-12-11 (#48, #49). The wrist's taper, the neck and wrist print study, the forearm's plates (#59 to #61) and the mount's strength check with its rounded corners (#62) followed; #64 thickens the mount and prints it with three walls. The Pi's place is provisional until the conversion | For the choice of carry posture, the walking repository |
| §5 The robot's program | Written, and tested without hardware. The count of hours walked and RB's brake were done on 2026-12-11 (#50, #51), and the pickup keeps the cube when it stops just after its grasp (#57) | For the changes to match training, the walking repository |
| DESIGN 7.9 Documents | All three done on 2026-12-11: `hollow/README.md`'s limits (#53), CI's running times (#54), the parity table (#55) | No one |
| §6 Print and buy | Not started. All three printed parts are final in `main`: the mount 75.1 g with three walls (#48, #62, #64), the forearm link 47.8 g (#61), the wrist link 28.0 g (#59) | The owner |
| §7 Convert the body | Not started; the guide is written | §2 and §6 |
| §8 Bring-up, stages 1 to 6 | Not started; the checklist is written | §7, and §10's answers before stage 5 |

## The pull requests merged since 2026-12-11

All into `main` at the owner's word. From #17 on, merges are made locally with GitHub's no-reply address and `main` is pushed: GitHub's own merge button recorded the account's personal address on #46 and #47. Every figure is from simulation or CAD.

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
| #59 | The wrist bridge tapered into the SO-101 servo seat ([hollow/README.md](hollow/README.md#stiffness)). Landed as `15d2ebc` | 2026-12-13 |
| #60 | The neck's print profiles and the straight against the tapered wrist ([hollow/NECK_WRIST_REVIEW.md](hollow/NECK_WRIST_REVIEW.md)). Landed as `fd12d71` | 2026-12-13 |
| #61 | The forearm's plates carried to the roll servo's seat, at nearly the same weight (47.8 g); 85 of 85 targets within the load limit. Landed as `7fb2169`, rebuilt on #59 and #60 | 2026-12-13 |
| #62 | The mount's strength check, and its three most stressed inside corners rounded: the plastic now holds the arm pushing at full torque, by a small margin; a fall can still crack it ([hollow/STRENGTH.md](hollow/STRENGTH.md)). 60.4 g, seat 0.370° per N m | 2026-12-14 |
| #63 | This roadmap brought up to date through #62, and the accuracy budget run again with the revised parts | 2026-12-14 |

On 2026-12-14 the accuracy spike was also run again with the three revised parts (`spikes/accuracy/REPORT.md`): no sum of the budget moved by more than 0.1 mm, and the proposed pickup came out the same.

**What is left for the builder** needs the walking repository's answers (next actions, item 4) or hardware. No item that runs in the cloud alone is open.

## The pull requests merged on 2026-12-09

- Both lines went into `main` oldest first, each with a merge commit, as #15 did.
- First, `main` was merged into the robot line. Only the generated inventory conflicted, and CI passed again on each of its PRs.
- The tables say which PR covers what.

**The spike line** (plan, spikes, documents):

| PR | What | Build list |
| --- | --- | --- |
| #16 | The draft bring-up checklist, [BRINGUP.md](BRINGUP.md) | §4 checklist, §8 |
| #18 | Bus timing and mount access, folded into the design | §2, §4 order of parts |
| #20 | Accuracy budget for the tool point, and a pickup that keeps clearance | §4 |
| #21 | Guard and jog solver for free arm control, checked and timed | §4, decision 2 |
| #22 | Cable hops for the arm: lengths, routes, weight | §4 cable route |
| #23 | Wiring and power, the Pi's place, the independent stop ([WIRING.md](WIRING.md)) | §4, decision 9 |
| #24 | The walking model's hand-off, carry candidates, the jaw at park | §4 walking model |
| #30 | What the arm does when the robot falls (simulated) | §4, §5 safety |
| #32 | Where the robot is held when lifted, hung and tethered | §8 |
| #33 | The saturation stop's figures in the checklist | §4 checklist |
| #34 | The floor template for the study's stance | §4, DESIGN 7.9 |
| #35 | CI: the arm guard against the exact meshes | §5 tests in CI |
| #36 | `hollow/BUILD.md`: IDs 40 to 46, cables, print and fit checklist | DESIGN 7.9 |
| #37 | The conversion guide, [CONVERSION.md](CONVERSION.md) | §7, DESIGN 7.9 |
| #40 | The maintenance page, [MAINTENANCE.md](MAINTENANCE.md) | §6, DESIGN 7.9 |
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
- **#26 and #38:** the stored motions for both stances, one piece of work. #26 is the search and its first export; #38 holds #26's commit, the fixes of its review and the full search's results. On 2026-12-10 the owner gave the word to review, fix and merge #26, which takes #38 first. If you read this on `main`, both are in; otherwise see [Stored motions](#stored-motions-where-the-search-stands) for the steps left.
- **#17:** the first tethered walk has the arm in the carry posture, not parked. The program's Walk mode holds the arm at the hub's carry posture, and park is not proven clear of the moving legs. The walking repository's own hardware order does walk with the arm parked first, and its training includes that pose; BUILD_PLAN stage 5 states the difference. Brought into `main` on 2026-12-11 as one commit, since four of its commits had an author address that is not GitHub's no-reply one.


**Review.**
- On 2026-12-09, the session that wrote #35, #36, #37, #39 and #40 reviewed them against the code, the CAD and the spikes.
- What it found is fixed in new commits on each, named "Review: …". The PR descriptions were not rewritten.
- Each fixed branch of the spike line is merged into the one above it, so the line stays stacked.
- No independent review has been done.

**CI.** The `hollow` workflow took 25 minutes on #34. #35 adds the guard check (about 4 minutes and 3.1 GB of memory in a trial run). On #35 the whole job passed on 2026-12-09 in 27 minutes, against its limit of 40. Every workflow's running time is under [Setting up on another PC](#setting-up-on-another-pc).

## What waits, and on whom

**The owner:** [OWNER_TASKS.md](OWNER_TASKS.md), the one list of what a person must do. Since 2026-12-10 it holds six tasks (one sitting with the Duck, where heavy computing runs, printing and buying, the conversion, bring-up, maintenance), a few that happen only if something is found, and decisions that wait on no one. No other document gives the owner a task; `scripts/check_owner_tasks.py` holds them to it in CI.
  - Decision 7, publishing the program as a fork of upstream's runtime and asking upstream for a licence, is the owner's alone. Nothing waits on it.
  - The builder never pushes a fork of upstream and never contacts upstream.

**The owner's walking repository** (BUILD_PLAN §10):
- which policy file is the candidate;
- the carry postures it has passed;
- what it does with a dead IMU;
- the figures for bring-up stage 5;
- where the program must change to match training;
- the as-built masses: the model's, with the cables and the Pi's place. Nothing is weighed: its SO-Duck training scales every body's mass by 0.9 to 1.1, the arm's included, and adds −0.05 to +0.1 kg to the trunk, assumed (not checked) to cover the Duck's body; stage 5 shows it if not.

**The built robot:**
- the comparison of the fork with the seller's program, both on the official policy;
- the timing of a lost gamepad link;
- the legs' calibration registers;
- the action delay;
- every reading the checklist predicts.

**The stored motions** (#26, #38) wait on no one: searched, read and replayed ([where they stand](#stored-motions-where-the-search-stands)). What is still open in them is settled by the walking simulation of DESIGN 7.7 and by bring-up.

## What comes next, in order

1. **Done: both lines were merged on 2026-12-09, the stack #41 to #45 on 2026-12-10** (this handoff, the owner's list and its check, the sitting's commands, fewer owner tasks, DESIGN's section 9), **#38 then #26 on 2026-12-10, #17 and #46 to #58 on 2026-12-11, #59 to #61 on 2026-12-13 and #62 and #63 on 2026-12-14** ([the list](#the-pull-requests-merged-since-2026-12-11)). #64 is open for the owner's word: the mount thickened and printed with three walls, so that a fall is less likely to crack it ([hollow/STRENGTH.md](hollow/STRENGTH.md)).
2. **The owner's sitting** ([OWNER_TASKS.md](OWNER_TASKS.md#1-one-sitting-with-the-duck-as-it-is)), whenever the owner chooses. It is one command, written and tested against a stand-in (`spikes/ready-to-build/sitting.sh`, 2026-12-10). The Duck's address and key are in `~/.so-duck/sitting.env` on this PC, outside the repository; on a new PC the builder writes that file again. Nothing on the Duck changes before the sitting.
   - Also the builder's, needing no one. **All done on 2026-12-11, each on its own branch cut from `main`, checked locally with the workflows' commands, reviewed, and merged into `main` the same day at the owner's word:
     1. Done (`design/mount-trim`): the mount's holder wall is trimmed by 1.3 mm. The bare mount now passes the roof opening with 1.00 mm to spare; the arm on it still does not, so the order is mount and yaw servo during the conversion, then the shell, then the arm. The mount was then 60.5 g and its seat turned 0.385° per N m; after #62 rounded its corners, 60.4 g and 0.370°; with three walls from #64, 75.1 g and 0.259°. Every check of the `hollow` workflow passed again, with the viewer rebuilt.
     2. Done (`spikes/walk-current`): I_walk is 8.6 A on average in the walking simulation, 15.8 A at the 99th percentile and 17.4 A at most; standing 2.5 A. The protection board and the cells then need at least 18.7 A, and the independent stop's 40 A covers it ([WIRING.md](WIRING.md)).
     3. Done (`robot/walked-hours`): the program counts the hours walked in `~/soduck_hours.json` and says at start-up when an inspection is due, after the first hour and then every five; `python -m soduck inspected` records one.
     4. Done (`robot/rb-brake`): RB in the middle of a jog now waits until the arm has braked within the balance limit, then hands over to the stored motions. The count of stored targets, 78 of the 85 at the study's stance, is in [OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one) with its default.
     5. Done (`docs/wording-fixes`): `stow/README.md`, `stock/README.md` and the comment in `hollow/cad/params.py`.
3. **Done on 2026-12-11: DESIGN 7.9's last three documents,** each on its own branch, merged into `main` the same day:
   - `docs/hollow-limits`: the limits section of `hollow/README.md` now cites the cable, mount and stored-motion spikes, the guard and the walking runs, each simulation only; hardware stays checked nowhere;
   - `docs/ci-times`: each workflow's running time, measured, where the workflows are described;
   - `docs/parity-check`: the parity table of BUILD_PLAN §11 against the program. Two rows were wrong: in Walk the projector is on RB, not X, and the walking ranges are still upstream's.
4. **After the walking repository answers:**
   - the carry postures, and whether the walking hub moves to where the policy stands (a move needs the walking set searched again);
   - the program's changes to match training;
   - the walking model with the as-built masses.
5. **Then the hardware:**
   - §6, printing and buying ([OWNER_TASKS.md](OWNER_TASKS.md#3-print-and-buy)), once §4 is settled; the first part printed is the old test print;
   - §7, converting the body, once the program passes its tests against the simulated bus;
   - §8, bring-up, stage by stage.

## What the owner has decided

In the owner's words or by an explicit choice:

1. The goal above.
2. The design is written in `DESIGN.md`. The build list in `BUILD_PLAN.md` was merged on 2026-12-07.
3. The robot keeps two sets of stored postures: the 85 targets at the study's stance, used on a floor template, and a second set at the walking stance.
4. The design covers the Raspberry Pi's specification, a gamepad driver, and parity of function with the original Duck.
5. The build is an update of the owner's existing Duck.
6. **Work orders go into this repository.** Heavy computing that the builder hands off (searches, simulation sweeps) is written up here, not in the walking repository.
7. **Where heavy computing runs** is the owner's choice. An assistant does not weigh in on it ([OWNER_TASKS.md](OWNER_TASKS.md#2-where-heavy-computing-runs)).

## Findings behind the design

All from simulation, CAD or reading; none from hardware.

1. **Servo IDs clash.** The Duck's program addresses head servos 30 to 33; the old build guide numbered the arm 31 to 37. The arm is now 40 to 46 (#36).
2. **Walking depends on how the arm is held.**
   - Parked, the robot does not walk ahead, and with a dead IMU it falls backward.
   - With the arm's weight over the old head position and as low as possible, it walks 1.74 m in 20 s, against 1.91 m for the stock Duck, with more drift.
   - Of four other postures with the weight over the old head position, three fall in every run with a dead IMU (`spikes/ready-to-build/walk_arm.txt`, rerun on 2026-12-07).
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
- **Every finished item goes up as its own pull request, without asking.**
  - Run `gh pr list` first: other sessions work on this repository.
  - Base each PR on the one it builds on.
  - Add files by name.
  - **Never merge without the owner's word.** A question such as "do you want to merge?" is a question: answer with a recommendation and its tested basis.
- **Never add the CSV files under `collision/`, `legs/`, `search/` and `study/` that show as changed only by their line endings.**
- **Before each commit:** `python scripts/study_inventory.py`, then `python scripts/verify_study.py`. Both now run the same on Windows as on Linux.
- **To push:** `python scripts/push_branch.py`. It runs the privacy check and pushes only if that passes, and stops if another session has pushed to the branch.
- **Before saying that a pull request is ready:** `python scripts/check_merge.py origin/<branch>`, with several branches in the order they would land. It merges them into the newest `main` in a scratch copy and runs `main`'s checks there.
- **This repository is public.** No credentials, addresses, host names, order numbers, seller contacts or personal data, and nothing private from the walking repository.
  - On the PC this work was done on, a pre-push hook in `.git/hooks` blocks a push that carries such a detail.
  - Its term list is itself private, so it is not in the repository. On a new clone, ask the owner for it before pushing ([OWNER_TASKS.md](OWNER_TASKS.md#only-if-something-is-found)).
  - Never push past it with `--no-verify` without the owner's word.
- **Never type or store passwords, tokens or keys**, and do not change any login.

**The robot**
- **Nothing an assistant produces goes onto the robot except by the owner's hand.** Commands for the robot are written as one ssh command each, never for an interactive login: the Duck starts its walking program at every interactive login.
- **The robot is never opened or wired while powered.** All wiring and assembly happen with the battery disconnected.

**The design**
- **The joint configuration is fixed.** Joint frames and `params.RANGES_DEG` stay as merged. Geometry is cut and joined within them.
- **Three custom printed parts, no fourth** without asking. Their servo seats are the stock SO-101 seats with all four screws.
- **Custom and stock parts are weighed by the same rule.** Any change of weight is stated plainly, with the count of covered targets run again. Added plastic counts most on the two links: the count of 85 holds until they weigh about 8 g more together, or the mount about 30 g more (`hollow/BUILD.md`, worked out per part on 2026-12-07 and again on 2026-12-15). The mount's weight is held tighter by one stored walking motion, which allows about 1 g more ([hollow/STRENGTH.md](hollow/STRENGTH.md#why-not-1)).
- **Learn from the stock parts first:** measure how the stock SO-101 parts carry a load before proposing a shape of one's own.

**How to work and report**
- **Build the full request and report what it costs.** Do not shrink a request to fit a check, and do not offer reduced versions as choices.
- **Before calling a list complete, check it item by item against the list it came from,** and name what is not done. The owner has caught a "complete" that was not.
- **No silent human tasks, and as few as possible** (2026-12-09). Before giving a person a task, design it away: compute it, take the worst case, pick the option that works either way, or fold it into a step the person takes anyway. What is left goes into [OWNER_TASKS.md](OWNER_TASKS.md) only, with why it cannot be removed, and is told to the owner in the reply. `python scripts/check_owner_tasks.py` fails on a line elsewhere that gives the owner a task without linking the list.
- **Decisions with nameable options are put as a question form**, not buried in prose.
- **Posture searches:** at most three at a time; each holds about 2.5 GB.
- **Writing:** plain prose, the answer first, no jargon of the process.

## Lessons from the work so far

- **Tasks for the owner piled up silently.** Reports and table cells had given the owner a cable to weigh, a script to run on the Pi, a material to look at, an unplug test and a shell to try. The owner learned of them only by asking what waited on them, and said: never create silent human tasks; minimize them. Since 2026-12-10 `OWNER_TASKS.md` is the one list, most of those tasks are designed away, and CI checks the other documents against it. Its patterns cannot catch every phrasing: a new task written another way is still the writer's to list.
- **Make every new check fail once on purpose before trusting it.** Examples:
  - The CI guard check, given a guard loosened by 20 mm, must fail. Its first version missed meshes that touch (a distance of exactly 0).
  - The operator's card test, given a card with one row cut, must fail. Its first version missed a message fragment that starts with a space.
- **Check what a document tells someone to do against the code that does it.**
  - The operator's card first said "go back to the hub" for a missing park path. The code shows the cause is a set with no stored park motion, which the gamepad cannot fix.
  - The conversion guide first fitted the mount after the legs went back, but its rear screws need the hip yaw servos out.
- **Read what a check covered before relying on its conclusion.** The mount spike computed a raised shell for the front screws only, yet three documents relied on it for the rear pair. Computed on 2026-12-09, it holds for them too (8.0 and 11.5 mm), and the documents now say so.
- **A branch's own checks do not say that it can merge.** All three cases are from 2026-12-10, and `scripts/check_merge.py` now finds each:
  - #38 was green and failed a check that `main` had gained;
  - a branch was green and held old commits without a GitHub no-reply address, which a merge would have put into `main`;
  - #17 and #38 each merge, but not one after the other: both change this file's list of open pull requests.
- **A check that is not tied to the next step does not stop it.** The privacy check said BLOCKED and the push ran anyway, because the two commands were only written one after the other. Nothing new was exposed. `scripts/push_branch.py` is one command that cannot go on.
- **Look for newer pushes before fixing someone's branch.** On 2026-12-10 one session resolved #26's conflicts while another was pushing the same fix to #38. The list of running sessions did not show the other one; `git fetch` and the commit times did.
- **Do not guess facts the repository does not hold** (a material, a rating, a weight), and do not ask a person for them first either. Design the need away: a worst case, an option that works either way, a figure the training already varies, or a measurement the robot takes anyway. Only what is left goes into [OWNER_TASKS.md](OWNER_TASKS.md).
- **MuJoCo on Windows cannot open a model under a path with non-ASCII characters.** On such a PC the `hollow` tests that load the robot error. Run them under WSL or leave them to CI.
- **`spikes/ik_guard` needs `make_assets.py` before `check_guard.py`.** The assets are generated, not committed.
- **An older branch may still have the old `scripts/study_inventory.py`,** which lists a `.venv` inside the clone. Merge `main` into it, or run `main`'s copy against the clone: `python <temp>/inv.py .`.
- **Fetch the walking repository before quoting it.** On 2026-12-10 a local copy seven commits behind gave this file a wrong statement about its training poses. Read the newest branch, and name the commit read.
- **Check the inventory's entry count before committing.** A run that fails part-way can leave generated files that git ignores but the inventory lists, such as `spikes/mount_access/build/`.
- **Merge commits are built locally.** GitHub's merge button would author them with the account's primary email, so the merges of 2026-12-09, like #15's, were made with the noreply identity and pushed to `main`. GitHub marks a PR merged once its head is in its base.
- **A green branch is not a green merge.** #38 passed every check on 2026-12-10, while `main` had gained a check that #38 failed. Before a merge: fetch `main`, merge it into the branch, and run `main`'s checks on the result.
- **A fix to the mode machine brings its own edge cases.** In #38, the third to the ninth reading of `robot/soduck/modes.py` each looked at the fixes of the one before. Each found something in them, down to two small faults in the last. What brought it to an end:
  - a fresh reader for each change, asked only about that change and to prove each fault with a run;
  - each fix broken on purpose: a break that no test noticed showed, several times, a test that never reached the code it was written for;
  - tests with the real free control (`free_machine` in `robot/tests/test_arm.py`). A stand-in hid that the way back along a jog was lost.
- **`gh` has its own `--jq`; Git Bash has no `jq`.** A CI watch that piped to `jq` reported nothing for 30 minutes.
- **Long CI runs:** ask GitHub once with `gh run view <run id>` rather than keeping a watch open. A background watch on the assistant's side can be stopped when the PC runs short of memory.

## Setting up on another PC

```bash
git clone https://github.com/hafnium49/SO-Duck && cd SO-Duck
git checkout main                          # everything merged so far is here
python -m venv .venv && . .venv/bin/activate
pip install -r crosswise/requirements.txt
python scripts/restore_assets.py
python collision/build_bvh.py
export OPENBLAS_NUM_THREADS=1
python -m pytest hollow/tests -q           # 147 tests
python spikes/ik_guard/make_assets.py && python spikes/ik_guard/check_guard.py --check   # about 4 min, 3.1 GB
```

`python -m pytest robot/tests -q` needs only numpy and pytest. With `SODUCK_UPSTREAM_RUNTIME` naming a clone of upstream's runtime, two more tests run.

The checks CI runs on a pull request are in `.github/workflows/`. Their running times, so a long wait is not read as a stuck job. "Here" is the steps after the installs, measured on 2026-12-11 on a 4-core Linux machine with 15 GB, one BLAS thread, the 1.3 mm mount trim in the tree; "GitHub" is a whole job, installs included, where one was recorded.

| Workflow | What it runs | Here | GitHub |
| --- | --- | --- | --- |
| `hollow` | the parts rebuilt and checked, `hollow/tests`, the guard against the exact meshes, the viewer, the postures, the stiffness table | about 33 min: the tests 18 min 38 s, the stiffness check 11 min 31 s, the guard check 1 min, the rest under 2 min | 27 min on #35 (2026-12-09), limit 40 |
| `coverage` | `coverage/replay.py` | 70 s | not recorded |
| `centered-stow` | `stow/verify.py` and the diff with `stow/results` | 44 s | not recorded |
| `crosswise` | `crosswise/verify.py` and `targets.py` | 44 s | not recorded |
| `stock` | `stock/verify.py` | 33 s | not recorded |
| `checks` | the repository and owner-task checks, the sitting's stand-in test, the Jacobian check | 13 s, 12 of them the sitting's test | not recorded |
| `robot` | `robot/tests` with upstream's runtime cloned | 11 s | not recorded |
| `smoke`, `study-integrity` | the structure check; restoring the assets and the inventory check | under 1 s each | not recorded |

`hollow` is the one to wait for. Its tests and the stiffness check are most of it, and a job that has run 30 minutes there is still within its limit.

## What stayed on the old PC

Nothing below is needed to continue, but it is gone unless copied.

- **The assistant's notes** about the owner's preferences and this project. The rules above carry what matters from them.
- **A work area outside the repository** with the slicer, the sliced files of the three parts, earlier shape experiments and a bulkier variant of the links kept as a patch. The merged parts and their checks do not depend on any of it.
- **Copies of the upstream sources** read for the design. The spikes' README lists them with their versions.

## Stored motions: where the search stands

One work package, DESIGN 7.6, in #26 and #38. Written 2026-12-09, brought up to date 2026-12-10. All from simulation.

- **The search** of the stored postures and their checked paths for both stances is `spikes/stored_motions/search.py`. Its [README](spikes/stored_motions/README.md) is the work order: what the search does, what has been tried, the steps, and the stop rules.
- **Its results** are [REPORT.md](spikes/stored_motions/REPORT.md), `stored.json` and `search.txt` in that folder, and `robot/soduck/data/motions.json`, which the program loads: 78 targets at the study's stance with overhead, park and the pickup, 75 at the walking stance with overhead and park, and a feet tolerance for each stance.
- **Checked:** the full search ran on `search.py` as it now is on 2026-12-10 (1 hour 21 minutes, 2.8 GB). `spikes/stored_motions/replay.py` then gave the exported file the search's full check again: 41,319 postures, none failing (24 minutes).
- **Nine readings** went before the merge, all in that README (items 1 to 17 of its second review): the first two of the search, its export and the program; the third to the ninth of the program's stopped motions, the servo watches' hold and free control's hand-over. The last found nothing serious.
- **What is known and left as it is:**
  1. Upstream's standing posture reads 21.0 mm and 6.8° from the walking hub, outside that stance's feet tolerance. The program refuses to leave Walk where the policy stands, so the walking set cannot be used on a robot that stands as `init_pos` does. The walking simulation of 7.7 decides it (the README's "Inputs still open").
  2. Seven of the study's 85 targets have no posture at the study's stance that passes this search's further rules: 3, 12, 63, 81, 83, 91 and 95. Four of them, 3, 12, 81 and 83, are stored at the walking stance.
  3. The way back from the pickup is checked with the jaw at 3.3° and without the cube. A cube that holds the jaw more than 3° wider makes the program wait.
  4. The jog's own way back retraces the jaw too, where the pickup's holds it closed.
  5. The study stance's feet tolerance, 2 mm and 1°, is about the size of the leg servos' reading error: legs read within ±0.5° at each joint read inside it only half the time. Bring-up measures it.
  6. With the mount at 75.1 g (#64) the walking motion to target 83 ends with 5.01 mm of support margin, 0.01 mm above the minimum. With the arm's 9.6 g of cables at its plugs, which the replay leaves out by rule, three walking motions end under 5 mm, as they already did before #64. Searching the walking set again for more margin would take this up and free weight for a stronger mount ([hollow/STRENGTH.md](hollow/STRENGTH.md#why-not-1)).
- **RB in the middle of a jog** now waits until the arm has braked (2026-12-11).
- **Three choices have a default and wait on no one:** the arm's torque limits, a park while a servo watch's trip lasts, and the 78 stored targets of item 2 ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)).
- **Before changing the search**, read the README's section of that name. In short: take the quick run to its end, try the file's tests on a quick result, have the change read by someone else, run the full search last, and replay its file.
- **Steps left if #26 and #38 are still open:**
  1. CI green on #38's head, and `main` not moved since it was last merged in.
  2. Merge #38 into `spikes/stored-motions`.
  3. Change #26's base to `main`: its old base, `robot/program-part2`, is merged, and against it #26 shows conflicts that are not real.
  4. CI green on #26, then merge it into `main`. Both merge commits are built locally (above).
