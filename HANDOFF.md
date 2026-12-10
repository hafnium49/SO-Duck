# Handoff: getting the SO-Duck ready to build

Written on 2026-12-04, when the work moved to another PC. It is for whoever continues: a person, or an assistant session that remembers nothing of the one before.

## Where things stand

- **Goal, set by the owner on 2026-12-04:** prepare the SO-Duck so that it is ready to build in the real world, as an update of the owner's existing Open Duck Mini v2, covering all bases.
- **Nothing has been built, printed, wired or run on a robot.** The repository's `main` holds the CAD and posture study of the hollow three-part design. This branch adds a design of the preparation, this handoff and the spikes behind the design.
- **[DESIGN.md](DESIGN.md) is written and waits for the owner's approval.** It is about 11,000 words, with twelve work packages. Choices its author made without the owner are marked **(call)**; the owner has not confirmed them one by one.
- **No plan exists yet.** The step after approval is to write the step-by-step plan from the design, and only then to start work.
- **Do not build from [hollow/BUILD.md](hollow/BUILD.md) as it is.** Its servo IDs clash with the Duck's head IDs, and it does not say where the Raspberry Pi goes once the head is off.

## What the owner has decided

In the owner's words or by an explicit choice:

1. The goal above.
2. The design is written in `DESIGN.md`.
3. The robot keeps two sets of stored postures: the 85 targets at the study's stance, used on a floor template, and a second set at the walking stance.
4. The design covers the Raspberry Pi's specification, a gamepad driver, and parity of function with the original Duck.
5. The build is an update of the owner's existing Duck.

Asked by the owner and answered with a recommendation that is now in the design, but not confirmed: forking the program that runs on the owner's robot (section 7.5).

## What comes next, in order

1. **The owner runs the capture** on the Duck's Raspberry Pi and fills in the sheet of things only eyes can see. See [spikes/ready-to-build/README.md](spikes/ready-to-build/README.md) and section 7.12 of the design. Run it as one ssh command, never in an interactive login: the owner's Duck starts its walking program at every interactive login. The script has never run on a robot.
2. **The owner says which arm** goes onto the Duck: one of the SO-101 arms already in use, or a new kit.
3. **The owner approves the design**, or says what to change.
4. **Read the related walking work** before touching section 7.7. See below.
5. Write the plan. Then start with the packages that need no hardware.

## Related work that this design did not know about

The owner's walking-policy repository, which is private, holds a closed work order for a walking policy on the SO-Duck body, a simulation of the SO-Duck with the arm's joints, a benchmark with a gate, results, a proposal for sim-to-real work that is not approved, and training work as recent as 2026-12-04. This was found only at the end of the session, and none of it has been read in detail. The design's section 5 says so and section 7.7 now starts with reading it. Expect that some of 7.7 and of appendix A is already answered there, and that the two may disagree. Ask the owner for access and for which branch is current.

The copy of that repository on the old PC was an old one, on a branch whose task is closed with the rule "do not train". That rule shaped this design's non-goal on training. Check with the owner whether it still describes what they want.

## Findings behind the design

All from simulation, CAD or reading; none from hardware.

1. **Servo IDs clash.** The Duck's program addresses head servos 30 to 33; the build guide numbers the arm 31 to 37. The design renumbers the arm 40 to 46.
2. **Walking depends on how the arm is held.** Parked, the robot does not walk ahead and falls backward with a dead IMU. With the arm's weight over the old head position and as low as possible it walks 1.74 m in 20 s against 1.91 m for the stock Duck, with more drift; of four other postures with the weight over the old head position, three fall in every run with a dead IMU (`spikes/ready-to-build/walk_arm.txt`, rerun on 2026-12-07).
3. **No cable passage** from the arm into the trunk: the mount's plug fills the neck socket.
4. **The reaching stance is not the walking stance**, and no motion with planted feet joins them.
5. **The Duck's computer is in the head**, with its 5 V regulator and every optional light, speaker, antenna and camera. The body shell in the model has one pocket that takes the board.
6. **The owner's Duck** was bought assembled and runs upstream's program of April 2025 (commit `c1876c5`) with a few changes by the seller, not as a git checkout, and starts it at every interactive login. Its IMU failed twice: once from the seller's expansion board working loose on the Pi's pin header, once in an error state reading zero on every axis, cause unknown. All 14 joint offsets in its configuration are zero; whether the servos hold a calibration has not been read. Section 5 of the design has the rest; the servo settings and the wiring are still unknown.
7. A second reader found, among other things: the mount's flex moves the tool 4.86 mm against a solving tolerance of 1.5 mm; the pickup passes the cube with under 0.05 mm of clearance; an STS3215 can release itself on overload; upstream's pitch-bias option is accepted but never applied.

## Rules the owner has set for this work

These came up over many sessions and are easy to break without knowing them.

- **Commits, pushes, merges and pull requests only at the owner's word.** A question such as "do you want to merge?" is a question: answer with a recommendation and its tested basis, and act when told to.
- **The joint configuration is fixed.** Joint frames and `params.RANGES_DEG` stay as merged. Geometry is cut and joined within them.
- **Three custom printed parts, no fourth** without asking. Their servo seats are the stock SO-101 seats with all four screws.
- **Custom and stock parts are weighed by the same rule.** Any change of weight is stated plainly, with the count of covered targets run again. Added plastic on the two links does not pass the count; the margin is about 2 g on the links and about 16 g overall.
- **Learn from the stock parts first:** measure how the stock SO-101 parts carry a load before proposing a shape of one's own.
- **Build the full request and report what it costs.** Do not shrink a request to fit a check, and do not offer reduced versions as choices.
- **Decisions with nameable options are put as a question form**, not buried in prose.
- **Before each commit:** `python scripts/study_inventory.py`, then `python scripts/verify_study.py`. Add files by name. Never add the CSV files under `collision/`, `legs/`, `search/` and `study/` that show as changed only by their line endings.
- **Other sessions work on this repository.** Run `gh pr list` before pushing.
- **Never type or store passwords, tokens or keys**, and do not change any login. Nothing an assistant produces goes onto the robot except by the owner's hand.
- **Posture searches:** at most three at a time; each holds about 2.5 GB.
- **Writing:** plain prose, the answer first, no jargon of the process.

## Setting up on another PC

```bash
git clone https://github.com/hafnium49/SO-Duck && cd SO-Duck
git checkout design/ready-to-build        # or main, once this is merged
python -m venv .venv && . .venv/bin/activate
pip install -r crosswise/requirements.txt
python scripts/restore_assets.py
python collision/build_bvh.py
export OPENBLAS_NUM_THREADS=1
python -m pytest hollow/tests -q          # 142 tests
```

The checks CI runs on a pull request are in `.github/workflows/`; the `hollow` one takes about 25 minutes.

## What stayed on the old PC

Nothing below is needed to continue, but it is gone unless copied.

- **The assistant's notes** about the owner's preferences and this project. The rules above carry what matters from them.
- **A work area outside the repository** with the slicer, the sliced files of the three parts, earlier shape experiments and a bulkier variant of the links kept as a patch. The merged parts and their checks do not depend on any of it.
- **Copies of the upstream sources** read for the design. The spikes' README lists them with their versions.
- **The session's own ledger** of decisions. Its content is in the design and in this file.

## Open offers the owner has not answered

- Wording fixes for two findings of the review of the merged `stow/` and `stock/` work: `stow/README.md` puts a drop in coverage down to a heavier arm although most of the lost combinations fail only the leg gap; and the 29 of 96 in `stock/` is a lower bound, because 30 failed candidates were not searched again.
- `stock.yml` runs on every push; the other heavy checks run on pull requests only.
- A stale comment at line 74 of `hollow/cad/params.py`.
- Deleting the merged branches; removing `hollow/review-meshes/` and `hollow/meshes/`.

## Stored motions: where the search stands (added 2026-12-09, updated 2026-12-10)

This section is about one work package, DESIGN 7.6. The sections above are as written on 2026-12-04; the plan they call missing is now [BUILD_PLAN.md](BUILD_PLAN.md).

- **The search** of the stored postures and their checked paths for both stances is `spikes/stored_motions/search.py`. Its [README](spikes/stored_motions/README.md) is the work order: what the search does, what has been tried, the steps, and the stop rules.
- **Its results** are [REPORT.md](spikes/stored_motions/REPORT.md), `stored.json` and `search.txt` in that folder, and `robot/soduck/data/motions.json`, which the program loads: 78 targets at the study's stance with overhead, park and the pickup, 75 at the walking stance with overhead and park, and a feet tolerance for each stance.
- **Several readings** went before the merge, all in that README (items 1 to 15 of its second review): six faults of the first runs; a second reading of the search, the export and the program; then readings of the program's stopped motions, the servo watches' hold and free control's hand-over, until one found nothing serious. Each fix was checked by breaking it on purpose. `spikes/stored_motions/replay.py` gives the exported file the search's full check again.
- **For the owner to decide:**
  1. Upstream's standing posture reads 21.0 mm and 6.8° from the walking hub, outside that stance's feet tolerance. The program refuses to leave Walk where the policy stands, so the walking set cannot be used on a robot that stands as `init_pos` does. The README's "Inputs still open" says what follows and what the walking simulation of 7.7 decides.
  2. Seven of the study's 85 targets have no posture at the study's stance that passes this search's further rules: 3, 12, 63, 81, 83, 91 and 95. Four of them, 3, 12, 81 and 83, are stored at the walking stance.
  3. The way back from the pickup is checked with the jaw at 3.3° and without the cube. A cube that holds the jaw more than 3° wider makes the program wait.
  4. The servos' torque limits and the saturation stop's figures are computed over the study's postures, not over the stored motions. By the same rules the stored motions ask more at four joints, the shoulder pitch already at the register's limit; `robot/README.md` gives the figures under "Not yet". Raising a limit is the owner's call.
  5. The jog's own way back retraces the jaw too, where the pickup's now holds it closed. It is not changed.
  6. The study stance's feet tolerance, 2 mm and 1°, is about the size of the leg servos' reading error: legs read within ±0.5° at each joint read inside it only half the time. Bring-up measures it (the README's "Inputs still open").
  7. A servo watch's trip that lasts cancels every park, so the program can neither park nor shut down until it clears (`robot/README.md`, "Not yet"). Whether a park goes on through it is the owner's call.
  8. RB in the middle of a jog stops the arm dead, past the acceleration limit (`robot/README.md`, "Not yet"). The card says to let go of the stick first; whether RB should wait for the brake is the owner's call. Two older ways of free control are listed beside it.
- **Before changing the search**, read the README's section of that name. In short: take the quick run to its end, try the file's tests on a quick result, have the change read by someone else, run the full search last, and replay its file.
- **The inventory** leaves out `spikes/stored_motions/stored_quick.json`, which git ignores. Before 2026-12-09 it counted the file, and a commit made with it present would have failed `verify_study.py` in CI.
