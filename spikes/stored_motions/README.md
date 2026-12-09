# Stored motions for both stances (DESIGN 7.6): work order

BUILD_PLAN section 4, "Stored motions": search the stored postures and their checked paths again for both stances. This folder holds the search and the order to run it. **It has not been run in full.** Simulation only. No SO-Duck has been built.

## What the search does

[`search.py`](search.py) builds, for each stance, everything the program's stored-motion mode plays (`robot/soduck/library.py`):

- **Two stances** (DESIGN 7.6):
  - *study*: the study's stance on the floor template, feet 184 mm apart and turned out 10° each;
  - *walking*: where the walking policy stands. Until the walking simulation of 7.7 measures where the feet stand after a stop, this is upstream's standing posture (`init_pos` at `c1876c5`) moved to the nearest posture with both soles flat on one floor and the trunk level. That is within 3.7° of `init_pos` at every joint, with the feet parallel and 181 mm apart.
- **The hub of each stance:** its legs, with the arm in the carry posture `fold_waypoint`, which `spikes/handoff` (#24) proposes. Every motion starts there.
- **The targets.** The study's 96 targets. A target is covered when it passes the study's checks within the shoulder load limit and the build limits, with 5 mm between the arm's own bodies. At the study's stance only targets that lack the 5 mm are searched again; at the walking stance, every target is.
- **A path from the hub** to each covered target, to the overhead reach and to the park. It is sampled at most 0.5° a joint, and every sample passes the checks of a stored posture with the jaw closed:
  - joint limits inside the 2° reserve, and the build limits of `hollow/BUILD.md`;
  - support margin, both soles on their anchors (the legs are bent at each sample to keep them there), the floor, the leg links' gap to the trunk;
  - the shoulder load, empty and with the payload;
  - every mesh pair of the study;
  - **5 mm between arm bodies that are not neighbours.** The study checks these for intersection only. `spikes/ik_guard` (#21) found 27 stored postures with the gripper within 5 mm of the forearm, and asked for this.

  Direct in joint angles where that passes, otherwise through one waypoint. Targets with no clear path are listed with the reason.
- **The pickup:** the 21 mm far-face clip of `spikes/accuracy` (#20), copied to [`inputs/pickup_flip21.csv`](inputs/pickup_flip21.csv). It is stored at the study's stance only, since the cube's place is on the floor template. The jaw opens above the cube or at the hub, whichever has a clear path.
- **The jaw's range** at the hub and at the end of every motion: the openings from closed, every 5°, at which the end posture passes. At park the jaw stays closed (#24).
- **The feet tolerance:** how far the right sole may sit from its place, seen from the left sole, before the hub, the park and its path, or a stored target stop passing. Six levels from 1 mm and 0.5° to 10 mm and 5°, eight directions and both turns at each.
- **The move between the two hubs**, with the robot lifted: legs only, the arm in the carry posture.

It writes `stored.json`. [`robot/tools/export_motions.py`](../../robot/tools/export_motions.py) turns that into the program's file, `robot/soduck/data/motions.json`. [`robot/tests/test_motions_file.py`](../../robot/tests/test_motions_file.py) then checks the file and pins the counts.

## What has been tried

On 2026-12-09, on a machine with 3.9 GB of memory for Linux, before memory ran out:

- **Study stance:**
  - the 85 covered targets of the study are reproduced;
  - the first four paths are direct;
  - the park path is direct, 89 samples;
  - the hub's support margin is 16.9 mm, and its jaw is clear from 0 to 98°.
- **Walking stance:** the hub passes with a margin of 24.9 mm.
- **The pickup clip** passes every check on its own frames, with 8.9 mm between the arm's own bodies. The direct path from the hub to its first frame did not pass; the waypoint search for it was added after that run.

Not yet run: the full target search with the 5 mm clearance, the pickup's waypoint search, the feet tolerance, the move between the hubs, and the export. The first full run is their first test.

## The order

### Machine

- Linux, or WSL2 on Windows.
- About 3 GB of free memory for one run: the model and its collision meshes take 2.6 GB. Run nothing else heavy beside it.
- No GPU. The work is single-threaded collision checking.
- Time: not measured. The study stance took 144 s for four targets, including set-up. Expect an hour or more for both stances.

### Steps

From the repository root, on this pull request's branch:

1. Set up the model, as `hollow/README.md` "Checks" does:

   ```sh
   python -m pip install -r crosswise/requirements.txt
   python scripts/restore_assets.py
   python collision/build_bvh.py
   python hollow/cad/build_parts.py --stock
   ```

2. Try it: `OPENBLAS_NUM_THREADS=1 python spikes/stored_motions/search.py --quick`. Four targets a stance; it writes `stored_quick.json`, which is not committed. Each stance should print the hub, the covered targets, paths, overhead, park, the pickup (study), the feet tolerance and, at the end, the move between hubs. Fix what fails, in `search.py` only.
3. Run it: `OPENBLAS_NUM_THREADS=1 python spikes/stored_motions/search.py > spikes/stored_motions/search.txt 2>&1`.
4. Export: `python robot/tools/export_motions.py`.
5. In `robot/tests/test_motions_file.py`, set `WALKING_TARGETS` and `STUDY_TARGETS` to the counts the export prints. Then `python -m pytest robot/tests` must pass.
6. Write `REPORT.md` here:
   - the counts for each stance, and the targets without a path and why;
   - the feet tolerance table, and the level chosen;
   - the move between hubs;
   - time and memory.

   Update DESIGN 7.6's "The first search covered 79" with the walking count, and add a dated line under BUILD_PLAN's "Stored motions (7.6)".
7. `python scripts/study_inventory.py`, then `python scripts/verify_study.py` must pass.
8. Commit by name: `search.txt`, `stored.json`, `REPORT.md`, `robot/soduck/data/motions.json`, the test's counts, the DESIGN and BUILD_PLAN lines and the inventory. Push to this branch. Do not merge.

### Stop rules

- **Study stance doesn't reproduce 85:** if it does not print 85 covered targets, stop and report it. The model or its inputs differ from the study's.
- **Run killed for memory:** do not start it again beside other work. Report how far it got.
- **Study files stay as they are:** do not change `hollow/targets.csv` or any other file of the study. The search writes only into this folder.
- **No private details:** nothing about the machine it ran on, and nothing from other repositories, goes into this public repository.

## Inputs still open

- **Where the feet stand after a stop.** DESIGN 7.6 wants the walking set solved at the foot positions the policy holds when it stands still in the walking simulation of 7.7, and the park checked over their spread. When those are measured, run the search again with `--walking-legs` (ten angles in radians, left five then right five, the study's order) and widen the feet tolerance check to the measured spread.
- **Cable weight.** If one of the kit's cables weighs more than 6.5 g a metre (#22), the cables join the model and targets 65 and 90 are searched again.
- **The carry posture.** `fold_waypoint` is #24's proposal. It stays until the walking simulation names the posture the policy file in use has passed.
