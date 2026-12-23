# Stored motions for both stances (DESIGN 7.6): work order

BUILD_PLAN section 4, "Stored motions": search the stored postures and their checked paths again for both stances. This folder holds the search and the order to run it. **It was run in full on 2026-12-10, after its second review: [REPORT.md](REPORT.md) has the results.** Simulation only. No SO-Duck has been built.

## What the search does

[`search.py`](search.py) builds, for each stance, everything the program's stored-motion mode plays (`robot/soduck/library.py`):

- **Two stances** (DESIGN 7.6):
  - *study*: the study's stance on the floor template, feet 184 mm apart and turned out 10° each;
  - *walking*: where the walking policy stands. Until the walking simulation of 7.7 measures where the feet stand after a stop, this is upstream's standing posture (`init_pos` at `c1876c5`) moved to the nearest posture with both soles flat on one floor and the trunk level. That is within 3.7° of `init_pos` at every joint, with the feet parallel and 181 mm apart.
- **The hub of each stance:** its legs, with the arm in the carry posture `fold_waypoint`, which `spikes/handoff` (#24) proposes. Every motion starts there.
- **The targets.** The study's 96 targets. A target is covered when it passes the study's checks within the shoulder load limit and the build limits, with 5 mm between the arm's own bodies, on the hub's side of the wrist-roll stop (below).
  - *The study's own count comes first.* At the study's stance the postures as stored must give the study's 85 (reached within the shoulder load limit). That is the test that the model is the study's; the search stops by itself if it fails. The count of covered targets is lower than 85, because this search asks more of a target than the study did.
  - *Searched again* at the study's stance: the targets among the 85 that fail one of this search's further rules. At the walking stance, every target.
  - *The wrist-roll stop.* The wrist link and the gripper meet when wrist roll is between −117.5° and −115°, whatever the rest of the arm does. The model's range goes on to −141°, and twelve of the study's stored postures lie beyond the stop. No path from the hub, where wrist roll is +31°, reaches them, so those targets are searched again for a posture on the hub's side.
- **A path from the hub** to each covered target, to the overhead reach and to the park. It is sampled at most 0.5° a joint, and every sample passes the checks of a stored posture with the jaw closed:
  - joint limits inside the 2° reserve, and the build limits of `hollow/BUILD.md`;
  - support margin, both soles on their anchors (the legs are bent at each sample to keep them there), the floor, the leg links' gap to the trunk;
  - the shoulder load, empty and with the payload;
  - every mesh pair of the study;
  - **5 mm between arm bodies that are not neighbours.** The study checks these for intersection only. `spikes/ik_guard` (#21) found 27 stored postures with the gripper within 5 mm of the forearm, and asked for this.

  Direct in joint angles where that passes, otherwise through one waypoint, otherwise through several: waypoints drawn over the arm's range, a shortest route over them by the cheap checks (joint limits, shoulder load), then every stretch of it checked in full. Targets with no clear path are listed with the reason.

  Bending the legs moves them between samples too. The samples are counted again until every joint, legs included, moves at most 0.5° from one to the next, and a path with a wider step fails. At the walking stance the feet are parallel, and the legs, which have no ankle roll joint, cannot move one sole sideways against the other there. An exact solve answered a sideways error of a hundredth of a millimetre with a degree at the hips; that direction is now left alone, and the check that each sole sits within 0.2 mm and 0.15° of its anchor still applies.
- **The pickup:** the 21 mm far-face clip of `spikes/accuracy` (#20), copied to [`inputs/pickup_flip21.csv`](inputs/pickup_flip21.csv). It is stored at the study's stance only, since the cube's place is on the floor template. The jaw opens above the cube or at the hub, whichever has a clear path.
  - The clip's 91 frames are up to 3.1° apart, so they are joined at 0.5° like any other path, the jaw too, and every sample is checked.
  - The direct way down from the hub overloads the shoulder (1.2 times the limit halfway), and no single waypoint tried gives a path. The path through several waypoints does.
  - **The way back.** The motion ends with the jaw closed on the cube. Run plainly backwards, the jaw would open again at the bottom. So the whole path is checked once more with the jaw held where it ended, and the program's way back holds it there (`back_jaw`; `Motion.way_back`). Without that check the program has no way back from the pickup and says so. The cube in the jaw is not in the model, and the way back is checked at the clip's last opening, 3.3°, only. If a real cube holds the jaw more than 3° wider than that, the program waits and says so instead of starting back.
- **The jaw's range** at the hub and at the end of every motion: the openings from closed, every 5°, at which the end posture passes. At park the jaw stays closed (#24).
- **The feet tolerance:** how far from the hub's the feet may read before something fails. Six levels from 1 mm and 0.5° to 10 mm and 5°, eight directions and both turns at each.
  - *What is tried at a level.* The program reads the feet from the leg angles (`arm.feet_offset`) and takes the stance when they read inside the tolerance. So each level is tried with legs that read it: the legs nearest to the hub's whose right sole sits that far off. The distance and the turn are each scaled until the reading is at the level in both, and the search prints what it tried at each level. For such a robot, with the arm in the carry posture, three things must pass, as `robot/soduck/modes.py` does them: standing there; the legs' move to the hub's angles ("settle at the hub"); and the park from there with the legs where they stopped. Each posture is placed on the feet its own legs give it.
  - *Stored targets are not tried with the feet off.* A stored motion starts only from the hub, after the legs have settled.
  - *Not tried:* feet planted apart with the legs solved again flat on the floor. That is a robot set down in a different stance. At the walking stance a twentieth of a millimetre sideways already takes 2° to 5° at a leg joint, and at the study's stance each millimetre sideways costs 5 mm of support margin.
  - *Where the policy stands.* Upstream's standing posture itself is read against the walking hub, and tried the same way.
  - *No level passes:* the export refuses the stance, and `soduck run` refuses a file that states no tolerance. Nothing is assumed in its place.
- **The move between the two hubs**, with the robot lifted: legs only, the arm in the carry posture.

It writes `stored.json`. [`robot/tools/export_motions.py`](../../robot/tools/export_motions.py) turns that into the program's file, `robot/soduck/data/motions.json`. [`robot/tests/test_motions_file.py`](../../robot/tests/test_motions_file.py) then checks the file and pins the counts.

## What has been tried

### First try

On 2026-12-09, before the machine ran out of memory:

- **Study stance:**
  - the 85 covered targets of the study are reproduced;
  - the first four paths are direct;
  - the park path is direct, 89 samples;
  - the hub's support margin is 16.9 mm, and its jaw is clear from 0 to 98°.
- **Walking stance:** the hub passes with a margin of 24.9 mm.
- **The pickup clip** passes every check on its own frames, with 8.9 mm between the arm's own bodies. The direct path from the hub to its first frame did not pass; the waypoint search for it was added after that run.

Not run then: the full target search with the 5 mm clearance, the pickup's waypoint search, the feet tolerance, the move between the hubs, and the export.

### Review of 2026-12-09: six faults, corrected

The quick run was taken to its end for the first time (43 minutes), the full run was started, and the export and the file's tests were tried on the result. Six things were wrong. Each is corrected in `search.py`, the export or the program, as "What the search does" now describes.

1. **The pickup had no path from the hub.** Direct, and through each of 98 single waypoints, the way down overloads the shoulder. Now it goes through two waypoints, 916 samples.
2. **The way back from the pickup opened the jaw.** The program ran the stored motion backwards, jaw path and all: 3.3° to 60° at the bottom. Now the way back holds the jaw where it ended, and the search checks the path with it there.
3. **No feet tolerance came out, and the program assumed one.** Every level failed at both stances, the export wrote none, and `soduck run` then used an assumed 5 mm and 3°.
   - At the walking stance the search solved the legs again flat for each offset, which the legs cannot do sideways: the answers were postures 10° to 120° away.
   - At the study's stance it asked every stored target, which sit at the support margin's limit by design, to keep the whole margin with the feet off.
   - Now a level is tried as the program meets it (above), the export refuses a stance without a tolerance, and `soduck run` refuses a file that states none.
4. **The stop rule asked the wrong count for 85.** With the 5 mm between the arm's bodies, 80 targets were covered, not 85, so the first full run would have stopped with "the model differs". Now the study's own count of the postures as stored is checked (85), and the covered count is reported apart.
5. **Twelve stored postures lie beyond the wrist-roll stop.** No path reaches them; each took ten minutes of waypoints to say so. Now they are named at once and searched again on the hub's side.
6. **Three of the file's tests failed on a real result.**
   - The pickup's frames were stored as they were, up to 3.1° apart, so the descent was not checked at 0.5°.
   - Three of four walking paths ended with a jump of 1.0° to 1.2° at the hips.
   - A forearm pitch on its limit of −93° rounded to outside it in the exported file.

After the corrections the quick run takes 21 minutes and passes every stage, and every test of the exported file passes except the two that need a full run (the pinned counts, and every target stored or listed).

- **Study stance:**
  - as stored, 91 targets are reached and 85 are within the shoulder load limit, the study's count;
  - of the 85, twelve lie beyond the wrist-roll stop and 26 more lack the 5 mm; these 38 are searched again;
  - 78 are covered (front 55 of 64, broad 23 of 32). Seven of the 85 are not: 3, 12, 63, 81, 83, 91 and 95 have no posture that passes every rule;
  - the feet tolerance is 2 mm and 1°: at 3 mm and 2° the park's support margin falls to 4.8 mm, under the 5 mm it must keep.
- **Walking stance:**
  - the feet tolerance is 10 mm and 5°, the last level tried; the smallest support margin there is 12.3 mm;
  - **upstream's standing posture reads 21.0 mm and 6.8° from this hub's feet**, outside the tolerance. Standing there, the legs' move to the hub and the park all pass, with 17.9 mm of margin. See "Inputs still open".
- **The move between the hubs**, robot lifted: 26 samples, clear.

The full search then ran to its end, and a second review followed before the merge.

### Second review, before the merge (2026-12-09 and 10)

Three readers went over the search, the export and the program's use of the file. `replay.py` gave every posture of the exported file the full check again, after the full run of 2026-12-10: 41,319 postures, none failing. What they found:

1. **The feet tolerance was tried short of its levels.** Distance and turn were scaled together, so the states of the "10 mm and 5°" level read 5.3 to 9.9 mm. Now each is scaled to the level on its own, and the table records what each level was tried at.
2. **The reasons given for seven of the study's targets named the stored posture's fault**, not what the search found when it looked again. Targets 3, 63 and 83, for instance, were listed for the 5 mm; searched again, they fail the leg gap. Now the reason says both.
3. **The settle at the hub went to the hub of the set in use** whenever the feet read inside either stance's tolerance. Now it goes to the hub of the stance the feet read, and that stance's set is used.
4. **The selected target was kept as a number across a change of set.** The two sets differ in length and order. Now it is kept by name, and a target the new set lacks is named at the next A, before anything moves.
5. **While a lost link slowed the pickup, the jaw left its path.** Now it keeps to it.
6. Smaller: "1 waypoints" in the printout; a motion's way back built anew every cycle of a wait; tests for the gaps the readers found, among them every motion and its way back timed against the speed and acceleration limits, the jaw included.

Then the rest of the program's stack reached `main`, with the walking script and the foot switches, and the branch was brought up to it. Two more things followed from that:

7. **The walking script built its controller without the file's feet tolerance**, so on the robot it would have used the assumed 5 mm and 3°. Now it uses each stance's own and refuses a file that states none, as `soduck run` does.
8. **A move between the stances stopped half way had no way on.** With the foot switches wired in, the walking script can start that move. Now it goes on or back along its own checked path, with the robot lifted, and the legs stop where they are if the robot is set down during it.
9. **Parks.** A park held by a lost link could not go on, and B and the servo watches were ignored while a park moved. A battery-critical park that could not start said so a hundred times a second. Both are corrected in the program, with tests.
10. **A stored motion stopped part way had no way on or back.** After B or a watch, A said "back to the hub first" and then could not go. Now the program remembers the motion it stopped, and A, Walk and Park go on or back along it. A watch's trip, sent every cycle while it lasts, no longer lets the held posture follow a sagging joint.
11. **A third reading of item 10** found that going back after the pickup's grasp opened the jaw on the cube, that a way back could end off the hub and enter Walk there, and that a trip in free control held the jog's goal instead of the arm's reading. It also found a trip left the jaw free to open into the shoulder mount, and Park pressed while B slowed the arm hung. All five are corrected, with tests, and each fix was checked by breaking it on purpose.
12. **A fourth reading** found two faults in those corrections. A second stop on the pickup's way back was counted against the pickup itself, so going back again could still open the jaw. And separate trips, such as the let-go check's once a second, each took the hold from the readings, so the robot sank by the servos' settling error every second. Now the way back is what a second stop resumes, and the hold is taken once until the arm moves again.
13. **A fifth reading** confirmed the pickup's way back on the real 916-posture pickup. It found that a stick held into a refusal counted as the arm moving, and two older faults on the same branch: a trip with a servo silent kept the hold from before the motion, a jump of 20.7° in its run, and a trip in free control sent the jaw angle asked for rather than the guard's. All three are corrected, each checked by a mutant.
14. **A sixth reading** cleared those changes but one: the trip sent free control's jaw even when free control no longer set it (after RB to stored motions, or while a park waited for the jaw to close), and could reopen the jaw. A trip now holds the jaw where it was last sent. The same reading showed that RB into stored motions left the jaw without any range away from the hub; it now stays where free control left it.
15. **A seventh reading** found that the first form of that fix also reset free control on RB, which lost the way back along the jog: away from the hub, A and Park then had no way home. Free control's state is now kept; the jaw's range is set however stored motions are entered, a typed `stored` included. A test with the real free control covers it.
16. **An eighth reading** found that free control, kept across RB, came back with its old jaw and speed: the jaw could jump open, and after a jog interrupted by RB a lost link moved the arm on its own. A trip still lost the way back. Now free control hands over at rest each time (RB, a typed command, a trip), and its way back along the jog is kept as a path of its own; A and Park retrace each jog, the latest first. Two older faults went with it: a lost link sent the jaw asked for, not free control's, and a set-down between the stances left the hub's jaw range. Tests with the real free control cover each.
17. **A ninth reading** found nothing serious. It found two small faults of item 16, both corrected: a typed `go` could leave a kept way back behind a stored motion, and a mark that the hold was free control's goal outlived Walk. It listed three older faults of free control, recorded in `robot/README.md` under "Not yet".

The search was run again in full on the corrected code. [REPORT.md](REPORT.md) holds the results of that run.

## The order

### Machine

- Linux, or WSL2 on Windows.
- About 3 GB of free memory for one run: the model and its collision meshes take 2.6 GB. Run nothing else heavy beside it.
- No GPU. The work is single-threaded collision checking.
- Memory at the peak, of a quick run and of the full run: 2.8 GB.
- Time: a quick run takes 21 minutes. The full run takes 1 hour 20 minutes on one thread. A target that needs waypoints costs minutes, one with a direct path about ten seconds.

### Steps

From the repository root. They were carried out on 2026-12-09, and again on 2026-12-10, and stay as the order for running the search again:

1. Set up the model, as `hollow/README.md` "Checks" does:

   ```sh
   python -m pip install -r crosswise/requirements.txt
   python scripts/restore_assets.py
   python collision/build_bvh.py
   python hollow/cad/build_parts.py --stock
   ```

2. Try it, and take it to its end: `OPENBLAS_NUM_THREADS=1 python spikes/stored_motions/search.py --quick`. Four targets a stance; it writes `stored_quick.json`, which is not committed. Each stance should print the hub, the study's own count as stored (study: 85), the covered targets, paths, overhead, park, the pickup with its way back (study), the feet tolerance, where the policy stands (walking) and, at the end, the move between hubs. Fix what fails, in `search.py` only.
3. Run it: `OPENBLAS_NUM_THREADS=1 python spikes/stored_motions/search.py > spikes/stored_motions/search.txt 2>&1`. Leave `search.py` and its inputs as they are until it ends: the digests it records are read at the end, so a change during the run makes the result name code it did not run.
4. Export with `python robot/tools/export_motions.py`. The exporter applies [support_fit.json](support_fit.json) only to the matching SHA-256 of `stored.json`. A different search uses its own postures. Refresh the mass tables and replay both sets with `python spikes/handoff/as_built.py` and `python spikes/handoff/check_paths.py` ([equipment replay](../handoff/REPORT.md)).
5. In `robot/tests/test_motions_file.py`, set `WALKING_TARGETS` and `STUDY_TARGETS` to the counts of targets the export prints. Then `python -m pytest robot/tests` must pass. Then replay the file through the checks: `OPENBLAS_NUM_THREADS=1 python spikes/stored_motions/replay.py`, 35 minutes. It gives every posture of the exported file, as rounded, the full check again, and must end with none failing.
6. Write `REPORT.md` here:
   - the counts for each stance, and the targets without a path and why;
   - the feet tolerance table, and the level chosen;
   - the move between hubs;
   - time and memory.

   Update DESIGN 7.6's "The first search covered 79" with the walking count, and add a dated line under BUILD_PLAN's "Stored motions (7.6)".
7. `python scripts/study_inventory.py`, then `python scripts/verify_study.py` must pass.
8. Commit by name: `search.txt`, `stored.json`, `REPORT.md`, `robot/soduck/data/motions.json`, `spikes/handoff/handoff.json`, any changed mass tables, the test's counts, the DESIGN and BUILD_PLAN lines and the inventory. Push to the pull request's branch. Merging is the owner's word.

### Before changing the search

What the first runs taught, for whoever changes `search.py` next:

- **The quick run to its end, first.** Every one of the six faults above showed only when a run got past the stage before it. A run that stops early says nothing about the stages after.
- **The file's tests are skipped until the file exists.** `robot/tests/test_motions_file.py` skips without `robot/soduck/data/motions.json`, and a skipped test has checked nothing. To try them before a full run:
  1. copy `stored_quick.json` to a place outside the repository and set `"quick"` to `false` in the copy;
  2. `python robot/tools/export_motions.py --stored <the copy>`;
  3. `python -m pytest robot/tests/test_motions_file.py`: the test of the counts and the test that every target is stored or listed fail on a quick result, and the others must pass;
  4. delete `robot/soduck/data/motions.json` again. It is committed only from a full run.
- **A second reader before the long run.** Finish the changes, run the tests and the quick run, have the change read by someone who did not write it, and start the full run last. The full run takes over an hour, and a change to `search.py` means running it again.
- **Nothing in `robot/tests` runs the search itself**, since it needs the full model. The route through several waypoints, the stop at the wrist and the feet tolerance are checked by the runs only. [`replay.py`](replay.py) checks their product: every posture of the exported file, through the same checks, without the search's own bookkeeping.

### Stop rules

- **Study stance doesn't reproduce 85:** the search stops by itself if the postures as stored do not give 85 within the shoulder load limit. Report it: the model or its inputs differ from the study's. The count of covered targets is lower than 85 and is not this rule's business.
- **No feet tolerance:** if the export refuses a stance for want of one, do not put a number in by hand. Report the table.
- **Run killed for memory:** do not start it again beside other work. Report how far it got.
- **Study files stay as they are:** do not change `hollow/targets.csv` or any other file of the study. The search writes only into this folder.
- **No private details:** nothing about the machine it ran on, and nothing from other repositories, goes into this public repository.

## Inputs still open

The [roadmap](../../ROADMAP.md) carries these as B13, W3 and W4. The reasons:

- **The walking hub is not where upstream's posture stands.** Flattening `init_pos` moves the right sole 21.0 mm and 6.8° against the left, as the program reads the feet. The largest tolerance level tried is 10 mm and 5°, so the program does not take the policy's standing posture for the walking stance.
  - What follows, tried on the program's mode machine: from Walk it refuses to go to the arm. Started on the pad there, it comes up with the study's set and refuses Walk, the stored targets and the move between the stances.
  - The standing posture itself passes every check here, with 17.9 mm of margin.
  - Either the hub is solved where the policy really stands (the next point), or the soles of the study's leg model do not sit as upstream's do. The walking simulation of 7.7 decides. Until then the walking set cannot be used on a robot that stands as `init_pos` does.
- **What the feet reading does not see.** The program reads only where the right sole is against the left (`arm.feet_offset`). Both legs bent alike, as with the trunk lower, read as no offset at all. Each tolerance level was tried with the legs nearest to the hub's that give that reading, at most 2.5° from the hub's at any joint. A stance that reads inside the tolerance with its legs further from the hub's was not tried. The spread measured in 7.7 (the next point) says whether the program needs a second limit, on the leg angles themselves.
  - The reading is also sharp at the study's stance. With every leg joint read within ±0.25° of the hub's, the feet read inside 2 mm and 1° 99 % of the time; within ±0.5°, 51 %; within ±1°, 9 %. One hip joint off by 1° is outside already. The walking stance's 10 mm and 5° hold at ±1°. Start finds a hub by the legs themselves and a stance change takes the new set on arrival, so a missed reading at the study's hub mostly costs the settle there. Bring-up should measure the reading at the study's hub, after calibration, before relying on it.
- **Where the feet stand after a stop.** DESIGN 7.6 wants the walking set solved at the foot positions the policy holds when it stands still in the walking simulation of 7.7, and the park checked over their spread. When those are measured, run the search again with `--walking-legs` (ten angles in radians, left five then right five, the study's order) and widen the feet tolerance check to the measured spread.
- **Cable weight.** If one of the kit's cables weighs more than 6.5 g a metre (#22), the cables join the model and targets 65 and 90 are searched again.
- **The carry posture.** `fold_waypoint` is #24's proposal. It stays until the walking simulation names the posture the policy file in use has passed.
