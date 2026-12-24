# Progress Report #1 - SO-Duck

**Reporting period:** from the first commit, `68ea994` (2026-11-22 14:04 JST), to the cut, `main` at `96ac6f1` (2026-12-23 16:49 JST). SO-Duck had no progress report before this one, under this or another name, so this report starts at the beginning. The next report can start at the cut and give the difference.

**The cut:** all refs on GitHub, read with `git ls-remote` on 2026-12-23 at 17:46 JST: 101 branches, 102 pull requests, no tags. The [branch table](#local-branches) gives the tip of each of the 101. Work pushed later is outside every count here.

**Mode:** bootstrap (a first report, from the first commit). **Generated:** 2026-12-23 JST. **Previous report:** none.

**Counts at the cut:** 336 commits on `main` and 17 more on 6 other branches; 102 pull requests, all closed, 96 of them merged and 6 brought in as single commits; 538 tracked files; 419 automated tests in the two main suites (210 for the arm, 209 for the program), rerun for this report and passed.

**Nothing has been built.** No SO-Duck part has been printed, wired or powered. Each figure about the SO-Duck comes from simulation, CAD or reading code. The report says "in simulation" or "in CAD" where a sentence could be read as a measurement.

**See the robot in 3D:** the [SO-Duck blueprint](https://claude.ai/artifact/2Q2Hr99Yo1LUBqsmTmyLM3) is an interactive page with drawing sheets and a parts list. It was made on 2026-12-24, after the cut, so it is not in any count here. It shows the printed parts as they were finished after the cut: 76.3, 47.9 and 28.2 g, against 75.1, 47.8 and 28.0 g in this report.

**Terms**
- **The Duck** is the owner's Open Duck Mini V2, a walking biped bought assembled. **The SO-Duck** is that robot with its head removed and an SO-101 arm on the neck socket: 17 servos, 10 in the legs and 7 in the arm. It does not exist yet.
- **The 96 targets** are the study's fixed list of gripper poses, 64 in front and 32 in a broad range of directions, to be reached with both feet planted. A target is **reached** when a posture passes the checks, and **covered** when that posture also stays within the shoulder load limit: the worst load that the stock SO-101 arm puts on the same servo.
- **Strength factor** is strength divided by the highest computed stress. Below 1, the plastic is predicted to yield there. "Across the layers" is the weaker direction of a printed part.
- **Default** and **stiffer** falls are the two floor-contact settings in the fall simulation. A real floor may differ from both.
- **Support margin** is how far the centre of mass stays inside the footprint, standing still. The study requires 5 mm.
- **Item codes** such as B1 (for the builder) and W1 (for the walking repository) name the 20 open items of the [roadmap](../ROADMAP.md), which holds their state, order and finish line. The codes are B1 to B11, B13 to B15 and W1 to W6; B12 was dropped. This report only cites them.
- **Pinned runtime** is upstream's walking program at the version that the Duck's own program is based on, `c1876c5`.
- **Policy** is the trained network that moves the legs. **IMU** is the sensor that tells the program how the body is tilted.
- **Hub** is the whole-body posture that stored motions start from and return to: the legs standing in a stance and the arm in its carry posture, one for each stance. A distance from a hub, such as 21.0 mm and 6.8°, compares where the right foot is against the left. In the **study's stance** the feet are 184 mm apart and turned out 10° each. In the **walking stance** they are parallel. A **carry posture** is how the arm is held while walking.
- **Seven equipment layouts** are seven assumed cases of what the cables and electronics weigh and where they sit, the first with none of them.
- **17-caps2** is one print setting of the last mount study: 17 % infill in the mount and two solid end layers on the forearm.
- **Spike**, in titles, is a quick experiment. **Sitting** is the optional check of the Duck before the conversion. A **stand-in** is a simulated Duck used to test that check.

## Executive Summary

**In one month the SO-Duck went from a published study to a design with 20 items left before it is ready to build.** The arm has CAD and print files for its three parts, whose print settings are still open. There is a computed wiring and power plan, a robot program tested on simulated servos, searched and checked motions, and guides for conversion, bring-up and maintenance. The first commit was on November 22. The goal, set on December 4, is a robot that is ready to build.

**The arm covers 85 of the 96 targets in simulation, and that count has held since November 30** through seven changes to the printed parts. It reaches 91. Earlier claims of 96 of 96 did not survive a stricter check: in the six-part design a leg cut into the body in 33 of those postures (#3), and in the first hollow arm 36 of the 96 were left (#5).

**Three limits around the printed parts are not met in simulation.** The neck mount still yields in a default fall (factor 0.72 against a target of 1.0) and more so in a stiffer one (0.36). The four neck screws need at least about 1.9 times their assumed allowance in default falls with the arm parked or reaching, even with the socket's help. Two models of the forearm's stiffness disagree, and one of them puts it over its limit. No print setting tried so far passes all three.

**That the robot walks with the arm on is not shown.** No policy file is approved for it. In simulation, upstream's standing pose misses the program's walking hub by 21.0 mm and 6.8°, against limits of 10 mm and 5°, so the program refuses to go from walking to using the arm.

**Seven of seven offline reviews are done, and none of the six physical stages has started.** A finished review means the question was worked through and its failures written down, not that every limit passed.

**No branch holds work that is missing from `main`.** Of 101 branches, 95 are fully contained in it. The other 6 keep 17 commits whose changes went into `main` as single commits instead.

### Key Metrics

| Metric | Value at the cut | Source |
| --- | --- | --- |
| Commits on `main` | 336, of which 140 are merges | `git rev-list --count 96ac6f1`; `--merges` |
| Commits on all branches | 353, on 26 different days | `git rev-list --count` over the 101 tips |
| Pull requests | 102: 96 merged, 6 closed after landing as one commit each, 0 open | GitHub API |
| Branches | 101: `main`, 94 merged into it, 6 landed another way | `git ls-remote`; `git merge-base --is-ancestor` |
| Tracked files | 538, 83.0 MB, 71,085 text lines | `git ls-tree -r -l`; `git diff --numstat` from the empty tree |
| Python | 190 files, 32,701 lines | the same |
| Targets reached and covered | 91 and 85 of 96, in simulation | `hollow/postures.py`, rerun for this report |
| Stored motions | 78 targets at the study's stance, 75 at the walking stance | `robot/soduck/data/motions.json` |
| CAD and print tests | 210 passed | rerun for this report |
| Robot program tests | 209 passed, on a simulated servo bus | rerun for this report |
| GitHub workflow runs | 3,016: 3,003 passed, 13 failed | GitHub API |
| Offline reviews | 7 of 7 | `scripts/check_handoff.py` |
| Physical stages passed | 0 of 6 | `scripts/check_handoff.py` |
| Items before the robot is ready to build | 20: 14 for the builder, 6 for the walking repository, 0 for the owner | [ROADMAP.md](../ROADMAP.md) |

## Build Items and Bring-up Stages

This section takes the place of per-step progress. It gives the evidence behind the 20 items and the six stages. What has to be done, in what order and when an item counts as finished is in the [roadmap](../ROADMAP.md), and only that file is kept up to date. The gaps named below are a picture at the cut, not a second list of work.

### The evidence behind the 20 items

The 20 items fall into six subjects. For each, the period settled the parts in the second column, and the third says what the evidence does not yet show.

| Subject | Settled in the period (simulation, CAD or code) | Not shown yet | Items |
| --- | --- | --- | --- |
| Printed parts | Three parts with STEP and STL files, 75.1, 47.8 and 28.0 g. Four stock-type screws in each of the two link seats. Print files within 0.05 mm of the CAD surface at the sampled points | That the mount, its screws and the forearm pass together: factor 0.72 of 1.0 in a default fall, screw demand at least about 1.9 times the allowance with the arm parked or reaching, and, for the best print setting tried (17-caps2, not the 75.1 g reference), forearm tool movement 0.692 or 0.777 mm against 0.71 mm depending on the model | B1, B2, B3 |
| Power, wiring and stand | A current budget of 14.9 A walking, a rating of 18.7 A for the battery side and a 40 A switch. A 17-servo bus map. Cable lengths for six hops. Safe places to hold, hang and tether the robot | A supply for the arm's first powered test: at 5.0 V on the simulated bus the program does not leave idle. A drawing of the stand. The switch's wire and plugs. An order-ready list. Places for the eyes, projector and speaker | B4, B5, B6, B7, B8 |
| Servo and Pi setup | Setup, status, on, off and step-test commands for the servos. Install steps for the Pi with a way back to the seller's program | Commands that find the arm's offsets and directions and write its limits. A second known network on the Pi | B9, B11 |
| Pickup accuracy | An error budget: up to 84.9 mm off without correction, 30.3 mm if the program reads the joints and solves again. A pickup path that approaches with 21 mm of clearance | The correction itself, which the program does not do | B10 |
| Walking | The arm's weights handed over. `fold_waypoint` proposed as the carry posture, 55 mm clear of the legs. A test that refuses to move from walking to arm mode at a wrong stance | That a policy walks with the arm on this robot. Upstream's standing pose is 21.0 mm and 6.8° from the walking hub, against limits of 10 mm and 5°. The walking repository's own results are private and were not read | W1, W2, W3, W4, W5, W6, B13, B14 |
| Bring-up commands | A checklist for six stages with pass criteria and stop rules. An optional one-command check of the Duck as it is, rehearsed on a stand-in | One command per stage that judges its own readings | B15 |

### The seven offline reviews

"Seven of seven" means that each question below was worked through offline. Each of the seven leaves something that only hardware or a roadmap item can settle, and the first two show limits that are not met.

| Review | Pull requests | What it showed (simulation, CAD or code) | What it leaves |
| --- | --- | --- | --- |
| Neck and balance | #76, #82, #85 to #90, #93, #95 | No print setting tried passes every check | Mount, neck screws and forearm, in the [search](#the-search-for-a-mount-that-survives-a-fall-simulation) below |
| Walking stance | #77 | The program accepts the walking hub and refuses upstream's standing pose | Where a real policy stops |
| Wiring | #78 | The tests find swapped and missing servos on the simulated bus | Real directions, offsets and wiring |
| Assembly | #79 | The shell clears the mount by 1.00 mm a side. All 172 postures of the study's own files (91 targets and 81 pickup frames) keep their balance with 61 g of electronics behind the hips; at 90 g target 75 is lost | The real board stack and wire reach |
| Faults | #80 | Two faults in the gamepad and shutdown handling, both fixed | Radio timing, and that the switch cuts all servos |
| Manufacturing | #81 | Parts, screws, leads and settings agree across the guides | Real strength and fit |
| Physical verification | #83 | The checklist of the six stages agrees with the program | All six stages |

### The six bring-up stages

No stage has started. The offline column is what [docs/STAGE_REVIEW.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/docs/STAGE_REVIEW.md) records.

| Stage | Offline evidence | What only the robot can show | Physical result |
| --- | --- | --- | --- |
| 1. The Pi in the body | The check command names 17 missing servos on an empty simulated bus and returns a failure; it cannot start anything itself | Power, temperature, the IMU's direction, radio timing | Open |
| 2. The arm on its stand | 27 closed-jaw paths pass with the legs fixed; only the seven arm IDs are commanded | Offsets, directions, friction, real limits and timing | Open |
| 3. Hanging, feet off the floor | The bus map and tests cover the 17 servos | That the independent switch cuts all 17, and that the supply holds | Open |
| 4. Standing on a tether | The support replay passes in seven equipment layouts, unloaded and standing still | Planted feet and balance after the conversion | Open |
| 5. Walking on a tether | The program accepts the walking hub and refuses the reference stance; the fall response is tested | A walking policy, measured delay and masses | Open |
| 6. The floor pickup | The 91 frames of the 21 mm approach are in the exported motion, in order | Grip, sideways error and a repeated lift | Open |

## Timeline & Milestones

Ten sub-periods, each ending in a gap between packages of work. Times are JST, and a PR's landing time is when GitHub merged or closed it. "Lines" are text lines added and removed by the landing itself, generated files included. For #2 and #67 to #74 the files and lines are those of the PR's own commits. #68 to #74 were merged into one another's branches at the times shown and reached `main` with #67 on December 17 at 18:02. Of the 102 PRs, 6 were closed and brought in as one commit each; the tables mark them.

### 2026-11-22 to 11-25 - Study published, five arm designs, and a stricter leg check

The repository opened on November 22 with the finished whole-body study: source, data, CAD and a viewer. Five pull requests followed within two days, each putting an arm on the Duck in a different way. The stricter check of November 25 is the turning point: a gap between the legs and the trunk is now required, and claims of 96 of 96 targets fell to 95 for the six-part arm and 93 for the first hollow arm.

| PR | What it did | Landed in `main` as | Landed (JST) | Files | Lines |
| --- | --- | --- | --- | ---: | ---: |
| [#2](https://github.com/hafnium49/SO-Duck/pull/2) | Mount the stock SO-101 forearm on a crosswise terminal joint | `69870ae`, `55931c0` (through #3) | 11-25 15:18 | 34 | +1,467 −122 |
| [#3](https://github.com/hafnium49/SO-Duck/pull/3) | Reach 95 of 96 planted-feet grasp targets with the 17-actuator SO-Duck | `d788e7f` | 11-25 15:18 | 59 | +3,386 −109 |
| [#5](https://github.com/hafnium49/SO-Duck/pull/5) | Reach 93 of 96 grasp targets with three hollow parts and a gap between legs and trunk | `d227a4e` | 11-25 15:19 | 25 | +1,808 −4 |

The study itself landed as five direct commits before any pull request: `68ea994`, `22bd824`, `5b72409`, `5213b62` and `9eaf990`.

### 2026-11-25 to 12-04 - The hollow arm becomes printable

This is where today's arm took shape. #6 turned open display meshes into three closed solids that can be printed, and shortened the arm so that the shoulder is loaded no more than on a stock SO-101. #7 put back the full servo seats that #6 had cut in half, after finding that the custom parts had been weighed as solid plastic and the stock ones had not. #9 and #12 gave the parts sections like the stock ones. The two older designs, #1 and #4, landed last and stay as references.

| PR | What it did | Landed in `main` as | Landed (JST) | Files | Lines |
| --- | --- | --- | --- | ---: | ---: |
| [#6](https://github.com/hafnium49/SO-Duck/pull/6) | Make the three hollow parts printable and bring the shoulder load within the stock arm's | `606caa7` | 11-27 15:57 | 64 | +4,920 −407 |
| [#7](https://github.com/hafnium49/SO-Duck/pull/7) | Restore the full servo seats and weigh printed parts as the stock ones are | `2ea33e9` | 11-30 10:40 | 23 | +421 −326 |
| [#8](https://github.com/hafnium49/SO-Duck/pull/8) | Give the count more room and correct the wording after review | `0da32b3` | 11-30 16:42 | 14 | +238 −58 |
| [#9](https://github.com/hafnium49/SO-Duck/pull/9) | Redraw the three printed parts with sections like the stock SO-101 parts | `42b1beb` | 12-03 09:27 | 24 | +765 −260 |
| [#11](https://github.com/hafnium49/SO-Duck/pull/11) | Reuse the original SO-101 servo mounting interface in the custom parts | `ccecdc1` | 12-04 13:08 | 4 | +22 −11 |
| [#12](https://github.com/hafnium49/SO-Duck/pull/12) | Forearm link: thicken the plates into slabs beyond the upper arm | `0829f1a` | 12-04 13:35 | 11 | +158 −147 |
| [#10](https://github.com/hafnium49/SO-Duck/pull/10) | Recommend a precision manipulation benchmark for SO-Duck | `83bb4c4` | 12-04 14:38 | 3 | +49 −1 |
| [#1](https://github.com/hafnium49/SO-Duck/pull/1) | Add a 17-motor centered elbow stow and torso cradle | `8996897` | 12-04 14:56 | 19 | +1,415 −57 |
| [#4](https://github.com/hafnium49/SO-Duck/pull/4) | Mount the complete stock SO-101 on the first Duck neck joint with one adapter | `f462159` | 12-04 15:19 | 33 | +1,906 −7 |

### 2026-12-04 to 12-07 - The goal: ready to build

On December 4 the goal changed from a study to a real conversion of the owner's Duck. #13 wrote down what "ready to build" means and ran five quick experiments. They found that the arm's servo numbers clashed with the head's, that the computer sits in the head that comes off, and that walking depends on how the arm is held. #15 turned this into a build list with nine decisions.

| PR | What it did | Landed in `main` as | Landed (JST) | Files | Lines |
| --- | --- | --- | --- | ---: | ---: |
| [#13](https://github.com/hafnium49/SO-Duck/pull/13) | Design, handoff and spikes for getting the SO-Duck ready to build | `092e649` | 12-04 17:37 | 18 | +1,259 −7 |
| [#14](https://github.com/hafnium49/SO-Duck/pull/14) | Fix the review findings: safe capture, per-part weights, limits, keyframes | `c3b820d` | 12-07 13:51 | 17 | +491 −141 |
| [#15](https://github.com/hafnium49/SO-Duck/pull/15) | Add the SO-Duck build list: printing, wiring, program, gamepad, bring-up | `fac26fe` | 12-07 15:39 | 5 | +305 −14 |

### 2026-12-07 to 12-09 - Two lines at once: experiments and the robot's program

Twenty-two pull requests were written side by side and landed together on December 9. One line answered open design questions in simulation: bus timing, mount access, accuracy, collision guard, cables, wiring, falls, and where to hold the robot. The other wrote the robot's program in three parts, then its servo tools, watches and operator's card. Each line was a stack, so its PRs landed oldest first.

| PR | What it did | Landed in `main` as | Landed (JST) | Files | Lines |
| --- | --- | --- | --- | ---: | ---: |
| [#16](https://github.com/hafnium49/SO-Duck/pull/16) | Add the draft bring-up checklist | `cd819bf` | 12-09 16:41 | 6 | +184 −14 |
| [#18](https://github.com/hafnium49/SO-Duck/pull/18) | Fold the bus-timing and mount-access spikes into the design | `1a94d65` | 12-09 16:41 | 33 | +3,387 −31 |
| [#20](https://github.com/hafnium49/SO-Duck/pull/20) | Accuracy budget for the tool point, and a pickup that keeps clearance | `7c1e048` | 12-09 16:41 | 25 | +9,546 −8 |
| [#21](https://github.com/hafnium49/SO-Duck/pull/21) | Guard and jog solver for free arm control, checked and timed | `ec28017` | 12-09 16:41 | 28 | +3,362 −4 |
| [#22](https://github.com/hafnium49/SO-Duck/pull/22) | Cable hops for the arm: lengths, routes and their weight on the stored postures | `fd50224` | 12-09 16:41 | 7 | +508 −4 |
| [#23](https://github.com/hafnium49/SO-Duck/pull/23) | Wiring and power: budgets, voltage drop, thresholds, the Pi's place, the stop | `b1b0ea7` | 12-09 16:41 | 11 | +478 −12 |
| [#24](https://github.com/hafnium49/SO-Duck/pull/24) | Walking-model hand-off, carry candidates, and the jaw at park | `65595f8` | 12-09 16:41 | 9 | +670 −4 |
| [#30](https://github.com/hafnium49/SO-Duck/pull/30) | Spike: what the arm does when the robot falls (simulated; option 1 as the working assumption) | `ebab693` | 12-09 16:41 | 8 | +2,241 −9 |
| [#32](https://github.com/hafnium49/SO-Duck/pull/32) | Spike: where the robot is held when lifted, hung and tethered | `15f342f` | 12-09 16:41 | 7 | +307 −9 |
| [#33](https://github.com/hafnium49/SO-Duck/pull/33) | Checklist: the saturation stop's figures and how a load reading compares with a torque limit | `65c4599` | 12-09 16:41 | 4 | +19 −12 |
| [#34](https://github.com/hafnium49/SO-Duck/pull/34) | Floor template for the study's stance (A3, full size, with coordinates) | `b0efb0c` | 12-09 16:41 | 10 | +446 −16 |
| [#35](https://github.com/hafnium49/SO-Duck/pull/35) | CI: the arm guard against the exact meshes (BUILD_PLAN section 5) | `fff370f` | 12-09 16:41 | 6 | +62 −15 |
| [#36](https://github.com/hafnium49/SO-Duck/pull/36) | hollow/BUILD.md: IDs 40 to 46, cable routes, print and fit checklist (DESIGN 7.9) | `40f6e63` | 12-09 16:41 | 8 | +77 −38 |
| [#37](https://github.com/hafnium49/SO-Duck/pull/37) | Conversion guide for an existing Duck (DESIGN 7.9) | `86c2733` | 12-09 16:41 | 6 | +110 −12 |
| [#40](https://github.com/hafnium49/SO-Duck/pull/40) | Maintenance page: thread-locker, inspections, spares (DESIGN 7.9) | `2e0aabd` | 12-09 16:41 | 7 | +92 −16 |
| [#19](https://github.com/hafnium49/SO-Duck/pull/19) | Robot program, part 1: bus, hardware layer, gamepad, modes and watches | `2a14077` | 12-09 17:32 | 19 | +2,223 −1 |
| [#25](https://github.com/hafnium49/SO-Duck/pull/25) | Robot program, part 2: free control, two stances, the main loop, tools and install | `47f8517` | 12-09 17:32 | 31 | +3,512 −166 |
| [#27](https://github.com/hafnium49/SO-Duck/pull/27) | Robot program part 3: the walking script, a fork that changes no upstream file, telemetry and latency | `a4e8386` | 12-09 17:32 | 14 | +1,012 −57 |
| [#28](https://github.com/hafnium49/SO-Duck/pull/28) | Robot program: status, on, off and the step test for seventeen servos | `9e3644f` | 12-09 17:32 | 8 | +427 −15 |
| [#29](https://github.com/hafnium49/SO-Duck/pull/29) | Robot program: read the watches' limits from the servos, and predict the saturation stop's figures | `7206a17` | 12-09 17:32 | 14 | +462 −36 |
| [#31](https://github.com/hafnium49/SO-Duck/pull/31) | Robot program: the fall watch (hold everything, lower the arm's limits, refuse all until the stop) | `66e7a65` | 12-09 17:32 | 10 | +222 −28 |
| [#39](https://github.com/hafnium49/SO-Duck/pull/39) | Operator's card, held to the program's messages by a test (DESIGN 7.9) | `cceff12` | 12-09 17:32 | 7 | +244 −11 |

### 2026-12-10 - One list of human tasks, and the stored motions

The owner found that tasks for a person had been piling up unseen in reports. #42 designed many of them away and put the rest in one list with a check that keeps it the only one, and #44 removed more. The same day the full search of the stored motions finished: 1 hour 21 minutes, 41,319 postures checked again in the exported file, none failing.

| PR | What it did | Landed in `main` as | Landed (JST) | Files | Lines |
| --- | --- | --- | --- | ---: | ---: |
| [#41](https://github.com/hafnium49/SO-Duck/pull/41) | Handoff brought up to date, rules for assistants, checks that run the same on Windows | `c16e7fb` | 12-10 13:04 | 9 | +251 −65 |
| [#42](https://github.com/hafnium49/SO-Duck/pull/42) | One list of what the owner does, and a check that keeps it the only one | `7191e8b` | 12-10 13:04 | 22 | +399 −241 |
| [#43](https://github.com/hafnium49/SO-Duck/pull/43) | The three commands of the owner's sitting, tested against a stand-in Duck | `2ebd755` | 12-10 13:04 | 9 | +280 −20 |
| [#44](https://github.com/hafnium49/SO-Duck/pull/44) | Fewer owner tasks: nothing weighed, read off a label or measured by hand | `4be6103` | 12-10 13:05 | 22 | +250 −212 |
| [#45](https://github.com/hafnium49/SO-Duck/pull/45) | DESIGN.md: what people do and why, and the lines that had gone stale | `2bb342c` | 12-10 13:05 | 6 | +70 −35 |
| [#38](https://github.com/hafnium49/SO-Duck/pull/38) | Stored motions: correct six faults the first runs showed | `5db91d0` (into #26's branch) | 12-10 14:03 | 140 | +23,135 −530 |
| [#26](https://github.com/hafnium49/SO-Duck/pull/26) | Stored motions for both stances: the search, its results and its work order | `c12304a` | 12-10 14:31 | 33 | +3,221 −147 |

#38 was merged into #26's branch, and its count includes a merge of `main` into that branch.

### 2026-12-11 to 12-12 - Merge and push checks, and the small finishes

Pull request #46 added two tools for mistakes made the day before: one rehearses a merge before a branch is called ready, the other pushes only after the privacy check has passed. The rest closed items of the build list: the mount trimmed so that the body shell passes over it, the walking current estimated, hours of walking counted, and a pickup that no longer drops the cube when stopped after the grasp.

| PR | What it did | Landed in `main` as | Landed (JST) | Files | Lines |
| --- | --- | --- | --- | ---: | ---: |
| [#46](https://github.com/hafnium49/SO-Duck/pull/46) | Check a merge before it is real, push only after the privacy check, and the roadmap gate by gate | `989493b` | 12-11 16:04 | 10 | +450 −24 |
| [#47](https://github.com/hafnium49/SO-Duck/pull/47) | The sitting's record is readable by its owner alone | `72613d6` | 12-11 16:05 | 5 | +27 −13 |
| [#17](https://github.com/hafnium49/SO-Duck/pull/17) | Stage 5's first tethered walk: the arm in the carry posture, not parked | `ada3760` (one commit; PR closed) | 12-11 16:08 | 5 | +17 −14 |
| [#48](https://github.com/hafnium49/SO-Duck/pull/48) | Trim the mount's holder wall by 1.3 mm so the bare mount passes the roof opening | `da8e7f0` | 12-11 16:09 | 20 | +105 −100 |
| [#49](https://github.com/hafnium49/SO-Duck/pull/49) | I_walk and I_stand estimated in the walking simulation | `b6de0de` | 12-11 16:12 | 6 | +342 −15 |
| [#50](https://github.com/hafnium49/SO-Duck/pull/50) | Count the hours walked and say at start-up when an inspection is due | `3e1e58b` | 12-11 16:13 | 11 | +417 −30 |
| [#51](https://github.com/hafnium49/SO-Duck/pull/51) | RB in the middle of a jog waits until the arm has braked | `d586770` | 12-11 16:13 | 8 | +77 −28 |
| [#52](https://github.com/hafnium49/SO-Duck/pull/52) | Wording fixes for stow/ and stock/, and params.py's stale comment | `02bd7e0` | 12-11 16:14 | 5 | +19 −15 |
| [#53](https://github.com/hafnium49/SO-Duck/pull/53) | hollow/README.md: say what is now checked between the endpoints, for cables and for walking | `972a233` | 12-11 16:15 | 4 | +13 −11 |
| [#54](https://github.com/hafnium49/SO-Duck/pull/54) | State each CI workflow's running time where the workflows are described | `61bad6c` | 12-11 16:16 | 4 | +23 −10 |
| [#55](https://github.com/hafnium49/SO-Duck/pull/55) | BUILD_PLAN §11: check the parity table against the program as it is | `28b49a9` | 12-11 16:17 | 3 | +20 −18 |
| [#57](https://github.com/hafnium49/SO-Duck/pull/57) | Keep the cube when a pickup stops just after its grasp | `9e63413` | 12-11 16:18 | 4 | +53 −16 |
| [#56](https://github.com/hafnium49/SO-Duck/pull/56) | Roadmap: the builder's items of 2026-12-11 marked done, each with its branch | `df3a296` | 12-11 16:20 | 3 | +22 −22 |
| [#58](https://github.com/hafnium49/SO-Duck/pull/58) | README: lead with the current design's render | `a0ac58c` | 12-12 05:04 | 4 | +25 −12 |

### 2026-12-12 to 12-16 - The three parts reshaped, and the first strength check

Pull requests #59 and #61 made the wrist and forearm stiffer at nearly the same weight, and #60 compared the old and new wrist. #62 then checked the mount's strength for the first time and found that in simulation a fall could crack it: factor 0.37 on the fine mesh, 0.53 after rounding three corners. #64 added a third printed wall and reached 0.72, at 75.1 g instead of 60.4 g. The limit was then the robot's balance, since one stored walking motion ended 0.01 mm above its 5 mm margin.

| PR | What it did | Landed in `main` as | Landed (JST) | Files | Lines |
| --- | --- | --- | --- | ---: | ---: |
| [#59](https://github.com/hafnium49/SO-Duck/pull/59) | Taper the wrist bridge into the SO-101 servo seat | `15d2ebc` (one commit; PR closed) | 12-13 14:42 | 21 | +256 −221 |
| [#60](https://github.com/hafnium49/SO-Duck/pull/60) | Compare neck print profiles and straight versus tapered wrist geometry | `fd12d71` (one commit; PR closed) | 12-13 14:42 | 13 | +555 −10 |
| [#61](https://github.com/hafnium49/SO-Duck/pull/61) | Extend the forearm plates to the roll servo seat at nearly unchanged print weight | `7fb2169` (one commit; PR closed) | 12-13 14:42 | 24 | +329 −229 |
| [#62](https://github.com/hafnium49/SO-Duck/pull/62) | Check the neck mount's strength and round its three most stressed corners | `513e59a` | 12-14 14:02 | 14 | +647 −34 |
| [#63](https://github.com/hafnium49/SO-Duck/pull/63) | Roadmap through #62, and the accuracy budget rerun with the revised parts | `b37631f` | 12-14 15:57 | 14 | +3,990 −3,961 |
| [#64](https://github.com/hafnium49/SO-Duck/pull/64) | Strengthen the neck socket mount for falls (0.53 to 0.72), within the weight the walking motions allow | `b72f419` | 12-16 05:31 | 42 | +4,216 −4,111 |

### 2026-12-16 to 12-18 - Physical Engineering: the program made stricter

Pull request #66 set a work order for Physical Engineering, a plugin for an AI coding assistant that traces and checks engineering inputs. Its first series, #67 to #74, went through the program for ways to move the arm on bad data. The arm now stops in the same cycle when a servo or the IMU goes silent, the gripper is included in the torque limit after a fall, and an arm-only mode exists for stage 2. #73 and #74 found that the electronics' weight broke the 5 mm support margin on some motions and corrected six of them. #75 put mount strength and stance first.

| PR | What it did | Landed in `main` as | Landed (JST) | Files | Lines |
| --- | --- | --- | --- | ---: | ---: |
| [#65](https://github.com/hafnium49/SO-Duck/pull/65) | Compare PR #64 neck-mount density against original SO-101 parts | `46c0375` (one commit; PR closed) | 12-17 18:02 | 3 | +49 −1 |
| [#66](https://github.com/hafnium49/SO-Duck/pull/66) | Use Codex Physical Engineering to advance the SO-Duck build | `27ac004` (one commit; PR closed) | 12-17 18:02 | 3 | +29 −1 |
| [#67](https://github.com/hafnium49/SO-Duck/pull/67) | Validate saved calibration before live control | `fe122e0`, `0794d46`; merge `48dd29a` | 12-17 18:02 | 9 | +169 −28 |
| [#68](https://github.com/hafnium49/SO-Duck/pull/68) | Reject wrist steps through the interference band | `529572f` (through #67) | 12-17 17:32 | 8 | +82 −42 |
| [#69](https://github.com/hafnium49/SO-Duck/pull/69) | Isolate stage 2 to the seven arm servos | `1e22425` (through #67) | 12-17 17:32 | 12 | +211 −48 |
| [#70](https://github.com/hafnium49/SO-Duck/pull/70) | Stop stored and free arm motion on lost feedback | `f7b4eb8` (through #67) | 12-17 17:32 | 5 | +80 −15 |
| [#71](https://github.com/hafnium49/SO-Duck/pull/71) | Apply the fall limit to the gripper as well as the six axes | `eaa4215` (through #67) | 12-17 17:32 | 9 | +1,241 −1,234 |
| [#72](https://github.com/hafnium49/SO-Duck/pull/72) | Record current and voltage per ID and probe the longer read | `afcd693`, `2f41378` (through #67) | 12-17 17:31 | 16 | +159 −71 |
| [#73](https://github.com/hafnium49/SO-Duck/pull/73) | Recheck installed equipment over the full motion export | `61c87ae` (through #67) | 12-17 17:31 | 13 | +237 −62 |
| [#74](https://github.com/hafnium49/SO-Duck/pull/74) | Keep stored reaches and park above 5 mm across seven equipment layouts | `e5fb14d` (through #67) | 12-17 17:28 | 26 | +808 −140 |
| [#75](https://github.com/hafnium49/SO-Duck/pull/75) | Prioritize neck mount strength and walking stance in the SO-Duck roadmap | `99b7ca6` | 12-18 17:36 | 5 | +78 −57 |

### 2026-12-18 to 12-21 - Seven offline reviews in two stacks

Fifteen pull requests landed on December 21. One stack reviewed stance, wiring, assembly, faults, parts and the bring-up stages. The other looked for a mount that passes both strength and balance, first by thicker walls, then by local solid zones, then with masses from a slicer. It also corrected two faults of its own method: print files up to 0.114 mm off the CAD surface (#88), and a fall screen that looked at 40 moments of each fall instead of the whole history (#90).

| PR | What it did | Landed in `main` as | Landed (JST) | Files | Lines |
| --- | --- | --- | --- | ---: | ---: |
| [#76](https://github.com/hafnium49/SO-Duck/pull/76) | Compare neck mount reinforcement profiles with fall loads and seven support layouts | `5bad773` | 12-21 14:47 | 9 | +663 −16 |
| [#82](https://github.com/hafnium49/SO-Duck/pull/82) | Model local neck reinforcement and verify twelve profiles against both targets | `5588971` | 12-21 14:49 | 11 | +834 −56 |
| [#84](https://github.com/hafnium49/SO-Duck/pull/84) | Record evidence and remaining gates for all seven roadmap items | `7d46bcd` | 12-21 14:49 | 3 | +19 −15 |
| [#85](https://github.com/hafnium49/SO-Duck/pull/85) | Check sliced mount and link masses against every installed target and path | `e9c5ece` | 12-21 14:49 | 9 | +688 −17 |
| [#86](https://github.com/hafnium49/SO-Duck/pull/86) | Test sliced reinforcement in falls from the exported walking hub and historical postures | `f94f8d5` | 12-21 14:50 | 10 | +719 −47 |
| [#87](https://github.com/hafnium49/SO-Duck/pull/87) | Bound neck screw shear with frictionless socket bearing over complete fall traces | `5859c11` | 12-21 14:50 | 9 | +340 −16 |
| [#88](https://github.com/hafnium49/SO-Duck/pull/88) | Correct STL deflection for all three printed parts and verify against STEP | `d48dc46` | 12-21 14:50 | 20 | +836 −334 |
| [#89](https://github.com/hafnium49/SO-Duck/pull/89) | Retain all 85 targets with localized reinforcement on both sides of the shelf | `aded25a` | 12-21 14:50 | 9 | +822 −28 |
| [#90](https://github.com/hafnium49/SO-Duck/pull/90) | Check peak neck stress against every simulated fall load using the convex hull | `c61f194` | 12-21 14:50 | 12 | +414 −51 |
| [#77](https://github.com/hafnium49/SO-Duck/pull/77) | Check the walking transition against the shipped stances and simulated bus | `d7970fd` | 12-21 14:47 | 6 | +133 −10 |
| [#78](https://github.com/hafnium49/SO-Duck/pull/78) | Check the 17-servo harness against independent simulated reads and writes | `f6de08d` | 12-21 14:50 | 5 | +154 −9 |
| [#79](https://github.com/hafnium49/SO-Duck/pull/79) | Check installation clearances and correct the Pi placement limit | `298c7a8` | 12-21 14:50 | 9 | +142 −50 |
| [#80](https://github.com/hafnium49/SO-Duck/pull/80) | Reject stale gamepad recovery and preserve parked terminal shutdown | `92decd2` | 12-21 14:51 | 7 | +117 −16 |
| [#81](https://github.com/hafnium49/SO-Duck/pull/81) | Reconcile fabrication profiles, assembly hardware and cable requirements | `bbdc34a` | 12-21 14:51 | 7 | +95 −19 |
| [#83](https://github.com/hafnium49/SO-Duck/pull/83) | Audit six bring-up stages against the simulated bus and exported motions | `72a9335` | 12-21 14:51 | 6 | +126 −12 |

### 2026-12-21 to 12-23 - The Duck's check hardened, and the plan put in one file

Pull requests #91, #92, #94, #96, #98 and #99 fixed ways in which the optional check of the original Duck could report success on incomplete data or lose a backup. #93 and #95 tested the best mount candidates against small weight errors and a second stiffness model, which left none qualified. #97 saved a handoff with a check of its own. #102 closed the period: all open work is in one file, 20 items, and the build no longer waits for a check of the Duck before the conversion. The repository names three things lost without that check, none of them a safety check: a walk of the original Duck to compare with, a copy of its card if the card breaks during the conversion, and early notice if the Duck differs from upstream's design, which would now show only after the parts are bought.

| PR | What it did | Landed in `main` as | Landed (JST) | Files | Lines |
| --- | --- | --- | --- | ---: | ---: |
| [#91](https://github.com/hafnium49/SO-Duck/pull/91) | Stop the baseline sequence when the original Duck reads are incomplete | `0cdfb9c` | 12-22 10:20 | 7 | +160 −25 |
| [#92](https://github.com/hafnium49/SO-Duck/pull/92) | Preserve baseline backups during dry runs and incomplete transfers | `5a95c12` | 12-22 10:21 | 5 | +124 −26 |
| [#94](https://github.com/hafnium49/SO-Duck/pull/94) | Distinguish a fresh walk record from a successful backup | `eb1e630` | 12-22 10:21 | 6 | +118 −23 |
| [#93](https://github.com/hafnium49/SO-Duck/pull/93) | Check independent mass variation on all three prints against targets and paths | `45b1fff` | 12-22 10:22 | 8 | +398 −14 |
| [#95](https://github.com/hafnium49/SO-Duck/pull/95) | Test print profiles against support, neck impacts and link stiffness | `23be44e` | 12-22 10:53 | 10 | +854 −28 |
| [#96](https://github.com/hafnium49/SO-Duck/pull/96) | Report an unconfirmed shutdown after baseline backup | `87b3686` | 12-22 11:14 | 5 | +38 −16 |
| [#97](https://github.com/hafnium49/SO-Duck/pull/97) | Save the SO-Duck roadmap handoff and evidence checks for Claude Code | `d1d006b` | 12-22 14:07 | 18 | +350 −74 |
| [#98](https://github.com/hafnium49/SO-Duck/pull/98) | Record the Duck's stored calibration and reject an empty walk record | `6896fe9` | 12-23 11:34 | 9 | +167 −68 |
| [#99](https://github.com/hafnium49/SO-Duck/pull/99) | Keep the evidence and give the right switch-off order when the sitting fails | `c69501c` | 12-23 12:02 | 6 | +174 −58 |
| [#100](https://github.com/hafnium49/SO-Duck/pull/100) | Keep the study's CSV files byte for byte so they stop showing as changed | `7c07a5a` | 12-23 12:02 | 6 | +25 −15 |
| [#101](https://github.com/hafnium49/SO-Duck/pull/101) | Count only finished reviews, check every local link, and set up CAD on ARM | `23aea4a` | 12-23 12:05 | 9 | +102 −44 |
| [#102](https://github.com/hafnium49/SO-Duck/pull/102) | One roadmap: 20 items left before the SO-Duck is ready to build, none for the owner | `96ac6f1` | 12-23 16:49 | 32 | +578 −342 |

## Technical Achievements

Grouped by what the project can now do. Each subsection says what kind of evidence it rests on.

### From six designs to one arm (CAD and simulation)

The current arm is the last of six designs tried against the same 96 targets. The counts below are each design's own, with the gap between legs and trunk applied except where noted.

| Design | Landed | Forward, of 64 | Broad, of 32 | Total | Why it was left |
| --- | --- | ---: | ---: | ---: | --- |
| Original neck and a new forearm (first study) | 11-22 | 45 | 9 | 54 | Older baseline; no leg gap rule yet |
| The same with a stow cradle, targets reached in any of three stances | #1 | 33 | 10 | 43 | Needs three foot placements for the count |
| Crosswise forearm | #2 | 45 | 12 | 57 | Low coverage; no leg gap rule yet |
| Stock SO-101 on one adapter | #4 | 26 | 3 | 29 | Low coverage; a lower bound, since 30 failed targets were not searched again |
| Six printed parts, forearm roll added | #3 | 64 | 31 | 95 | Six parts; shoulder load above the stock arm's |
| First hollow arm, three parts | #5 | 62 | 31 | 93 | Display meshes only; shoulder load above the stock arm's |
| **Today's hollow arm, reached** | #6 on | 64 | 27 | **91** | |
| **Today's hollow arm, covered** | #7 on | 58 | 27 | **85** | |

The load limit is what separates 91 from 85. The stock SO-101 asks at most 0.864 N m of its shoulder servo empty and 1.267 N m with 100 g. The first hollow arm asked 1.17 and 1.63 N m. Today's worst covered target asks 0.850 and 1.148 N m.

### Three printed parts (CAD)

Seven changes of shape or print setting since #7 kept 85 targets covered and made each part turn less under load. A seat that turns less means a gripper that sags less. "Turn" is degrees of servo seat rotation under 1 N m, about the worst axis.

| Part | #7, 11-30 | #9, 12-03 | #12, 12-04 | #59 and #61, 12-13 | #62, 12-14 | At the cut (#64) | Stock SO-101 links |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Neck socket mount | 31.3 g, 4.52° | 60.6 g, 0.386° | same | 60.5 g, 0.385° (#48) | 60.4 g, 0.370° | **75.1 g, 0.259°** | 0.195° to 0.257° |
| Elbow to forearm roll | 38.5 g, 2.04° | 46.2 g, 0.485° | 48.0 g, 0.451° | 47.8 g, 0.417° | same | **47.8 g, 0.417°** | 0.195° to 0.257° |
| Forearm roll to wrist | 24.6 g, 0.80° | 27.8 g, 0.331° | same | 28.0 g, 0.223° | same | **28.0 g, 0.223°** | 0.195° to 0.257° |

Masses are estimates from a wall and infill rule that reproduces the six stock parts within 4 g each. They matter: the 85 holds only until the two links together weigh about 8 g more than this, or the mount about 30 g more. The whole robot weighs 2.168 kg in the model, against 2.107 kg for the stock Duck's model. Sources: [hollow/README.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/hollow/README.md), [hollow/stiffness.csv](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/hollow/stiffness.csv), and the descriptions of #7 and #9.

### The search for a mount that survives a fall (simulation)

No tested print setting passes everything. The target is a factor of 1.0 across the layers in default falls while keeping 5 mm of support margin in seven equipment layouts. The studies below changed the question step by step, and the last one left no candidate.

| Study | Candidates | Passed that study's own checks | What stopped the rest, or the best |
| --- | ---: | ---: | --- |
| #76, thicker walls and denser infill | 7 | 0 | Best factor 0.97 |
| #82, solid zones inside the mount, CAD weights | 12 | 4 | Balance at target 75 or on a stored path, or the factor |
| #85, the same with sliced weights, balance only | 10 | 3 | Shoulder load at target 65 and balance at target 90 with cables; balance at target 75; one motion's balance |
| #86, sliced weights in falls | 11 | 0 | Best factor 0.93 among those keeping targets and paths |
| #89, solid bands at both sides of the shelf | 9 | 3 clearly, 1 undecided | Balance at target 75, or the factor |
| #90, six of those over the whole fall history | 6 | 3 | One missed by 0.0007 (factor 0.99929) |
| #93, those three with each part 0.5 g off | 3 | 1 | At 1 g off, none |
| #95, seven pairs of mount infill and link setting, 1 g off, nominal falls | 7 | 1 (17-caps2) | It fails the second stiffness model: 0.777 mm against 0.71 mm |

The 8 settings that passed a study whose checks included the default falls (4 in #82, 3 in #90, 1 in #95; the 3 in #89 are the same as in #90) all yield in the stiffer falls, with factors between 0.39 and 0.46. The neck screws need at least 1.87 to 1.92 times their allowance in default falls in the seven profiles of #95, even when the socket's faces take part of the load. Those falls start with the arm parked or reaching. In default falls from the walking hub the same lower bound was 0.81 to 0.85 (#87), which leaves that case undecided. The 75.1 g mount therefore stays the reference for the design, not a part cleared for printing. Sources: [hollow/MOUNT_PROFILES.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/hollow/MOUNT_PROFILES.md), [hollow/LOCAL_CORE.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/hollow/LOCAL_CORE.md), [hollow/PRINT_REPLAY.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/hollow/PRINT_REPLAY.md), [hollow/PRINT_STRENGTH.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/hollow/PRINT_STRENGTH.md), [hollow/SHELF_BANDS.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/hollow/SHELF_BANDS.md), [hollow/FALL_HISTORY.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/hollow/FALL_HISTORY.md), [hollow/PRINT_VARIATION.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/hollow/PRINT_VARIATION.md), [hollow/LINK_PROFILES.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/hollow/LINK_PROFILES.md), [hollow/SOCKET_LOADS.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/hollow/SOCKET_LOADS.md).

### The robot's program (code, on a simulated bus)

The program in `robot/` runs 17 servos beside upstream's walking script without changing a file of upstream's. It has been tested against simulated servos, a simulated gamepad and upstream's real program, never against hardware. One gap for walking is still open (W5 and B14 in the roadmap): if the IMU dies while the robot walks, the policy pauses and the legs hold, and whether the robot then stays up is not known. The Duck's IMU has already failed twice ([DESIGN.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/DESIGN.md), section 5).

| Capability | What it does | Where |
| --- | --- | --- |
| Bus and hardware layer | Reads 17 servos in one request and names any that does not answer | `soduck/bus.py`, `soduck/hwi.py`, #19 |
| Modes | Idle, Walk, Arm and Park for two stances, with a way back from each stopped motion | `soduck/modes.py`, #19, #25, #38 |
| Free arm control | The sticks move the gripper; a guard checks each step for contact, balance and load | `soduck/guard.py`, `soduck/arm.py`, #21, #25 |
| Stored motions | Plays the searched paths at up to 30°/s per joint, without dead stops | `soduck/motions.py`, `data/motions.json`, #26, #74 |
| Watches | Stops on battery, heat, saturation, lag, silent servos, a dead IMU, a lost gamepad and a fall | `soduck/watches.py`, `soduck/controller.py`, #19, #29, #31, #70, #71, #80 |
| Stage 2 bench mode | Moves the arm alone with the legs fixed, on 27 checked paths | `soduck/bench.py`, #69 |
| Walking fork | Adds one file to upstream's runtime at `c1876c5`; leg goals match upstream's within half a servo step | `soduck/walk.py`, `fork/`, #27 |
| Upkeep | Counts walked hours and says when an inspection is due | `soduck/upkeep.py`, #50 |

### Stored motions and the arm guard (simulation)

The search gives the robot a checked path to each stored posture instead of a list of end poses. At the study's stance 78 targets are stored, with overhead, park and the pickup; at the walking stance 75, with overhead and park. The 78 are the 85 covered targets less seven (3, 12, 63, 81, 83, 91 and 95), which have no posture at this stance that passes every rule of this search, such as 5 mm between the arm's own bodies and a checked path. Four of them (3, 12, 81 and 83) are stored at the walking stance. The walking set cannot be used as it is: upstream's standing pose is outside the stance's limits. After #74 changed six motions, 41,294 stored samples and 51,310 rounded playback samples pass in each of seven equipment layouts, with a smallest margin of 5.119 mm. The guard for free control accepted no unsafe posture among 5,000 random and 1,000 boundary ones; the nearest boundary posture it accepted was 5.30 mm clear. Sources: [spikes/stored_motions/REPORT.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/spikes/stored_motions/REPORT.md), [spikes/handoff/REPORT.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/spikes/handoff/REPORT.md), [spikes/ik_guard/REPORT.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/spikes/ik_guard/REPORT.md).

### Answers from the design experiments (simulation, CAD and reading)

| Question | Answer | Source |
| --- | --- | --- |
| Can one bus serve 17 servos at 50 Hz? | Yes in the model, 10 ms of 20 ms, if each servo's return delay is set to its minimum. At a 500 µs delay a loop takes 26 ms | [spikes/bus_timing/REPORT.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/spikes/bus_timing/REPORT.md) |
| Does the mount fit through the body shell? | Yes, with 1.0 mm a side since the trim of #48. The arm goes on last | [spikes/mount_access/REPORT.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/spikes/mount_access/REPORT.md) |
| Where does the arm's cable go? | In front of the mount and down through the roof opening, 111 mm, without a cut | [spikes/mount_access/REPORT.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/spikes/mount_access/REPORT.md) |
| How far off is the gripper? | Pickup: 84.9 mm worst case uncorrected, 30.3 mm corrected, 9.3 mm if the feet are also placed to 1 mm and 0.5° and no backlash is left. The grip forgives 9.8 mm sideways and the corrected error there can be 24.6 mm, so the correction alone does not make the pickup reliable. At the worst covered target, 66: 119.7 mm uncorrected, 42.8 mm corrected | [spikes/accuracy/REPORT.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/spikes/accuracy/REPORT.md) |
| What should the arm do in a fall? | Hold at a lowered torque. Going limp gave the largest gear load in 7 of 8 default falls. Each option puts several times the stall torque through the gears | [spikes/falls/REPORT.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/spikes/falls/REPORT.md) |
| Does the Duck still walk with the arm on? | Only in some arm postures, with upstream's policy and the arm modelled as rigid. All figures are from simulation, with the arm as it was on December 4 and 7. In 20 s the stock Duck goes 1.91 m. With the arm parked it goes 0.02 m, and falls backward while standing if the IMU is dead. With the arm's weight low over the old head position it goes 1.74 m, with 1.26 m of sideways drift against 0.37 m. With the arm overhead it falls | [DESIGN.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/DESIGN.md), section 5 |
| How much current does walking take? | In simulation, 8.6 A for the legs: the mean of the worst command, and an upper bound on the average drawn from the battery. The motor current peaks at 17.4 A. 14.9 A for the whole budget | [WIRING.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/WIRING.md) |
| Where may hands, sling and tether go? | Sides over the centre of mass to carry; a sling at 60°; a tether from the tail | [spikes/handling/REPORT.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/spikes/handling/REPORT.md) |

### Faults found in the project's own checks and code

The table lists 18 faults that mattered, with what each had hidden. Several had passed the checks of their day.

| Fault | What it hid | Found and fixed in |
| --- | --- | --- |
| The replay tested only shins and feet against the trunk | A hip link or thigh cut the shell in 33 of 96 "passing" postures | #3 |
| Custom parts were weighed as solid plastic, stock ones as printed | A shoulder load that only looked too high, and half-size servo seats chosen because of it | #7 |
| The program's first part read the leg offsets under the wrong name | The robot's own leg calibration would have been dropped | #25 |
| Temperature and torque limits never reached the watches | Two safety watches that watched nothing | #29 |
| The first guard check missed meshes that touch | A distance of exactly 0 counted as clear | #35 |
| A pickup stopped after the grasp was placed on the wrong segment | The jaw would reopen and drop the cube | #57, found by the automated reviewer on #56 |
| Saved calibration was not checked before the bus opened | Invalid calibration could reach a live start | #67 |
| The electronics' weight was missing from the exported motions' check | 25 samples below 5 mm in the planned layout; six motions had to change | #73, #74 |
| A stale button release could restore a lost gamepad link | Motion could resume on old input | #80 |
| Print files were compared with a mesh made the same way | All 3 parts were off by more than 0.05 mm, up to 0.114 mm | #88 |
| The fall screen kept 40 moments per fall | A peak force outside those 40 would be missed | #90 |
| A failed servo probe still reported success | The check of the Duck would go on to the walk with incomplete data | #91 |
| A dry run overwrote an existing card image | A lost backup | #92 |
| Mass cases were keyed to six digits | Two mass changes that agree to six digits would share results: 63 cases kept of 119 in the new test. No saved run used such a pair | #93 |
| Both shutdown commands could fail and the script still said "switch off" | Power cut on a running Pi | #96 |
| An empty walk record passed the Duck's check | A walk that never left pause would have been kept as a valid record | #98 |
| One unreadable file discarded the whole fallback archive | A lost backup | #99 |
| The count of finished reviews also took a row marked "not started" | "Seven of seven" could not have come out lower. The seven rows still count after the fix | #101 |

## Branch Activity

The 101 branches fall into three groups: `main`; 94 branches merged into it; and 6 that landed as single commits. The 353 commits reachable from the 101 tips also include each of the 102 pull requests' head commits, so no pull request holds a commit outside these branches.

### Local Branches

The repository was read from a fresh clone, so "local" here means every branch on GitHub at the cut. "CI at the tip" is passed runs over all runs for that commit. The 101 tips are 94 different commits with 1278 runs, and none of those runs failed.

| Branch | Tip | Tip time (JST) | PR | Commits not in `main` | State at the cut | CI at the tip |
| --- | --- | --- | --- | ---: | --- | ---: |
| `main` | `96ac6f1` | 12-23 16:49 | – | 0 | the trunk | 5/5 |
| `design/centered-elbow-stow` | `8fa4e81` | 12-04 14:38 | #1 | 0 | merged | 10/10 |
| `design/crosswise-forearm` | `55931c0` | 11-22 21:30 | #2 | 0 | merged | 7/7 |
| `design/grasp-coverage` | `836d6e9` | 11-25 14:21 | #3 | 0 | merged | 8/8 |
| `design/stock-so101-neck` | `ee3cd13` | 12-04 14:56 | #4 | 0 | merged | 11/11 |
| `design/symmetric-neck-mount` | `cf6e88f` | 11-25 15:16 | #5 | 0 | merged | 9/9 |
| `design/buildable-hollow-arm` | `92c83ae` | 11-27 15:40 | #6 | 0 | merged | 9/9 |
| `design/full-servo-seats` | `ce5fb2e` | 11-30 10:28 | #7 | 0 | merged | 9/9 |
| `design/margin-and-wording` | `c4d8bef` | 11-30 15:55 | #8 | 0 | merged | 9/9 |
| `design/stock-like-sections` | `b434298` | 12-02 17:28 | #9 | 0 | merged | 9/9 |
| `houston/precision-benchmark-landscape-20261203` | `af2b563` | 12-04 14:15 | #10 | 0 | merged | 9/9 |
| `houston/reuse-stock-servo-interfaces-20261204` | `1467855` | 12-04 05:12 | #11 | 0 | merged | 9/9 |
| `design/forearm-slabs` | `11b6eab` | 12-04 13:09 | #12 | 0 | merged | 9/9 |
| `design/ready-to-build` | `afdefe3` | 12-04 16:54 | #13 | 0 | merged | 11/11 |
| `fix/review-findings-20261207` | `9158606` | 12-07 11:31 | #14 | 0 | merged | 12/12 |
| `plan/build-list` | `afaabfb` | 12-07 15:05 | #15 | 0 | merged | 11/11 |
| `plan/bringup-checklist` | `2d1cfdc` | 12-07 16:36 | #16 | 0 | merged | 15/15 |
| `houston/align-tethered-walk-carry-pose` | `0d27b01` | 12-10 13:44 | #17 | 7 | landed as `ada3760` | 13/13 |
| `spikes/bus-timing-mount-access` | `2bd4527` | 12-08 09:49 | #18 | 0 | merged | 15/15 |
| `robot/program-part1` | `8525cc4` | 12-09 16:46 | #19 | 0 | merged | 13/13 |
| `spikes/accuracy-budget` | `04057c6` | 12-09 10:46 | #20 | 0 | merged | 11/11 |
| `spikes/ik-guard` | `281580a` | 12-09 10:48 | #21 | 0 | merged | 11/11 |
| `spikes/cables` | `eab5839` | 12-09 10:50 | #22 | 0 | merged | 11/11 |
| `spikes/wiring` | `d287fd0` | 12-09 10:51 | #23 | 0 | merged | 11/11 |
| `spikes/handoff` | `c275517` | 12-09 10:52 | #24 | 0 | merged | 11/11 |
| `robot/program-part2` | `3f91115` | 12-09 16:50 | #25 | 0 | merged | 13/13 |
| `spikes/stored-motions` | `5db91d0` | 12-10 14:03 | #26 | 0 | merged | 13/13 |
| `robot/program-part3` | `e02ec09` | 12-09 16:51 | #27 | 0 | merged | 13/13 |
| `robot/servo-tools` | `4390f96` | 12-09 16:52 | #28 | 0 | merged | 13/13 |
| `robot/saturation` | `665745f` | 12-09 16:53 | #29 | 0 | merged | 13/13 |
| `spikes/falls` | `8b8c771` | 12-09 12:22 | #30 | 0 | merged | 11/11 |
| `robot/fall-watch` | `21011b0` | 12-09 16:54 | #31 | 0 | merged | 13/13 |
| `spikes/checklist` | `81d126d` | 12-09 13:04 | #32 | 0 | merged | 11/11 |
| `plan/saturation-stop` | `ab7194e` | 12-09 13:06 | #33 | 0 | merged | 11/11 |
| `hollow/floor-template` | `7baa4eb` | 12-09 13:18 | #34 | 0 | merged | 11/11 |
| `ci/guard-check` | `430a5ee` | 12-09 13:51 | #35 | 0 | merged | 11/11 |
| `docs/build-guide` | `afcd758` | 12-09 14:47 | #36 | 0 | merged | 11/11 |
| `docs/conversion` | `3b5d3ac` | 12-09 14:49 | #37 | 0 | merged | 11/11 |
| `spikes/stored-motions-fixes` | `9223de5` | 12-10 13:39 | #38 | 0 | merged | 14/14 |
| `robot/operator-card` | `1916d04` | 12-09 16:56 | #39 | 0 | merged | 13/13 |
| `docs/maintenance` | `08864ed` | 12-09 14:51 | #40 | 0 | merged | 11/11 |
| `docs/handoff-2026-12-09` | `104e3b1` | 12-09 17:47 | #41 | 0 | merged | 13/13 |
| `docs/owner-tasks` | `8d51b0a` | 12-10 09:30 | #42 | 0 | merged | 13/13 |
| `spikes/sitting-commands` | `3187a91` | 12-10 09:48 | #43 | 0 | merged | 13/13 |
| `docs/fewer-owner-tasks` | `02c95b2` | 12-10 11:09 | #44 | 0 | merged | 14/14 |
| `docs/design-people` | `bf2a547` | 12-10 11:33 | #45 | 0 | merged | 13/13 |
| `tools/check-before-merge` | `0ef719d` | 12-11 16:03 | #46 | 0 | merged | 13/13 |
| `spikes/sitting-private-record` | `c42a921` | 12-11 16:04 | #47 | 0 | merged | 13/13 |
| `design/mount-trim` | `35e8433` | 12-11 16:08 | #48 | 0 | merged | 13/13 |
| `spikes/walk-current` | `8d2d3ad` | 12-11 16:10 | #49 | 0 | merged | 13/13 |
| `robot/walked-hours` | `4e9ef05` | 12-11 16:12 | #50 | 0 | merged | 13/13 |
| `robot/rb-brake` | `f3c45b4` | 12-11 16:13 | #51 | 0 | merged | 13/13 |
| `docs/wording-fixes` | `ff10992` | 12-11 16:14 | #52 | 0 | merged | 14/14 |
| `docs/hollow-limits` | `9ba3a31` | 12-11 16:15 | #53 | 0 | merged | 13/13 |
| `docs/ci-times` | `611f17e` | 12-11 16:16 | #54 | 0 | merged | 13/13 |
| `docs/parity-check` | `0becdd3` | 12-11 16:16 | #55 | 0 | merged | 13/13 |
| `docs/roadmap-refresh` | `eeb48d7` | 12-11 16:19 | #56 | 0 | merged | 13/13 |
| `fix/pickup-stop-jaw` | `03231c6` | 12-11 16:17 | #57 | 0 | merged | 13/13 |
| `docs/readme-render` | `8932a77` | 12-11 17:07 | #58 | 0 | merged | 13/13 |
| `design/wrist-seat-taper` | `e6e64ff` | 12-12 17:05 | #59 | 1 | landed as `15d2ebc` | 13/13 |
| `review/neck-wrist-print-study` | `702e28a` | 12-12 18:21 | #60 | 2 | landed as `fd12d71` | 13/13 |
| `design/forearm-seat-stiffness` | `396db7b` | 12-13 10:28 | #61 | 1 | landed as `7fb2169` | 13/13 |
| `claude/project-thread-ht4xqx` | `00d7a2c` | 12-15 23:03 | #62, #63, #64 | 0 | merged | 18/18 |
| `houston/neck-mount-density-20261216` | `3afd1a2` | 12-16 08:10 | #65 | 2 | landed as `46c0375` | 13/13 |
| `houston/physical-engineering-fit-pilot-20261217` | `ad9b5e7` | 12-17 04:01 | #66 | 5 | landed as `27ac004` | 13/13 |
| `fix/calibrated-run` | `0794d46` | 12-17 17:30 | #67 | 0 | merged | 52/52 |
| `fix/guard-step` | `0794d46` | 12-17 17:30 | #68 | 0 | merged | 52/52 |
| `fix/arm-bench` | `0794d46` | 12-17 17:30 | #69 | 0 | merged | 52/52 |
| `fix/feedback-stop` | `0794d46` | 12-17 17:30 | #70 | 0 | merged | 52/52 |
| `fix/fall-gripper` | `2f41378` | 12-17 17:30 | #71 | 0 | merged | 26/26 |
| `fix/record-electrical` | `2f41378` | 12-17 17:30 | #72 | 0 | merged | 26/26 |
| `fix/installed-support` | `e5fb14d` | 12-17 16:36 | #73 | 0 | merged | 26/26 |
| `fix/support-envelope` | `e5fb14d` | 12-17 16:36 | #74 | 0 | merged | 26/26 |
| `docs/physical-engineering-roadmap` | `5f7e13f` | 12-18 15:25 | #75 | 0 | merged | 13/13 |
| `engineering/neck-balance` | `26bf1cc` | 12-21 10:26 | #76 | 0 | merged | 18/18 |
| `engineering/stance-check` | `4ad9fa2` | 12-21 10:03 | #77 | 0 | merged | 18/18 |
| `engineering/wiring-map` | `47a00f3` | 12-21 10:09 | #78 | 0 | merged | 18/18 |
| `engineering/assembly-check` | `8f9341e` | 12-21 10:14 | #79 | 0 | merged | 18/18 |
| `engineering/fault-review` | `c7e2d28` | 12-21 10:17 | #80 | 0 | merged | 18/18 |
| `engineering/parts-check` | `f5fc548` | 12-21 10:33 | #81 | 0 | merged | 18/18 |
| `engineering/local-neck-core` | `3df2c44` | 12-21 10:36 | #82 | 0 | merged | 18/18 |
| `engineering/stage-review` | `f5fc548` | 12-21 10:33 | #83 | 0 | merged | 18/18 |
| `engineering/roadmap-evidence` | `4bc3562` | 12-21 11:22 | #84 | 0 | merged | 18/18 |
| `engineering/sliced-neck` | `543e85b` | 12-21 11:38 | #85 | 0 | merged | 18/18 |
| `engineering/carry-falls` | `3c384a9` | 12-21 11:39 | #86 | 0 | merged | 18/18 |
| `engineering/socket-bearing` | `91cdf9a` | 12-21 12:02 | #87 | 0 | merged | 18/18 |
| `engineering/forearm-mesh` | `65cf71f` | 12-21 12:47 | #88 | 0 | merged | 18/18 |
| `engineering/shelf-bands` | `d8391e7` | 12-21 13:01 | #89 | 0 | merged | 18/18 |
| `engineering/fall-history` | `d8391e7` | 12-21 13:01 | #90 | 0 | merged | 18/18 |
| `engineering/baseline-reads` | `6a99f0d` | 12-22 09:48 | #91 | 0 | merged | 13/13 |
| `engineering/baseline-backup` | `c1c11a6` | 12-22 09:50 | #92 | 0 | merged | 13/13 |
| `engineering/print-variation` | `28dbccc` | 12-22 09:53 | #93 | 0 | merged | 13/13 |
| `engineering/walk-record` | `b633561` | 12-22 09:51 | #94 | 0 | merged | 13/13 |
| `engineering/print-support` | `b22557c` | 12-22 09:54 | #95 | 0 | merged | 13/13 |
| `engineering/shutdown-status` | `53c3e8b` | 12-22 10:54 | #96 | 0 | merged | 13/13 |
| `engineering/claude-handoff` | `86f8640` | 12-22 11:32 | #97 | 0 | merged | 13/13 |
| `fix/baseline-record` | `f226837` | 12-22 17:41 | #98 | 0 | merged | 13/13 |
| `fix/sitting-failures` | `eee3dc1` | 12-23 11:35 | #99 | 0 | merged | 13/13 |
| `fix/csv-line-endings` | `bc78248` | 12-23 11:36 | #100 | 0 | merged | 13/13 |
| `fix/handoff-checks` | `45ce784` | 12-23 11:36 | #101 | 0 | merged | 14/14 |
| `claude/project-thread-c1g0uz` | `70c8d0d` | 12-23 16:42 | #102 | 0 | merged | 13/13 |

**The six branches outside `main`.** They hold 17 commits that `main` does not contain. Each change is in `main` in another form.

| Branch | Commits | Landed as | How the landed version differs |
| --- | ---: | --- | --- |
| `houston/align-tethered-walk-carry-pose` (#17) | 7 | `ada3760` | Same subject in one commit; HANDOFF kept `main`'s text where both had changed it |
| `design/wrist-seat-taper` (#59) | 1 | `15d2ebc` | Identical files |
| `review/neck-wrist-print-study` (#60) | 2, one of them #59's | `fd12d71` | Identical files |
| `design/forearm-seat-stiffness` (#61) | 1 | `7fb2169` | Rebuilt on top of #59 and #60, with the generated files made again |
| `houston/neck-mount-density-20261216` (#65) | 2 | `46c0375` | Same report in one commit |
| `houston/physical-engineering-fit-pilot-20261217` (#66) | 5 | `27ac004` | The work order was extended by 15 lines and shortened by 8 before landing |

**Branches that share a tip.** Five groups of stacked branches ended on the same commit after their stack was merged: `engineering/fall-history` and `shelf-bands`; `engineering/parts-check` and `stage-review`; `fix/arm-bench`, `calibrated-run`, `feedback-stop` and `guard-step`; `fix/fall-gripper` and `record-electrical`; `fix/installed-support` and `support-envelope`. The 101 branches therefore have 94 different tips.

**Work under way at the cut.** The 20 open items had been handed to three parallel sessions: printed parts (B1 to B3), design gaps (B4 to B11, B15) and walking (W1 to W6, B13, B14). By the roadmap, 12 of the 20 could be started at the cut, one of them only for stage 1, and 8 waited for others. None of the three had pushed a branch by the cut, so nothing of theirs is counted or described here.

### Tags

No tags and no releases exist.

### Worktree and Plant Context

This report was made in the cloud from GitHub. It could not see the following, and makes no claim about it.

| Place | What it may hold | Treatment here |
| --- | --- | --- |
| The owner's PCs | Branches, worktrees, stashes and files never pushed | Unknown. [HANDOFF.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/HANDOFF.md) names a work area with sliced files and shape experiments that is only there, and says nothing merged depends on it |
| Sessions running at the cut | Unpushed work on the 20 items | Named above, not counted |
| The owner's private walking repository | Policies, training and walking results | Not read. Only what SO-Duck already says in public is used |
| The Duck itself | Its real settings, wiring and condition | No access. What the design states comes from the owner's records and earlier read-only checks |

## Commit Statistics

### Commits by kind

| Kind | On `main` | Only on other branches | Total |
| --- | ---: | ---: | ---: |
| Merge commits | 140 | 1 | 141 |
| Other commits | 196 | 16 | 212 |
| Total | 336 | 17 | 353 |

Of the 353, 350 were made under the owner's account and 3 under the name Codex. Many commits were written with an AI assistant; 218 of the 336 on `main` name one in their message.

### Commits by day (JST)

| Day | All | On `main` | Merges | Main events |
| --- | ---: | ---: | ---: | --- |
| 11-22 | 9 | 9 | 0 | Study published; first three arm designs |
| 11-23 | 1 | 1 | 0 | Stock SO-101 on one adapter |
| 11-24 | 6 | 6 | 0 | First hollow arm |
| 11-25 | 18 | 18 | 5 | Leg gap rule; #2, #3 and #5 land |
| 11-26 | 9 | 9 | 0 | Printable parts drawn |
| 11-27 | 7 | 7 | 1 | #6 lands; full seats restored |
| 11-30 | 4 | 4 | 2 | #7 and #8 land |
| 12-01 | 2 | 2 | 0 | Parts redrawn with stock-like sections |
| 12-02 | 1 | 1 | 0 | Collar on the mount |
| 12-03 | 3 | 3 | 1 | #9 lands; benchmark study |
| 12-04 | 17 | 17 | 13 | #1, #4, #10 to #13 land; goal set |
| 12-07 | 12 | 12 | 2 | Build list, #14 and #15 land |
| 12-08 | 13 | 9 | 0 | Experiments and program part 1 |
| 12-09 | 69 | 69 | 39 | Two stacks, 22 PRs, land |
| 12-10 | 33 | 30 | 11 | Stored motions finished; #26, #38, #41 to #45 land |
| 12-11 | 41 | 41 | 25 | #17 and #46 to #57 land |
| 12-12 | 3 | 1 | 1 | #58 lands; wrist and neck study |
| 12-13 | 5 | 4 | 0 | #59 to #61 land; first strength check |
| 12-14 | 5 | 5 | 2 | #62 and #63 land |
| 12-15 | 2 | 2 | 0 | Mount with three walls |
| 12-16 | 3 | 1 | 1 | #64 lands; density report |
| 12-17 | 18 | 13 | 1 | #65 to #74 land |
| 12-18 | 3 | 3 | 1 | #75 lands; mount profiles |
| 12-21 | 36 | 36 | 15 | Seven reviews, #76 to #90, land |
| 12-22 | 20 | 20 | 13 | #91 to #97 land |
| 12-23 | 13 | 13 | 8 | #98 to #102 land |
| **Total** | **353** | **336** | **141** | |

The peak, 69 commits on December 9, is the landing of two stacks: 39 of the 69 are merges.

### Tracked files by folder at the cut

| Folder | Files | Size, MB | Text lines |
| --- | ---: | ---: | ---: |
| `spikes/` | 125 | 8.2 | 23,527 |
| `hollow/` | 124 | 25.6 | 13,700 |
| `robot/` | 57 | 6.2 | 10,815 |
| `archives/` | 31 | 12.9 | 168 |
| `stock/` | 28 | 8.8 | 1,724 |
| `coverage/` | 24 | 8.7 | 1,704 |
| `docs/` | 19 | 0.5 | 4,396 |
| (top level) | 18 | 1.2 | 2,237 |
| `crosswise/` | 17 | 4.4 | 1,177 |
| `search/` | 17 | 0.7 | 3,686 |
| `study/` | 15 | 1.9 | 1,586 |
| `collision/` | 13 | 0.1 | 2,247 |
| `scripts/` | 12 | 0.0 | 988 |
| `stow/` | 12 | 1.9 | 1,243 |
| `.github/` | 9 | 0.0 | 185 |
| `legs/` | 9 | 0.1 | 1,119 |
| `cad/` | 4 | 1.9 | 143 |
| `.claude/` | 2 | 0.0 | 38 |
| `LICENSES/` | 2 | 0.0 | 402 |
| **Total** | **538** | **83.0** | **71,085** |

The four largest folders are large because of meshes, CAD solids and viewers. Text lines count generated data too, such as 13,531 lines of JSON and 7,233 of CSV.

## Documents & Decisions Created

### Documents

The repository holds 74 Markdown documents. All were created in the period. The commit counts are for `main` and leave out merges. The list gives the 52 that belong to the current design, the program and the working rules, then the older ones by group.

| Document | Kind | Created | Last change | Commits | Title |
| --- | --- | --- | --- | ---: | --- |
| `.claude/agents/so-duck-evidence.md` | handoff and rules | 12-22 | 12-22 | 1 | Read-only evidence reviewer for assistants |
| `.claude/skills/so-duck-review/SKILL.md` | handoff and rules | 12-22 | 12-23 | 2 | SO-Duck evidence review |
| `AGENTS.md` | handoff and rules | 12-09 | 12-23 | 8 | For assistants working on this repository |
| `BRINGUP.md` | guide | 12-07 | 12-23 | 24 | The SO-Duck bring-up checklist |
| `BUILD_PLAN.md` | plan | 12-07 | 12-23 | 55 | The SO-Duck build list |
| `CLAUDE.md` | handoff and rules | 12-09 | 12-23 | 3 | Resume SO-Duck |
| `CONVERSION.md` | guide | 12-09 | 12-23 | 14 | Converting an existing Duck into the SO-Duck |
| `DESIGN.md` | plan | 12-04 | 12-23 | 28 | SO-Duck: ready to build |
| `HANDOFF.md` | handoff and rules | 12-04 | 12-23 | 47 | Handoff: getting the SO-Duck ready to build |
| `MAINTENANCE.md` | guide | 12-09 | 12-23 | 9 | Maintenance |
| `OWNER_TASKS.md` | plan | 12-10 | 12-23 | 24 | What the owner does |
| `README.md` | guide | 11-22 | 12-23 | 27 | SO-Duck |
| `ROADMAP.md` | plan | 12-23 | 12-23 | 2 | The SO-Duck roadmap |
| `WIRING.md` | guide | 12-08 | 12-23 | 14 | Wiring and power |
| `docs/PHYSICAL_ENGINEERING_BUILD_WORK_ORDER.md` | plan | 12-17 | 12-23 | 6 | Physical Engineering work order for the SO-Duck build |
| `docs/STAGE_REVIEW.md` | evidence | 12-21 | 12-23 | 5 | Six-stage offline review |
| `docs/precision-manipulation-benchmark-landscape.md` | evidence | 12-03 | 12-10 | 3 | Precision manipulation benchmarks for SO-Duck |
| `docs/superpowers/plans/2026-11-25-buildable-hollow-arm.md` | plan | 11-25 | 11-25 | 1 | Buildable Hollow Arm Implementation Plan |
| `docs/superpowers/specs/2026-11-25-buildable-hollow-arm-design.md` | plan | 11-25 | 11-25 | 3 | Buildable hollow arm for SO-Duck: design |
| `hollow/BUILD.md` | guide | 11-27 | 12-23 | 26 | Building the hollow arm |
| `hollow/FABRICATION.md` | evidence | 12-21 | 12-23 | 3 | Fabrication review of the comparison design |
| `hollow/FALL_HISTORY.md` | evidence | 12-21 | 12-21 | 1 | Peak stress over the full simulated fall history |
| `hollow/LINK_PROFILES.md` | evidence | 12-21 | 12-21 | 1 | Link settings and the neck support margin |
| `hollow/LOCAL_CORE.md` | evidence | 12-21 | 12-21 | 2 | Local reinforcement at the neck |
| `hollow/MOUNT_PROFILES.md` | evidence | 12-18 | 12-21 | 2 | Neck mount strength and static support |
| `hollow/NECK_MOUNT_DENSITY.md` | evidence | 12-17 | 12-17 | 1 | Neck mount: effective print-density check |
| `hollow/NECK_WRIST_REVIEW.md` | evidence | 12-13 | 12-13 | 1 | How the wrist and neck use printed plastic |
| `hollow/PRINT_MESHES.md` | evidence | 12-21 | 12-21 | 1 | Print mesh verification |
| `hollow/PRINT_REPLAY.md` | evidence | 12-21 | 12-21 | 2 | Replaying the sliced arm |
| `hollow/PRINT_STRENGTH.md` | evidence | 12-21 | 12-21 | 3 | Sliced mass and falls from the walking hub |
| `hollow/PRINT_VARIATION.md` | evidence | 12-21 | 12-21 | 2 | Effect of print mass variation on static support |
| `hollow/README.md` | evidence | 11-24 | 12-23 | 35 | Hollow neck mount and arm links |
| `hollow/SHELF_BANDS.md` | evidence | 12-21 | 12-21 | 3 | Reinforcing the sides of the neck shelf |
| `hollow/SOCKET_LOADS.md` | evidence | 12-21 | 12-21 | 1 | Can the socket take enough load off the screws? |
| `hollow/STRENGTH.md` | evidence | 12-13 | 12-21 | 10 | Strength of the neck socket mount |
| `hollow/cad/donors/README.md` | evidence | 11-25 | 11-30 | 3 | SO-101 donor solids |
| `robot/INSTALL.md` | guide | 12-09 | 12-23 | 12 | Installing the SO-Duck's program on the Duck's Pi |
| `robot/OPERATOR.md` | guide | 12-09 | 12-21 | 11 | Operator's card |
| `robot/README.md` | guide | 12-08 | 12-23 | 29 | robot/: the SO-Duck's program |
| `spikes/accuracy/REPORT.md` | evidence | 12-08 | 12-15 | 8 | Spike: an accuracy budget for the tool point |
| `spikes/bus_timing/REPORT.md` | evidence | 12-08 | 12-23 | 7 | Spike: can one servo bus serve 17 servos inside the 20 ms loop? |
| `spikes/cables/REPORT.md` | evidence | 12-08 | 12-10 | 3 | Spike: the arm's servo cables |
| `spikes/falls/FAULTS.md` | evidence | 12-21 | 12-21 | 1 | Stop and recovery review |
| `spikes/falls/REPORT.md` | evidence | 12-09 | 12-21 | 4 | What the arm does when the robot falls |
| `spikes/handling/REPORT.md` | evidence | 12-09 | 12-09 | 1 | Where the robot is held: lifted, hung and tethered |
| `spikes/handoff/REPORT.md` | evidence | 12-08 | 12-23 | 6 | Hand-off to the walking model, and the carry postures |
| `spikes/ik_guard/REPORT.md` | evidence | 12-08 | 12-23 | 6 | Spike: the guard for free arm control |
| `spikes/mount_access/INSTALLATION.md` | evidence | 12-21 | 12-21 | 1 | Installation check for the three-wall mount |
| `spikes/mount_access/REPORT.md` | evidence | 12-08 | 12-23 | 5 | Spike: mount access, body shell order and the cable passage |
| `spikes/ready-to-build/README.md` | evidence | 12-04 | 12-23 | 17 | Spikes for the ready-to-build design |
| `spikes/stored_motions/README.md` | evidence | 12-09 | 12-23 | 17 | Stored motions for both stances (DESIGN 7.6): work order |
| `spikes/stored_motions/REPORT.md` | evidence | 12-09 | 12-21 | 4 | Stored motions for both stances: results of the search |

**Older designs and the first study, 22 documents.** Eleven in `docs/` and eleven in `archives/`, `cad/` (2), `collision/`, `coverage/`, `crosswise/`, `legs/`, `search/`, `stock/`, `stow/` and `study/` describe the published study and the designs before the hollow arm. They are kept for reference and replay.

### Decisions

These are the owner's decisions of the period as the repository records them, in [HANDOFF.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/HANDOFF.md), [BUILD_PLAN.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/BUILD_PLAN.md) and [the owner's list](../OWNER_TASKS.md).

| Date | Decision | Record |
| --- | --- | --- |
| 12-04 | Prepare the SO-Duck so that it is ready to build in the real world, as an update of the existing Duck | HANDOFF.md, "Where things stand" |
| By 12-04 | Keep two sets of stored postures, one for each stance. The design also covers the Pi's specification, a gamepad driver and the same functions as the original Duck | HANDOFF.md, "What the owner has decided", 3 and 4 |
| 12-07 | The build list becomes the plan of work | #15 |
| 12-09 | No silent human tasks, and as few as possible | OWNER_TASKS.md, the rule |
| 12-11 | The builder gets no access to the Duck; commands on it are run by the owner | [OWNER_TASKS.md](../OWNER_TASKS.md) |
| 12-23 | One list for all open work, and no step by hand before the build | #102, ROADMAP.md |
| Standing | Joint frames and ranges stay fixed; three custom printed parts, no fourth without asking; stock servo seats with four screws; custom and stock parts weighed alike | HANDOFF.md, "The design" |
| Standing | Publishing a fork of upstream's program, or contacting upstream, is the owner's alone | [OWNER_TASKS.md](../OWNER_TASKS.md) |

The nine build decisions of BUILD_PLAN.md section 0 run on their recommended options, and none waits for an answer.

## Verification, Registry & CI State

### Checks rerun for this report

The workflows' commands were run again on a clean copy of `96ac6f1`, on a 4-core x86-64 Linux machine, with the pinned CAD versions and one BLAS thread. "Passed" means the command ended without an error. It does not mean the robot would work.

| Check | Command | Time | Result |
| --- | --- | ---: | --- |
| Repository structure and Python syntax | `scripts/verify_structure.py, scripts/verify_repository.py` | 2 s | Passed: 11 required files, 190 Python files parse |
| Inventory of tracked files | `scripts/verify_study.py` | 0 s | Passed |
| Handoff, review and stage tables, one list of open work | `scripts/check_handoff.py; scripts/test_handoff.py` | 0 s | Passed: reviews 7/7, physical stages 0/6; 14 tests |
| No tasks for the owner outside the list | `scripts/check_owner_tasks.py` | 1 s | Passed: 74 documents, 0 problems |
| Merge and push tools | `scripts/test_git_tools.py` | 13 s | 12 of 12 passed |
| The Duck's optional check, on a stand-in | `spikes/ready-to-build/test_sitting.sh` | 31 s | Passed, as an ordinary user |
| Arm Jacobian | `search/check_jacobian.py` | 1 s | Passed |
| Stored motions: support in seven layouts | `spikes/handoff/check_paths.py` | 3 min 03 s | Passed |
| Robot program, with upstream's runtime | `pytest robot/tests` | 59 s | 209 passed |
| Print files against the CAD | `hollow/cad/build_parts.py --check` | 2 min 31 s | Passed |
| CAD, print and posture tests | `pytest hollow/tests, in three parts` | 30 min 23 s | 210 passed |
| Stiffness table | `hollow/stiffness.py --check` | 15 min 42 s | Passed |
| Arm guard against exact meshes | `spikes/ik_guard/make_assets.py; check_guard.py --check` | 1 min 27 s | Passed: 5,000 random and 1,000 boundary postures |
| Assembly viewer | `hollow/inspect_viewer.py --screen --legs --replay` | 17 s | Passed |
| Posture replay | `hollow/postures.py` | 52 s | Passed: 91 reached, 85 covered |
| Older designs: coverage, crosswise, stock, stow | `coverage/replay.py; crosswise/verify.py, targets.py; stock/verify.py; stow/verify.py` | 4 min 35 s | Passed; the stow results are identical to the stored ones |

The stand-in test of the Duck's check refuses to run as root, because root can read any file and one of its cases needs an unreadable one. It was run as an ordinary user.

### GitHub's own runs

GitHub ran 3,016 workflow runs in the period: 3,003 passed and 13 failed. The 13 failures are all of the workflow "Study integrity", on 6 branches between November 22 and December 8. One log was read per branch. In 4 of the 6 a document had changed without its entry in the inventory. In one, twelve files had been hashed with Windows line endings. In the last, the inventory listed a compiled file that git does not hold. Each branch was corrected before it landed.

| Workflow | Runs | Failed |
| --- | ---: | ---: |
| Source and Jacobian checks | 525 | 0 |
| Source & file smoke checks | 522 | 0 |
| Study integrity | 522 | 13 |
| Stock arm and connector | 444 | 0 |
| Robot program tests | 344 | 0 |
| Crosswise arm replay | 219 | 0 |
| Grasp coverage replay | 217 | 0 |
| Hollow parts inspection | 209 | 0 |
| Centered stow geometry | 13 | 0 |
| Automated code review (Copilot) | 1 | 0 |

`main` at the cut has the same files as the head of #102, on which the longest workflow, "Hollow parts inspection", also passed on GitHub.

### Reviews

An automated reviewer (Codex) commented on 32 of the 102 pull requests, with 47 line comments, and Copilot reviewed one. Several pull requests (such as #6, #8, #15 and #102) also report an independent review in their description, without saying who made it. [HANDOFF.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/HANDOFF.md) says of the December 9 stacks that no independent review had been done. The repository records no review of the design by a person outside the project.

### Registry

SO-Duck has no results registry. The nearest thing is the inventory, `docs/STUDY_INVENTORY.json`, which records a checksum for each tracked file except the 29 archive parts and the two checksum lists themselves, and is checked on each push.

### What this section does not claim

- No strength, fit, weight, current, timing or walking figure has been measured on a printed part or a robot.
- The fall, strength and stiffness studies of the "search for a mount" table were not run again for this report. Their figures are read from the committed reports.
- The slicer results depend on PrusaSlicer, which was not run here.
- The full search of the stored motions (1 hour 21 minutes) was not run again. Its exported file was checked with `spikes/handoff/check_paths.py`.

## Current Status & Governance Rung

SO-Duck has no autonomy levels. The nearest equivalent is its two counts, offline reviews 7 of 7 and physical stages 0 of 6, and its standing rule that nothing goes onto the robot except by the owner's hand.

**Completed [x]** - on `main` and checked offline only. Roadmap items will still change the print settings, the wiring and the program.
- [x] The hollow arm's CAD, print files, viewer and posture study: 91 reached, 85 covered (#6 to #9, #11, #12, #48, #59 to #64).
- [x] Stored motions for both stances, checked in seven equipment layouts (#26, #74).
- [x] The robot's program on a simulated bus, with its operator's card and install steps (#19, #25, #27 to #29, #31, #39, #50, #51, #57, #67 to #72, #80).
- [x] The wiring plan, power budget, conversion guide, bring-up checklist and maintenance page (#16, #23, #36, #37, #40, #49, #78).
- [x] The seven offline reviews (#76 to #90, #93, #95).

**In progress [ ]**
- [ ] The 20 items of the [roadmap](../ROADMAP.md): 12 open to work on and 8 waiting for others, handed to three sessions, with nothing pushed by the cut.

**Blocked or waiting on the owner [ ]**
- [ ] No item before the build is the owner's, and the open choices run on defaults. One question is still open with the owner in the walking repository, the order of the past actions in the policy's input. The program keeps upstream's order meanwhile ([OWNER_TASKS.md](../OWNER_TASKS.md)).

**Planned or deferred [ ]**
- [ ] Printing, buying, conversion and the six bring-up stages, once their items are finished ([ROADMAP.md](../ROADMAP.md)).
- [ ] Walking while carrying a load, a later step of its own ([ROADMAP.md](../ROADMAP.md)).
- [ ] The precision benchmark recommended in #10, kept apart from the walking work ([study](precision-manipulation-benchmark-landscape.md)).

## Key Learnings

### 1. A count means little without its rule

**The same postures scored 96, 45 or 36 of 96, depending on what was checked.** The first hollow arm claimed 96 of 96. With no leg link allowed to cut the trunk, 45 were left; with the required gap, 36 (#5). The search then found new postures and reached 93. The later step from 91 to 85 is again a rule, the shoulder load limit, and not a loss of reach.

**Takeaway: state the rule and the denominator beside each count, and expect a stricter rule to change it.**

### 2. Compare like with like before cutting anything

**A wrong weighing rule nearly cost the arm half its servo screws.** #6 left off half of each servo seat to save weight, because the custom parts looked too heavy. They had been weighed as solid plastic at 1.24 g/cm³, while the stock parts' model gives 0.41 to 0.74 g/cm³. With one rule for both, the full seats fit within the limit (#7).

**Takeaway: when a limit comes from another design, measure both by the same rule first.**

### 3. The three limits of the neck and arm pull against each other

**Strength, balance and stiffness cannot be fixed one at a time.** A heavier mount survives more but moves the centre of mass back until target 75 loses its margin. Heavier links take the margin of target 90 instead. Lighter links help target 90 but not 75, and, when the end layers are counted separately, the lighter settings tried bend more. The best profile of #95 passes balance at 1 g off and the default falls, then fails the forearm check in the second model. The screws' overload hardly changes with infill: at least 1.88 to 1.93 times the allowance in the default falls of the parked and reaching arm, over seven settings, because infill leaves the joint's shape as it is (#87).

**Takeaway: check mount, screws and links together for each candidate, as items B1 to B3 now ask.**

### 4. The model's assumptions can decide the verdict

**For the same mount and falls, the factor is 1.03 on a 1 mm mesh and 0.72 on a 0.75 mm mesh.** Stiffer floor contacts bring it to 0.36. Counting the end layers separately moves the forearm from 0.692 mm to 0.777 mm, across its limit of 0.71 mm. None of these numbers is a measurement.

**Takeaway: report the case that decides, and use the cautious model until a test on a real part settles it.**

### 5. A check has to fail once before it is trusted

**At least six checks in this period could miss the fault they were there for.** The guard check missed touching meshes (#35), the mesh check compared two files with the same error (#88), the fall screen kept 40 moments (#90), the Duck's check accepted a failed probe (#91) and an empty walk (#98), and the review count took unstarted reviews as done (#101). The repository's rule is now to break each new check on purpose first.

**Takeaway: a green check is evidence only after it has been seen to go red.**

### 6. A green branch is not yet a mergeable branch

**Three failures on December 10 came from branches whose own checks had passed.** One failed a check that `main` had gained, one carried old commits without a GitHub no-reply address, and two merged alone but not together. `scripts/check_merge.py` now rehearses the merge (#46).

**Takeaway: test the merged result, in landing order, before calling a branch ready.**

### 7. A list has to be the only one of its kind

**Tasks for the owner and open work both grew in several places at once until each was cut to one file with a check.** Human tasks were scattered through reports until #42. Open work was spread over a build list, a handoff and a work order until #102. In both cases the fix was a single file and a script that fails when another document starts its own.

**Takeaway: keep one owner for each fact, and let a script guard it.**

## Repository Structure

All folders are new in the period. The line to keep in mind is between the current design and program, and the older studies kept for reference.

```text
SO-Duck/
├── README.md, ROADMAP.md      what it is; the open work, its order and gates
├── DESIGN.md, BUILD_PLAN.md   why and how; the decisions and their record
├── OWNER_TASKS.md             the one list of steps by hand
├── CONVERSION.md, WIRING.md, BRINGUP.md, MAINTENANCE.md
├── HANDOFF.md, AGENTS.md, CLAUDE.md, .claude/     working rules and handoff
├── hollow/                    CURRENT ARM: CAD, print files, model, postures, strength studies, 210 tests
├── robot/                     CURRENT PROGRAM: package `soduck`, tools, fork file, 209 tests
├── spikes/                    design experiments, 11 folders, each with its report or outputs
├── scripts/                   repository checks, merge rehearsal, guarded push
├── docs/                      study documents, stage review, work order, this report
├── coverage/, crosswise/, stock/, stow/            earlier arm designs, still replayed in CI
├── study/, search/, legs/, collision/, cad/        the first study
└── archives/, LICENSES/       split mesh archive; upstream licences
```

Two things stay outside the repository: upstream's walking program, which publishes no licence and is cloned only for tests, and the owner's private walking repository.

## Resources

- **Current state:** [ROADMAP.md](../ROADMAP.md), [HANDOFF.md](../HANDOFF.md), [OWNER_TASKS.md](../OWNER_TASKS.md) and [STAGE_REVIEW.md](STAGE_REVIEW.md).
- **The arm:** [hollow/README.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/hollow/README.md), [hollow/BUILD.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/hollow/BUILD.md), [hollow/STRENGTH.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/hollow/STRENGTH.md), and the offline viewer `hollow/viewer.html`.
- **The whole robot in 3D:** the [SO-Duck blueprint](https://claude.ai/artifact/2Q2Hr99Yo1LUBqsmTmyLM3), made on 2026-12-24, after the cut.
- **The program:** [robot/README.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/robot/README.md), [robot/INSTALL.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/robot/INSTALL.md), [robot/OPERATOR.md](https://github.com/hafnium49/SO-Duck/blob/96ac6f1/robot/OPERATOR.md).
- **The cut:** [`96ac6f1`](https://github.com/hafnium49/SO-Duck/commit/96ac6f1fcaec02f7504920aafdf6e8dfca240013). Links that contain `96ac6f1` keep showing what was read. Relative links, such as the one to the roadmap, show the current version.
- **Upstream sources read by the design:** Open_Duck_Mini at `b23317a`, Open_Duck_Mini_Runtime at `c1876c5` and `376de65`, Open_Duck_Playground at `b9be205`.

## Next Steps & Open Decisions

The open work, its order and its gates are in [ROADMAP.md](../ROADMAP.md) and only there. No decision holds it up: the open choices run on the defaults in [OWNER_TASKS.md](../OWNER_TASKS.md). The next progress report starts from `96ac6f1` and the branch table above.

---

*Report generated: 2026-12-23 18:14 JST*
*Previous report: none; since: 2026-11-22 (first commit `68ea994`)*
