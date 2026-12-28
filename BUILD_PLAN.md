# The SO-Duck build list

**Nothing on this list has been built.** The SO-Duck does not exist yet. Figures about the SO-Duck come from simulation, CAD or reading code. Figures about the owner's Duck come from reading the robot as it is (DESIGN §5).

This list gives the steps from the owner's Open Duck Mini v2 plus one SO-101 follower arm to a working SO-Duck. The finished robot has the hollow arm of [`hollow/`](hollow/) on the Duck's neck socket. It walks on a policy from the owner's walking repository, and the Duck's Bluetooth gamepad drives both the walking and the arm. [DESIGN.md](DESIGN.md) gives the reasons, the pass criteria and the packages (7.1 to 7.12) cited below. **What is still open, in what order, and the gates are in [ROADMAP.md](ROADMAP.md) and only there.** This file keeps the decisions, the detail and the record behind them. Each step is taken by one of two people:

- **owner**: only what [OWNER_TASKS.md](OWNER_TASKS.md) lists: the hands-on work, being there whenever something is powered, and the decisions nothing else settles;
- **builder**: software, CAD, simulation, documents, and every command the robot runs. Nothing an assistant produces goes onto the robot except by the owner's hand, so the owner pastes those commands.

Wiring and assembly on the Duck are done with its battery disconnected. Only the few plugs outside the body that a stage's command asks to move are moved with the switch off, the stop pressed and the 7.5 V supply's mains plug pulled. Powered work happens only in the bring-up stages of section 8. Each stage starts only after the one before has passed, and its pass criteria, readings and stop rules are written down before it starts (section 4).

## 0. Decisions before work starts

The work goes on with the recommendations below. None waits on the owner's confirming it ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)); the owner may change any.

| # | Decision | Recommended | Why | What it changes |
| --- | --- | --- | --- | --- |
| 1 | Which walking policy | A policy from the owner's walking repository, trained on the arm as it will be built | Training there moves the arm while the robot walks. The official policy walks only in some carry postures, and with the arm parked it falls when the IMU is dead (DESIGN §5, finding 2). **Settled for the first walk on 2026-12-23, and tried again on the parts of 2026-12-27:** the owner's file with SHA-256 `1d051b88…8dc1ea` did not fall in 871 simulated walks, stops and pauses at the normal gait on those parts, with sideways walking held to 0.15 m/s, and it is the one the [walking report](spikes/walking/REPORT.md) names. The owner can put another in its place; the report says what is then run again. | DESIGN 7.5 and 7.11 keep the head-command inputs at zero. This policy needs the arm's centre of mass there at every step, and fails with zeros. 7.5's rule that the legs' path is untouched no longer holds, because the program must match training (section 10). 7.7 and appendix A test the official policy. 7.5's comparison with the program on the robot therefore runs with the official policy file: it shows the legs' path unchanged before the contract changes. The trained policy runs in the whole program against a walking simulation ([spikes/walking](spikes/walking/REPORT.md#the-whole-program)). |
| 2 | Moving the arm freely from the gamepad | Yes, from postures that leave the trunk near level, such as the hub. The sticks jog the gripper in space, and a guard on the Pi checks every step. | You asked for arm control from the gamepad. The design so far gives three wrist joints inside a box, plus stored motions. | DESIGN §5's table for the Pi says no solver runs on it. This adds a small inverse-kinematics solver and the guard (sections 4 and 5). It also changes DESIGN 7.10's Reach mode, called Arm here (section 9): the sticks jog the gripper instead of posing the last three joints inside 7.6's look box, RB switches between free control and stored motions and A goes to a stored motion, where 7.10 has RB go to one and back, and the projector moves from X to RB in Walk. Holding A to start comes from DESIGN 7.5. |
| 3 | The arm while walking | While walking, the arm holds one carry posture. It moves between carry postures while walking only where the policy file in use has passed those exact moves, at those speeds, in the walking simulation. Free jogging only while the legs are held. In Walk the jaw stays open until the walking repository has cleared a load. | In that simulation, the current candidate fell often when the arm moved between reach postures while walking, with moves of 2 to 12 s; the newer, proposed file did not fall in those runs. In the test of folding the arm while walking, nearly all falls came at the fastest moves, of 1 s. For the proposed file, in each of the 24 cases of its final test set, walking or standing, the arm's servos sat at their torque limit for 43 to 78 % of the moving steps, and 91 % at worst in an earlier selection set, against a limit of 5 %. A first payload test found falls with 50 g held overhead. No payload test has passed, and no load limit exists. | Adds carry postures to DESIGN 7.6; these are not its "walking set", which is the reach postures at the walking stance. Changes DESIGN 7.10, where the jaw keeps its state across modes and the d-pad's left and right do nothing in Walk. |
| 4 | What the triggers do | The jaw, in Arm mode | The gripper is the part used most. Upstream gives the triggers to the antennas, which sat in the head. | DESIGN 7.10 and 7.11 |
| 5 | Eyes, projector, antennas and speaker | The speaker into the body; the eyes, the projector and the antennas stay in the head, unplugged *(changed on 2026-12-23)* | The owner's configuration switches all four on. In upstream's design all four sit in the head with the Pi (DESIGN §5). In the closed body the eyes and the projector would need a hole for their light and a holder each, and nothing in the robot's work reads them; the speaker needs neither ([WIRING.md](WIRING.md#the-speaker-the-eyes-and-the-projector)). The projector could instead go on the wrist, as a light the arm aims. That would need a holder, which is a fourth custom part (a non-goal in DESIGN §3). It would put weight at the end of the arm, where the two printed links together tolerate only about 3 g more. And it needs a wire through six joints, which 7.2 does not route. | DESIGN 7.3 and 7.11. Each part kept adds weight that the walking model must carry. |
| 6 | The seventh servo | A new STS3215 of the 7.4 V kind (1/345) | The arm has seven joints and a follower kit has six. A new servo keeps the head whole, so the conversion can be undone. One of the four freed head servos is the same kind and is the fallback. | DESIGN 7.3 |
| 7 | Where the robot's program lives | Ask upstream to add a licence. The program goes in a public GitHub fork of upstream's runtime at `c1876c5`, without the seller's changes. | Upstream publishes no licence. GitHub's terms let other users view and fork a public repository. A fork of a public repository is public and cannot be made private (GitHub's documentation on forks). A private repository would have to be a copy that is not a fork. The terms allow copies only by forking, so that a private copy is not covered is a reading of them, not something GitHub states. The terms do not clearly allow publishing modified files, and the fork will hold them: a 17-joint hardware layer, the contract changes and the gamepad driver. A licence from upstream settles that; without one, the owner accepts the risk. Nothing waits on this decision ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)). The seller's changes move the IMU's calibration file, rewrite one setup script, and add a script that writes acceleration 0 and D 0 into the servos, an audio script and a requirements file. None changes how the robot walks, provided the IMU's calibration file is placed where the fork loads it (section 5). Without them, no unlicensed seller code and no path from the robot is published. | DESIGN 7.5, which leaves the seller's changes to this decision |
| 8 | Which follower arm | One of the 7.4 V kind | The Duck's battery is 7.4 V. If the arm has been calibrated with LeRobot, its servos hold offsets and angle limits, which are read first and then overwritten. Its own bus board serves the preparation and stage 2; its 5 V supply does not ([WIRING.md](WIRING.md#power-for-stage-2)). | DESIGN 7.4 |
| 9 | An independent stop | A hand switch on a lead, or a relay that does not depend on the Pi, in the servos' supply, rated from section 4's current budget. It is used in every powered stage from stage 3 on, with the robot held by a stand or a tether. In stage 2 the arm runs on the robot with the Duck switched off, from its own 7.5 V supply, and the same stop sits in that supply. | Every other stop goes through the Pi and the gamepad link. The walking repository requires an independent stop before its first test on hardware. Cutting the power drops the arm from wherever it is (DESIGN §11), and stages 2, 3, 4 and 6 raise it. That risk is accepted and stated: whenever the switch may be used, hands stay clear of the arm and the robot is supported. | Adds a part to DESIGN 7.3 and a check to 7.8 |

## 1. Order and gates

In the [roadmap](ROADMAP.md#gates), with everything that is still open.

## 2. The Duck as it is

Optional since 2026-12-23. The conversion no longer waits for a record of the Duck. The legs, their servos, the Pi and its card all stay in the robot, so what the record held can be read afterwards, in stages that are run anyway. [BRINGUP.md](BRINGUP.md#before-the-conversion-the-duck-as-it-is) lists each reading, who needs it and where it is taken now.

Two things cannot be recovered afterwards: a walk of the Duck as it was, and the card's content if the card breaks during the conversion. Neither guards a powered step. [OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one) states what is lost.

[`spikes/ready-to-build/sitting.sh`](spikes/ready-to-build/README.md#sittingsh-the-optional-check-before-the-conversion) still takes the whole record in one command, for an owner who wants the comparison. CI runs its remote parts against a stand-in home folder (`test_sitting.sh`). Stage 1's command reuses its card copy, capture and shutdown (B15).

## 3. The test print

Dropped on 2026-12-23. All parts are printed in one job ([OWNER_TASKS.md](OWNER_TASKS.md#3-print-and-buy)), for these reasons:
- **The stock seat does not settle the fit by itself.** The stock holder is a separate clip that can flex. Here it is one closed band, and in the model the servo overlaps it by up to 0.40 mm over the first 16 mm. Both links' seats are now opened by that overlap ([`cad/parts.py`](hollow/cad/parts.py)).
- **The test print would not have been the final part.** The print profile of all three parts was still open, and it changed, so the wrist link would have been printed twice in any case.
- **The risk left is small and can be repaired.** Only the printer's own tolerance remains. A tight seat is filed. At worst both links, 84 g together, are printed again, and the build waits for that print.

## 4. CAD, simulation and the checklist (builder, at once)

- **Cable route (7.2).**
  - Find a way for the arm's bus cable from the yaw servo into the trunk. If there is none, cut a channel in the mount and rerun its checks. This can change the mount, which is why the mount is printed after this. *Found on 2026-12-07 ([spike](spikes/mount_access/REPORT.md)): in front of the mount's upright and down through the shell's opening, with no cut in the mount. If the conversion finds the front of the body blocked once the shell is off, the cable takes the rear gap, the designed fallback.*
  - Give the length, route, fixing and slack of each of the six hops between servos.
  - Add the cables' weight to the model.
  - *Computed on 2026-12-08 ([spike](spikes/cables/REPORT.md)):*
    - Lengths to order: 140, 160, 150, 150, 80 and 120 mm.
    - At an assumed 6 g a metre the six weigh 9.6 g. With them every stored posture still passes but targets 65 and 83, which go about 1 % over the shoulder's limit. From 7 g a metre target 66 does too.
    - So the six are bought at 26 AWG, about 5 g a metre ([cable spike](spikes/cables/REPORT.md)), and no kit cable is weighed. The weights go into the walking-model hand-off; `hollow/robot.xml` takes them when the stored postures are searched again.
- **Order of shell, mount and arm (7.1).** *The question then:* find out whether the mount's four screws can be reached with the arm already built on it, since section 8 builds the arm on the bench first. If they cannot, the mount goes on the trunk first and the arm is built on it there, as `hollow/BUILD.md` orders it.
  - *Checked in CAD on 2026-12-07 ([spike](spikes/mount_access/REPORT.md)).* The arm blocks none of the four screws.
    - The front pair needs the shell off or lifted by 11.5 mm.
    - The rear pair needs the hip yaw servos out of the trunk; so does taking the neck servo out (section 7). It also needs the shell off or lifted by 11.5 mm, as the front pair does (checked on 2026-12-09).
    - The shell cannot pass over the built arm. As first drawn, it could not pass over the bare mount either: one wall of the mount was 0.30 mm too wide.
  - So the arm could be built on the bench only if the shell lifts 12 mm in place with the mount through it, and only a look at the Duck could tell that.
  - *Done by the builder on 2026-12-11, so that no look is needed:* the mount's holder wall is trimmed by 1.3 mm, to y 24.0 where its other side already was (`hollow/cad/parts.py`), and the mount's checks were run again. The shell now passes straight down over the fitted mount with 1.0 mm a side ([spike](spikes/mount_access/REPORT.md)). The mount goes on the trunk during the conversion, while the legs are out, so they come out once instead of twice. The shell goes over it, and the arm, built on the table, goes onto it there. Stage 2 then runs on the robot, on its stand with the Duck switched off and the arm powered from its 7.5 V supply through the follower's board. Its sweeps then stay within the ranges the study's collision checks clear for the body. The stop is unplugged from the Duck for it and plugged into that supply ([WIRING.md](WIRING.md#power-for-stage-2)).
- **The Pi's place (7.3).** Settle a place for the Pi, its expansion board, the regulator and the speaker. Give the cable lengths and the weights at those places.
  - The [provisional pocket](WIRING.md) behind the hips retains all 172 simulated postures with 61 g, by 0.15 mm at target 60. Further back, at x −105 mm, 60 g loses that target and target 75. It is confirmed at the conversion's step 5 with the body open, and the original cables are routed there uncut ([OWNER_TASKS.md](OWNER_TASKS.md#4-convert-the-body)).
- **Power (7.3).**
  - Draw up the power budget for 17 servos from the 2S battery and its protection board, and the 5 V budget.
  - Set the voltage watch's thresholds, and the independent stop's current rating.
  - Draw the wiring diagram, with the independent stop of decision 9.
  - Write the purchase list, with cable lengths.
  - *Drawn up on 2026-12-08 ([WIRING.md](WIRING.md)):*
    - Budget I_walk × 1.05 + 6.0 A, with the arm's currents computed over the stored postures; the board and cells are rated at 1.25 times that. I_walk is estimated in simulation (below) and then measured in stages 3 to 5; it cannot be read before the conversion, since the walking program holds the bus.
    - Thresholds 7.0 and 6.6 V at the bus.
    - The arm gets its own lead, its power taken after the stop and before the servo board: through a leg's chain the drop at the gripper servo is two to three times larger.
    - The independent stop is bought for the worst case: a 40 A breaker for up to 48 V DC (WIRING.md).
    - The cells', protection board's and regulator's ratings are not read: stage 3's recording shows whether the first two hold, and stage 1's load on every core of the Pi shows it for the regulator ([WIRING.md](WIRING.md)).
    - *Estimated in simulation on 2026-12-11 ([`walk_current.py`](spikes/electrical/walk_current.py), [WIRING.md](WIRING.md)):* I_walk 8.6 A for the ten leg servos at the specification's Kt, an upper bound, with the arm in the carry posture; I_stand 2.5 A. The budget is then 14.9 A, the board and cells at least 18.7 A, and the stop's 40 A covers it. Stages 3 to 5 measure it.
    - *Again on 2026-12-26, with the policy that this robot will walk with ([`leg_load.py`](spikes/walking/leg_load.py)):* I_walk 10.0 A. The budget is then 16.4 A, the board and cells at least 20.5 A, and the 40 A still covers it. On the parts of 2026-12-27, with steps 1.1 times as quick, it is 10.3 A: a budget of 16.8 A, and 21.0 A for the board and cells.
- **The walking model.** Hand the weights (the model's: nothing is weighed, since the SO-Duck training varies the masses, section 10), the cables, the Pi and the kept parts to the owner's walking repository, so its policy is checked against the robot as it will be built.
  - *Replayed on 2026-12-17* in the [equipment study](spikes/handoff/REPORT.md). The revised motions pass the 5 mm unloaded static support check in seven simulated mass cases. The smallest margin was 5.149 mm over stored rows and jaw ranges, and 5.119 mm in simulated playback rounded to servo steps. With the final motions and parts they are 11.058 mm and 10.768 mm, in eleven cases of up to 117.1 g.
- **Stored motions (7.6).** Search the stored postures and their checked paths again for both stances.
  - Require clearance between the arm's own links ([guard spike](spikes/ik_guard/REPORT.md)).
  - Check each path with the jaw at the angle the program holds on it, and each target over the jaw opening allowed there; the exported motions carry that jaw angle. The study checked them all with the jaw closed, and at park the open jaw runs into the mount ([hand-off spike](spikes/handoff/REPORT.md)).
  - *Searched in simulation on 2026-12-10 ([report](spikes/stored_motions/REPORT.md)).* Stored with a checked path from the hub: 78 targets at the study's stance, with overhead, park and the pickup, and 75 at the walking stance, with overhead and park. Feet tolerance 2 mm and 1° at the study's stance, 10 mm and 5° at the walking stance. *Searched again on 2026-12-23,* with the walking hub where the first walk's policy stops: 78 at each stance, of which 59 and 59 are offered. The others tip the robot over on legs that give way. *On 2026-12-24* 50 and 53 were taken out at the walking stance, which leaves 57: they tipped a robot over when a person had set the feet down. *On 2026-12-25* 75 was taken out at the study's stance, which leaves 58: with the final neck mount, 9 g heavier, it tipped two robots over.
- **Carry postures** (decision 3).
  - Choose them only from the postures and moves that the policy file in use has passed in the walking simulation, at the speeds it passed.
  - Check them against the legs over a recorded walking motion; the study's checks hold the legs fixed.
  - *Candidates checked on 2026-12-08 ([spike](spikes/handoff/REPORT.md)):*
    - `fold_waypoint` clears the legs by 55 mm over a sweep wider than any walk, with the jaw at any opening, and loads the shoulder least: it is proposed.
    - `park` is not cleared for walking: the guard cannot prove it clear of the legs at the ends of their ranges, and its jaw must stay closed.
    - Which candidate the policy file has passed is for the walking repository to answer.
- **The guard for free arm control.**
  - A model of the arm and body made of capsules, conservative by construction: each capsule encloses its link's mesh, and that is checked.
  - The study's limits: joint ranges with their 2° reserve, the support margin computed from where the leg angles put the feet, and the shoulder load limit.
  - Random postures checked against the study's full-resolution collision checks confirm the model.
  - Time it, with the inverse kinematics, on a Pi Zero 2 W or on a PC scaled to one.
  - *Built on 2026-12-08 ([spike](spikes/ik_guard/REPORT.md)):*
    - The kinematics and balance match the study's to 1e-7 mm.
    - The guard's bound stays below the exact distance at every stored posture.
    - The jog solver holds limits and the wrist band.
    - On a PC a cycle takes 0.6 ms at the median; the Pi is not yet timed. Stage 1 times it (`bench_pi.py`). If it is too slow, free jogging gets a lower rate or stays off, and stored motions work without it.
    - The guard accepts 34 of the 91 stored postures. Most of the others put the gripper near the forearm, one of them touching, so the next search of the stored postures asks for clearance between the arm's own links.
    - *Checked on 2026-12-09, and again on 2026-12-25:* against exact meshes, over 5000 random postures and 1000 just inside its boundary, the guard accepted no posture closer than its 5 mm clearance (nearest 5.30 mm). It refuses 6.7 % of the random postures that are clear by 5 mm, mostly for the arm against itself.
- **Accuracy budget (7.6).** Add up the mount's flex, joint sag, backlash, offset error and foot placement, for the pickup and for the worst target.
  - *Added up on 2026-12-09 ([spike](spikes/accuracy/REPORT.md); figures in DESIGN 7.6):*
    - Holding the stored joint targets, the pickup misses by up to 84.5 mm (33.3 mm root-sum-square), mostly from sag and gear friction. Reading the joints back once settled and solving the arm again leaves 30.3 mm (14.6 mm). These are the figures rerun on 2026-12-25 with the parts as they are printed.
    - A pickup with the fixed jaw on the cube's far face, backed off 21 mm, covers that worst case in x, and the root-sum-square in x and z, but not y. It replaces the stored clip, and #26's search uses it ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)).
    - With the soles on the floor template to 1 mm and 0.5° ([`hollow/template`](hollow/template/floor_template.svg)) and a servo encoder that sees the backlash, the budget falls to 9.3 mm (4.2 mm) and is covered. Both reduced figures need the program to read the joints and solve again, which it does since 2026-12-23 ([robot/README.md](robot/README.md#the-pickups-correction)). Where the encoder sits is on record nowhere, and no stage measures it by itself: stage 6's five pickups show whether the whole of it holds.
- **The bring-up checklist (7.8)**, drafted in [BRINGUP.md](BRINGUP.md). For each stage of section 8:
  - its pass criteria, the readings to record, and its stop rules;
  - the walking repository's stop rules for stage 5: a slip, an unexpected contact, a servo at its limit, a dropout of telemetry or a loss of balance stops progression, and a result with the robot supported does not count as free walking;
  - what "a servo at its limit" means, in numbers: how long an arm servo may stay at its torque limit, and how large its position error may grow, before a move stops. In simulation every allowed move sits at the limit for much of its steps, so the figures come from the simulation's figures for those moves: a move that behaves as in simulation passes, and one that saturates longer or lags further stops. The simulation scores only moves with the walking policy running, walking or standing. For the bench and for Arm mode, the figures come from what stage 2 measures, read against the torque limits written into each servo (7.4), and they are written in before stage 3. In stage 2 itself, a move stops on any sustained time at the torque limit. The checklist also says how a real servo's load reading is compared with the simulation's torque limit;
    - *Written on 2026-12-09* ([BRINGUP.md](BRINGUP.md), the rules): a load reading is the motor's duty and compares with the servo's own `Torque_Limit` directly; a simulation's torque converts to a reading through the BAM motor model. Predicted figures for Arm mode come from the robot program's `saturation.py`, and Walk mode's come from the walking simulation's figures per move.
  - what the arm does when the robot falls;
    - *Simulated on 2026-12-09* ([spikes/falls](spikes/falls/REPORT.md)): a limp arm puts the most torque through its gears with the default contacts (with stiffer ones the options differ little); lowering the torque limit barely changes the impact, which is mostly the rotor being stopped. The rule: option 1, with a check of the arm after any fall ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)).
  - where the robot is held when it is lifted.
    - *Worked out on 2026-12-09 from the model* ([spikes/handling](spikes/handling/REPORT.md)): hands on the sides' upper half over the centre of mass to carry it, at the tail when the legs move; a two-line sling for stage 3 and a tether from the tail for stages 4 and 5. *Replaced on 2026-12-23* by a wooden stand for stages 1 to 3 and a tether from the foot of the arm's mount ([spikes/stand](spikes/stand/REPORT.md)).

## 5. The robot's program (builder, at once)

- **Where.** A public fork of upstream's [Open_Duck_Mini_Runtime](https://github.com/apirrone/Open_Duck_Mini_Runtime) at `c1876c5`, the commit the robot's program matches (DESIGN §5); see decision 7.
  - It is installed beside the seller's copy, which stays as it is.
  - When it goes in, the console's automatic login and the line in `~/.bashrc` that starts the old program are switched off.
  - *Made on 2026-12-09 ([robot/INSTALL.md](robot/INSTALL.md) section 4), not published:* the fork changes no file of upstream's. It adds `scripts/soduck_walk.py`, which runs upstream's walking script, checked and unchanged, with the SO-Duck's hardware layer and controller around it (`robot/soduck/walk.py`). `robot/tools/make_fork.py` makes it as a branch of a local clone and never pushes. So a published fork would hold upstream's files unmodified and one new file, which narrows decision 7's question about modified files; publishing stays the owner's call, and nothing waits on it ([OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one)).
- **Hardware layer.**
  - Seventeen joints: legs 10 to 14 and 20 to 24, and the arm 40 to 46. The four head joints get no servo.
  - Each servo that does not answer is named.
  - Bus time is counted against the 20 ms loop. A second bus is the fallback.
- **The policy's inputs.**
  - The arm's centre of mass is computed from its joint angles and the mass table at every step, and filled into the head-command inputs as the walking repository defines them.
  - The head joints are reported at their target with zero speed, as in training.
  - Where the program differs from training's contract, it is changed to match as section 10 says.
  - Before those changes, the program's leg targets are compared with the program on the robot, both running the official policy.
  - *Done on 2026-12-09 for upstream's program:* on synthetic observations with the official policy, the fork's leg goals equal upstream's within half a servo step, with and without the low-pass filter. Section 10's two timing changes come with a policy's contract file, and upstream's own policy has none of them. The comparison with the seller's copy waits on observations recorded on the robot (section 2).
- **The arm program.**
  - Stored postures and their checked paths. Jaw open, close and hold.
  - The arm starts from wherever it is and ramps; it never jumps. Speed and acceleration are limited per move.
- **Free arm control** (decision 2).
  - Small steps of the gripper's position and angle are turned into joint targets by a damped least-squares solver, a few lines of NumPy.
  - Each step is checked by the guard of section 4 before it is sent. A refused step is not taken, and the gamepad rumbles.
  - Every accepted step is kept, so the way back to the hub is the jog's own path in reverse. After a stored motion it is that motion's own path back.
  - It keeps 34 mm of support to the front edge of the soles and 16 mm to the other sides, and starts only where the legs lean the trunk by 10° at most. With less, or from a reach that leans it further, jogs tipped the robot over in simulation ([spikes/walking](spikes/walking/REPORT.md#free-control)). Where no checked way leads back, it starts at any lean: there it is the only way out but the stop, and it keeps the support it starts with.
- **Safety.**
  - **Lost link.** Without a fresh sample, the walking command goes to zero and the arm slows and holds.
    - Stage 1 measures how a lost link actually shows through pygame. The controller dropping off is clear, but samples that stop changing look the same as a stick held steady.
    - DESIGN 7.10 asks for 0.3 s. If that cannot be met, the measured time is stated and the walking speed is limited to suit it.
  - **Sticks centred.**
    - After a lost link, nothing resumes until both sticks are centred and A is pressed (DESIGN 7.10).
    - After a mode switch or a resume, nothing moves until both sticks are centred.
    - The triggers count only after each has been seen at rest.
  - **IMU.**
    - Its status is checked at start, and its readings are watched for being all zero or for not changing, since upstream's reader keeps returning its last reading after an error.
    - With a dead IMU the robot does not walk.
    - What it does when the IMU dies while walking is set after the walking repository has tried a dead and a frozen IMU with its policy. With the arm parked, the official policy falls backward with a dead IMU (DESIGN §5), so the robot may fall; until then the tether is the protection.
  - **Watches.** Battery voltage, the temperatures of the servos and the Pi, and the arm servos' load and position error during moves.
    - *Written on 2026-12-09:* the temperature and torque limits are read from the servos at start; the saturation stop's per-joint figures are predicted by `robot/tools/saturation.py` until stage 2 measures them ([robot/README.md](robot/README.md), Watches).
    - *Written on 2026-12-09:* a fall watch from the IMU, since 2026-12-23 from its gyro and accelerometer together: past 35° the policy stops, everything holds, the arm's torque limits drop to 15 %, and nothing moves until the stop and a restart (BRINGUP.md's falls rule, option 1 as the working assumption).
  - **A servo that lets go by itself** is detected, and the others hold.
  - **Park and shutdown.** A park is always available, and shutdown is taken only when parked.
  - **Boot.** Nothing moves at boot: the program starts idle. (7.5, 7.10)
- **Gamepad driver.**
  - The four layers of DESIGN 7.10: device, conditioning, intents and link watch.
  - The bindings of section 9.
  - An `identify` command that prints each control's index.
  - *Written on 2026-12-09:* the operator's card, [robot/OPERATOR.md](robot/OPERATOR.md): the controls by mode, the commands, and every message the program says, with what it means and what to do. A test reads the messages from the source and fails if the card lacks one.
- **Tools.**
  - Servo setup, one servo at a time on a bus of its own, since new servos share a default ID.
  - Checks of all seventeen servos, offsets, voltage, turn on and turn off.
    - *Written on 2026-12-09:* `python -m soduck status`, `on`, `off` and `step` ([robot/README.md](robot/README.md)). `on` moves nothing; `off` needs `--supported`; `step` is stage 2's step test for the arm's IDs.
  - Recording and replay of observations with the arm included, and upstream's low-pass option.
  - Timestamped telemetry of every joint (command against actual), the foot contacts, and the loop and bus timing, from which latency is measured.
    - *Written on 2026-12-09:* `--record` keeps each cycle's goals and readings of all seventeen, loads, temperatures, voltage, foot switches and IMU, and `robot/tools/latency.py` gives each joint's delay and the loop's timing from it.
- **Tests in CI.**
  - A simulated bus and a fake gamepad, covering every rule of section 9.
  - The leg comparison above.
  - The guard against the full checks.
    - *In CI on 2026-12-09* (`.github/workflows/hollow.yml`): `spikes/ik_guard/check_guard.py --check` compares the guard with python-fcl on the model's meshes over 5000 random and 1000 boundary postures. It fails if the guard accepts any posture closer than the clearance asked of it. About 4 minutes. The robot program's tests check that its guard is the spike's, byte for byte.
- **Install steps** for the Pi, and the steps to go back to the seller's program. They include placing the copied IMU calibration file where the fork loads it: upstream looks in the directory it is started from, and runs uncalibrated if the file is not there.

## 6. Print and buy (owner: [OWNER_TASKS.md](OWNER_TASKS.md#3-print-and-buy)), after section 4)

| Part | Notes |
| --- | --- |
| `neck_socket_mount` (93.6 g), `elbow_to_forearm_roll` (56.9 g) and `forearm_roll_to_wrist` (27.2 g), `trunk_bracket_left` and `trunk_bracket_right` (7.0 g each), with the parking pad in one job | PLA, 0.4 mm nozzle. [`hollow/parts/print_project.3mf`](hollow/parts/print_project.3mf) holds all six with their settings ([hollow/BUILD.md](hollow/BUILD.md#printing)). They are not weighed ([OWNER_TASKS.md](OWNER_TASKS.md#taken-off-on-2026-12-10)). The count of 85 covered targets holds until the two links together weigh about 3 g more than the table, or the mount about 39 g more. That is without cables and electronics; with all of them aboard 82 pass, to 1 g a part ([replay](hollow/PRINT_REPLAY.md#the-chosen-profile)), and the project file settles the weight to within that. A changed profile needs its own balance and strength checks. |
| `Rotation_Pitch_SO101` (38.5 g), and the spares: a second mount with its brackets and a second forearm link | The second plate, [`hollow/parts/print_second.3mf`](hollow/parts/print_second.3mf). The shoulder part has the SO-101's own shape and is solid in its neck, for walking would crack the follower's own within minutes ([LINK_STRENGTH.md](hollow/LINK_STRENGTH.md)). |
| Both links' seats | Tried with a servo before assembly, and eased with a file if tight ([OWNER_TASKS.md](OWNER_TASKS.md#3-print-and-buy)). |
| The parking pad, [`crosswise/park_pad.stl`](crosswise/park_pad.stl) | Park depends on it. |
| A holder for the Pi | Only if section 4 finds no way to hold the board without one, and the owner says yes: it would be one more printed part ([OWNER_TASKS.md](OWNER_TASKS.md#only-if-something-is-found)). |
| The floor template, on paper | For the study's stance (7.9): [`hollow/template/floor_template.svg`](hollow/template/floor_template.svg) printed on A3 at 100 %, ordered with the purchase list. Both scale bars are measured at stage 4, before its first use. One piece: the budget counts on soles placed to 1 mm and 0.5°. |

The follower arm supplies five stock parts: `Motor_holder_SO101_Base`, `Upper_arm_SO101`, `Wrist_Roll_Pitch_SO101`, `Wrist_Roll_Follower_SO101` and `Moving_Jaw_SO101`. Six of its parts are not used: the base, the base motor holder, its own `Rotation_Pitch_SO101`, the under arm, the wrist motor holder and the mounting plate. Keep them, so the follower can be rebuilt.

**To buy: the [purchase list](WIRING.md#purchase-list),** with a part number or an exact specification for each item, in five orders, a mat, a trip to a home centre, a print on A3, and from anywhere the filament and a cube. It covers:

- One STS3215 of the 7.4 V kind (1/345), unless decision 6 reuses a head servo. The shop's page names no horn with it: the freed neck servo's fits.
- Servo cables of 26 AWG: six in the lengths section 4 gives, one for the signal, and three of 40 cm for the arm's own lead (300 mm to the yaw servo) and stage 2.
- Screws: 8 × M2 × 10, 8 × M2 × 12, 2 × M2 × 8 and 10 × M2 × 6, all thread-forming, and 12 × M3 × 6 with heads no wider than 5.4 mm.
- The thread-locker of [MAINTENANCE.md](MAINTENANCE.md), spacers for the Pi's expansion board, a heatsink, cable ties and the parking pad's glue.
- The [independent stop](WIRING.md#the-independent-stop) of decision 9 with its wire and plugs, the fuses of the arm's lead and of the legs' cables, and [stage 2's supply](WIRING.md#power-for-stage-2).
- The wood, tape and cord of the [stand and the tether](spikes/stand/REPORT.md), and for the stages on the floor a mat to fall on and a board under the feet.
- For the readings: an angle gauge, a 100 g weight, a 20 mm cube, and the two A3 sheets printed at 100 %. A multimeter for + and − before first power, and for the cells ([WIRING.md](WIRING.md#the-multimeter)).

A second bus board and a micro-USB OTG hub are bought only if the bus timing fails at stage 3 (7.3).

## 7. Converting the body (owner: [OWNER_TASKS.md](OWNER_TASKS.md#4-convert-the-body)), battery disconnected)

[CONVERSION.md](CONVERSION.md) is the guide for these steps: what comes off, what moves into the body, what stays, and how to go back. At its steps 1 to 3 the inside is photographed with a phone before anything is unplugged, for the way back. Nothing is read, weighed or measured for the builder.

1. Take off the head, with its servos 31 to 33, and out of it the speaker with its amplifier, the Pi and the regulator. The eyes, the projector and the antennas stay in it, unplugged. Take out the neck servo (ID 30) and the neck parts, as in `hollow/BUILD.md` step 1. Its two rear screws are reached only with the hip yaw servos out of the trunk, so each leg comes off its hip first, and then the hip's two servos go out to the front ([CONVERSION.md](CONVERSION.md#steps), step 4). Nothing is weighed ([OWNER_TASKS.md](OWNER_TASKS.md#taken-off-on-2026-12-10)).
2. Fit the Pi with its expansion board held down, the regulator, and each part kept by decision 5, at the places from section 4. The IMU stays where it is in the body.
3. Reroute the cables that ran up the neck, uncut, and tie their slack: the USB cable to the servo board, the IMU's wires, the foot switches' wires and the regulator's feed.
4. Fit the independent stop of decision 9 in the servos' supply, and the arm's lead behind it, and measure + and − before the servo board or a servo hangs on them.

The arm is built on the table, goes onto its mount after stage 1, and onto the Duck's bus after stage 2.

## 8. Bring-up

These are the six stages of DESIGN 7.8, with the arm's preparation and fitting between them, run by the checklist of section 4, one command a stage. In normal use, the arm is parked before the main power switch is touched.

1. **Stage 1: the Pi in the body.** Nothing is powered but the Pi, and the robot is on its stand.
   - Copy the card before anything on it changes.
   - Install the program.
   - Gamepad: pairing, `identify`, rumble, how a lost link shows (which sets the watch), and the rules for centred sticks.
   - The IMU and its frame. Calibrate it now if it needs it, with the head off and the arm not yet on: calibration means turning the robot through several orientations.
   - The foot switches, and the temperature in the closed body.
2. **The arm, prepared off the robot,** which is done before the conversion (the owner with the builder: [OWNER_TASKS.md](OWNER_TASKS.md#5-bring-up)).
   - Work on the follower's own bus board and the 7.5 V supply, never on the Duck's bus. All seven are prepared in one go before the conversion, and only one servo moves at a time ([the command](BRINGUP.md#the-arm-prepared-off-the-robot)).
   - Read every setting, then set the ID. The IDs run 40 to 46 from the trunk outward: shoulder yaw 40, shoulder pitch 41, elbow 42, forearm roll 43, wrist flex 44, wrist roll 45, gripper 46. `hollow/BUILD.md` numbers them so since 2026-12-09. Its warning stands: the arm is wired and powered only in the order of BRINGUP.md.
   - Clear old offsets and limits and centre the servo at 2048. Write the settings table and read it back: P 16, I 0, D 32, LeRobot's three gripper limits, and the protection registers set explicitly (7.4).
   - The shoulder yaw servo goes into the mount at the conversion (section 4).
   - The rest of the arm is built on the table, `hollow/BUILD.md` steps 4 to 9, indexing each horn by its table. After stage 1 has passed it goes onto the mount, which is on the trunk since the conversion, with the robot on its stand and nothing powered (steps 10 and 11).
3. **Stage 2: the arm on the robot**, on its stand, powered from its own 7.5 V supply through the follower's board, with the stop in that supply. The Duck is switched off, and the stage's program runs on the owner's PC.
   - Check the indexing, find the offsets and write the angle limits.
   - Run a step test per joint to settle the gains, and sweep each joint slowly.
   - The arm's part of the stored postures, and temperatures after holding.
   - Record each joint's load and position error during the sweeps and the stored postures. They set the saturation stop for Arm mode.
   - What a lost servo does is tested against the simulated bus (`robot/tests`), not by unplugging one.
   - The guard at its limits.
4. **The arm onto the Duck's bus** (the Duck switched off, the stop pressed: the plug is outside the body). The mount went into the neck socket at the conversion (`hollow/BUILD.md` step 3), and the pad was glued to the roof as the arm was fitted. Now the arm's chain goes onto [its own lead](WIRING.md#the-arms-lead) from the Duck's servo board.
5. **Stage 3: the whole robot on its stand,** the feet off the ground once the blocks are out.
   - First the independent stop: with the arm on its pad and hands clear, it must cut every servo.
   - The legs' settings read and filed, and their zeros checked, before the arm moves.
   - Stored postures.
   - Free jogging near the body: the guard must refuse before any contact.
   - The mode switches.
6. **Stage 4: standing on the floor on a tether.**
   - Reaching in the study's stance on the template, starting with the postures that have the largest support margin.
   - Then the walking set, from its hub.
   - In stages 3 and 4, record what stage 5 needs: as-built zeros and signs of every joint, timestamped telemetry with command against actual, foot contacts, the servos' limits, and the loop's latency.
7. **Stage 5: walking on a tether.**
   - Entered only when all of these hold:
     - section 10's items are settled;
     - the as-built masses have been checked in the walking repository;
     - recorded inputs have been replayed offline, with stale-data handling and the stop path verified *(since 2026-12-25 the stage's own command does the first: the policy runs on the robot's live readings while the legs are held, and nothing is sent; the tests on the simulated bus do the rest)*;
     - the arm's centre of mass computed on the robot agrees with the simulation's;
     - the walking repository's transfer tests have been repeated with the measured values, latency among them.
   - Then, in the walking repository's order but for one posture: a supported stand, a stop and unload check, a slow walk with the arm in the carry posture and the jaw empty (DESIGN 7.8), slow arm motion without load.
     - That repository's order has the arm parked for the slow walk. Here the program's Walk mode holds the arm at the hub's carry posture and starts from nowhere else, and park is not proven clear of the moving legs ([spikes/handoff](spikes/handoff/REPORT.md)).
     - So the policy file must have passed the walk with that carry posture in the walking simulation first (section 10).
   - Then this list's own additions: moving between carry postures while walking, only as decision 3 allows, and the switch from Walk to Arm and back on the floor.
   - Progression stops on any of the stop rules in the checklist. Compare each step with the walking simulation, and with the Duck's earlier walk if the optional check was done (section 2).
8. **Stage 6: the floor pickup**, with the legs held and the policy off, gated by the study's checks and DESIGN 7.8. Walking with a load is a separate gate: it waits until the walking repository has cleared a load, and that repository leaves pickup and arbitrary loads out of its scope.

## 9. Gamepad bindings, proposed

These start from upstream's bindings, which the owner's robot uses, and from DESIGN 7.10. In Arm mode the d-pad works as in phosphobot: tilt on up and down, roll on left and right. The sticks are swapped on purpose from phosphobot's layout, so the left stick moves in the plane in both modes, as it does for walking. Upstream reads only the d-pad's up and down. Left and right are new: they are the sideways value of the same hat, and `identify` confirms every index at stage 1.

| Control | Walk | Arm (legs held, policy off) | Park |
| --- | --- | --- | --- |
| Left stick | Walk forward, back and sideways, at upstream's ranges, narrowed until simulation clears them | Gripper forward, back, left and right, in the trunk's frame | — |
| Right stick, up and down | — | Gripper up and down | — |
| Right stick, sideways | Turn | Gripper turns left and right | — |
| D-pad up, down | Gait frequency trim (upstream) | Gripper tilts | — |
| D-pad left, right | Arm to the previous or next carry posture, only for moves decision 3 allows; otherwise nothing | Gripper rolls. With stored motions: picks a motion | — |
| X | Nothing: the jaw stays open in Walk until a load is cleared (upstream: projector) | Jaw open or close | — |
| Triggers | Nothing (upstream: antennas) | Jaw, finer: right closes, left opens, at a rate set by the pull. Both pulled: nothing | — |
| LB held | Faster gait, only if simulation allows it (upstream) | Fine speed | — |
| RB | The projector on or off, if fitted | Switch between free control and stored motions | — |
| A | Pause and resume: the legs hold their last targets (upstream). Held 1 s when idle: start (DESIGN 7.5) | With stored motions: go to the picked motion when none runs; pause or resume the one running. In free control: pause and resume | — |
| B | Stops the walk, with upstream's sound | Stop and hold | Held: torque off with the finger on the pad, then halt the Pi |
| Y | To Arm, when the robot stands still with its feet in tolerance | Back to the hub, then to Walk, paused. Accepted only in the walking stance and with the jaw open | — |
| Y held | Park | Park | Out of Park, to the hub |

- **The stop in each mode.** In Walk: B stops, A pauses, and releasing the sticks commands zero. In Arm: B. In every mode: the independent stop of decision 9, which also drops the arm.
- **Sticks after a lost link.** Nothing resumes until both sticks are centred and A is pressed.
- **Sticks after a mode switch or a resume.** Nothing moves until both sticks are centred.

What phosphobot (MIT licence, read at `a5de051`) shows:

- Its gamepad control runs in a browser, which sends about 30 relative moves a second to a server that solves the arm's pose with PyBullet. Only the bindings are taken from it.
- It stops sending when the browser reports the gamepad gone. But nothing watches for a link that freezes, nothing checks that a pose can be reached, it writes no speed limit, and its stop only stops sending. The SO-Duck adds a link watch, the guard, speed limits, a stop that holds, and the independent stop.

## 10. What the walking repository still has to settle

These questions were the owner's walking repository's. They were settled in simulation on 2026-12-23, with that repository read. Of it, this repository has the policy file's checksum, what its contract asks of the program, and the posture it stops in, which the program needs. The policy, its contract and its training are not here. The figures are this repository's own runs, in [spikes/walking](spikes/walking/REPORT.md), run on the parts of 2026-12-27.

- **Which file is the candidate.** The one the report names by its checksum.
- **Where the robot's program differs from training's contract.** The policy's contract file says how, and the program follows it:
  - the phase is advanced before the observation is read, where upstream's program reads first;
  - a goal moves by at most 5.24 rad/s, a limit that is commented out in upstream's program;
  - the past actions are given newest first, as upstream does. The file was scored that way, so that is how it runs, whatever order its training used.
- **The carry posture.** `fold_waypoint`.
- **The action delay.** A built robot's delay is not known. It is measured from the telemetry of stages 3 and 4 and fed back. Stage 3 takes off what the simulation's own servos lag, 57 ms in the arm and 42 ms in the legs. The policy did not fall while readings and goals together were up to 60 ms later than that. At 80 ms it fell in 2 of 6 runs, with the delay split evenly and with most of it in the readings.
- **The arm's servos at their torque limit.** Where the arm holds as hard as its servos can, a move while walking keeps a joint at its simulated limit for up to 1.90 s; with the softer hold of P 16 it does not reach the limit, and lags up to 6.2° instead. The robot walked through both. The figures for each move are in [BRINGUP.md](BRINGUP.md)'s rules. On the robot, the load and position-error watch of section 5 and the saturation stop defined in section 4's checklist apply, in Arm mode as well as in Walk.
- **Tried since:** a dead and a frozen IMU, sideways walking and turning, joint sag and flex of the printed parts, sensor lag and battery sag. **Not tried:** a load in the gripper beyond a first look, and contact of the arm with the body, which stayed at least 15 mm away.
- **As-built masses.** The model's masses of the printed parts, the cables and the Pi's place are fed back to it, and its checks are run again. Nothing is weighed. Its SO-Duck training (`training/soduck_randomize.py`) scales every body's mass by 0.9 to 1.1, the arm's included, and adds −0.05 to +0.1 kg to the trunk, and moves the arm's centre of mass by up to 10 mm on each axis. That covers the printed parts many times over: ±10 % of the arm and mount is about ±68 g. That the Duck's own body falls inside its ranges is assumed, not checked. If it does not, stage 5's tethered walk shows it, and the ranges are widened and the policy trained again, with no weighing then either.

## 11. Parity and upgrades

Checked against the program on `main` on 2026-12-11. The third column says where each row is in `robot/`, tested against a simulated bus and gamepad only (robot/README.md).

| The Duck now | The SO-Duck | In the program |
| --- | --- | --- |
| Walking by gamepad, pause, gait trim, faster gait | The same bindings: left stick and right stick to walk, A to pause, D-pad up and down to trim the gait, LB held for 1.3 times faster. The ranges are upstream's, or narrower ones if the policy file was cleared for less; the faster gait the same way, and the first walk's policy is not cleared for it. | `soduck/gamepad.py` (`intents`), `soduck/policy.py` (the clearance), `soduck/walk.py` (trim and 1.3 as upstream) |
| Head mode: the sticks pose the head | Arm mode: the sticks move the gripper in space, with a guard. Stored motions, park and pickup. **Upgrade.** | `soduck/arm.py`, `soduck/guard.py`, `soduck/motions.py`, `soduck/library.py`, `soduck/modes.py` |
| Four head joints and the head | Gone. The arm takes their place: six joints and a jaw. The policy's four head inputs stay, as the policy's contract says. | `soduck/hwi.py` (head joints report their targets), `soduck/com.py` |
| Eyes, projector, antennas, speaker | As decision 5: the speaker in the body; the eyes, the projector and the antennas stay in the head, unplugged. The program keeps their switches. In Walk the projector moves from X to RB, B stops the walk with its sound, and the triggers move the jaw in Arm instead of the antennas. | `soduck/gamepad.py`, `soduck/walk.py` |
| IMU, foot switches, `duck_config.json` | The same; the configuration is extended for the arm: its offsets, its signs and the saturation stop's figures. | `soduck/hwi.py`, `soduck/config.py` |
| Servo tools, soft start, recording and replay, low-pass | Counterparts for seventeen servos, with telemetry for latency. Replay and the low-pass are upstream's, on the legs. | `soduck/servotools.py` (`status`, `on`, `off`, `step`), `soduck/controller.py` (stiffness 2 for 1 s at start, `Recorder`), `soduck/walk.py`, `tools/latency.py` |
| Starts walking at every login | Idle at boot, started by the operator with A held, after the start checks. **Safer.** | `soduck/modes.py`, `soduck/controller.py` (`start_checks`) |
| Nothing happens when the gamepad is lost; the last command stays | Link watch. **Upgrade.** | `soduck/gamepad.py` (link watch) |
| A dead IMU goes unnoticed | IMU check: dead or frozen. **Upgrade.** | `soduck/watches.py` (`ImuWatch`) |
| No battery or temperature watch | Both, and the arm servos' load, and a servo that lets go. **Upgrade.** | `soduck/watches.py` (`BatteryWatch`, `TemperatureWatch`, `SaturationWatch`, `LetGoWatch`) |
| The pause button and the power switch are the only stops | Pause in Walk (A), a stop that holds in Walk and Arm (B), and an independent stop on the servos' supply. **Upgrade.** | `soduck/gamepad.py`, `soduck/modes.py`; the independent stop is wiring, not program ([WIRING.md](WIRING.md)) |
| Power-off at any moment | Park first (Y held), with shutdown from the gamepad (B held in Park). **Upgrade.** | `soduck/gamepad.py`, `soduck/modes.py`, `soduck/commands.py` |

## 12. Where each item of this list went

A record of the check on 2026-12-23, against `main` at `23aea4a`. What was open then has a code. The [roadmap](ROADMAP.md) carries it from there, and says which have been [finished since](ROADMAP.md#codes-taken-off).

| Item | On 2026-12-23 | Evidence, and the code of what is open |
| --- | --- | --- |
| Decisions 1 to 9 (section 0) | Done: the recommendations stand | [Defaults](OWNER_TASKS.md#decisions-that-wait-on-no-one). Publishing the fork holds up nothing. |
| The record of the Duck (section 2, DESIGN 7.12) | Not needed first since 2026-12-23: its readings moved to stages 1, 2, 3 and 5 | #91, #92, #94, #96, #98, #99 for the tested parts. B15 |
| The test print (section 3, DESIGN 7.1) | Dropped on 2026-12-23: one print job | The seats are opened in CAD, #105 |
| Cable route and lengths (DESIGN 7.2) | Done in CAD | #18, #22 |
| Order of shell, mount and arm | Done in CAD | #48, #79 |
| The Pi's place (DESIGN 7.3) | Done in the model with 61 g and the cables; the fit is tried at the conversion | #23, #74, #79. B7 for the lights and speaker |
| Power budget, voltage limits, diagram, stop rating | Done by calculation | #23, #49, #78. B4, B6 and B8 for the rest |
| Weights for the walking model | Done: the hand-off file matches today's model, and the walking trials ran on the parts of 2026-12-27 | #24, #74, [report](spikes/walking/REPORT.md) |
| Stored motions (DESIGN 7.6) | Done in simulation: 58 targets at the study's stance and 57 at the walking stance, all of which keep the robot on its feet on legs that give way | #26, #38, #74; B13 for the walking hub |
| Carry postures | Done in simulation: `fold_waypoint` | #24, [report](spikes/walking/REPORT.md) |
| The guard | Done in simulation; the Pi is timed at stage 1 | #21, #35. B15 |
| Accuracy budget | Done | #20. B10 for the program's part |
| Bring-up checklist, falls, lifting (DESIGN 7.8) | Written and reviewed | #16, #30, #32, #33, #83. B5 for the stand |
| Strength of the printed parts, added since | Settled in simulation on 2026-12-23 and 25, with little margin in ordinary falls and none in harder ones. In simulation the mount keeps a factor of at least 1.14 in all 213 ordinary falls from standing, onto a floor that gives 5 to 23 mm. In 30 of 215 harder falls, onto one that gives 2 to 13 mm, it goes under 1, and nothing is claimed for wood or tile. The neck screws stay within their allowance only if their holes give by up to 1.15 mm. Another risk is the yaw servo's four screws in a default fall ([strength](hollow/STRENGTH.md), [screws](hollow/SOCKET_LOADS.md)) | #62, #64, #76, #85 to #90, #93, #95, #105, #113, #117 |
| Hardware layer, arm program, free control (section 5, DESIGN 7.5) | Done on the simulated bus | #19, #25, #27, #51, #57, #78 |
| The policy's inputs | Done: each policy file brings its contract | #27, [report](spikes/walking/REPORT.md) |
| Safety watches, faults, falls | Done on the simulated bus | #29, #31, #70 to #72, #80. An IMU that dies while walking: [report](spikes/walking/REPORT.md#what-the-program-does-differently-now) |
| Gamepad driver and bindings (section 9, DESIGN 7.10) | Done with simulated controls | #19, #25, #39, #80. For the first walk's policy the ranges are held to 0.12 m/s ahead and back, 0.15 m/s sideways and 0.8 rad/s of turning |
| Servo tools (DESIGN 7.4) | Partly done | #28, #67, #69. B9 |
| Tests in CI | Done | #27, #35. The walking simulation is run by hand: it needs the policy file, which is not public |
| Install steps and the fork | Written; the fork is made and not published | #25, #27. B11 |
| Print and buy (section 6) | Not started | The [gates](ROADMAP.md#gates) |
| The conversion (section 7) | [Guide](CONVERSION.md) written, not started | The [gates](ROADMAP.md#gates) |
| Bring-up (section 8) | 0 of 6 [stages](docs/STAGE_REVIEW.md) passed | The [gates](ROADMAP.md#gates) |
| Section 10 | Settled in simulation | Run on the parts of 2026-12-27. The action delay and the as-built check come from stages 3 and 4 |
| Parity (section 11, DESIGN 7.11) | Done against the program | #55. B7 for the parts from the head |
| Documents (DESIGN 7.9) | Written | #34, #36, #37, #39, #40, #50, #53 |
