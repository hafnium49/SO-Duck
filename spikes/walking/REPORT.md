# Walking: which policy, in which arm posture, and what the program must do

Written 2026-12-23 for package 7.7 of [DESIGN.md](../../DESIGN.md). **Simulation only. No SO-Duck has been built**, and nothing here was tried on a robot. The figures come from [`trials.py`](trials.py), [`reach.py`](reach.py), [`free.py`](free.py) and [`program.py`](program.py) in this folder. [`results.json`](results.json) has the counts of `trials.py`, and a [test](../../robot/tests/test_walking_report.py) holds the tables of falls to it. Those of the others stand in this report and in the five kept outputs of `reach.py` and `free.py`. [What is not kept here](#what-is-not-kept-here) says which runs only the owner can repeat.

**These are the figures of the last parts and of quicker steps, 2026-12-27.** The owner's policy went through all of it again: the trials, the clearance, the whole program and the walks for stage 5. Two things changed since the runs of 2026-12-26:

- **The steps come 1.1 times as quick,** for the sake of the printed parts ([why](#why-the-steps-are-quicker)). *The normal gait* below is that one.
- **The arm and its foot are heavier,** by 33 g: a stronger [forearm link and shoulder part](../../hollow/LINK_STRENGTH.md) and [two brackets](../../hollow/TRUNK_BRACKETS.md) beside the neck socket. The robot weighs 2.33 kg here, on the [`robot.xml`](../../hollow/robot.xml) whose SHA-256 begins with `8957cc39`.

The trials, the clearance, the walks for stage 5, the reaches and free control ran on just those parts. The longer runs were begun again on them: the walks over and over, the program's runs, the floors, the mats and the comparison with the stock Duck. The legs' current came to the same within 0.1 A as on parts that weighed less than 1 g apart, of which its table is. The public policy's column is still of the parts of 2026-12-23.

The stick asks for at most 0.15 m/s sideways and not upstream's 0.2, and for at most 0.8 rad/s of turning and not 1.0 ([why](#why-sideways-and-turning-are-slower)).

## The answer

- **For the first walk on a tether: the policy file with SHA-256 `1d051b88ef82c6c5636579ae129f4019be2c57b5517b8963f547b5f0de8dc1ea`,** the owner's own, from the owner's private walking repository. At the normal gait, 1.1 times upstream's steps, it did not fall once in the 871 trials that its clearance rests on: every direction at full stick on fourteen slightly different robots, and stands, stops and pauses at different moments of the stride.
- **With these limits:** the arm at `fold_waypoint`, the jaw open, and 0.12 m/s forward and back, 0.15 m/s sideways and 0.8 rad/s turning. Upstream's stick reaches 0.15 m/s forward and back, 0.2 m/s sideways and 1.0 rad/s. The trials here walked at 0.15 m/s ahead and back where nothing else is said, so they asked more of the robot than the program does. **Not the faster gait** (LB, and the d-pad's trim up to it): on these parts it fell in none of its 280 trials at full stick, but it did once on the parts before, and the worst robots fall more often from 1.2 times upstream's steps on ([the count](#why-the-steps-are-quicker)). So `report.py --normal-gait` keeps it off. The limits are in the policy's [clearance](../../robot/soduck/data/cleared/1d051b88ef82c6c5636579ae129f4019be2c57b5517b8963f547b5f0de8dc1ea.json), and the program keeps to them.
- **The public policy** (`3c606f93…3a1067`) is not cleared. It stays up with the arm folded, but it walks crooked, and it falls with the arm overhead.
- **It is still a first walk on a tether.** The clearance counts the standing, walking, stopping and pausing trials alone. An IMU or a leg servo that dies in mid-stride still ended in falls ([below](#what-the-program-does-differently-now)), and so did hard pushes. Ankles set 6° off fell too, and the program now refuses to walk on them. What no trial shows is [below](#what-this-does-not-show) too.

| 20 s forward at full stick, floor friction 0.6 | Owner's policy | Public policy |
| --- | --- | --- |
| Arm at `fold_waypoint` | 2.30 m, 0.39 m to the side, turned 23° | 1.84 m, 1.09 m to the side, turned 49° |
| Arm parked | 2.30 m, under 0.01 m to the side, turned 12° | 0.32 m, 0.53 m to the side, turned 95° |
| Arm overhead | 2.08 m, 0.50 m to the side, turned 29° | falls before it walks |

## The robot in the simulation

[`sim.py`](sim.py) puts it together from public files at every start, so a changed part shows by itself: upstream's legs, feet and servos; the trunk, mount and arm of [`hollow/robot.xml`](../../hollow/robot.xml); and the 117.1 g of cables, electronics and connectors of [`handoff.json`](../handoff/handoff.json). The owner's policy was tried on the last parts, the public one on those of 2026-12-23. It weighs 2.33 kg, of which the arm, the mount and the brackets are 0.74 kg. The policy gets its inputs through the program's own code.

One of the fourteen robots is the nominal one. Nine differ from it in one thing each: the floor, a mass, or goals that arrive one step late. The other four have every fault at once: a soft arm on a flexing mount, a low battery, 1° wrong ankle zeros, noise, and goals and readings that are each one step late.

## What was tried

Falls in trials, each family at its worst grouping. `python spikes/walking/report.py` prints all of it.

| Family | Owner's policy | Public policy |
| --- | --- | --- |
| Standing, walking and stopping, arm folded, fourteen robots | 0 in 84 | 0 in 84 |
| Stops from eleven kinds of command, both gaits | 0 in 306 | 0 in 306 |
| Twenty directions at full stick, fourteen robots | 0 in 280; the faster gait 0 in 280 | 4 in 280; the faster gait 1 in 280 |
| The arm moving between fold, overhead and park during a walk or a stand | 0 in 48 | 24 in 48, every one with overhead in it |
| One arm joint 5° off the carry posture | 0 in 72 | 0 in 72 |
| 20, 50 or 100 g in the gripper, unknown to the program | 0 in 54 | 0 in 54 |
| Goals and readings up to 60 ms late together; noise; an offset accelerometer | 0 in 102 | 0 in 102 |
| IMU alone 60 ms late; 100 ms late | 1 in 6; 6 in 6 | 0 in 6; 1 in 6 |
| Soft arm joints, flexing mount, battery down to 5.4 V | 0 in 54 | 1 in 54, at 5.4 V |
| Leg zeros 3° off, ankles or hips | 0 in 24 | 2 in 24, the ankles |
| Ankle zeros 6° off | **12 in 12** | **12 in 12** |
| A push of 2 N at the wrist for 0.1 s | 0 in 16 | 0 in 16 |
| A push of 4 N; of 6 N | 3 in 16; 6 in 16 | 6 in 16; 12 in 16 |

- **The leg zeros matter most.** Both policies fall with the ankles set 6° off. At 3° the owner's fell in none of 12 here and twice in 12 on the parts before, so 3° is about the edge. [Stage 3](../../BRINGUP.md#stage-3-the-whole-robot-on-its-stand) holds each ankle against its twin before any walk.
- **What each command gives, on the nominal robot, the owner's policy:** 0.11 m/s forward, 0.13 m/s back, 0.09 to 0.12 m/s sideways, and a full turn in about 8 s. A turn wins over a walk: with both sticks full it turns on the spot. A small stick does not move it: tried by hand, nothing at 0.05 m/s, and it walks at 0.06.
- **The arm touches nothing.** At `fold_waypoint` the guard's bound to the body never fell below 15 mm in the walks of the fourteen robots, soft arms included. Parked, the arm stays at least 75 mm from the moving legs over 4,320 leg postures of 80 walks and stops ([hand-off](../handoff/REPORT.md#carry-postures-decision-3)).

### Why sideways and turning are slower

With the gamepad's full ranges, one of the 871 trials on the parts of 2026-12-25 fell. A robot with every fault at once walked forward, to the left and turned, all at full stick, stopped, and fell after the stop. With 0.15 m/s sideways one fell again, on the same robot, in the same way, after walking forward and turning left. The clearance allows no fall, so the ranges had to come down.

One fall says little about the cause, and trying again until none falls would say nothing. So the same twenty commands were given to the four robots with every fault at once over and over, each time with other noise:

| Parts | Sideways | Turning | Falls |
| --- | ---: | ---: | ---: |
| Parts of 2026-12-23 | 0.2 m/s | 1.0 rad/s | 0 in 2,400 walks |
| Parts of 2026-12-25, first version | 0.2 m/s | 1.0 rad/s | 3 in 800, two turning left and one turning right |
| Parts of 2026-12-25 | 0.15 m/s | 1.0 rad/s | 2 in 2,400, both forward and turning left |
| Parts of 2026-12-25 | 0.15 m/s | 0.8 rad/s | 0 in 2,400 |
| The same with a neck mount 9 g heavier | 0.15 m/s | 0.8 rad/s | 0 in 2,400 |
| The same with the final neck mount, 10.8 g heavier | 0.15 m/s | 0.8 rad/s | 2 in 2,400, both forward and turning left |
| **The last parts, steps 1.1 times as quick** | **0.15 m/s** | **0.8 rad/s** | **1 in 2,400, walking back** |

So the limits make these falls rare and do not end them. Upstream's steps on the last parts had 4 in 2,400, two of them forward and turning left. Both falls of the last row but one are of one robot, whose ankles both read 1° off to the same side, and of one command. That command on that robot, 600 times with other noise at each turning speed: 27 falls at 1.0 rad/s, 4 at 0.8, 1 at 0.7 and none at 0.6. The clearance stays at 0.8: its own 871 trials have no fall, a sound robot has none either, and the first walks are on a tether. Whoever turns while walking and wants more margin turns with half the stick. *First version* is a forearm 0.1 g heavier, before its joint with the servo seat was corrected. The outputs of these walks are [not kept](#what-is-not-kept-here).

**Walking ahead and back is held to 0.12 m/s.** Back: in the whole program, with stage 5's walks repeated on the four robots with every fault at once, 5 of 256 walks back at 0.15 m/s fell at the steps of now, late in the walk or at its end. At upstream's steps it was 0 of 220, and with the stick 0.8 over 0 of 256 at the steps of now. That is what the quicker steps cost. The sound robot fell in none of its trials. So the clearance gives the full stick back 0.12 m/s. With that 1 of 221 fell at full stick and 0 of 221 with the stick 0.8 over. Slower ones still set off: at 0.094 m/s, stage 5's least, each robot went back by a quarter of a metre or more in eight seconds. Ahead: with servos that [rub harder under load](#servos-that-rub-harder-under-load) or have [play in their gears](#servos-with-play-in-their-gears), most falls were at full stick ahead. For a day the operator's page asked for a stick a little short of its end. Now the program sees to it, since 2026-12-28. It costs a fifth of the pace: 1.87 m in 20 seconds in place of 2.29, still a little more than the stock Duck's 1.84 at its own full stick.

**A small command moves nothing.** The nominal robot, five seconds on one command:

| Told | Stands still | Walks |
| --- | --- | --- |
| Forward or back | 0.05 m/s | from 0.08 m/s |
| To its left | 0.09 m/s | from 0.10 m/s |
| To its right | 0.10 m/s | from 0.11 m/s |
| Turning | 0.1 rad/s | from 0.2 rad/s |

### Why the steps are quicker

Each step rocks the arm, and that is what wears the printed parts ([STRENGTH.md](../../hollow/STRENGTH.md)). A quicker step is a smaller one. In the simulation the neck mount lasts 1.8 times as long at 1.1 times upstream's steps on a robot as designed. On the four worst ones it is 0.9 to 2.1 times, and the shortest of their lives doubles ([the hours](../../hollow/STRENGTH.md#walking-tires-it)). On the lighter parts of 2026-12-26 it was 1.7 times as designed. So [`many.py`](many.py) counted what quicker steps cost: the four robots with every fault at once walk the twenty commands thirty times over, each time with other noise and begun at another moment of the stride.

| Steps, times upstream's | Falls on the parts of 2026-12-26 | On the last parts ([output](many.txt)) |
| ---: | ---: | ---: |
| 1.0 | 1 in 2,400 | 4 in 2,400 |
| **1.1, the normal gait now** | **0 in 2,400** | **1 in 2,400** |
| 1.2 | 7 in 2,400 | 6 in 2,400 |

At 1.1 the falls are as rare as at upstream's steps. At 1.2 they are more often than at 1.1, on both sets of parts together 13 against 1 in 4,800. Against upstream's 5 that may still be chance. The clearance names the gait, so the program walks at it by itself, and the trim on the d-pad goes neither below it nor above it. A policy whose clearance names none walks at upstream's steps.

### Arm moves while walking

None is offered: in Walk the program holds the carry posture (decision 3). The owner's policy did not fall during any of these at the program's own speed limits, so the figures are here for the day one is wanted. *Stiff* is the arm servo of the SO-101's model, *soft* the program's P 16 as Rhoban's servo model has it.

| Move | Takes | At the torque limit, stiff and soft | Largest error, stiff and soft |
| --- | --- | --- | --- |
| `fold_waypoint` to `overhead` | 2.83 s | 1.12 s, 0 s | 0.6°, 5.3° |
| `overhead` to `fold_waypoint` | 2.83 s | 1.90 s, 0 s | 0.8°, 3.6° |
| `fold_waypoint` to `park` | 1.95 s | 1.30 s, 0 s | 0.6°, 2.6° |
| `park` to `fold_waypoint` | 1.95 s | 0.54 s, 0 s | 1.4°, 6.2° |

## Where it stops

After every stop the owner's policy stands the same way: the feet 163 mm apart and side by side within a centimetre, the toes turned in by 10° and 13°, and **the trunk leaning 15° to the left**. That is how it stands, not a fault of a trial. Over 306 stops no leg joint was more than 0.4° from the mean and no foot read more than 2.6 mm and 0.8° from it; on the four robots with every fault at once, 3.7 mm and 2.0°.

The program needs the ten angles, so they are in the policy's [clearance](../../robot/soduck/data/cleared/1d051b88ef82c6c5636579ae129f4019be2c57b5517b8963f547b5f0de8dc1ea.json).

The arm can't work from a leaning trunk. So the [walking hub](../stored_motions/REPORT.md) is this stance with the trunk level, and the program moves the legs there before the arm does anything. In the simulation the feet slide by up to 9 mm in that move, and the policy starts again from the hub without a fall.

## Reaching

The legs' servos give way under load, and the arm changes that load as it moves. [`reach.py`](reach.py) plays every stored motion on such legs, without the policy: out, two seconds there, and back.

- **Without a correction** the trunk leans after the arm, which loads the legs more, and 45 of the 61 motions then offered at the walking stance and 39 of 62 at the study's tip even the nominal robot over.
- **So the held legs' goals are trimmed** until the readings are on the stored angles ([`settle.py`](../../robot/soduck/settle.py)).
- **5 mm of support is still too little.** With the trim, 44 of 79 motions at the walking stance and 27 of 80 at the study's still tipped the robot over on one or more of seven slightly different robots.
- **What helped:** 54 of these reaches got a posture with 9 to 24 mm of support, and every reach now plays at 12°/s instead of 30°/s, which gives the correction time ([stored motions](../stored_motions/REPORT.md#staying-on-its-feet)). Those that still tipped a robot over are left out.
- **What is offered now** stays up on all seven and on two more with twisted ankles: 57 targets at the walking stance and 58 at the study's, with overhead at both and the pickup at the study's ([`reach.txt`](reach.txt)).
- **One thing in how `reach.py` counts changed on 2026-12-27.** It puts the robot down with a mount that has not bent yet, and in the first second, before anything moves, the trunk swings by 9 to 11° and comes back. On the last parts that swing passed the limit of 10° on one of the nine robots, by 1.4°, and all of its 59 motions counted as falls, though it stood upright a second later. So that first second is no longer judged. A robot that goes over in it still leans when the next one begins, and the control still falls: with 2° of twist the same robot tips over at 9 of 59 motions.
- **Also with the feet as a person sets them down.** The policy stops with one foot a little ahead and the toes turned in. The stands of the bring-up and a person's hands put the feet where the hub has them. From there targets 50 and 53 at the walking stance tipped one of the nine robots over, though they stay up where the policy stops. They are taken out, and all others stay up on all nine ([`set_down.txt`](set_down.txt)). Target 75 at the study's stance is out as well: with the neck mount 9 g heavier it tipped two of the nine over. With the last parts targets 24 and 56 at the walking stance each tipped one over, and [got postures with more support](../stored_motions/REPORT.md#staying-on-its-feet).
- **On Ducks as stage 3 leaves them, nearly every reach stays up too.** The nine robots have legs whose zeros are all but right. 20 made-up Ducks have what is [left in the zeros](#everything-at-once) after the stand, and 0.5° of play in every gear. At the walking stance none of them tips over in 59 reaches each. At the study's stance one tips over as it parks and one in target 92, and one, whose trunk lay 2° askew on the stand, does not stand up at all. Without that last one it is 2 of 2,339 reaches; on 2026-12-27 it was 16, on nine of the Ducks. So a reach that fails at [stage 4](../../BRINGUP.md#stage-4-standing-on-the-floor-on-a-tether), over the mat, is one that this robot is not to have. The counts are in [`levelled_reach.txt`](levelled_reach.txt).
- **What made them firmer** (2026-12-28): four targets got [postures with more support](../stored_motions/REPORT.md#staying-on-its-feet), and the held legs lean against a tilt that only the IMU sees ([`settle.Upright`](../../robot/soduck/settle.py)). With a zero that is a degree off, the readings are on their angles while the trunk leans 1° to 2° more than the posture has it, and nothing took that back. How the trunk stands is read at the hub, so the board's own tilt does not count.
- **That leaning must not feed a swing.** With 1° of play the trunk rocks over it once in about 2 s. Answered slowly alone, 0.4 of the lean each second, that swing grew: 24 of 1,080 reaches tipped a robot over, where 11 did without. So the quick part of the lean is answered at once, by 0.8 of it, and with 1° of play none of them tips a robot over now ([`play_reach.txt`](play_reach.txt)). An IMU 0.06 s late, or one with 0.3° of noise in each reading, changed little: of the 126 hardest reaches two and none tipped a robot over, with a sound one none.
- **The swing is damped from the first moment off the hub.** What counts as upright is known only after two seconds or more of standing there. But a swing shows against anything that stays, so its damping does not wait for that (since 2026-12-29). With 1° of play 15 of 16 draws of the four worst robots stay up as they are let go with the arm on its pad, where it was 12.
- **An IMU's own errors would move the legs as well,** so what it could make of a lean by itself is left out. With a board turned by 5° about the vertical the legs of a sound robot would else lean by 2.5° in a far reach, where it is 1.1° now. An accelerometer that reads 0.9 m/s² too much along its up axis would give 4.6° at the study's stance and 2.6° at the walking one, now 2.0° and 1.4°.
- **Twisted soles are the weak point.** Those two have ankles that read 0.5° off in opposite directions. With twice that, 6 of the 61 motions then offered at the walking stance tip one of the two over (9 of 59 on the last parts), and the other leans over before it reaches, in this replay without a policy; at the study's stance 18 of 62 tip a robot over, its park among them. Since 2026-12-25 the program takes that twist out of the ankles' zeros when it stands after a walk ([11](#what-the-program-does-differently-now)). Stage 3 shows it from the readings, and stage 4 starts with the reaches that have the most support.

### Free control

Under free control the legs stay where they are, and the guard takes a step only where it finds enough support on rigid legs. [`free.py`](free.py) pushes the sticks for up to a minute from the hub and from every stored motion, on the same nine robots and the same legs. A jog that starts from a stored motion starts at its end, or part way out, where the legs reach the lean that the rule allows. As for the reaches, a robot counts as tipped over once its trunk is more than 10° from where the legs hold it.

| Support kept to the front, and to the sides and back | Largest lean at the start | Sticks | Walking stance: jogs that tip the robot over | Study's stance |
| --- | --- | --- | ---: | ---: |
| 16 mm, 16 mm | any, so at the ends of the reaches | random, 60 s | 28 of 540 | 1 of 540 |
| 12 mm, 12 mm | 10° | random, 60 s | 2 of 558 | 4 of 567 |
| 12 mm, 12 mm | 5° | random, 60 s | 2 of 558 | 4 of 567 |
| 16 mm, 16 mm | 10° | random, 60 s | **8 of 1,080** | 0 of 567 |
| **34 mm, 16 mm: the program's rule** | **10°** | random, 60 s | **0 of 540** | **0 of 558** |
| **34 mm, 16 mm: the program's rule** | **10°** | pushed to the front, 30 s | **0 of 540** | **0 of 558** |

- **16 mm on every side was the rule of #111, and it was not enough.** Its run had shown 0 of 1,125. That was one random jog for each start and robot, and the zero was luck: with targets 50 and 53 gone the later starts drew other random numbers, and 6 of the 540 jogs at the walking stance tipped the robot over. A second draw gave 2 more.
- **All eight went over the toes.** In the seconds before, the rigid-leg figure had them 16 to 26 mm inside the front edge of the soles. The legs give way as the weight goes forward, and more so with the load on one foot. From 34 mm on the trunk leaned at most 3.2° after the arm; to the sides and the back it was at most 2.5° from 16 mm on. So the front gets its own figure. The sides keep theirs, for the study's hub has only 16.9 mm to the back.
- **The rule was chosen on the first two draws and tried on a third,** and then with sticks that push forward all the time. As a control, 120 forward jogs of two of the robots at the walking stance ended in 2 falls with 16 mm to the front, and the same 120 in none with 34 mm.
- **It takes the lean limit too.** Every jog in the first row that tipped the robot over started where the legs lean the trunk by 14° or more, and kept its 16 mm all the way. Two of the 28 robots at the walking stance fell before their jog began, at targets 50 and 53, which are no longer offered.
- **What that leaves in practice:** a jog starts at a hub, overhead or at target 19. From any other target the program asks to go back to the hub first. Until the first refusal a straight jog from the walking hub goes about 17 cm forward, 24 cm to the left, 30 cm down, and 3 to 4 cm back, to the right and up. From the study's hub it goes 24 cm forward, 16 cm down, 4 cm to the left, 2 cm up, and hardly at all back or to the right. From the study's pickup, which has 29.4 mm to the front, no step goes any more, and at a park the guard refuses every one.
- **54 of the 1,098 jogs in each of the last two rows never moved:** those from both parks and the pickup, and those part way to the walking set's target 29 and the study's 66 and 77. They show nothing.
- **On a stand the guard's own 5 mm stay.** In stage 2 the stand carries the robot: with 12 mm, as before, an arm that a hand had stood 4° back at two joints was refused at once, and the stage stopped. So do stage 3's jogs up to the guard's limits: with 16 mm five of the six ended at the support, and a guard that saw no body would have passed.
- **What this does not show:** a flat floor, the jaw empty and the feet where they belong. A person's jogs are not random. A zero in 1,098 still allows for a rate of about 3 in 1,000. The result files are [`free.txt`](free.txt) and [`forward.txt`](forward.txt). The outputs of the first four rows [are not kept](#what-is-not-kept-here), and the first three ran on the motions of an earlier state.

**A dead end is the one exception.** Something that stops the arm on its way to a reach, further beside its path than the program forgives (some degrees, by the joint), leaves it where no checked way leads back, and mostly where the legs lean the trunk by more than 10°. Without a jog only the stop is left, which drops the arm. So there a jog starts at any lean. It keeps the support that it starts with, up to the rule's figures, and leads the arm back to its path.

- **Hardly one of these tips over:** 0 of 504 jogs at the walking stance and 1 of 513 at the study's, that one before the jog began ([`dead_ends.txt`](dead_ends.txt), `free.py --dead-ends`). Until the legs [leaned against what the IMU sees](#reaching) it was 2 and 1. On the parts of 2026-12-23 it was 19 and 3 with 16 mm as the most to the front too, and 2 and 2 like this. The operator is told to hold the robot by its body first ([OPERATOR.md](../../robot/OPERATOR.md)).
- **Not every place has that way out.** At 215 of the 719 places drawn at the walking stance and 231 of the 744 at the study's the guard lets no jog start at all, mostly because the arm is too near itself. There only the stop is left: one hand holds the robot by its body and the other presses it.

## What the program does differently now

Each of these came out of the trials or of the review of this work. The program has them, with tests.

1. **It never freezes the legs in stride.** A pause, a lost gamepad link, a park and a dead IMU used to switch the policy off at once, or to wait without an end. Holding the legs at once made the robot fall in **172 of 480** pauses. Then the policy was told to stop, and the legs were held once the robot stood still, after 1.5 s at the latest: **0 of 480**, and 0 of 192 on the four worst robots. Since 2026-12-27 it goes on balancing for two seconds more, until the soles are read (item 13): the legs are held 2.8 to 3.4 s after the press, in 60 pauses.
2. **A dead IMU.** The policy cannot balance on a dead reading, and the IMU's two halves are needed for different things. Gravity it gets as the robot last stood on the policy, or, when it walked off at once, from where the clearance says this policy stands: it leans, and the held legs do not. The turning it gets from the legs (since 2026-12-25): the feet on the floor do not turn, so what their joints did in one cycle is how the trunk turned. Then it is told to stop. A frozen reading counts as dead after 0.1 s while walking (0.5 s elsewhere).

   | An IMU that dies in mid-stride, owner's policy | Nominal robot | Four robots with every fault at once |
   | --- | --- | --- |
   | Hold the legs at once, a frozen one noticed after 0.5 s (the program until 2026-12-23) | 78 falls in 288 | not run |
   | Stop first, on the dead reading | 45 in 288 | not run |
   | Stop first, all from the last stand (until 2026-12-25) | 7 in 288 | 106 in 384 |
   | **Stop first, gravity from the last stand and three tenths of the turning that the legs show (now)** | **0 in 288** | **8 in 384** |

   Three tenths, because the joints' noise is as large as the turning itself. The share was chosen on the parts of 2026-12-25 before the final neck mount, on the 192 trials of the worst robots at the full ranges of the stick and the normal gait: 4 falls with 0.2 of it, 2 with 0.3, 3 with 0.4, 26 with 0.5 and 86 with all of it. On the last parts and at the quicker steps those 192 gave 2 falls, and the other 192, at the faster gait, 6. The last stand alone gave 67 and 39. The gain is this policy's: the public one fell 8 times in 384 with it and 9 times without. So a new policy file needs these trials again.

   One axis of the gyro can also die alone, and then the policy and the fall watch are blind to a turn about it. The trunk of a walking robot never holds still about any axis: in all 60 walks for stage 5 the quietest turned to and fro by 0.2 rad/s or more. So an axis that keeps its value for half a second of a walk counts as a dead IMU, since 2026-12-26.

   So it helps, and it is not a cure: an IMU that dies while walking can still end in a fall. The tether is there for it. Afterwards the arm still parks, so the power can go off with the arm on its pad.
3. **A leg's servo that stops answering no longer ends the walk at once.** It holds its last goal, and a stop on such a leg is when the robot falls. So for ten seconds the policy walks on slowly, at 0.08 m/s straight ahead, on that servo's last reading, and the program says to take hold of the body and press B. A second silent servo, a dead IMU or a lost gamepad link ends it too. Any other silent servo, a bus that answers nothing and a robot that was told to stand get the stop as before. A stage of the bring-up steps on for three seconds, tells the person beside the robot to take hold of it, and stops.

   | Falls after a leg's servo goes silent, each of the ten at twelve moments of the stride | Nominal robot | Four robots with every fault at once |
   | --- | --- | --- |
   | Stop at once (until 2026-12-25), falls in the first 3 s | 16 in 120 | 85 in 480 |
   | **Step on (now)**, falls in the first 3 s | **6 in 120** | **41 in 480** |
   | Stop at once, falls in 10 s | 21 in 120 | 107 in 480 |
   | **Step on**, falls in 10 s, still stepping | **7 in 120** | **70 in 480** |
   | To the end, 16 s: stop at once | 22 in 120 | 112 in 480 |
   | To the end: steps for 3 s, then the stop (a stage) | 20 in 120 | 129 in 480 |
   | To the end: steps for 10 s, then the stop (the operator, without a hand) | 21 in 120 | 127 in 480 |

   **So the steps buy the seconds in which a hand takes hold, and not the robot.** Left alone it falls about as often, for it falls in the stop that ends the steps. The program steps on all the same: a stop at once fells it within three seconds, before anybody can reach it, and the steps leave three to ten in which the prompt can be followed. The stop comes once somebody holds the body. Freezing the legs in place of that last stop is worse: 52 in 120 and 295 in 480 with both feet on the floor, tried on a mount 1.8 g lighter. Turning on the spot, walking back and half the speed were tried too, and more robots fell. It is the knees, the ankles and the hips' pitch that matter: with a hip's yaw or roll silent it fell in none of 480 runs, whatever was done.
4. **The arm's centre of mass is an input only.** Upstream's script adds the four head inputs to the head's goals, which come back in the next observation. There is no head, and no policy was scored that way.
5. **The centre of mass includes the mount** when the policy's contract says so. Leaving it out moved the input by centimetres.
6. **A joint that sags is where its goal is.** In Walk the arm hangs up to some degrees below its goals. The program wanted 2° before it would start a motion. Walk itself starts only with every arm joint within 5° of the carry posture, which is what the trials covered.
7. **A deliberate lean is not a fall.** Far reaches lean the trunk on purpose, by up to 55°. The fall watch now moves its reference with the held legs' goals. Before, one of these reaches used up 28° of its 35°. Past 75° from upright it is a fall wherever the legs were told to lean the trunk.
8. **It rights itself slowly after a walk.** From the policy's lean to the level hub is 15°. At the other moves' 30°/s the trunk swung on, and with readings and goals 20 ms late the robot fell backward. The move now runs at 6°/s and takes about four seconds.
9. **A policy without its contract and its clearance is refused,** and so is one whose files belong to another checksum or that was scored with another contract. The gait stays between the two that were tried.
10. **Soles that read off level walk nowhere** (since 2026-12-25). On the nominal robot, ankles set 6° off stand, and fall once they walk ([table](#what-was-tried)). Under the policy both soles lie flat on the floor. So after each two seconds of standing on the policy the program works out from the legs and from gravity how far each sole reads off level: that is what the leg's zeros are off by, its three pitch joints added up. On the nominal robot it reads an error of up to 5° to about half a degree. Beyond 4.5° in one sole, or 4° between the two, the program refuses to walk and says what it read. Until the first reading after Walk begins, about two and a half seconds, it does not walk either. What held legs read does not count: they read their own goals. **A floor that slopes** is read the same way since 2026-12-25, ahead and sideways, from both soles together: to about a degree on slopes of up to 2° in 630 trials, and on steeper ones too much, now and then by several times ([`floor.py`](floor.py)). From 2.5° on the program says so, and beyond 3.5° it walks nowhere. Of the walks on a slope of 4°, 29 in 108 ended in a fall, and with the limit 2 of the 12 that it would still start; on 6° it starts none, where 65 of 78 fell. On 3° it starts most, and 5 in 96 fell. On 2°, where it starts them all, 2 in 120 did, and none with the steps of before. **What no refusal prevents is the fall before the first step:** 12 of 120 robots on 4° and 42 of 120 on 6° fell as they stood. So the floor is measured before the robot is set down on it ([stage 5](../../BRINGUP.md#stage-5-walking-on-a-tether)). A robot whose IMU sits askew reads a slope on a level floor, or none on one that slopes the other way. So the program also takes off what the IMU read on the level stand in stage 3, and the larger of the two readings counts. Turned the other way round it reads the same there, and a real slope does not. The two soles are held against each other in the plane they share. Until then a sideways slope of 4.5° read like 2° of twist, because the toes turn in, and the program would have moved the ankles' zeros for it.

    One or both ankles were set 3° to 6° off on the nominal robot and on the four worst ones, and each walked the six commands:

    | What the soles read | Walks | Falls |
    | --- | --- | --- |
    | Within the two limits: the program walks | 120 | **12** |
    | Beyond them: it refuses now | 300 | 155, of which 72 before the first step |

    The two limits were chosen on these same walks. The public policy, on which they were not, falls in 6 of the 96 that they let through and in 241 of the 324 that they refuse. So the limits stop most of those falls and not all: with both ankles 3° or 4° off a robot can pass and fall. The floor's slope and a tilted IMU read the same in both soles, and which joint is off does not show. An error in roll does not show either.
11. **It takes the soles' twist out by itself** (since 2026-12-25). Two ankles that read 1° off in opposite directions press a twist into the floor once the legs are held, and a far reach then tipped the robot over. The policy stands with both soles flat, so the twist the legs read there is their zeros'. When it is more than the 1° that the reaches were tried with, the program moves both ankles' zeros by half of it, at 0.5° a second, and says so. The change to Arm and the park wait for the reading, two seconds of standing. One second was too short: on a robot that sways a little it could show 1.1° where no twist was, and the ankles were then moved the wrong way. In 1 of 32 runs of the worst robots the far reach to target 00 tipped the robot over for it, with the trunk leaning 32° where 28° is meant. Over two seconds, 128 such reaches after a walk, 32 on each of those four robots, all stayed up. Walking writes nothing to the configuration. [Stage 3](../../BRINGUP.md#stage-3-the-whole-robot-on-its-stand) and stage 5 keep there what they read (`soles_untwist_deg`, at most 2° each), so the next start already has it. A sole that is too far off to walk on is not corrected: that is a zero gone wrong, for a person to see.
12. **It stands upright before it parks** (since 2026-12-27). After a walk the arm used to go to its pad with the legs held where the policy stopped, leaning by 15°. Its way back moves the weight backward, and that tipped some of the four worst robots over. Now the legs go to the hub first, as they do for Arm. The arm hangs a few degrees below its place in Walk and has three seconds from there to come up before the park moves it: an elbow that sticks as a real one does had stopped 8 of 12 rehearsed parks. The legs do not wait for it. Held in the policy's lean for those three seconds, 3 of 14 of the worst robots fell; straightening up meanwhile, none of 288. With a foot off its place they may not go there under load, and the park goes as before.
13. **It reads the soles only while the policy balances** (since 2026-12-27). After a pause it read them again on the held legs before a park. Held legs give way little by little: on one of the worst robots that looked like 2.9° of twist, both ankles were turned by 1.5° for nothing, and it fell as it parked. Now every stop keeps the policy on until the soles are read, two seconds of standing. That also helps the change to Arm: held after half a second, one of the worst robots fell in 2 of 128 changes after a pause as it righted itself, and none in 128 with the two seconds (both at steps 1.1 times as quick). On the last parts it still happened now and then: 2 of 96 such changes, and about one in two hundred walks to Arm or to the park, on the worst robots only. Righting itself at half the speed, leaning forward first or putting the light foot in its place first made it no rarer, in 24 to 144 runs each. What did is the next item.

    | Parks after a walk, on the program of before and of now | Before | Now |
    | --- | --- | --- |
    | The nominal robot: after the stick was let go, a pause, a lost gamepad, a flat battery, a dead IMU, and a battery that goes flat on the way to Arm | 0 falls in 72 | 0 falls in 72 |
    | The four robots with every fault at once | 5 falls in 288 | 1 fall in 288, after a dead IMU |

14. **It straightens up gently** (since 2026-12-27). On the way from where a walk ended to the hub, the legs are held and their goals trimmed to the readings. The policy stands with its left knee pressed against the end of its range. The reading stays there for a while as the goal goes on, and the trim ran ahead of the knee and swung the trunk back: two of 50 runs with twisted soles ended on the back, both after a pause. Now the trim has a third of its gain on that one way ([`settle.py`](../../robot/soduck/settle.py)). In 360 runs, with three sets of noise on the twisted robots and two on the worst, none fell. The largest lean backward on the twisted ones was 0.9°, where the runs that stayed up had reached 3° before.

## The whole program

[`program.py`](program.py) runs the program as the Duck would: upstream's walking script, the hardware layer, the controller, the stored motions and the policy file, on seventeen simulated servos whose joints are the simulation's. An operator presses the gamepad's buttons.

| | The nominal robot | Four robots with every fault at once |
| --- | --- | --- |
| The whole round: out of Park, forward, a turn, back, sideways, a stop, Arm, three stored targets and back (the last leans the trunk by 36°), a second walk, a park from Walk, torque off | passes | all four pass |
| A stop, a pause or a lost gamepad, then Arm, the settle and one of 16 targets | 24 of 24 | 96 of 96 (94 before it [straightened up gently](#what-the-program-does-differently-now)) |
| Any end of a walk but a dead IMU, then the park | 64 of 64 | 256 of 256 |
| A dead IMU in a walk, then the park | [7 of 8](#parks-after-a-dead-imu) | [31 of 32](#parks-after-a-dead-imu) |
| A pause in mid-stride, then on again | 8 of 8 | 32 of 32 |
| The gamepad gone in mid-stride | 8 of 8 | 32 of 32 |
| The IMU dead in mid-stride or soon after the first steps: zeros, frozen, or raising an error | **0 falls in 32** (1 in 32 with the steps of before, and 2 in 96 more at other moments) | **4 falls in 128** (13 before 2026-12-25, on lighter parts) |
| A leg servo silent in mid-stride, holding its last goal: up after three seconds of stepping on, before any stop | **2 falls in 24** | **12 falls in 96** (18 before #130, 14 with the steps of before) |
| The walks of [stage 5](../../BRINGUP.md#stage-5-walking-on-a-tether), the stick at its rim and at its least | 12 of 12 | 48 of 48 |

- **The stage 5 file.** The last row wrote [`walk_gate.json`](../../robot/soduck/data/walk_gate.json), which stage 5 waits for. Its limits are the largest figures of those 60 walks, rounded up, and some more, so none of the 60 could have failed them: they say what is unusual on the robot, not what is safe. How much more comes from 432 further walks of the four worst robots, with other noise, on the parts and the steps of 2026-12-26. (Of 480, 48 did not begin: with that noise one robot's legs read 3° off their stance at the start, and the program asked for its feet in the air first.) Two of those took 1.7 and 2.0 s to come to a stand where the 60 took at most 1.5 s, and one bent the arm by 3.54° where they bent it by 3.45°. So the stop has 0.5 s more, each arm joint 0.5° and the tilt 3°. All 432 stayed inside the limits. The same 432 on the last parts and the steps of now, still at 0.15 m/s ahead and back: 430 stay inside, and [two fall as they walk back](#why-sideways-and-turning-are-slower). The least stick was 0.8 of its way, which commands 0.77 of the range, and the stage counts no slower walk. Until 2026-12-26 it was 0.7, on which the policy [stands still](#why-sideways-and-turning-are-slower) when it is told to go to its right. The five walks to that side then passed without a step, here and in stage 5. Both now also ask that each foot leaves the floor at least three times in four seconds, that the trunk turns to and fro about every axis, that a turn turns the robot that way, and that the legs stand still for at most two seconds while the stick is over. Here every walk also has to go where it was told. On the slowest command to its right the four worst robots stand for up to 1.3 s before their first step. The file names the parts and the contract it was made with, and the stage refuses it with others. The tilt is worked out from the gyro and the accelerometer together, and came to 18.4° at the most in the 60 of now, most of which is how this policy stands. In the 60 that walked ahead at 0.15 m/s it was 16.9°, and 18.6° in the 430. The robots of now took up to 1.9 s to come to a stand and bent the arm by up to 3.8°. On the lighter parts of 2026-12-25 it came to 17.9°, and to 20.1° in 480 more. Until 2026-12-25 the accelerometer alone was read, and the shaking of the steps looked like up to 40° of tilt. Of robots with ankles 3 to 6° off, or on a slope of 4°, that did not fall a limit of 21° stopped about one walk in seven, and of those that went on to fall one in three to one in two, before they fell. The file also has how far the policy's goals may be from the legs' posture while the legs are still held: half as much again as the largest of the 60, which was 13.3°. A gravity reading that is 7° off moves that by 1°.
- **The fall watch** came to at most 25.4° of its 35° in the runs with a working IMU in which no servo went silent.
- **With twisted soles,** on the two robots whose ankles read 1° off in opposite directions, which is 2° between the soles: all 50 runs pass: they walked, stopped, settled and reached, and the fall watch read at most 23.5°. (With other noise one of the two reads 2.1° off its stance at the start, and the program asks for both feet in the air before the arm leaves its pad.) Before the program took the twist out by itself, 10 of 18 runs ended in a fall once the arm reached. [Stage 3](../../BRINGUP.md#stage-3-the-whole-robot-on-its-stand) reads the twist too, on the stand.

### Parks after a dead IMU

This is where the worst robots still fall, which the 32 runs of the table hide: with other noise 13 of 152 more ended wrongly, 11 in a fall and two parked as they leaned (on the program before 2026-12-28 8 of 128, so it is not a change of the program). Without the IMU the policy balances on what the legs last read, the legs are held in a stand that nobody has measured, and the way up starts from there. The nominal robot fell in one of its 8, ahead at full stick, and in 2 of 96 more with a tenth of the worst ones' noise in its readings. So the operator's page has a hand take the robot by its body before Y is held. The other ends of a walk: none in 192 more.

## Beside the stock Duck

[DESIGN.md](../../DESIGN.md) 7.7 asks for the stock Duck's figures in the same simulation, and for at least 80 % of its forward distance. [`stock.py`](stock.py) puts both through the same trials, and [`stock.txt`](stock.txt) is what it printed. The stock Duck is upstream's model as it is, neck and head included, with upstream's official policy. The SO-Duck has the owner's. Eleven robots of each: the nominal one, six that differ from it in one thing, and four with every fault at once that both can have.

| | Stock Duck | SO-Duck |
| --- | ---: | ---: |
| Weight | 2.11 kg | 2.33 kg |
| 20 s forward at full stick, nominal; all eleven | 1.84 m; 1.48 to 2.04 m | 2.29 m; 1.89 to 2.38 m |
| Falls in twenty commands at both gaits, the gamepad's full ranges | 0 in 440 | 1 in 440 |
| The same at the ranges the program holds the SO-Duck to | 0 in 440 | 0 in 440 |
| Falls when the IMU dies and nothing is done about it | 0 in 36 | 10 in 36, and 7 in 36 at the held ranges |

**The SO-Duck walks 124 % of the stock Duck's distance** at the same command, and 101 % at the 0.12 m/s to which its program holds it, so the criterion is met. It is the less forgiving robot all the same: only it falls with a dead IMU, which is why the program [does something about it](#what-the-program-does-differently-now). At the full ranges it fell once here and [more often in other trials](#why-sideways-and-turning-are-slower), which is why its stick is held narrower. The stock Duck's clean sheet has a reason besides its balance. The official policy hardly moves for some commands: it does not go to its right at all, nor to its left at 0.15 m/s, and it goes back 0.29 m in eight seconds where the SO-Duck goes 1.0 m.

What no earlier trial had, at the held ranges. Five robots of each: the nominal one and the four with every fault at once.

| | Stock Duck | SO-Duck |
| --- | ---: | ---: |
| A floor that slopes by 2°; 4°; 6° | 0; 11; 52 in 120 | 0; 26; 103 in 120 |
| A steady pull on the trunk of 0.5 N; 1 N; 2 N | 0; 2; 41 in 120 | 0; 0; 24 in 120 |
| A hard floor uneven by 3 mm; 6 mm; 10 mm, a bump or a dip every 50 mm | 0; 0; 12 in 180 | 0; 3; 18 in 180 |
| A push on the trunk for 0.1 s while it walks, 5 N; 10 N; 15 N; 20 N | 0; 16; 63; 123 in 160 | 0; 1; 13; 53 in 160 |
| The same while it stands | 0; 24; 72; 123 in 160 | 0; 27; 48; 68 in 160 |

- **The floor for a walk is level to about 1°,** which is 17 mm over a metre. At 2° the SO-Duck fell in none of 120 walks, at 3° in 5. With the arm's softer hold and the mount's give, which this comparison leaves out, it was 2 at 2° and 13 at 3° ([`floor.txt`](floor.txt)). Falling away behind the robot is the worst direction. The program [looks at the floor](#what-the-program-does-differently-now) before it walks.
- **The tether has to hang slack.** 1 N, the weight of 100 g, felled it in none of 120 walks here and in one on the parts before. 2 N felled it in 24 of 120. Pulling back is the worst case, and that is the side the cord is held on.
- **A hard floor may be uneven by a few millimetres.** A door sill or the edge of a mat is more than that. Carpet gives way, and was not tried. Foam mats [were](#on-foam-mats).
- **Pushes:** the SO-Duck takes them better than the stock Duck, in a walk and, from 15 N on, standing.

### What it asks of the leg servos

[`leg_load.py`](leg_load.py) keeps the current of each leg servo, 500 times a second, for 20 s of each command ([output](leg_load.txt)). Both Ducks get the same commands, at the held ranges.

| | Stock Duck | SO-Duck |
| --- | ---: | ---: |
| Supply current of the ten leg servos in the worst walk, mean; 99th percentile | 1.6; 5.6 A | 3.0; 6.6 A |
| Heat in the warmest servo, a knee, mean of four walks | 3.1 W | 4.4 W |
| Heat in the ankles' servos, the warmer of the two | 1.0 W | 2.7 W |
| The longest that a servo is at its torque limit | 2.7 % of the time | 15.1 % |

- **Its legs run warmer than the stock Duck's:** the knees by 1.4 times, the ankles by 2.6. A servo's rise over the room goes with its heat, so a knee that gets 20 °C warmer on the stock Duck would get some 28 °C warmer here.
- **So the first walks are three minutes at a time, with five to ten minutes between them.** By hand, from [one laboratory's test](https://robonine.com/testing-of-feetech-sts3215-servomotor-backlash-repeatability-and-torque/) of the servo's 12 V model, the knee reaches 35 to 52 °C in three minutes from a room of 25 °C ([`leg_heat.py`](leg_heat.py), [output](leg_heat.txt)). At 60 °C the program ends a walk: after 4.3 minutes at the worst, or never. Three minutes is also when a new neck mount wants its first look. Once `bash robot/stage.sh inspection` shows how warm the knees got, the five minutes between two looks are the measure.
- **The program holds to the rest:** a leg's servo that reads 45 °C or more starts no walk, and the line says which one and what it reads. From there the next walk could be over in two minutes. A walk that is under way goes on until 60 °C.
- **The sensor lags the winding.** It sits on the servo's board, so in a short, hard walk the winding is warmer than the program reads. That is a second reason for the rests.
- **Stage 5 is no trouble:** its six walks last 33 seconds together, which warm a knee by some 6 °C at the most.
- **It is the policy's way of walking more than the weight.** On upstream's policy a robot of nearly this weight took 2.0 A ([`walk_current.txt`](../electrical/walk_current.txt)). This one lifts its feet more and moves to every side, which the stock Duck hardly does.
- **The battery's budget goes by these figures now** ([WIRING.md](../../WIRING.md#current-at-the-battery)): I_walk is 10.3 A in place of 8.6 by the specification's Kt. Stage 3 works out from 6.6 A in place of 5.4 how far a battery would sag in a walk, so stage 5 asks for a fuller one.
- The four robots with every fault at once take no more, 2.5 A and 5.7 A at the most, for their lower battery gives less.

## Another policy file

Everything that depends on the file is in two small files beside it, `<policy>.contract.json` and `<policy>.cleared.json`, and in the walking stance. For a new file:

1. Write its contract ([`soduck/policy.py`](../../robot/soduck/policy.py) says what it holds).
2. Run the trials and the clearance, about half an hour on four cores:

   ```
   python spikes/walking/trials.py <Open_Duck_Playground> walk.onnx --out trials.json
   python spikes/walking/report.py trials.json --clear walk.cleared.json
   ```

   If it falls at full stick, try narrower ranges with `--limits x,y,yaw`; the clearance then carries those, and the program keeps to them.

   For a file that has a clearance in `robot/soduck/data/cleared/` already, put the new one in its place. The program refuses a policy with one clearance beside it and a different one shipped: it does not choose.
3. If it stops somewhere else, the program says so at its start and will not change from Walk to Arm. Then search the walking stance again from the ten leg angles in the clearance (`spikes/stored_motions/search.py --walking-legs=…`), keep its reaches on their feet (step 4 of its [order](../stored_motions/README.md#steps)), export, replay, run `program.py`, and write the file for stage 5 with `program.py --gate robot/soduck/data/walk_gate.json`.

The same three steps follow a change of the printed parts or of the electronics' masses, with step 1 left out.

### Servos that rub harder under load

Everywhere else here a servo's friction is one figure, 0.07 N m in a leg. A real servo's gears are pressed together by the load. In Rhoban's published identification of the STS3215 (BAM, model m6, the one behind [`saturation.py`](../../robot/tools/saturation.py)) friction grows by 0.29 N m for each N m, and by 0.14 more while the joint hardly moves. [`friction.py`](friction.py) walks with that, eight seconds at full stick and the stop, in every direction. How fast the last part goes away with speed is not known here, so three speeds are tried, and the worst there is: that it never goes away.

| A servo's friction | Falls of the sound robot | Of the four with every fault at once | Of the stock Duck |
| --- | ---: | ---: | ---: |
| The same at every load | 0 in 160 | 0 in 640 | 0 in 160 |
| The model's, the last part gone by 0.02, 0.1 or 0.3 rad/s | 0 in 480 | 3 in 1,920 | 0 in 480 |
| The model's at rest, at every speed | 14 in 160 | 12 in 640 | 0 in 160 |
| The same, with the sticks at 0.8 of their way | 0 in 160 | 1 in 640 | 0 in 160 |
| The same, ahead and back 0.12 m/s at the most, as the program holds it | 0 in 160 | 5 in 640 | 0 in 160 |

- **With the model as published the walk holds.** The three falls are about as rare as those of the [walks over and over](#why-the-steps-are-quicker).
- **At its harshest reading the SO-Duck falls at full stick ahead,** 25 of the 26 while it also walks forward, and the stock Duck does not. With the sticks at 0.8 of their way it is 1 of 800, and with the walk ahead and back held to 0.12 m/s 5 of 800. So the program [holds it there](#why-sideways-and-turning-are-slower).
- **Not known:** a real servo's friction in this robot. The counts are in [`friction.txt`](friction.txt), with the commands that fell.

### Servos with play in their gears

A real STS3215's output turns a little against its motor. The seller says up to 0.5°, [one laboratory](https://robonine.com/testing-of-feetech-sts3215-servomotor-backlash-repeatability-and-torque/) measured 0.87° on a new one, and upstream's own model of the Duck has 1°. No other trial here has any. [`play.py`](play.py) puts it into every joint of legs and arm, with the encoder on the output as the servo has it, and walks eight seconds in every direction, and the stop.

| Play from end to end | Falls of the sound robot | Of the four with every fault at once | Of the stock Duck |
| --- | ---: | ---: | ---: |
| 0.5°, at full stick | 0 in 160 | 3 in 640 | 0 in 160 |
| 1° | 1 in 160 | 14 in 640 | 0 in 160 |
| 2° | 3 in 160 | 45 in 640 | 0 in 160 |
| 0.5°, the sticks at 0.8 of their way | 0 in 160 | 4 in 640 | 0 in 160 |
| 1° | 0 in 160 | 5 in 640 | 0 in 160 |
| 2° | 0 in 160 | 37 in 640 | 0 in 160 |
| **0.5°, ahead and back 0.12 m/s at the most, as the program holds it** | 0 in 160 | 2 in 640 | 0 in 160 |
| **1°** | 1 in 160 | 4 in 640 | 0 in 160 |
| **2°** | 2 in 160 | 38 in 640 | 0 in 160 |

- **Play costs balance, and worn gears cost more of it.** With the 1° of a new servo about one walk in fifty at 0.15 m/s ahead or back falls on the four worst robots, where it was one in 2,400 without. As the program holds it now, it is one in 160. Of the sound robot's 960 walks with up to 1°, two fell.
- **At 0.12 m/s ahead and back it is rarer:** 5 of 800 in place of 15 with 1° of play, and as many with every stick 0.8 over. So the program [holds it there](#why-sideways-and-turning-are-slower).
- **It is the legs' play and not the arm's:** with play in the legs alone 5 of 480 fell on the worst robots, with both 7. At upstream's steps it was 5 of 480 too, at 1.2 times them 14. So the steps stay as they are.
- **The sound robot does everything with 1°:** all 97 runs of the whole program with its stops, settles, reaches and parks, and all 120 stored motions, there and back.
- **The four worst robots park, settle and reach with it.** After a walk, a pause, a lost link or a flat battery they came to the pad in 512 of 512 parks and to the hub in 192 of 192, and none of eight long sessions, with five walks and three reaches each, ended in a fall. Of the stored motions 0 in 1,080 tipped a robot over ([`play_reach.txt`](play_reach.txt)). Until 2026-12-27 it was 11, three of them at target 66 of the walking stance, the posture with the heaviest load on the arm; now [the legs damp the trunk's swing](#reaching). With 2°, as of gears worn out, it does not help enough: of eight far targets at the walking stance every one tipped each of the nine robots over, with it as without, and of six at the study's 2 in 54, in place of 29. After a dead IMU in mid-stride 14 of 64 fell, and 25 of 88 with other noise, where without play it was [about one in fifteen](#parks-after-a-dead-imu).
- **Worn gears show as the robot stands.** Its joints hunt over the play: the widest moves by 0.7° on the simulated robot with 0.5° of play, 1.4° with 1° and 2.6° with 2°. With 2° some robots do not come to rest after a walk at all: in 131 of 752 a leg still moved after three seconds.
- **Not known:** how much play the Duck's own leg servos have after their hours of walking. The counts are in [`play.txt`](play.txt).

### Leg zeros off alike in both legs

[Stage 3](../../BRINGUP.md#stage-3-the-whole-robot-on-its-stand) holds each leg joint against its twin. An error that both legs share does not show there. [`alike.py`](alike.py) walks with such errors, each both ways, in every direction at the sticks' ends as the program holds them.

| Off in both legs | By 2.5°, the sound robot | The four with every fault at once | By 4°, the sound robot | The four |
| --- | ---: | ---: | ---: | ---: |
| The ankles | 1 in 80 | 23 in 320 | 11 in 80 | 194 in 320 |
| The knees | 0 in 80 | 4 in 320 | 2 in 80 | 41 in 320 |
| The hips' pitch | 0 in 80 | 3 in 320 | 0 in 80 | 15 in 320 |
| Hips and knees against each other | 0 in 80 | 1 in 320 | 0 in 80 | 0 in 320 |
| Knees and ankles against each other | 0 in 80 | 0 in 320 | 0 in 80 | 26 in 320 |

- **The ankles count most, the hips least.** By 2.5° the sound robot fell once in 400 walks, as it walked with the ankles off, and the four worst robots in 31 of 1,600, 23 of them with the ankles.
- **The errors that nothing on the robot shows cost the least.** Hip, knee and ankle add up to the angle between trunk and sole, which the program reads as the robot stands. Two joints off against each other leave that as it is. By 2.5° one of 640 such walks on the four worst robots fell, by 4° 26, all of them with knees and ankles.
- **The others the program reads as a floor that slopes,** for both soles lie alike. It says so from 2.5° on and walks nowhere beyond 3.5° ([10](#what-the-program-does-differently-now)), so the walks with one joint 4° off would not begin. If it names a slope on a floor that a spirit level calls level, the legs' zeros are among the things to look at ([operator's page](../../robot/OPERATOR.md)).
- The four worst robots have their two ankles a degree off besides. The counts are in [`alike.txt`](alike.txt), with the commands that fell.

### Everything at once

The last three sections change one thing each. A real robot has all three, so [`together.py`](together.py) walks with the published friction, play in every gear, and leg zeros off alike by 2.5°, at the sticks' ends as the program holds them.

| Off in both legs, by 2.5° | The four with every fault at once, 0.5° of play | 1° of play |
| --- | ---: | ---: |
| Nothing | 0 in 320 | 0 in 320 |
| The ankles, soles read nose down | 38 in 320 | 69 in 320 |
| The knees, the same way | 15 in 320 | 22 in 320 |
| The hips' pitch, the same way | 12 in 320 | 12 in 320 |
| Any of the three the other way | 7 in 960 | 10 in 960 |
| Two joints against each other | 3 in 1,280 | 9 in 1,280 |

- **With sound zeros friction and play fell no robot,** the sound one neither, in 800 walks. Zeros off alike cost more with them than [alone](#leg-zeros-off-alike-in-both-legs): with both ankles about one walk in eight, or in five with 1° of play.
- **It is the sum of hip, knee and ankle that counts,** so it need not be known which joint is off. With an ankle against it a hip or a knee does little harm.
- **So stage 3 takes that sum out of both ankles** (since 2026-12-28), and what both soles read off level sideways out of the hips' roll, with nothing more to do by hand. There both soles lie on level blocks, so what both read off level alike is the zeros'. The trunk's lean on the stand and that of the IMU's board come into it, so the middle of two readings is taken, one without the IMU and one with it.
- **What that brings** is counted on 400 made-up Ducks with every horn up to half a tooth off ([`levelled.py`](levelled.py)). What both soles are off by alike goes from 1.0° to 0.6° in the middle case, and from 2.9° to 1.5° in 19 of 20. Ordinary ones walked before, too: of the first 24, once sound and once with every other fault, 0 of 960 walks fell, with the step as without it. **It is for the unlucky one:** of the 24 whose soles stood furthest nose down, 23 of 960 walks fell without it, on 13 of them, and 3 with it, on two.
- The sound robot of `together.txt` has the 1.3 m/s² that upstream's simulation adds to the accelerometer, and no real robot. With the ankles 2.5° off that way 35 of its 160 walks fell. The sound one of `levelled.txt` is without it. The counts are in [`together.txt`](together.txt) and [`levelled.txt`](levelled.txt).

## On foam mats

A mat under the robot makes a fall milder for the neck mount. So [`mat.py`](mat.py) lets the SO-Duck walk on three of them: the 4 cm play mat of stages 4 and 6, two of those, and a 2 cm joint mat of firm foam. The foam's pressure is fitted to published figures. Each walk is one of six commands for eight seconds, at two thirds of the stick or all of it, with its stop. One of the twelve, the slow one to its right, is no walk: the policy [stands still](#why-sideways-and-turning-are-slower) on it. The numbers are at a friction of 0.8, and at 0.5.

| Falls while walking | Nominal robot, of 12 | Four robots with every fault at once, of 48 |
| --- | ---: | ---: |
| Hard floor | 0; 0 | 0; 0 |
| **Joint mat, 2 cm** | **0; 0** | 2; 3 |
| Play mat, 4 cm | 3; 3 | 26; 23 |
| The same with foam twice as stiff; four times as stiff (friction 0.8) | 1; 0 | 8; 3 |
| Two play mats, 8 cm | 7; 6 | 40; 37 |

- **It does not walk on the play mat,** and stage 5 is not for it. The mat's real stiffness under a narrow sole is not known, so two and four times as much was tried too: at twice the nominal robot still fell, at four times only the worst ones did. The program does not refuse to walk there, for the floor reads level.
- **On the 2 cm joint mat the nominal robot walks nearly as on the hard floor.** The whole program took stage 5's walks there (`program.py --mat`): 11 of 12 on that robot, each inside the limits, and in the twelfth, ahead at full stick, it fell forward. Two of the four robots with every fault at once never got to walk there. They tipped over backwards after 5.3 and 7.9 s, before their first step, which they do not on the hard floor. So stage 5 stays on the hard floor. These walks are at the foot of [`mat.txt`](mat.txt).
- **A board on the play mat is as good as the floor to stand on.** Stage 4's board spreads the robot's 23 N over 0.126 m², where the foam is as stiff as it gets: a turn of the board by a degree would take some 160 N m, and the robot's whole weight at the board's edge makes 5. So the first stand under the policy is there, where a fall lands on foam. The simulation above has no such board: a rigid plate on a grid of undamped springs only rattled.
- **Why the walks are on the bare floor all the same.** There a fall cracks the neck mount in more than four cases of five, by the study's hardest contacts, and on the mat in one of seven ([the mount's strength](../../hollow/STRENGTH.md)). So the bare floor is the better one only while the robot falls there less than about a sixth as often. Here it was 0 in 120 against 6 in 24. A real robot that fell once in ten walks on the bare floor would do its mount more harm than on the mat.
- **Not measured:** the pull of a mat's cover, what printed soles hold on it, and a gap between two mats. Every figure is in [`mat.txt`](mat.txt).

## What this does not show

- **A real robot.** The servos' stiffness, backlash, the floor and the delay are models. The simulated servos' friction is the same at every load, and a real one's is not ([tried apart](#servos-that-rub-harder-under-load)), and they have no play ([tried apart](#servos-with-play-in-their-gears), and [both together](#everything-at-once)).
- **More delay than 60 ms, readings and goals together.** Goals and readings together up to 60 ms late passed in every split. This delay is added to the simulated servos' own lag behind their goals, which is 57 ms in the arm and 42 ms in the legs. At 80 ms, goals and readings 40 ms late each, and goals 20 ms late with readings 60 ms late, fell in 2 of 6 each. So 80 ms is past the edge. An IMU that lags 100 ms behind the joints fell in 6 of 6, and one that lags 60 ms in 1 of 6, and no stage measures that lag by itself. The delay is measured in stages 3 and 4.
- **Contact of the arm with the body.** The arm has no contact shapes here. Its distance is measured instead, and it never came close.
- **A load in the gripper, beyond a first look.** Up to 100 g fixed at the tool point caused no fall, with the arm still. A load that swings or slips was not tried, and stage 5 walks with the jaw empty.
- **Cables pulling, a carpet, and a tether that jerks.** A steady pull, sloping and uneven hard floors are [tried](#beside-the-stock-duck), and so are [foam mats](#on-foam-mats).
- **The end of the left knee's range.** The policy stands with that knee at the limit of the model's joint, 90°. The simulation clamps goals beyond it, and a real knee has its own end.

## What is not kept here

- **The private policy and its contract.** The 871 trials, the walks for stage 5 and the runs of the whole program need them. This repository has their results: [`results.json`](results.json), the [clearance](../../robot/soduck/data/cleared/1d051b88ef82c6c5636579ae129f4019be2c57b5517b8963f547b5f0de8dc1ea.json) and [`walk_gate.json`](../../robot/soduck/data/walk_gate.json). It has neither the raw outputs nor a trace of the policy's movements, so only someone with that file can repeat them.
- **The walks with other noise that chose 0.8 rad/s** ([above](#why-sideways-and-turning-are-slower)): 8,000 in all. They were made by a loop over the seeds of the robots with every fault at once, which is what `many.py` does now.
- **The raw outputs of the reaches before the final ones.** The counts of reaches that tipped over in earlier versions are in the reports only.
- **The raw outputs of the rules that were not chosen** for [free control](#free-control): the first four rows of its table, the 120 forward jogs with 16 mm to the front, the 19 and 3 falls out of a dead end, and the leans and distances from the edge that the 34 mm were chosen by.
- **The tries that chose the damping** of the trunk's swing: 14 far targets on eleven robots, with 1° and 2° of play, with an IMU that is late or noisy, and with other settings, and the 1,080 reaches of the version without it.
- **What anyone can repeat:** `reach.py` and `free.py` need no policy, and their results on the shipped motions are here: `reach.txt`, `set_down.txt`, `free.txt`, `forward.txt` and `dead_ends.txt`, each with the checksum of the motions file it ran on.

Setup: Python 3.11 or later with `mujoco` 3.3.7, `onnxruntime` and `numpy`; [Open_Duck_Playground](https://github.com/apirrone/Open_Duck_Playground) at `b9be205` and [Open_Duck_Mini_Runtime](https://github.com/apirrone/Open_Duck_Mini_Runtime) at `c1876c5`.
