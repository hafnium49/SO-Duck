# Walking: which policy, in which arm posture, and what the program must do

Written 2026-12-23 for package 7.7 of [DESIGN.md](../../DESIGN.md). **Simulation only. No SO-Duck has been built**, and nothing here was tried on a robot. The figures come from [`trials.py`](trials.py), [`reach.py`](reach.py) and [`program.py`](program.py) in this folder; [`results.json`](results.json) has the counts of `trials.py`; those of the others stand in this report, in [`reach.txt`](reach.txt) and in [`free.txt`](free.txt). [What is not kept here](#what-is-not-kept-here) says which runs only the owner can repeat.

## The answer

- **For the first walk on a tether: the policy file with SHA-256 `1d051b88ef82c6c5636579ae129f4019be2c57b5517b8963f547b5f0de8dc1ea`,** the owner's own, from the owner's private walking repository. At the normal gait it did not fall once in the 871 trials that its clearance rests on: every direction at full stick on fourteen slightly different robots, and stands, stops and pauses at different moments of the stride.
- **With these limits:** the arm at `fold_waypoint`, the jaw open, and the gamepad's own full ranges: 0.15 m/s forward and back, 0.2 m/s sideways, 1.0 rad/s turning. **Not the faster gait** (LB, and the d-pad's trim up to it): it fell once in 769 such trials, with every fault at once, backward, sideways and turning together, so the program does not offer it. The limits are in the policy's [clearance](../../robot/soduck/data/cleared/1d051b88ef82c6c5636579ae129f4019be2c57b5517b8963f547b5f0de8dc1ea.json), and the program keeps to them.
- **The public policy** (`3c606f93…3a1067`) is not cleared. It stays up with the arm folded, but it walks crooked, and it falls with the arm overhead.
- **It is still a first walk on a tether.** The clearance counts the standing, walking, stopping and pausing trials alone. An IMU or a leg servo that dies in mid-stride still ended in falls ([below](#what-the-program-does-differently-now)), and so did hard pushes and ankles set 6° off. What no trial shows is [below](#what-this-does-not-show) too.

| 20 s forward at full stick, floor friction 0.6 | Owner's policy | Public policy |
| --- | --- | --- |
| Arm at `fold_waypoint` | 2.17 m, 0.09 m to the side, turned 15° | 1.84 m, 1.09 m to the side, turned 49° |
| Arm parked | 2.05 m, 0.50 m to the side, turned 4° | 0.32 m, 0.53 m to the side, turned 95° |
| Arm overhead | 1.88 m, 0.42 m to the side, turned 30° | falls before it walks |

## The robot in the simulation

[`sim.py`](sim.py) puts it together from public files at every start, so a changed part shows by itself: upstream's legs, feet and servos; the trunk, mount and arm of [`hollow/robot.xml`](../../hollow/robot.xml); and the 117.1 g of cables, electronics and connectors of [`handoff.json`](../handoff/handoff.json). The parts are the final ones, those of the [print project](../../hollow/BUILD.md#printing). It weighs 2.29 kg, of which the arm and mount are 0.70 kg. The policy gets its inputs through the program's own code.

One of the fourteen robots is the nominal one. Nine differ from it in one thing each: the floor, a mass, or goals that arrive one step late. The other four have every fault at once: a soft arm on a flexing mount, a low battery, 1° wrong ankle zeros, noise, and goals and readings that are each one step late.

## What was tried

Falls in trials, each family at its worst grouping. `python spikes/walking/report.py` prints all of it.

| Family | Owner's policy | Public policy |
| --- | --- | --- |
| Standing, walking and stopping, arm folded, fourteen robots | 0 in 84 | 0 in 84 |
| Stops from eleven kinds of command, both gaits | 0 in 306 | 0 in 306 |
| Twenty directions at full stick, fourteen robots | 0 in 280; the faster gait 1 in 280 | 4 in 280; the faster gait 1 in 280 |
| The arm moving between fold, overhead and park during a walk or a stand | 0 in 48 | 24 in 48, every one with overhead in it |
| One arm joint 5° off the carry posture | 0 in 72 | 0 in 72 |
| 20, 50 or 100 g in the gripper, unknown to the program | 0 in 54 | 0 in 54 |
| Goals and readings up to 60 ms late together; noise; an offset accelerometer | 0 in 102 | 0 in 102 |
| IMU alone 60 ms late; 100 ms late | 1 in 6; 4 in 6 | 0 in 6; 1 in 6 |
| Soft arm joints, flexing mount, battery down to 5.4 V | 0 in 54 | 1 in 54, at 5.4 V |
| Leg zeros 3° off, ankles or hips | 0 in 24 | 2 in 24, the ankles |
| Ankle zeros 6° off | **11 in 12** | **12 in 12** |
| A push of 2 N at the wrist for 0.1 s | 0 in 16 | 0 in 16 |
| A push of 4 N; of 6 N | 3 in 16; 6 in 16 | 6 in 16; 12 in 16 |

- **The leg zeros matter most.** Both policies fall with the ankles set 6° off. At 3° the owner's stayed up in 12 of 12; in the same trials on the parts before it fell once, so 3° is about the edge. [Stage 3](../../BRINGUP.md#stage-3-the-whole-robot-on-its-stand) holds each ankle against its twin before any walk.
- **What each command gives, on the nominal robot, the owner's policy:** 0.11 m/s forward, 0.13 m/s back and sideways, and a full turn in about 6 s. A turn wins over a walk: with both sticks full it turns on the spot. A small stick does not move it: tried by hand, nothing at 0.05 m/s, and it walks at 0.06.
- **The arm touches nothing.** At `fold_waypoint` the guard's bound to the body never fell below 15 mm in the walks of the fourteen robots, soft arms included. Parked, the arm stays at least 75 mm from the moving legs over 4,320 leg postures of 80 walks and stops ([hand-off](../handoff/REPORT.md#carry-postures-decision-3)).

### Arm moves while walking

None is offered: in Walk the program holds the carry posture (decision 3). The owner's policy did not fall during any of these at the program's own speed limits, so the figures are here for the day one is wanted. *Stiff* is the arm servo of the SO-101's model, *soft* the program's P 16 as Rhoban's servo model has it.

| Move | Takes | At the torque limit, stiff and soft | Largest error, stiff and soft |
| --- | --- | --- | --- |
| `fold_waypoint` to `overhead` | 2.83 s | 1.10 s, 0 s | 0.7°, 5.4° |
| `overhead` to `fold_waypoint` | 2.83 s | 1.84 s, 0 s | 0.8°, 3.5° |
| `fold_waypoint` to `park` | 1.95 s | 1.26 s, 0 s | 0.8°, 2.6° |
| `park` to `fold_waypoint` | 1.95 s | 0.54 s, 0 s | 1.4°, 6.3° |

## Where it stops

After every stop the owner's policy stands the same way: the feet 163 mm apart and side by side within a centimetre, the toes turned in by 10° and 13°, and **the trunk leaning 15° to the left**. That is how it stands, not a fault of a trial. Over 306 stops no leg joint was more than 0.44° from the mean and no foot read more than 2.6 mm and 0.8° from it; on the four robots with every fault at once, 3.7 mm and 2.0°.

The program needs the ten angles, so they are in the policy's [clearance](../../robot/soduck/data/cleared/1d051b88ef82c6c5636579ae129f4019be2c57b5517b8963f547b5f0de8dc1ea.json).

The arm can't work from a leaning trunk. So the [walking hub](../stored_motions/REPORT.md) is this stance with the trunk level, and the program moves the legs there before the arm does anything. In the simulation the feet slide by up to 9 mm in that move, and the policy starts again from the hub without a fall.

## Reaching

The legs' servos give way under load, and the arm changes that load as it moves. [`reach.py`](reach.py) plays every stored motion on such legs, without the policy: out, two seconds there, and back.

- **Without a correction** the trunk leans after the arm, which loads the legs more, and 45 of the 61 motions offered at the walking stance and 39 of 62 at the study's tip even the nominal robot over.
- **So the held legs' goals are trimmed** until the readings are on the stored angles ([`settle.py`](../../robot/soduck/settle.py)).
- **5 mm of support is still too little.** With the trim, 44 of 79 motions at the walking stance and 27 of 80 at the study's still tipped the robot over on one or more of seven slightly different robots.
- **What helped:** 54 of these reaches got a posture with 9 to 24 mm of support, and every reach now plays at 12°/s instead of 30°/s, which gives the correction time ([stored motions](../stored_motions/REPORT.md#staying-on-its-feet)). Those that still tipped a robot over are left out.
- **What is offered now** stays up on all seven and on two more with twisted ankles: 59 targets at the walking stance and 59 at the study's, with overhead at both and the pickup at the study's.
- **Twisted soles are the weak point.** Those two have ankles that read 0.5° off in opposite directions. With twice that, 6 of 61 motions at the walking stance tip one of the two over, and the other leans over before it reaches, in this replay without a policy; at the study's stance 18 of 62 tip a robot over, its park among them. Stage 3 shows that twist from the readings, and stage 4 starts with the reaches that have the most support.

### Free control

Under free control the legs stay where they are, and the guard takes a step only where it finds enough support on rigid legs. [`free.py`](free.py) pushes the sticks at random for 60 s from the hub and from every stored motion, on the same nine robots and the same legs. A jog that starts from a stored motion starts at its end, or part way out, where the legs reach the lean that the rule allows.

| Support kept | Largest lean at the start | Walking stance: jogs that tip the robot over | Study's stance |
| --- | --- | ---: | ---: |
| 16 mm | any, so at the ends of the reaches | 28 of 540 | 1 of 540 |
| 12 mm | 10° | 2 of 558 | 4 of 567 |
| 12 mm | 5° | 2 of 558 | 4 of 567 |
| **16 mm, the program's rule** | **10°** | **0 of 558** | **0 of 567** |

- **It takes both limits.** Every jog in the first row that tipped the robot over started where the legs lean the trunk by 14° or more, and kept its 16 mm all the way. With 12 mm kept, a more level start did not help: one of the six in the third row began overhead, where the trunk is level.
- **What that leaves in practice:** a jog starts at a hub, overhead or at target 19, and from the study's pickup if it was not corrected. From any other target the program asks to go back to the hub first. At a park the guard refuses every step, because the support there is just under or just over the 16 mm.
- **In stage 2 the robot is on its stand,** so free control keeps only the guard's own 5 mm there. So do stage 3's jogs up to the guard's limits: with 16 mm five of the six ended at the support, and a guard that saw no body would have passed. With 12 mm, as before, an arm that a hand had stood 4° back at two joints was refused at once, and the stage stopped.
- **27 of the 1,125 jogs in the last row never moved:** those from both parks, and those part way to the study's target 75. They show nothing.
- **One case has no way back but the stop:** a stop that leaves the arm more than about 5° off its path, as when something blocks it, at a reach that leans the trunk by more than 10°. The program says so. Before, free control still moved the arm there, but did not bring it back to its path either.
- **What this does not show:** one random jog for each start and robot, on a flat floor, with the jaw empty and the feet where they belong. A person's jogs are not random. The rule was chosen with these results in view, and 0 of 1,125 still allows for a rate of about 3 in 1,000. The result file is [`free.txt`](free.txt).

## What the program does differently now

Each of these came out of the trials or of the review of this work. The program has them, with tests.

1. **It never freezes the legs in stride.** A pause, a lost gamepad link, a park and a dead IMU used to switch the policy off at once, or to wait without an end. Holding the legs at once made the robot fall in **248 of 480** pauses. Now the policy is told to stop, and the legs are held once the robot stands still, after 1.5 s at the latest: **0 of 480**, and 0 of 192 on the four worst robots. They were held 0.76 to 1.52 s after the press; the limit was reached once in 672 pauses.
2. **A dead IMU.** The policy cannot balance on a dead reading, so it gets the reading of the last time the robot stood still, and is told to stop. A frozen reading counts as dead after 0.1 s while walking (0.5 s elsewhere).

   | An IMU that dies in mid-stride, owner's policy | Falls |
   | --- | --- |
   | Hold the legs at once, a frozen one noticed after 0.5 s (the program until now) | 100 in 288 |
   | Stop first, on the dead reading, noticed after 0.1 s | 49 in 288 |
   | **Stop first, on the standing reading, noticed after 0.1 s (now)** | **4 in 288** |
   | The same on the four robots with every fault at once | 111 in 384 |

   So it helps, and it is not a cure: an IMU that dies while walking can still end in a fall. The tether is there for it. Afterwards the arm still parks, so the power can go off with the arm on its pad.
3. **A servo that stops answering ends the walk** after 0.2 s, the same way: the policy steps to a stand on that servo's last reading. An arm servo costs nothing then. A leg servo that holds its last goal in mid-stride made the robot fall in 10 of 24 runs of the whole program (left hip pitch, knee and ankle at eight moments). The tether is there for that too.
4. **The arm's centre of mass is an input only.** Upstream's script adds the four head inputs to the head's goals, which come back in the next observation. There is no head, and no policy was scored that way.
5. **The centre of mass includes the mount** when the policy's contract says so. Leaving it out moved the input by centimetres.
6. **A joint that sags is where its goal is.** In Walk the arm hangs up to some degrees below its goals. The program wanted 2° before it would start a motion. Walk itself starts only with every arm joint within 5° of the carry posture, which is what the trials covered.
7. **A deliberate lean is not a fall.** Far reaches lean the trunk on purpose, by up to 55°. The fall watch now moves its reference with the held legs' goals. Before, one of these reaches used up 28° of its 35°.
8. **It rights itself slowly after a walk.** From the policy's lean to the level hub is 15°. At the other moves' 30°/s the trunk swung on, and with readings and goals 20 ms late the robot fell backward. The move now runs at 6°/s and takes about four seconds.
9. **A policy without its contract and its clearance is refused,** and so is one whose files belong to another checksum or that was scored with another contract. The gait stays between the two that were tried.

## The whole program

[`program.py`](program.py) runs the program as the Duck would: upstream's walking script, the hardware layer, the controller, the stored motions and the policy file, on seventeen simulated servos whose joints are the simulation's. An operator presses the gamepad's buttons.

| | The nominal robot | Four robots with every fault at once |
| --- | --- | --- |
| The whole round: out of Park, forward, a turn, back, sideways, a stop, Arm, three stored targets and back (the last leans the trunk by 36°), a second walk, a park from Walk, torque off | passes | all four finish without a fall; one walked 19 cm in its second walk, where the script asks for 20 |
| A stop after a walk, then Arm, the settle, a stand and one target | 8 of 8 | 32 of 32 |
| A pause in mid-stride, then on again | 8 of 8 | 32 of 32 |
| The gamepad gone in mid-stride | 8 of 8 | 32 of 32 |
| The IMU dead in mid-stride or soon after the first steps: zeros, frozen, or raising an error | 32 of 32 | **23 falls in 128** |
| A leg servo silent in mid-stride, holding its last goal | **10 falls in 24** | not run |
| The walks of [stage 5](../../BRINGUP.md#stage-5-walking-on-a-tether), the stick at its rim and at its least | 12 of 12 | 48 of 48 |

- **The stage 5 file.** The last row wrote [`walk_gate.json`](../../robot/soduck/data/walk_gate.json), which stage 5 waits for. Its limits are the largest figures of those 60 walks, rounded up, so no walk of the simulation could have failed them: they say what is unusual on the robot, not what is safe. The least stick was 0.7 of its way, which commands 0.67 of the range, and the stage counts no slower walk. The file names the parts and the contract it was made with, and the stage refuses it with others. Its 33° of tilt comes from one of the four worst robots; the nominal one never tilted by more than 19°.
- **The fall watch** came to at most 24° of its 35° in the runs with a working IMU.
- **With twisted soles,** on the two robots whose ankles read 1° off in opposite directions, which is 2° between the soles: they walked, stopped and settled, but 10 of 18 runs ended in a fall once the arm reached. One robot fell on the first target every time, the other on the target that leans furthest. The robots above have half that twist. [Stage 3](../../BRINGUP.md#stage-3-the-whole-robot-on-its-stand) reads the twist and says so when it is more than the 1° that the reaches were tried with.

## Another policy file

Everything that depends on the file is in two small files beside it, `<policy>.contract.json` and `<policy>.cleared.json`, and in the walking stance. For a new file:

1. Write its contract ([`soduck/policy.py`](../../robot/soduck/policy.py) says what it holds).
2. Run the trials and the clearance, about half an hour on four cores:

   ```
   python spikes/walking/trials.py <Open_Duck_Playground> walk.onnx --out trials.json
   python spikes/walking/report.py trials.json --clear walk.cleared.json
   ```

   If it falls at full stick, try narrower ranges with `--limits x,y,yaw`; the clearance then carries those, and the program keeps to them.
3. If it stops somewhere else, the program says so at its start and will not change from Walk to Arm. Then search the walking stance again from the ten leg angles in the clearance (`spikes/stored_motions/search.py --walking-legs=…`), keep its reaches on their feet (step 4 of its [order](../stored_motions/README.md#steps)), export, replay, run `program.py`, and write the file for stage 5 with `program.py --gate robot/soduck/data/walk_gate.json`.

The same three steps follow a change of the printed parts or of the electronics' masses, with step 1 left out.

## What this does not show

- **A real robot.** The servos' stiffness, backlash, the floor and the delay are models.
- **More delay than 60 ms, readings and goals together.** Goals and readings together up to 60 ms late passed in every split. At 80 ms, goals and readings 40 ms late each passed, and goals 20 ms late with readings 60 ms late fell in 1 of 6 (6 of 6 on the parts before). An IMU that lags 60 ms behind the joints fell in 1 of 6, and no stage measures that lag by itself. The delay is measured in stages 3 and 4.
- **The stock Duck in this same simulation.** [DESIGN.md](../../DESIGN.md) 7.7 asks for its figures beside these, and for at least 80 % of its forward distance. It was not run here. The 2.17 m above are more than the 1.91 m it walked with the official policy in the earlier simulation (appendix A), which is another one.
- **Contact of the arm with the body.** The arm has no contact shapes here. Its distance is measured instead, and it never came close.
- **A load in the gripper, beyond a first look.** Up to 100 g fixed at the tool point caused no fall, with the arm still. A load that swings or slips was not tried, and stage 5 walks with the jaw empty.
- **Uneven floors, cables pulling, a tether pulling.**
- **The end of the left knee's range.** The policy stands with that knee at the limit of the model's joint, 90°. The simulation clamps goals beyond it, and a real knee has its own end.

## What is not kept here

- **The private policy and its contract.** The 871 trials, the walks for stage 5 and the runs of the whole program need them. This repository has their results: [`results.json`](results.json), the [clearance](../../robot/soduck/data/cleared/1d051b88ef82c6c5636579ae129f4019be2c57b5517b8963f547b5f0de8dc1ea.json) and [`walk_gate.json`](../../robot/soduck/data/walk_gate.json). It has neither the raw outputs nor a trace of the policy's movements, so only someone with that file can repeat them.
- **The raw outputs of the reaches before the final ones.** The counts of reaches that tipped over in earlier versions are in the reports only.
- **What anyone can repeat:** `reach.py` and `free.py` need no policy, and their results on the shipped motions are here.

Setup: Python 3.11 or later with `mujoco` 3.3.7, `onnxruntime` and `numpy`; [Open_Duck_Playground](https://github.com/apirrone/Open_Duck_Playground) at `b9be205` and [Open_Duck_Mini_Runtime](https://github.com/apirrone/Open_Duck_Mini_Runtime) at `c1876c5`.
