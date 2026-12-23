# Walking: which policy, in which arm posture, and what the program must do

Written 2026-12-23 for package 7.7 of [DESIGN.md](../../DESIGN.md). **Simulation only. No SO-Duck has been built**, and nothing here was tried on a robot. The figures come from [`trials.py`](trials.py) and [`program.py`](program.py) in this folder; [`results.json`](results.json) has the counts.

## The answer

- **For the first walk on a tether: the policy file with SHA-256 `1d051b88ef82c6c5636579ae129f4019be2c57b5517b8963f547b5f0de8dc1ea`,** the owner's own, from the owner's private walking repository. It did not fall once in the 1,640 trials a clearance asks for: every direction at full stick and both gaits on fourteen slightly different robots, and stands, stops and pauses at different moments of the stride.
- **With these limits:** the arm at `fold_waypoint`, the jaw open, and the gamepad's own full ranges: 0.15 m/s forward and back, 0.2 m/s sideways, 1.0 rad/s turning, with or without the faster gait. They are in the policy's [clearance](../../robot/soduck/data/cleared/1d051b88ef82c6c5636579ae129f4019be2c57b5517b8963f547b5f0de8dc1ea.json), and the program keeps to them.
- **The public policy** (`3c606f93…3a1067`) is not cleared. It stays up with the arm folded, but it walks crooked, and it falls with the arm overhead.
- **It is still a first walk on a tether.** What a clearance does not cover is [below](#what-this-does-not-show).

| 20 s forward at full stick, floor friction 0.6 | Owner's policy | Public policy |
| --- | --- | --- |
| Arm at `fold_waypoint` | 2.16 m, 0.10 m to the side, turned 17° | 1.70 m, 1.30 m to the side, turned 60° |
| Arm parked | 2.06 m, 0.28 m to the side, turned 8° | 0.15 m, turned 115° on the spot |
| Arm overhead | 1.87 m, 0.45 m to the side, turned 29° | falls before it walks |

## The robot in the simulation

[`sim.py`](sim.py) puts it together from public files at every start, so a changed part shows by itself: upstream's legs, feet and servos; the trunk, mount and arm of [`hollow/robot.xml`](../../hollow/robot.xml); and the 72.1 g of cables and electronics of [`handoff.json`](../handoff/handoff.json). It weighs 2.24 kg, of which the arm and mount are 0.70 kg. The policy gets its inputs through the program's own code.

One of the fourteen robots is the nominal one. Nine differ from it in one thing each: the floor, a mass, or goals that arrive one step late. The other four have every fault at once: a soft arm on a flexing mount, a low battery, 1° wrong ankle zeros, noise, and goals and readings that are each one step late.

## What was tried

Falls in trials, each family at its worst grouping. `python spikes/walking/report.py` prints all of it.

| Family | Owner's policy | Public policy |
| --- | --- | --- |
| Standing, walking and stopping, arm folded, fourteen robots | 0 in 84 | 0 in 84 |
| Stops from eleven kinds of command, both gaits | 0 in 306 | 0 in 306 |
| Twenty directions at full stick, both gaits, fourteen robots | 0 in 560 | 5 in 560, all with the stick and the turn together |
| The arm moving between fold, overhead and park during a walk or a stand | 0 in 48 | 24 in 48, every one with overhead in it |
| One arm joint 5° off the carry posture | 0 in 72 | 0 in 72 |
| 20, 50 or 100 g in the gripper, unknown to the program | 0 in 54 | 0 in 54 |
| Goals, joint readings or IMU up to 60 ms late; noise; an offset accelerometer | 0 | 0 |
| IMU 100 ms late | 4 in 6 | 2 in 6 |
| Soft arm joints, flexing mount, battery down to 5.8 V | 0 | 0 |
| Leg zeros 3° off, ankles or hips | 0 in 24 | 3 in 24 |
| Ankle zeros 6° off | **11 in 12** | **12 in 12** |
| A push of 2 N at the wrist for 0.1 s | 0 in 16 | 0 in 16 |
| A push of 4 N; of 6 N | 3 in 16; 7 in 16 | 7 in 16; 14 in 16 |

- **The leg zeros matter most.** Both policies fall with the ankles set 6° off. The owner's does not mind 3°. [Stage 3](../../BRINGUP.md#stage-3-the-robot-hanging-feet-off-the-floor) checks the zeros on the floor template to 0.5°, before any walk.
- **What each command gives, on the nominal robot, the owner's policy:** 0.11 m/s forward, 0.13 m/s back and sideways, and a full turn in about 6 s. A turn wins over a walk: with both sticks full it turns on the spot. A small stick does not move it: tried by hand, nothing at 0.05 m/s, and it walks at 0.06.
- **The arm touches nothing.** At `fold_waypoint` the guard's bound to the body never fell below 15 mm in the walks of the fourteen robots, soft arms included. Parked, the arm stays at least 75 mm from the moving legs over 4,320 leg postures of 80 walks ([hand-off](../handoff/REPORT.md#carry-postures-decision-3)).

### Arm moves while walking

None is offered: in Walk the program holds the carry posture (decision 3). The owner's policy did not fall during any of these at the program's own speed limits, so the figures are here for the day one is wanted. *Stiff* is the arm servo of the SO-101's model, *soft* the program's P 16 as Rhoban's servo model has it.

| Move | Takes | At the torque limit, stiff and soft | Largest error, stiff and soft |
| --- | --- | --- | --- |
| `fold_waypoint` to `overhead` | 2.83 s | 1.10 s, 0 s | 0.9°, 5.4° |
| `overhead` to `fold_waypoint` | 2.83 s | 1.86 s, 0 s | 0.8°, 3.5° |
| `fold_waypoint` to `park` | 1.95 s | 1.28 s, 0 s | 0.9°, 2.6° |
| `park` to `fold_waypoint` | 1.95 s | 0.52 s, 0 s | 1.1°, 6.3° |

## Where it stops

After every stop the owner's policy stands the same way: the feet 163 mm apart and side by side within a centimetre, the toes turned in by 10° and 13°, and **the trunk leaning 15° to the left**. That is how it stands, not a fault of a trial. Over 306 stops no leg joint was more than 0.41° from the mean and no foot read more than 2.6 mm and 0.8° from it; on the four robots with every fault at once, 4.3 mm and 2.2°.

| | Hip yaw | Hip roll | Hip pitch | Knee | Ankle |
| --- | --- | --- | --- | --- | --- |
| Left, rad | −0.1948 | −0.2102 | −0.8626 | 1.5715 | −0.7428 |
| Right, rad | 0.2357 | −0.2839 | 0.5089 | 1.1587 | −0.5667 |

The arm can't work from a leaning trunk. So the [walking hub](../stored_motions/REPORT.md) is this stance with the trunk level, and the program moves the legs there before the arm does anything. In the simulation the feet slide by up to 6 mm in that move, and the policy starts again from the hub without a fall.

## What the program does differently now

Each of these came out of the trials or of the review of this work. The program has them, with tests.

1. **It never freezes the legs in stride.** A pause, a lost gamepad link, a park and a dead IMU used to switch the policy off at once, or to wait without an end. Holding the legs at once made the robot fall in **PAUSEHOLD** pauses. Now the policy is told to stop, and the legs are held once the robot stands still, after 1.5 s at the latest: **0 of 480**, and 0 of 192 on the four worst robots. HELDTEXT
2. **A dead IMU.** The policy cannot balance on a dead reading, so it gets the reading of the last time the robot stood still, and is told to stop. A frozen reading counts as dead after 0.1 s while walking (0.5 s elsewhere).

   | An IMU that dies in mid-stride, owner's policy | Falls |
   | --- | --- |
   | Hold the legs at once, a frozen one noticed after 0.5 s (the program until now) | IMUA |
   | Stop first, on the dead reading, noticed after 0.1 s | IMUB |
   | **Stop first, on the standing reading, noticed after 0.1 s (now)** | **IMUC** |
   | The same on the four robots with every fault at once | IMUD |

   So it helps, and it is not a cure: an IMU that dies while walking can still end in a fall. The tether is there for it. Afterwards the arm still parks, so the power can go off with the arm on its pad.
3. **A servo that stops answering ends the walk** after 0.2 s, the same way. The policy's arm inputs keep the last whole reading instead of dropping to zero.
4. **The arm's centre of mass is an input only.** Upstream's script adds the four head inputs to the head's goals, which come back in the next observation. There is no head, and no policy was scored that way.
5. **The centre of mass includes the mount** when the policy's contract says so. Leaving it out moved the input by centimetres.
6. **A joint that sags is where its goal is.** The legs rest 2.5° off their goals at the hub, and the arm up to a predicted 10.6° overhead. The program wanted 2° before it would start a motion, so it would have reached a target and then refused to come back. Walk itself starts only with every arm joint within 5° of the carry posture, which is what the trials covered.
7. **A policy without its contract and its clearance is refused,** and so is one whose files belong to another checksum or that was scored with another contract. The gait stays between the two that were tried.

## The whole program

[`program.py`](program.py) runs the program as the Duck would: upstream's walking script, the hardware layer, the controller, the stored motions and the policy file, on seventeen simulated servos whose joints are the simulation's. An operator presses the gamepad's buttons.

PROGRAM_TABLE

## Another policy file

Everything that depends on the file is in two small files beside it, `<policy>.contract.json` and `<policy>.cleared.json`, and in the walking stance. For a new file:

1. Write its contract ([`soduck/policy.py`](../../robot/soduck/policy.py) says what it holds).
2. Run the trials and the clearance, about half an hour on four cores:

   ```
   python spikes/walking/trials.py <Open_Duck_Playground> walk.onnx --out trials.json
   python spikes/walking/report.py trials.json --clear walk.cleared.json
   ```

   If it falls at full stick, try narrower ranges with `--limits x,y,yaw`; the clearance then carries those, and the program keeps to them.
3. If it stops somewhere else, the program says so at its start and will not change from Walk to Arm. Then search the walking stance again from the ten leg angles in the clearance (`spikes/stored_motions/search.py --walking-legs=…`), correct its support (`fit_support.py`), export, replay, and run `program.py`.

The same three steps follow a change of the printed parts or of the electronics' masses, with step 1 left out.

## What this does not show

- **A real robot.** The servos' stiffness, backlash, the floor and the delay are models.
- **More delay than 60 ms, readings and goals together.** DELAYTEXT The delay is measured in stages 3 and 4.
- **Contact of the arm with the body.** The arm has no contact shapes here. Its distance is measured instead, and it never came close.
- **A load in the gripper, beyond a first look.** Up to 100 g fixed at the tool point caused no fall, with the arm still. A load that swings or slips was not tried, and stage 5 walks with the jaw empty.
- **Uneven floors, cables pulling, a tether pulling.**
- **The end of the left knee's range.** The policy stands with that knee at the limit of the model's joint, 90°. The simulation clamps goals beyond it, and a real knee has its own end.

Setup: Python 3.11 or later with `mujoco` 3.3.7, `onnxruntime` and `numpy`; [Open_Duck_Playground](https://github.com/apirrone/Open_Duck_Playground) at `b9be205` and [Open_Duck_Mini_Runtime](https://github.com/apirrone/Open_Duck_Mini_Runtime) at `c1876c5`.
