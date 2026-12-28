# Operator's card

`feedback stop: …` means a servo did not answer, none did (`no servo answers`: the stop was pressed, or the servos have no power) or the configured IMU is invalid, silent or frozen. Arm motion stops in that cycle. The hold uses the current posture when complete and the last sent goal otherwise. Queued commands are cleared and new motion is blocked while the fault persists. In Walk the robot first comes to a stand (below). With `IMU fault` alone, hold Y: the arm still parks. With a servo missing nothing moves, and Park neither: take hold of the body, support the arm, press the stop, then see to that servo's plug. Recordings include `feedback_fault` and the missing IDs.

Stage 2, on the owner's PC, uses the [stand and fixture conditions](../OWNER_TASKS.md#5-bring-up). The messages `stage 2 fixture: arm only, no pad or leg moves` and `stage 2 start refused: study hub and closed jaw required` indicate that only guarded arm moves from the supported hub are available.

The SO-Duck's controls by mode, the commands, and what each message means (DESIGN 7.9). Every message the program on this branch says is here: [`tests/test_operator.py`](tests/test_operator.py) fails if one is added or changed without this card. A message the program stops saying is not caught; remove its row by hand.

**Every powered stage:**
- The independent stop is within reach. It cuts every servo: **the legs give way and the arm drops.** So, also where a message below speaks of the arm alone:
  - **It is falling, or lies on the floor:** press the stop at once. Do not catch it.
  - **It is on its stand and the cord holds it:** one open palm goes under the forearm, never a finger between two links. The other hand presses the stop.
  - **In every other case** first take hold of its body. On the floor put the gamepad down, one hand at the body, and the other presses the stop. The arm may drop: face and fingers out of its reach.
- **Glasses on, no child, pet or visitor in the room, its door shut, and the full bucket by the door.** (Adults may [watch a walk](../MAINTENANCE.md#taking-it-elsewhere), told what to do.) Smoke or hissing from the tail is a cell: everybody out, the door shut, 119 ([the rules](../BRINGUP.md#rules-for-every-stage)).
- The robot is on its stand or on its tether, as [BRINGUP.md](../BRINGUP.md) says for the stage. In stages 2 and 3 the stand's [cord](../spikes/stand/REPORT.md#a-cord-holds-it-down) holds it down. The cord comes off before every lift.
- In normal use the arm is parked before the main power switch is touched.

## Modes

| Mode | Legs | Arm | How to enter |
| --- | --- | --- | --- |
| Idle | Off | Off | At boot. Nothing moves until a start. |
| Park | Held | Fixed finger on the pad | Start with the arm on its pad, or hold Y |
| Arm | Held, both feet planted | Free control or stored motions | Start at a hub, or Y from Walk |
| Walk | The policy; held while paused | Carry posture, jaw open | Y from Arm, in the walking stance. It starts paused. |

A hold is 1 s.

## Gamepad

| Control | Walk | Arm, free control | Arm, stored motions | Park | Idle |
| --- | --- | --- | --- | --- | --- |
| Left stick | Walk forward, back and sideways | Gripper forward, back, left, right | — | — | — |
| Right stick, up and down | — | Gripper up and down | — | — | — |
| Right stick, sideways | Turn | Gripper turns | — | — | — |
| D-pad up, down | Gait trim; nothing with the first walk's policy | Gripper tilts | — | — | — |
| D-pad left, right | Previous or next carry posture, if cleared | Gripper rolls | Pick a target | — | — |
| LB held | Faster gait, if the policy is cleared for it. The first walk's is not | Fine speed (0.3) | — | — | — |
| RB | Projector | To stored motions | To free control | Nothing | — |
| X | Nothing: the jaw stays open in Walk | Jaw open or close | Jaw open or close | Nothing | — |
| Triggers | — | Jaw: right closes, left opens, by the pull | The same | — | — |
| A | Pause or resume. Held for a second it is B, here and in the next two | Pause or resume a motion under way; a jog ends when its stick is let go | Go to the picked target; while moving, pause or resume | Nothing | Held: start |
| B | **Stops the walk,** and never starts one; with a sound, if a speaker is fitted | **Stop and hold** | **Stop and hold** | Held: torque off with the finger on the pad, then halt. With a sole on something it asks first: hold it once more within 30 s | — |
| Y | To Arm | To Walk, by the hub | To Walk, by the hub | Nothing | — |
| Y held | Park | Park | Park | Out of Park, to the hub | — |

- **Far reaches after a walk.** Have a hand near the body at target 66 of the walking stance. With 1° of play in the gears it tipped three of nine simulated robots over, all weaker than planned; no other target tipped more than one ([reaches](../spikes/walking/play_reach.txt)).
- **A finger, a sleeve or a cord caught: press the stop at once,** before anything else, the arm supported if a hand is free. B only holds, and it holds hard.
- **The gamepad does not answer:** B changes nothing within three seconds. Its batteries are empty or its link is lost, or the program has ended or hangs, and then the servos hold and nobody watches them. From beside the robot you cannot tell which: take it by its body with one hand and press the stop with the other: the arm drops.
- **Somebody comes in,** a child or a pet above all: let go of the stick, call "Stay there!", take the robot by its body, then press **B**: it stops the walk or the arm and never starts anything, where A may set either going. If they reach the robot before you do, press the stop.
- **Stops.** B, in Walk and in Arm. In Walk A pauses too, however long it is pressed, and releasing the sticks commands zero. After A the robot first comes to a stand, about a second, and balances some two seconds more while its soles are read. Only then are the legs held. In every mode: the independent stop.
- **Nearly over is better than at the rim.** Against its rim a stick reads one value with the gamepad's link and without: if the link goes there, the robot walks on until the Pi itself notices, which stage 1 has timed. So the program then walks at a share of the speed that stage 1 found, and the first walk's policy may stand still on that.
- **A stick that is only a little over moves nothing.** The first walk's policy stands still on a small command: forward and back below about two thirds of the stick's way, sideways below about three quarters.
- **After a mode switch, a stop or a resume,** and with a gamepad that is switched on late: nothing moves until the sticks are let go, and for the arm the d-pad and the triggers too.
- **After a lost link:** nothing resumes until both sticks are centred and A is pressed.
- **Turning left while walking, both sticks at their ends,** is the command with which the first walk's policy still fell in simulation: 2 of 2,400 walks on the parts before, both on a robot whose ankles read a degree off, and none of 2,400 on those of now, where one walk straight back fell. With the 1° of play that new gears may have it is 4 in 640. At three quarters of the turning speed the same robot fell in none of 600, which looks safer and is too few walks to be sure. So turn with half the stick while it walks ([walks](../spikes/walking/REPORT.md#why-sideways-and-turning-are-slower)).
- **Walking ahead and back** is held to 0.12 m/s by the program, with the stick at its end. At upstream's 0.15 m/s most of the simulated falls came as the robot walked ahead at full stick, with servos that rub harder than their published model says or have play in their gears ([walks](../spikes/walking/REPORT.md#servos-with-play-in-their-gears)).
- **The triggers** count only after each has been seen at rest.

## A walk

After stage 5 every walk is one command on the PC: `bash robot/stage.sh walk`. It walks with the program that stage 5 passed with, and says what is missing if something has happened to the robot since. It rehearses in simulation in this order ([rehearsal](../spikes/rehearsal/REPORT.md)):

1. **Before:** the look at the neck mount, which the command asks for before the stop is released, and the floor: hard, level and bare, two metres clear, as for [stage 5](../BRINGUP.md#stage-5-walking-on-a-tether). [Never leave the room](../BRINGUP.md#rules-for-every-stage) while the servos have power. The stand on the floor, without its clamps, 1.3 m beside the walk's start and out of the walk's way, the robot on it, both soles on the blocks, the arm on its pad, its jaw shut by hand. The tether's cord goes round the foot of the arm's mount and over the roof's right rear, the stop's lead along it. The gamepad is on, with fresh batteries for it at hand, and the PC is on its mains lead with its sleep switched off, for nobody touches it for a quarter of an hour. The command says when to switch the Duck on and when to release the stop.
2. **Hold A,** hands off the arm: the servos take hold, the wrist turns to its place on the pad, by up to 8°, and the jaw opens to the 16 mm that count as closed. Pull both blocks out, then hands clear: the feet hang free.
3. **Hold Y.** The legs go the last degrees to their stance, or, if they stand there already, the arm comes off its pad at once. **Hold Y once more** only when it says that the legs stand at their stance: then the arm comes off its pad.
4. **Type `stance walking`** and Enter, hands clear: the legs change their stance. Then **X** opens the jaw (if it stands open already, leave X), and **Y** goes to Walk, paused.
5. **Set it down** on the floor as in stage 5: by its sides, high up and close behind the arm, thumbs over the roof's edge, the tail first off the stand and a foot on the stand's board, the stop on the floor beside you, its lead slack. Then the cord in a loose bow, the stop in that hand. Before that the gamepad lies on the floor beside the place, buttons up, where neither you nor the cord touches it.
6. **A,** count to four, then the stick. It leans some 15° to its left, standing and walking: that is this policy's way and no fall. At most three minutes, with five to ten between two walks. The stick let go, **A** pauses it. **If the PC says that the connection is lost,** or falls silent, the Duck goes on and still obeys the gamepad: let the stick go, take it by its body with one hand and press the stop with the other: the arm drops. Set it on its stand and give the command again. If the PC does not find the Duck any more, leave the stop pressed, wait until the Pi's green light no longer flashes, a few minutes if need be, and switch the power off.
7. **Y,** and wait until it stands still: it rights itself from its lean, slowly. **Hold Y:** the arm goes to its pad.
8. **Back onto the stand.** First lay the stop on the floor between the robot and the stand. Then lift the robot by the same grip and set its belly on the plate, and push the blocks under its feet. **Hold B, and once more** when it says so: everything lets go, and the Pi switches itself off. Press the stop, wait until the Pi's green light has stopped flashing, then switch the power off.
9. **The look** that the program has just asked for: mount, forearm link, shoulder part. Then the battery, while you are in the room ([charging](../MAINTENANCE.md#charging)), and for the night the robot stays where it is, on its stand, the room shut to children and pets.

For another walk, set it back on its stand after step 7 and let it rest there, held, the feet hanging free. From there: **Hold Y, X, Y,** and on with step 5. The program counts the walked minutes together and asks for the look at the mount after three or five of them, so in the middle of a second walk. Better to look in the rest after the first: a hand round the robot's body and one at the arm, press the stop, and the program ends by itself. Leave the Duck on, look, and give the walk's command again.

**If something was odd, or it fell:** make it safe and press the stop. The program keeps its last two minutes, without the time that it lay parked, and they lie on the PC in `so-duck-record/walks`, by date, once it has ended, or after the next walk's command if the connection was gone. That file is for a session.

**A pickup** is the other thing that it can do, once stage 6 has passed. The mat, the board and the A3 template on it, not the bare floor.

1. Steps 1 to 3 above, with the stand beside the mat. Leave out `stance walking`: a pickup is stored for the first stance only.
2. Set it down as in step 5, each sole inside its outline on the template. Hands off, clear of the arm.
3. The 20 mm cube into its square, the jaw empty and closed. Hands clear, then type `go pickup`. The arm goes down, takes the cube and comes back to its hub with it.
4. A hand under the cube, then **X** opens the jaw. The hand out, then **X** closes it. From here the next pickup can follow.
5. **Hold Y** and the arm goes to its pad. Then step 8.

Another thing than that cube at that place needs the arm steered by hand, with the sticks ([Gamepad](#gamepad)), or a new stored motion from a session.

## Commands (terminal)

The same actions as typed lines, through the same refusals. The gamepad is not needed for any of them. **A line may arrive late:** where the Wi-Fi stalls, what you typed is carried out once it is back, up to half a minute later. If the letters do not show, or nothing moves, keep your hands away for that long, or press the stop first. Do not type it twice.

| Command | Does |
| --- | --- |
| `start` | As holding A in Idle |
| `stop` | As B |
| `park`, `unpark` | As holding Y |
| `legs` | Parked and with both feet in the air: the legs go the last degrees to their stance |
| `shutdown` | As holding B in Park |
| `walk`, `arm` | Switch mode, as Y |
| `pause` | As A in Walk, and while a motion runs. It never sets off to a target: that is `go` |
| `free`, `stored` | Free control or stored motions, as RB |
| `go <target>` | Stored motions: go to the target, from the hub. One that tipped this robot at stage 4 is left out |
| `jaw open`, `jaw close`, `jaw <degrees>` | The jaw. Closed leaves its tips 16 mm apart |
| `stance walking`, `stance study` | Move the legs between the two hubs, with the robot on its stand, the blocks out and both feet hanging free, never in your hands. Stopped half way: the other stance's name goes on, this one's goes back (so do Park and, in stored motions, A) |
| `move <x> <y> <z> [cycles]` | Free control: jog the gripper, mm per second in the trunk's frame: 50 at the most on each axis, for one second (50 cycles) if you give none |
| `status` | The mode, the set in use, the battery and the last messages |
| `help` | The list |

## Messages

**Refusals and stops**, and what to do. What needs your hands at once makes the gamepad rumble, and all are printed on the PC. "Support the arm" is for a robot on its stand with the cord on. On the floor one hand holds the body, the other presses the stop, and the arm drops:

| Message | Means | Do |
| --- | --- | --- |
| walked … h since the last inspection; the next is due after … h. Before you walk, look at the mount … | At start-up of the walking script: the hours walked since the last inspection (MAINTENANCE.md) | The look that it names, if you have not just had it at the command's question. If it was carried to another place since, [inspect it first](../MAINTENANCE.md#taking-it-elsewhere) |
| ended, for no servo answers: the stop is pressed, as a rule, or its lead is out. If you have not pressed it, they may still hold: hold the robot by its body with one hand and press it with the other now: the arm drops. Then leave it pressed: the walk's command says when to release it. If the robot fell, look it over first (MAINTENANCE.md, After any fall) | No servo has answered for three seconds, and the walking program has ended by itself. Its recording is kept | Answer the question whether to switch the Duck off. For the next walk leave it on and give the command again |
| the servos had no power for a moment, and nothing is sent to them any more: they stay limp. Leave the stop pressed and start anew | The stop was pressed and released again, or the supply failed for a moment. The legs hang elsewhere by then, so the program gives them no torque from where it left off | Press the stop, a hand round the robot's body, then the command again. If nobody pressed the stop: the battery, its leads and the stop's lead ([inside the body](../MAINTENANCE.md#inside-the-body)) |
| feedback stop: no servo answers | All seventeen went silent at once: the stop was pressed, its lead came out, or the servos lost their supply. Legs and arm are limp, and the Pi stays on. **If you did not press the stop,** the legs' fuse may have blown, and then the arm still holds. The walking program keeps its recording and ends by itself after three seconds | Hold the robot by its body with one hand and press the stop with the other: the arm drops. If the lead came out while the robot was in use: **do not plug it in again as it is,** for with the stop released the servos' supply comes back at once. Press the stop, switch the Duck off, and put its cap on the robot's half of the plug, one of whose poles is the battery's +. If it fell, [After any fall](../MAINTENANCE.md#inspection) comes first. Pull lightly at the pigtail: its tie at the mount's foot has to hold it, and if it gives, look at its two connectors inside. Then the plug goes in with the stop pressed, and the Duck is switched on |
| INSPECTION DUE: … | At start-up of the walking script: the hours since the last inspection reached the interval, the robot fell since then, or the count could not be read | Before walking, inspect the robot as [MAINTENANCE.md](../MAINTENANCE.md) says. Then type `bash robot/stage.sh inspected` on the PC (`inspected 10` or `inspected 2.5` if the inspections say to change the interval, 20 hours at the most). It asks first whether everything found is mended: with n nothing is recorded, and the robot neither walks nor picks up before the same command is answered with y. Then it asks what was touched |
| The next parts are due in … minutes of walking: print the second plate again now, … | The mount and the shoulder part have less than an hour and a quarter left, and a plate takes a day | Print it, unless it lies ready. The robot walks on |
| NEW PARTS DUE: … | The neck mount, the forearm link or the shoulder part has walked its hours: two for the mount and the shoulder part, four for the forearm link | Change those that it names, even if they look whole ([how](../hollow/BUILD.md#changing-the-mount)), then type what it says on the PC, as `bash robot/stage.sh changed mount`, with a `1` behind it if the old mount cracked, as you bent it or in a walk |
| walked … minutes since the last look: … | In the middle of a walk, after the first three minutes on a new mount, forearm link or shoulder part, and then after every five | Let the stick go. Y, then hold Y until the arm is on its pad: the stop would else let it drop. Then set the robot on its stand, press the stop, and look at the neck mount as it says ([maintenance](../MAINTENANCE.md#inspection)). For the next walk give the command again |
| It has walked. … | At the end of a run that walked | The same look, and then one at the forearm link and the shoulder part ([maintenance](../MAINTENANCE.md#inspection)) |
| start refused: a start check failed | A start line above it says which: files (the policy's, the gait's, the IMU's calibration, the stored motions, the guard's data), servo board, I2C, IMU, runtime, servos (all seventeen: the stop was still pressed), old head IDs, servo limits, saturation figures | Fix that, or release the stop, then restart the program |
| start refused: close the jaw by hand first (on the pad an open jaw meets the mount) | Started on the pad with the jaw open | Close it by hand, start again |
| a servo is too hot: hands away from the arm, it parks in … s | A servo within 10 °C of its limit, or one of the arm's at 55 °C, while the arm rests | Hands away. B holds it ten seconds more, Y held parks at once. Then hold B, and ten minutes with the power off |
| the … does not come to its place on the pad: … deg off. Hold B to switch off, and see what holds it | Y on the pad, and the wrist did not turn as far as it should | As it says |
| the wrist turns to its place on the pad: Y again in two seconds | Y just after the start, with an arm that a hand laid down | As it says |
| start refused: put the arm on its pad by hand first: the … is … deg off | The arm is neither on its pad nor at a hub | First try the joint gently. **If it is stiff, its servo still has power from the last run: do not force it.** Support the arm, hold the robot by its body and press the stop. Then turn the joint back by so many degrees and start again. If it stands right to the eye and reads more than some 5° off, its zero has moved: stage 2 again, and stages 3 to 5 after it |
| the servos did not hear that they should let go: they may still hold. Take hold of the robot and press the stop, then hold B again | Hold B in Park, while the servo board's USB port fails | As it says |
| IMU not working: not walking | The IMU reads all zero or has frozen, or one axis of its gyro kept one value for half a second of a walk. In a walk the robot comes to a stand, balancing on what its legs read, and the legs are held; in the simulation it can still fall, there or as it straightens up to park, so keep the tether in hand. If the IMU comes back, as after a wire that touched again, A walks on | Take hold of the robot by its body, clear of the arm, and keep hold until the arm is on its pad: one such park in thirteen of the four worst simulated robots went wrong, and one in four with play in the gears. Park (hold Y: the arm still parks with a dead IMU), shut down (hold B), switch off. Then check that the expansion board is held down and the IMU's wires are seated ([inside the body](../MAINTENANCE.md#inside-the-body)). The next walk asks for stage 5, which asks what was touched and names the stage that measures it |
| a leg servo does not answer: the robot steps on slowly, and may fall when it stops. Take hold of its body, then press A | In a walk one leg's servo has been silent for 0.2 s and holds its last goal. In the simulation a stop at once makes the robot fall within three seconds, before a hand is there. So it walks on at 0.08 m/s straight ahead, whatever the sticks say, for ten seconds at the most, and then stops. With nobody's hand on it, it falls in that stop about as often | Pull the cord tight and take hold of the body at once, then A: it stops and the legs are held. Then see "a servo does not answer: not walking" below |
| it steps on no longer and stops now: hold it by its body | Ten seconds are over, a second servo or the IMU went silent, the gamepad's link was lost, or Y was held | Hold it by its body. Then as in the next line but one |
| the leg servo answers again: standing, and A walks on | It stops by itself then | Park (hold Y) and check that servo's plug and cable before the next walk |
| a servo does not answer: not walking | In Walk a servo has been silent for 0.2 s: one of the arm's, more than one, or a leg's while the robot was to stand. The policy steps to a stand and the legs are held. With a leg servo that can still end in a fall. If all are silent, nothing is sent to them until they answer: the legs stay as they are | Hold Y: the park waits for the servo and starts if it answers again. If it does not, take hold of the body and the arm and press the stop. Then check that servo's plug and cable |
| the servo board's USB port fails: … | The cable from the Pi to the servo board, or the board: no servo hears the program any more, and each holds its last goal | Take hold of the robot's body and press the stop. Then see that the cable sits at both ends ([inside the body](../MAINTENANCE.md#inside-the-body)). The next walk asks for stage 5, which asks whether the arm came off for it |
| [IMU]: … | The IMU's own words when it stops answering, such as `Remote I/O error` for a loose wire, or that it has started anew by itself: then it does not come back in this walk, whatever the line above says, and its 3.3 V or its plug failed for a moment. Once each time | As for `IMU not working` above |
| neither foot switch reads a floor: not walking. Set the robot down on both feet, hands off, then press A | In Walk, both feet off the floor for half a second, or A pressed while they are. In somebody's hands the policy would balance on them, so it stops and the legs hold | As it says. If it stands on both feet, a foot switch or its plug is at fault: stage 1 names it |
| a servo is too hot or has let go: not walking. Hold the robot by its body | In Walk a servo came within 10 °C of its limit, or one of the arm's to 55 °C, or its torque is off by itself. A line "servo N: …" names it. The policy steps to a stand and the legs are held; on a leg that has let go it can fall all the same | Take hold of its body and pull the cord tight, then press the stop. Too hot: ten minutes with the power off. Let go: check what blocks that joint. Only a new start gives the servo its torque back |
| the … reads … C: let the legs cool below … before the next walk | A in Walk with a leg's servo within 25 °C of its own limit, so above 45 °C as they come. In a few minutes of walking it would reach the 10 °C where the program ends the walk | Hold Y to park, set the robot on its stand and press the stop. Five to ten minutes, then again |
| it has just stopped by itself: with nobody's hands on it, press A again to walk on | A within two seconds of a stop that the program made: it was most likely meant for the stop | Hands off, then A |
| let go of both sticks first, then walk on | A in Walk with a stick still held over: the robot stands on the policy | Let go of both sticks, then push |
| the floor reads … deg off level, down ahead of the robot (or behind it, or to its left or right): not walking. Set the robot on a level floor | Standing on both feet, the program reads more than 3.5° of slope under both soles. In the simulation three walks in ten end in a fall on 4°, and nearly every one on 6° | Set it on a level floor. If it reads the same on a floor that a spirit level calls level, and also turned the other way round, the floor is not the cause: the IMU's board sits tilted in the body, or both legs' zeros are off alike. Park it, and tell the builder what it read on both places |
| the floor reads … deg off level …: a level one is safer | The same from 2.5° on. It walks | A more level floor, if there is one |
| the soles read … and … deg off level (left, right): not walking | Standing on both feet, a sole reads more than 4.5° nose up (+) or down, or the two more than 4° apart. In the simulation such a robot stands and falls once it walks | Stand it on a level floor and let it stand for two seconds. If it says so there too, one of that leg's pitch zeros is off (ankle, knee or hip): park, look for a loose horn screw at that leg's ankle, knee and hip, and run [stage 3](../BRINGUP.md#stage-3-the-whole-robot-on-its-stand) again. If it stops at that joint and its servo is new or its horn was off, say so there: it stores the joint's zero anew |
| the soles were not read against level yet: not walking until it has stood still for three seconds | A stick was pushed before the robot had stood still on both feet under the policy, for the first time since Walk began | Let it stand. With the stick still held it walks off by itself once they are read. If it does not, a foot switch stays open: check it as in stage 1 |
| an arm joint reads … deg off the carry posture: not walking | Y to Walk, but the arm is blocked, badly seated or sagging by more than 5° | Free the arm, or go to Arm and back to the hub. If it stays, park and check that joint |
| battery critical: stop and park (hold Y) | Below 6.6 V at the bus, in Walk | Stop walking and hold Y |
| battery critical: not walking. Hold Y to park, then charge it | Below 6.6 V for some five seconds of a walk, or every other second for ten: it ends by itself. Or A on such a battery | Hold Y, then charge the battery |
| what stage 3 read of the battery cannot be read: a walk asks for 8.0 V until stage 3 has been taken again | At the start of the walking program: the card lost that file, after a hard power cut, say | It walks on a full battery. When there is time, stage 3 again, and those after it |
| the battery reads … V, and by stage 3's reading of its sag a walk needs … V: charge it | A in Walk. Stage 3 measured how far this battery sags, and at a walk's peaks it would take the Pi down. Cold cells sag more: if the robot was colder at the start than at stage 3, the line says by how much | Hold Y, then charge the battery. In a cold room let the robot stand in a warm one for an hour first, and start again |
| not standing still with the feet in place: staying in Walk | Y to Arm, but the robot moves or its feet are off the walking set's anchors | Stand still. Place the robot by hand if needed |
| Walk only from the walking stance: set the robot on its stand and change the stance there | Y to Walk in the study stance | Set it on its stand, the blocks out, both feet hanging free, hands off. Then `stance walking` |
| open the jaw before walking | Y to Walk with the jaw closed | X, then Y. In stored motions away from the hub X does nothing: A to the hub first, then X |
| no checked path for … | That target has no checked path in this set | Pick another |
| no checked path back to the hub from here: jog back, or support the arm by hand and use the stop | The arm is held off every checked way: something stopped it beside its path, or B ended the way back along a jog | RB, then the sticks. This is the one place where free control starts though the trunk leans, so then take hold of the robot by its body first. Once the arm is on its path again, RB and A take it to the hub. If every jog is refused, support the arm by hand and use the stop |
| something held the arm back, off its path: see that nothing holds it now, then hold Y to park, or press A in stored motions; if it is refused, support the arm by hand and use the stop | A hand or an object held a joint back until the arm stopped, and it stands beside its path | As it says. It goes back the few degrees only when somebody asks. With a flat battery it offers Y alone |
| held off its path: clear what holds the arm or a leg, then again; if nothing does, support the arm by hand and use the stop | A, Park or Walk. The way back is there, but a joint stands off its goal: something holds it, or its servo does not follow | Clear it, then the same button again. A joint that stays off by itself is a fault: support the arm by hand before the stop, which drops it |
| no torque in servo …: nothing moves until a restart. Support the arm and the robot by hand and press the stop | A motion, or Park, asked for while a servo has let go by itself | As it says. Let the servo cool, clear what blocked it, or see its plugs if nothing did, then start the program again |
| servo …: … stands … deg off its goal. Take hold of the robot by its body. If something of yours is caught there, or nothing holds that leg, press the stop with the other hand: the arm drops | A held leg joint is more than 10° off: something holds it, its horn has slipped, or the leg gives way. The arm has stopped, and it parks only once the leg is back | As it says. Then look at that joint's horn screw |
| servo …: … stands … deg off its goal. Take hold of the robot by its body, and keep it until the arm is on its pad | The same while the arm is on its way home. It goes on, for on its pad the robot stands best | As it says |
| servo …: … stands … deg off its goal. Take hold of the robot by its body. The arm goes back to its hub: there support it too and press the stop | The same on the way back to the hub | As it says |
| a leg stands far off its goal: no reach and no jog until it is back | A or the stick after that | See the line that named the leg |
| battery critical: the arm stays on its pad. Charge it | Y in Park below 6.6 V | Hold B to switch off, and charge |
| the feet are off their place: hold Y to park; if that is refused too, support the arm by hand and use the stop | A or Walk with the arm at the carry posture. A foot was turned or moved, so the legs may not go to the hub under load | Hold Y: the park goes from the legs as they stand. If it is refused, hold the robot by its body with one hand and use the stop with the other: the arm drops |
| the arm is not at the start of … | A motion was asked from a posture it does not start from | Go back to the hub (A in stored motions, or Park), or jog back |
| no checked way back from … with the jaw held: jog back, or support the arm by hand and use the stop | After the pickup: the motions file has no way back checked with the jaw closed on the cube | Jog back the way you came, or B. Report it |
| … is not stored at the … stance: … is selected now; press A again to go there | The stance changed, and the set now in use lacks the target you had picked. Nothing moved | A goes to the target it names; or pick another |
| no checked path to the pad with the legs as they stand: take hold of the robot by its body, set both feet flat, and hold Y again; if it is refused again, support the arm by hand and use the stop | The legs stand so far off their stance that the parked arm would tip the robot over, or the set in use has no stored park motion | As it says. Before any stop, support the arm by hand: the stop drops it |
| no checked path from the pad | The same, leaving Park | It stays parked. Report it |
| no checked path from the … hub to the … hub | No checked stance change between those hubs | Stay in this stance. Report it |
| go back to the hub first | A stance change away from the hub | Go back to the hub |
| set the robot on its stand first: the legs move with both feet hanging free | A stance change on the floor, or on or back from one stopped half way | Set it on its stand, the blocks out, both feet hanging free, hands off. Then repeat |
| something holds servo …: …, so the legs stay where they are and push no longer. If something of yours is caught there, press the stop. If not, free that joint, hands clear, and give the stance again (on the pad: hold Y again) | While the legs moved on the stand, both feet in the air, one joint stayed more than 3° behind, or did not arrive | As it says. The legs go on from there. If nothing held it, that servo turns heavily or its horn has slipped: [MAINTENANCE.md](../MAINTENANCE.md#inside-the-body) |
| a foot touches while the legs move: holding; free both feet on the stand to go on | The foot switches closed during a stance change, or on the way back from where something had held a leg: the legs stop where they are | Take it by the tail and put it back on its stand, both feet hanging free, hands off. Then `stance` with either name: on, or back; or hold Y to park |
| a leg was held off its place too: set the robot on its stand, both feet hanging free, then hold Y to park; if it is refused, support the arm by hand and use the stop | Something held the arm back, and a leg with it. On the floor the legs do not move for it | As it says |
| half way between the stances: finish the move first (stance … or stance …) | Y to Walk after a stance change stopped half way | On its stand, the feet hanging free: `stance` with the other name goes on, with this one's goes back |
| the legs stand at neither stance: shut down (hold B), set them at a hub by hand, start again | Leaving Park after a start on the pad with the legs at neither hub's place | The legs are more than 10° from either hub. Hold B to shut down; with torque off, set the legs at a hub by hand, or on the stand's blocks; start again |
| the legs stand N deg off their stance: hold Y again with both feet in the air, and they go there first | Leaving Park with the legs up to 10° off, as the stand's blocks or a hand leave them | On the stand pull the blocks out, so that both feet hang free. Hold Y: the legs go to their stance at 5° a second, the arm still on its pad. Then hold Y once more |
| supply below 6.6 V: the arm holds and nothing starts; check the supply | Stage 2 only: the arm's 7.5 V supply reads low at the servos | Cut the power with the arm supported. Check the supply's plugs, then start again |
| pickup stopped, not corrected: … | At the cube the sag could not be corrected within its bounds; what stopped it follows. The jaw stays open | B, then A in stored motions goes back to the hub. Report it if it happens twice |
| the pickup's correction is in the arm: back to the hub before free control (A) | RB after a pickup was corrected: free control starts only from an uncorrected posture | A goes back to the hub; then RB |
| the trunk leans too far for free control: back to the hub first (A), or (RB, then A) | RB, or the stick in free control, where the legs lean the trunk by more than 10°, as at most reaches and after a walk. There a jog can tip the robot over, in the simulation (`spikes/walking/free.py`), though the guard finds enough support. The jaw stays where it is too | A in stored motions goes back to the hub; from free control RB first. Then RB. Where no checked way leads back it does start: "no checked path back" above |
| steered for so long that the way back takes ten minutes: back to the hub first (RB, then A) | The stick in free control, after some seven minutes of movement away from the hub without passing it: the arm goes back along the whole way it came | RB, then A: it goes back by itself, slowly. B stops it. To save the time next time, pass the hub now and then |
| free control waits until the arm is at rest: stop, or wait, then again | `free` or `move` typed while a motion runs, or waits for the jaw | B, or wait for its end; then type it again |
| the arm has paused on its way: A goes on, B ends it | Any other command while a motion is paused, as after a lost link or `pause` | A, or B |
| the arm still moves: stop, or wait, then again | `go`, Walk or a change of the stance while the arm moves. A jog goes on, but `go` ends it | Let go of the stick, and ask again once the arm is at rest |
| it is started already | Start, pressed or typed again | Nothing: go on |
| start first: hold A, or type start | Any other press before the start | As it says |
| it waits for the jaw still: B first, then empty the gripper | A press while a motion waits for the jaw to come into its range | B ends the wait; on the pad hold B. Then empty the gripper with the arm at rest, hands away, and ask again. Without that the arm sets off by itself three seconds after the jaw is free |
| that does nothing in Park: Y held (unpark) takes the arm off its pad, B held (shutdown) switches off | A press that belongs to another mode | As it says |
| that does nothing in Walk: Y (arm) first | The same, in Walk | As it says |
| that does nothing in Arm: it is for Park | `unpark`, `shutdown` or `legs` typed with the arm off its pad | Park first |
| it is in Arm already | `arm` typed in Arm | Nothing: go on |
| it stands still first, and that goes on by itself: wait | Y or Park in Walk. The robot stops, stands and reads its soles before the arm moves | Wait a few seconds, one hand at the tether |
| battery critical: nothing starts but the way to the pad. If that is refused too, support the arm by hand and use the stop | Any other press with a flat battery and the arm off its pad | As it says: Y held first |
| that does nothing here and now | A press that has no use at this place | Go on with another one |
| a stick is off its centre: the jog is dropped | `move` typed after B, with a stick of the gamepad off its centre. It is not kept for later | Let go of both sticks, then type it again |
| a jog goes only in Arm | `move` typed anywhere else: before the start, on the pad, in Walk or after a fall. It is not kept for later | Start, unpark or leave Walk, then type it again. After a fall: the stop |
| battery low: no new reach | Below 7.0 V: no new reach or jog starts, and one that was typed is not kept for later. Only a jog out of a dead end goes on ("no checked path back" above), until a checked way is back | Park, and charge |
| battery critical: the arm stops here, and then it parks | Below 6.6 V for three seconds, on the way out to a target | Nothing: it goes back to the hub and to its pad by itself |
| battery critical: the arm parks after this motion | The same, on the way back to the hub | Nothing |
| battery critical, and the arm is paused: press A, and it goes to its pad | Below 6.6 V while a motion waits, after A or a lost link. It does not set off by itself, for a hand may be in there | A, or Y held |
| battery critical: the arm goes on, for it parks after this motion. B stops it | A pressed while the arm is on its way home. A does not pause it then | Nothing |
| battery critical, and the link is lost: centre both sticks and press A, then hold Y to park. If the link does not come back, hold the robot by its body and press the stop | Nothing moves without the link, and the battery soon ends | As it says |
| battery critical: jog back to the path, the arm parks from there | Below 6.6 V, in the middle of a jog out of a dead end: no park goes from there | Jog on to the arm's path. The park then starts by itself |
| battery critical: the park is tried again in … s; until then X opens the jaw | B, or `stop`, below 6.6 V while the park waits at the hub for the jaw to close | X to open the jaw, and take out what is in it. Y held parks at once |
| battery critical: the park is tried again in … s | B, or `stop`, below 6.6 V anywhere else that a checked way leads from, or a battery that falls below it within 10 s of B. Part way along a stored motion the jaw stays shut, whatever X says | Clear what is in the arm's way, and keep your hands off the arm after that. Y held parks at once |
| free control is not available | Stage 1 found free control too slow on this Pi and left it off, or the guard did not load | Use stored motions. Report it |
| refused: … ahead | The guard refuses the next step: joint limit, wrist roll band, body or legs, arm against itself, floor, support margin, shoulder load. "Support margin" is about balance: on its feet a jog keeps the weight 34 mm inside the front edge of the soles and 16 mm inside the others | Jog the other way. From the study's hub the margin is narrow to the back, to the right and upwards: push forward first. Straight forward the first refusal comes after about 24 cm there and 17 cm at the walking hub; for more, use a stored target. From the pickup no jog goes: RB, then A goes back to the hub |
| fallen: holding where it is, the arm at a lowered torque limit; use the stop | The trunk tilted past 35° | Use the stop. Then the check after any fall (BRINGUP.md) |
| fallen: nothing starts until the stop and a restart | After a fall | The same |
| fallen: nothing moves until the stop and a restart | After a fall | The same |
| Take hold of the robot by its body, now. It steps on for three seconds, and then it stops | Ctrl-C in a walk with a leg's servo silent: a stop at once would fell it | As it says |
| ended, and the servos hold, from before this start. To switch off, hold the robot by its body with one hand and press the stop with the other: the arm drops | The program was started and ended with the servos still holding from the run before | As it says, or start the walk again: it takes them over as they stand |
| ended, and not every servo holds. Hold the robot by its body with one hand and press the stop with the other: the arm drops | The program has ended, and a servo has no torque | As it says |
| ended: every servo still holds the robot where it is. To switch off, hold it by its body with one hand and press the stop with the other: the arm drops | The program has ended with the servos still on | One hand round its body, the other presses the stop |
| the Pi does not switch itself off: wait a minute, then switch the power off | After B in Park: the torque is off, but this Pi's user may not switch it off | As it says |
| the recording was not saved (…) | The card is full or cannot be written; the reason stands in the brackets. The robot holds, and the last line says what to do with it | Set the robot down as that line says. Then make room on the card (`df -h`), before the next walk |
| … not written down (…): … | The next command cannot ask for what went wrong here, a fall or a silent servo | Before the next walk, take the stages that the line names |
| Policy control budget exceeded by … | A turn of the loop took longer than its 20 ms, by so many seconds. A single line does no harm | If it comes again and again, stop walking. If the end of that walk says that the Pi was hot, let it cool down. If not, start a session on this repository with the record |
| the Pi slowed itself down because it was hot; it is at … C now. Let the Duck cool down, switched off, for half an hour. If it comes again: the heatsink on the Pi (MAINTENANCE.md, Inside the body) | At the end of a walk: since it was switched on the Pi was so warm that it ran slower. The loop then keeps its 20 ms with less to spare, and a slow loop walks at a slower step | As it says |

**The servos** (the arm stops and holds):

| Message | Means |
| --- | --- |
| servo N: too hot | Within 10 °C of its own protection limit, and an arm's at 55 °C, from where the printed plastic softens. In Arm the arm goes home and parks by itself, told as with a flat battery: "a servo is too hot: …" and the rest as at "battery critical: …". Then hold B, and ten minutes with the power off. If the same joint alone gets hot again, turn it by hand, the stop pressed: one that goes harder than its neighbours rubs somewhere. If the arm does not park, support it and press the stop |
| servo N: at its torque limit for … s | Saturated longer than the stop rule allows |
| servo N: … deg behind its target | Position error above its figure: something holds the joint, or, if nothing touches the arm, the servo no longer pushes. Hold the robot by its body with one hand and press the stop with the other: the arm drops; release it only with the robot on its stand. If it comes again with nothing touching the arm, that servo gets [a new one](../MAINTENANCE.md#changing-a-servo), prepared first |
| servo N: held back from its target | Its goal, with the correction for its sag, reached the bound of what a correction may add |
| servo N: torque off by itself (…) | It let go, or holds on with little, or was overloaded twice within ten seconds, which is a joint that pushes against something: the causes are its error bits. Of a leg's it says too: take hold of the robot by its body with one hand and press the stop with the other: the arm drops. **With no cause named and the servo cool, nothing blocked it:** the Duck switched off, push its plugs home at both ends; if it lets go once more, it gets [a new one](../MAINTENANCE.md#changing-a-servo), prepared first |
| servo N: did not answer | Missing on the bus. Which one: 10 to 14 are the right leg and 20 to 24 the left, each from the top down: hip yaw, hip roll, hip pitch, knee, ankle; 40 to 46 the arm: shoulder yaw, shoulder pitch, forearm pitch, forearm roll, wrist flex, wrist roll, gripper. If it stays silent with its plugs seated, it is [replaced](../MAINTENANCE.md#changing-a-servo). All seven of the arm at once, 40 to 46, or the ten of the legs: their fuse has blown (the legs' can also show as no servo at all), inside the body ([MAINTENANCE.md](../MAINTENANCE.md#inside-the-body)). Find the bare cable that blew it first |

For each of these: the stage stops and is recorded (BRINGUP.md, stop rules).

**Status:**

| Message | Means |
| --- | --- |
| started in Park, started in Arm at the hub | The start was accepted |
| Walk mode, paused; Walk mode, paused: press A to walk | In Walk, legs holding; A walks |
| Arm mode: legs held | In Arm |
| no move between carry postures is cleared for walking (decision 3) | The d-pad's carry change in Walk does nothing yet |
| arm: free, arm: stored | Free control or stored motions. Into stored motions away from the hub, the jaw stays where free control left it: X does nothing until a stored motion or the hub gives it a range. A and Park retrace each jog. RB in the middle of a jog: the stick jogs no more, the arm brakes to a stop, and then this comes |
| selected … | The picked target |
| back to the hub first: press A again there | The arm goes back to the hub; press A there to go on |
| the feet read as the … stance: its set is in use now | On the way back to the hub the feet stand in the other stance's place: that stance's set is used, and the legs settle to its hub |
| pickup corrected by … mm | At the cube the arm made up for its own sag by that much, then went on |
| waiting for the jaw before … (press B first, then empty the gripper) | The motion waits for the jaw. Once the jaw is free the arm gives your hand three seconds, says so, and sets off by itself. Better: end the wait first, empty the gripper with the arm at rest, and ask again. At the hub X opens the jaw |
| waiting for the jaw before … (hold B first, then empty the gripper) | The same on the pad: this B does not switch off. Once the jaw is free the arm gives your hand three seconds, says so, and sets off by itself. Better: end the wait first, empty the gripper with the arm at rest, and ask again |
| the arm stays on its pad, and the legs hold. Hold B again to switch off | After that B |
| it stands on its feet, and the legs will let go: hold the robot by its body, or set it on its stand, then hold B again | B held in Park while a sole presses on something. The second B within 30 s switches off |
| at the other stance's hub | A stance change finished |
| already in the … stance | Nothing to do |
| staying in Walk | B, after Y had asked for Arm |
| it stands already: A, pressed for less than a second, walks on | B, or an A held for a second, in Walk while it stands |
| stopping, stopped: holding | B or a watch: slowing, then holding |
| the gamepad has read the same for … seconds: the arm stops here. Let go and push again. If it does not obey, press the stop | In free control a stick at its rim or the d-pad, or a trigger with the arm in any mode, was held without any change. A gamepad out of reach would read just so | Let go, then push again |
| link lost: holding; centre both sticks and press A | The gamepad link is lost. Recovery requires a fresh centred A press and release: wake the gamepad, or change its batteries with one hand at the robot, centre both sticks and press A. In Park the terminal still accepts `shutdown` while disconnected. A `stop` typed meanwhile is carried out once the link is back: the arm then does not go on to its target. **If the link does not come back,** nothing moves any more, nor does a typed `park`: hold the robot by its body with one hand and press the stop with the other: the arm drops. |
| another gamepad, …, and stage 1 learned the controls of …: it is not listened to | Another gamepad than the one of stage 1 is on. It may count its sticks the other way, so it moves nothing. Switch the learned one on and this one off. To keep the new one: `bash robot/stage.sh gamepad` learns its controls in a few minutes, and no stage comes again |
| link lost: centre both sticks and press A, then start | Before the start. Nothing moves |
| link lost: nothing typed starts a motion either; centre both sticks and press A first | A command typed while the link is lost. Only `stop`, and `shutdown` in Park, are taken |
| link lost: what was waiting is cancelled, and nothing goes on by itself | A motion or a park that waited for the jaw, or the legs on their way to a stance, is dropped. Ask for it again once the link is back. |
| link restored | It is back. Nothing goes on by itself: press A once more to go on |
| the legs go to the … stance | Parked, both feet in the air: the legs move slowly to that stance's place |
| the legs stand at their stance: hold Y again for the way off the pad | They are there; hold Y to take the arm off its pad |
| stopped: the legs hold where they are, for they move only with both feet in the air | A foot that touched something stopped them, or `stop` typed. A short B does nothing here, and B held switches everything off. Let both feet hang free and hold Y again |
| battery critical: parking | Below 6.6 V in Arm: it parks by itself |
| parking, parked, parking cancelled | Park under way, done, or cancelled (B or a watch). After a cancel, Park again goes on to the pad; A in stored motions goes back to the hub |
| the soles read … deg otherwise than the bring-up left them: a leg's horn may have slipped | At two readings in a row the twist between the soles is more than 2° off what stage 3 or 5 last found. The ankles' zeros take it out for now, as the next line says. End the walk: Y, then hold B. Rock the ten leg joints by hand and look for a loose horn screw, the ankles and knees first. No walk starts before stage 5 has read the soles on the blocks again: `bash robot/stage.sh 5`. If a horn was loose, or that stage reads otherwise too, stage 3 comes first |
| the soles read … deg twisted against each other: the ankles' zeros are moved by … deg each | Standing in Walk, the two soles read more than 1° apart in pitch though both lie flat. The program takes that out of the ankles' zeros at 0.5° a second, until it is switched off. Stages 3 and 5 have already taken out what they found then, and keep it in the configuration (`soles_untwist_deg`). So a new twist means that something has moved: look for a loose horn screw at the ankles and knees, and take stage 3 again |
| standing still: legs held, closing the jaw to park | Park from Walk: it stands, the legs are held, it rights itself from the policy's lean, the jaw closes, and the arm goes to its pad |
| parking: the arm comes up first, up to three seconds | It hung a little below its place in the walk, and comes back to it before it goes to its pad |
| parking: waiting for the jaw to close (press B first, then empty the gripper) | Park waits for the jaw. Once the jaw is free the arm gives your hand three seconds, says so, and sets off by itself. Better: end the wait first, empty the gripper with the arm at rest, and ask again: B ends it |
| the jaw is free: hands away, the arm sets off in three seconds | What kept the jaw from its range is out. B ends it, on the pad a held B |
| something keeps the jaw from its range again: the arm waits. Press B first, then empty the gripper | The jaw was free and is not any more, so the arm does not set off. Once it is free again the three seconds begin anew, and the arm sets off by itself. B ends the wait, on the pad a held B, and there the line says so: empty the gripper with the arm at rest, then ask again |
| a servo does not answer: the park waits for it, the legs held | Park was asked for in Walk and a servo is silent. The robot stands with its legs held. It parks by itself once the servo answers. B ends this wait, and so does `stop` typed |
| torque off with the finger on the pad; halting | Shutdown |
| no stored target … in the … set | `go` named a target that the set in use does not have, or one that stage 4 left out. The pickup is stored for the first stance only: on the stand, `stance study`, then [a pickup](#a-walk) |
