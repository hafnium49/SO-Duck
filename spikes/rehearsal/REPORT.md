# The bring-up rehearsed, from the arm's servos to the pickup

What happens when the owner types `bash robot/stage.sh prepare` and then 1 to 6, one after the other? The tests of the stages drive their steps in Python, each from a prepared start. Here the commands themselves run, and every stage starts from what the one before left behind. **On a simulated robot only: nothing here is hardware.** The figures of the last run are in [`rehearsal.txt`](rehearsal.txt), from [`rehearse.py`](rehearse.py), and what happens when the person slips is in [`slips.txt`](slips.txt), from [`slips.py`](slips.py).

## What is real in it and what is made up

| Real | Made up |
| --- | --- |
| `robot/stage.sh`, its prompts, the copy of the program it sends and the record it brings back | `ssh` and `scp`: they reach a folder that stands for the Duck |
| The program that `stage.sh` sent, with its own stored motions, guard data and limits | The servos, on the [simulated bus](../../robot/soduck/simbus.py): gravity, friction, sag and load of the arm, legs without load |
| Upstream's walking script at `c1876c5`, with the program's own loop in it (stages 3 to 6) | The IMU, the soles, the gamepad, the clock, and a person who does what each prompt asks |
| `onnxruntime`, running a policy | The policy: a small [made-up one](made_up_policy.py), which holds the walking stance. How the robot walks is not rehearsed here but in the [walking simulation](../walking/REPORT.md) |

Three things differ from the tests of the stages:

- **The arm is put together a few degrees off,** and some of its joints turn the other way, as a built one will. Stage 2 has to find that, and stages 3 to 6 run on what it found.
- **The servos keep what was written into them** from one command to the next, and lose the rest with their power.
- **Every stored posture is reached,** not a chosen few, and with the 100 g weight on the arm where a prompt hangs it there.

## What it found

**The whole way passes,** on the parts and the program of 2026-12-28: `prepare` and the six stages, each stage also ended by hand half way and started again. The program finds the arm's directions and zeros that were hidden in the servos, reaches every offered posture at both stances, walks every cleared command and picks the cube up five times. After stage 6 comes an everyday walk (`stage.sh walk`): from the stand to the floor, two walks with a rest between them, back, and off. Then the commands of the maintenance page: an inspection, a new mount, and no walk on that before its stages. No servo keeps its torque at the end of a stage or of the walk.

What came out, here and as three independent readers went through the stages after it, is corrected:

| What happened | What it would have cost | Now |
| --- | --- | --- |
| The gripper's zero was set with its tips touching. The model, and with it every stored motion, has the tips 15.8 mm apart at zero: 11.4° further open. The rehearsal had put the jaw where the model has it, and so did not see it; a reader of the guide did | On the cube the jaw would have stood 11° wider than the program knows. It would have pressed against its protection, and the first pickup of a sound robot would have ended in a STOP | Stage 2 takes the touching tips for what they are, −11.4°. The person of the rehearsal now shuts the jaw as a hand does, and its tips stop it |
| The weight's thread was to be held between the tips, which stand 15.8 mm apart when the program calls the jaw closed | The weight on the floor | It is tied round the fixed jaw |
| "Closed" was taken up to 3.0° and the cube stands at 3.3°. With the jaw's zero 0.4° off, the arm parked with the cube in its gripper, on a path never checked with one | A cube against the pad or the mount | Closed ends at 1.7°, half way to the cube, and stage 2 asks for a ruler between the tips at the zero |
| Stopped while the 100 g hung on the arm, stage 3 said nothing of them | The weight on the arm through the next start | The stop says to take it off |
| Stage 3 stopped a sound robot at the 100 g test. With the weight the arm trails its goal by 4° as it arrives at the hub, and the stage looked at that very moment | A session with the record, for nothing, and again at each try | It looks once the arm has settled |
| Enter without lifting the robot, at the last prompt of stages 4 to 6: the legs let go of a robot that stood on the floor | A fall | The feet have to hang free with the hands off, now and not at some time before. It asks three times, then stops with the servos still holding |
| Enter with the cube still in the jaws in stage 6, or with the robot not on its stand for the change of stance | A stop that sent the person to a new session with the record | The stop names the step |
| On the redesigned parts sideways walking is cleared to 0.15 m/s only, and stage 5 held the stick against the gamepad's 0.2 | A stick well over did not count, and a sound robot was stopped | The stick is held against what the policy was cleared for |
| The robot set down a little off its place in stages 4 to 6 | A stop, the robot back on its stand, the stage from its start | It is set down anew in place, up to twice |
| A servo that missed the one unanswered write that switches its torque on, as the limits are written | "Hands off", and the arm sinks | Each servo is asked whether it holds before the hand is sent away |
| A servo that goes silent just as the arm or the robot takes hold, or lets go | A stop without the line on what to support | The line is there |
| An arm that a stop left limp outside its limits in stage 2 | The same stop at each new try | It asks for the arm to be stood up |
| The 100 g forgotten or fallen off | A PASS for the arm's lead that had carried nothing | It asks whether the weight hangs free |
| A walk after stage 5: no page gave its command; started with the stop still pressed it refused to start and said so only in a list; and no page said that the legs have to be told to change their stance first | The robot passes stage 5 and then does not walk, or walks only inside stage 5 | `stage.sh walk`, which has the stop released first; [a walk](../../robot/OPERATOR.md#a-walk) in nine steps, rehearsed in that order |
| Stage 5, stopped in its very last step, could not be finished: the next start asked an unpowered robot to park | Stage 5 could never pass, and stage 6 never start | It takes hold on the stand, parks and lets go |
| The change of stance in stages 4 and 5 asked for the robot in both hands, and then for Enter; the first stand of stage 5 for one hand at the tether, one at the stop, and Enter | A second person | The legs change while the robot hangs on its stand, as in stage 3. The policy runs three seconds after Enter |
| The servos' own limits in stage 2 were written with the whole arm limp, held "with both hands", and then Enter | The same, or a dropped arm | One joint goes free at a time for a moment, the others hold, and one hand is enough |
| A policy that has to be looked for in a large home folder is looked for without a word | A command that seems to hang | It says so |
| Soles twisted by an ankle's zero that is some degrees off. The walking work takes that out while the robot walks, and until it is switched off. Stage 4 reaches before any walk, and stage 6 is a new start: both reached on soles 3.4° apart, and passed | In the walking simulation twice 0.5° at each ankle already tips a robot over at some reaches | Stage 3 works the twist out on the blocks and keeps half of it as an entry of its own in the configuration. Every start takes it out of the ankles' zeros. Stage 5 brings it up to date |
| A leg's horn that slips during stage 5's walks | A PASS for a robot whose zero has moved, up to a point where the program itself would no longer walk | After every walk and after the reach the robot stands until its soles are read again. A twist that has changed by more than 2° is a STOP that names the horn screws and takes stage 3's pass back |
| The first shape of the two lines above. A heel that stood up on its block was stored as a twist. The same command run a second time passed a hip that had slipped sideways. A foot on the tether's cord was kept as a small slip. A second attack found eight such ways | A sound robot made crooked by its own check, or a slipped horn passed at the second try | Stage 3 reads a twist twice, and once more with both feet pressed down. A new run of stage 5 reads the soles before it reaches. Stages 4 to 6 do not start without stage 3's entry |
| Y pressed in Walk just before the gamepad's link was lost | The press that brought the link back sent the legs on their way to Arm, with a person perhaps bent over the robot | A lost link, a park and a new Walk forget the Y |
| The post of the stand leaning under a plate that was packed level | A sound knee named as the wrong one | The angle gauge is held to the post too |
| On Windows, a home folder with letters that its older alphabet does not have | The servos' preparation broke off in the middle | The PC's program writes UTF-8 |

**What a machine found that no reader had** (2026-12-26). [Random stories](../../robot/tests/random_stages.py) break one thing at a random moment of a stage, on the simulated bus, and hold the program to a few rules. After some 250 of them, with the [link to the Duck cut](../../robot/tests/test_cut_connection.py) at each call of stages 1 and 3 and the preparation cut off at each of its 2,061 messages:

| What happened | What it would have cost | Now |
| --- | --- | --- |
| A loose USB cable, or the stop pressed, was told as seventeen servos' plugs | An evening with the plugs | Each is named as what it is |
| A servo that let go was told as a joint that something touches, or as a loose horn | The same command again, with a servo without torque | Its torque is asked first, and it gets its own advice: let it cool |
| Something that held a leg joint, or an arm joint on its way home, gave "start a session with the record" | A session for a cable in the way | The joint is named, with what to look for |
| The supply sagging between two of stage 2's step tests ended the command with an error of its own | A STOP without its reason | It is told as the supply |
| The link lost right after stage 1's restart gave a STOP without a word of why | The same | It says that the connection was lost |
| A power cut in the moment in which the program on the Duck is replaced lost stage 1's calibration of the IMU | The seller's calibration in its place, unnoticed | It is taken from the older copy |
| At the end of stage 3 the program read its 118 recordings at once, about a gigabyte (2026-12-26). The rehearsal's computer has 16, the Pi half of one | Stage 3 killed in its last steps, at every try, on a memory card nearly filled by the recordings | They are read one by one and packed to a tenth. The rehearsal, watched, takes at most some 215 MB with the simulated robot in it |
| Stage 3 stopped for a servo that answers late. With the servo changed, the same command judged the recordings from before the repair again | The same stop at every try, for good. The slips' own run found it | The postures are reached and recorded anew after such a stop |
| A fall that the program did not see: the stop pressed, the line lost, the IMU dead or the supply gone before the trunk was past 35° | The same command went on, and passed, on a robot that nobody had looked over. Found by an attack on the stages, not by the rehearsal | A mark is written before the robot is set down and taken off on its stand. While it is there the next command asks whether the robot came back without a fall |
| Stage 3 with a battery of 0.45 Ω, whose voltage a walk's peaks take to the regulator's limit from 8.6 V on | Passed, as good for a walk from 8.0 V on: the sag was divided by the arm's whole current, though a share of it flowed before | The sag is divided by the current that came with it, and is the mean of the ten legs' readings |
| Stage 1 stopped for a gamepad, or for the Pi's supply or heat. With another gamepad, or after work inside the body, the same command went on from there | A PASS with the first gamepad's buttons, or with the foot switches crossed | It goes on from the gamepad's controls, or from the IMU's directions |
| In stage 4 a sole stood crooked at the first reach that leans, and the IMU's board was fitted to it | The same stop at the next far reach at every try, with the soles flat | After that stop the postures are reached again, and the board is fitted anew |
| The two minutes that led to a stop were in memory only | A session with the record, and nothing in it of what happened | They are filed, and a stop leaves [one file](../../BRINGUP.md#how-a-stage-is-run) for the session, which [`read_record.py`](../../robot/tools/read_record.py) reads beside the readings of this rehearsal ([`sound.json`](sound.json)) |

**When the person slips** ([`slips.txt`](slips.txt)): Enter at a prompt without doing what it asks ends in a stop that names the step, or changes nothing that matters. What passes undone: releasing a stop that already is released, setting the blocks back under a robot that lies on its stand, and pressing the feet by hand where the blocks press them already. After each of the 88 stops that the stages' tests can bring about, the same command goes on from there and passes once the fault is put right, but for one: with the jaw's zero off, stage 6 sends the person back to stage 2.

**One thing broken before each question to the servos** (2026-12-27). A stage puts its questions from 24 to 70 places of the program. At each of them, the first time that it is reached, the stop was pressed, one servo went silent, let go or started anew, or the servo board's cable came out. The stages ended as they should, but the stop's advice was wrong or empty at some forty places: with every servo silent it named the plug of the one that was asked, or said "do what the line above says". It now names the stop and the supply where no servo answers, the cable where that is out, and otherwise the servo ([test](../../robot/tests/test_same_command_again.py)).

**By the real clock** (2026-12-26). Here and in the tests time stands still while the program works something out or saves a file. [`by_the_clock.py`](../../robot/tests/by_the_clock.py) runs stages 2 to 6 in real time, on the real serial library over a made-up cable, and with `--slow` each line of the program takes about as long as on the Pi: one turn 14 ms, of the 20 it has. Three faults showed that no other run had:
- after a walk's recording was saved, the reach of stage 5 was asked for before half a second of readings had shown a stand. It was refused three times, a sound hip was blamed, and stage 3's pass was taken back;
- a servo's answer that came 6 ms late was read as that of the next register, and stage 3 stopped for two settings that nobody had changed;
- at the Pi's pace one turn in fifty took 45 ms of its 20: once a second eight servos were asked one by one whether they still have torque. Stage 5 then held the 99th percentile of the loop's period against 25 ms and stopped a sound robot at 45.9; stage 3 stopped for 32 answers asked for twice in 1,552 turns. They are asked in one question now, and it is 20.4 ms and none (2026-12-27).

With them mended, `prepare` and all five stages pass. So do stages 2 to 6 on a cable that spoils one answer in a hundred (`by_the_clock.py N --spoil 100`), and stage 5 at the Pi's pace with one in two hundred. Stages 2 and 3 did not at first: an answer damaged twice, or damaged and then late, stopped the arm for a loose plug that was none. With one answer in 100 or 200 that comes 5 to 15 ms after its time (`--late 200`) they pass as well. Stage 2 did not at first: where both questions of one turn were answered late, no servo was heard, the arm stopped, and the person was asked about the stop. Now all are asked once more before that. The whole bring-up, typed as the owner types it (`rehearse.py --by-the-clock`), passed from `prepare` to stage 6: 98 s, 25, 70, 62, 4 and 4 minutes for stages 1 to 6, nearly all of it the arm's own motions. At the Pi's pace (`--by-the-clock slow`, 2026-12-27) it passed as well, stage 3 in 73 minutes. That run wants the computer to itself: beside other work the loop's period read 25.1 ms, where 25 are allowed, and 21.6 alone.

**The person of the rehearsal hears the prompts' own words,** and does what each asks. When a prompt was reworded, the 100 g once stayed on the arm unnoticed until a servo lagged under them. The rehearsal now fails if there is something the person can do and was never asked for.

## What it does not show

- How long the work by hand takes. The clock runs for the robot's motions only. That each prompt leaves a hand free for Enter was read through, not tried.
- The balance, a fall, the cable, heat, and radio. A simulated servo has no gear play.
- Windows' Git Bash in the owner's own window. `prepare` and stage 2 pass there, a Ctrl-C while the arm moves included, on one of GitHub's Windows computers with simulated servos: a [workflow](../../.github/workflows/windows.yml) types them ([`windows_pc.sh`](windows_pc.sh)), and runs the tests of the other stages' commands there against a stand-in Duck.
- Prompts whose effect the simulation does not have (taping the template, a lead over the roof, a look at the stop's lever). The person says yes there, and nothing contradicts them.

## Running it again

```bash
git clone https://github.com/apirrone/Open_Duck_Mini_Runtime /tmp/upstream     # it needs commit c1876c5
python spikes/rehearsal/rehearse.py --upstream /tmp/upstream --slips --write
python spikes/rehearsal/slips.py --write
python robot/tests/by_the_clock.py 5 --slow      # and 2, 3, 4, 6: one to thirteen minutes each; needs pyserial
```

With `--slips` it takes about half an hour, and `slips.py` about an hour on four cores. After a run that was broken off, `--room FOLDER --stages 4,5,6` goes on from stage 4, as the real one does. After a change to the robot's program, its stored motions, `stage.sh` or a printed part's mass, it is run anew.
