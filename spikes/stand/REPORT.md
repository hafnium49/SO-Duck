# The stand, the feet's blocks and the tether

What holds the robot at bring-up stages 1 to 3, how the legs get the ten angles that stage 2 assumes, and where the tether of stages 4 and 5 goes. Checked on the model on 2026-12-27, with the stored motions and the printed parts of that day. **Simulation only: nothing has been built.** The figures are in [`stand.txt`](stand.txt), from [`stand.py`](stand.py).

## What it is

One wooden stand does for stages 1, 2 and 3. It replaces the two-line sling that stage 3 had, and its frame ([the older spike](../handling/REPORT.md)): the robot is set down and lifted off by hand, and no line comes near the arm.

![The stand from the side and from the front](stand.svg)

- **The post** stands behind the robot, where neither the legs nor the arm come.
- **The beam** runs forward from the post's top, along the trunk's centreline and under it, between the legs.
- **The belly plate** on the beam's front end carries the robot. Two strips of hook-and-loop tape, one at its front end and one at its back end, hold the robot down. To lift the robot off, a hand raises the tail first, and the strips peel open one after the other.
- **The tail shelf** on the beam steadies the tail.
- **A cord holds the robot down** while the arm is on it: from two screws on one side of the shelf, over the tail, round the front of the arm's mount and back down to two screws on the other side ([why](#a-cord-holds-it-down)).
- **Two blocks under the feet**, loose. With them in place each sole stands in its outline at the study's stance, and that sets the ten leg angles by itself: nothing is measured, and no joint is set by hand. With the blocks pulled out, the feet hang free.
- **The board** has the A3 sheet glued on. The sheet shows where the post and the blocks go. Two clamps hold its back corners to the table.

### Why it has no front post

Until 2026-12-25 a second post stood under the belly, at x 32 to 70 mm of the trunk. It was checked against the motions of 2026-12-23. Those of the walking stance have changed since, and with those of 2026-12-25 a leg runs into it on the way to targets 12 and 75.

No place for a front post is left ([`stand.txt`](stand.txt)):

- **Under the belly** a leg comes within 8.2 mm of the centreline. So over all the motions together only a strip 16 mm wide stays free there, and the timber is 38 mm wide.
- **In front**, from x 90 mm on, a 38 mm post would leave the legs 7 mm, but the arm runs into it on its way to the pickup.

So the stand's only post is the one behind, wider now, and the beam reaches forward from it at the height where the legs keep furthest from the centreline.

## To make it

Print [`print_a3.pdf`](print_a3.pdf) at 100 %. Page 2 is the stand's sheet, and page 1 the [floor template](../../hollow/template/floor_template.svg) of stages 4 to 6. Every bar, two on page 1 and one on page 2, must measure 100.0 mm: 99.5 to 100.5 will do. Otherwise it is printed again at 100 %, with no "fit to page". Page 2's one bar checks one direction only, so there check the board's front and back edge lines too: 390 mm apart, 389 to 391.

| Piece | Cut | From |
| --- | --- | --- |
| Board | 390 × 300 × 12 mm | Plywood or MDF |
| Belly plate | 84 × 70 × 12 mm | The same board |
| Post | 150 mm, its 89 mm side fore and aft | 2×4 timber (38 × 89 mm) |
| Tail shelf | 60 mm, its 89 mm side fore and aft | 2×4 |
| Feet's blocks | four of 120 mm, in two pairs | 2×4 |
| Beam | 308 mm | 2×2 timber (38 × 38 mm) |

**For the home centre:** one sheet of 12 mm plywood or MDF, 910 × 300 mm, cut into 390, 420 and 84 mm (the last one then to 70 mm wide): the 420 mm piece is the board under the feet at stages 4 to 6, not a part of the stand. One 2×4 of 910 mm: 150, 60 and four of 120 mm; the rest becomes the stop's handle. One 2×2 of 910 mm: 308 mm.

Wood glue goes in every joint, and every screw head below the surface. Drill 4 mm through the piece under the screw's head, and 2.5 mm into the piece that the screw's point goes into, so that nothing splits. A 2.5 mm bit is too short to go through the beam into the wood under it: mark through the hole with a nail, take the piece off, and drill there. **Glasses on, and every piece clamped to the table while you drill it, never held by hand:** the small plate would spin with the bit.

One person can build it:

- **First dry.** Fit steps 2 to 5 together once without glue, screws only just tight, and take it apart again. Then every hole is drilled before the glue is open. Drill step 7's four holes now too, the shelf off the stand and clamped by itself: later both clamps hold the board.
- **The feet's blocks.** Glue each pair flat, one wide face on the other, all edges in line, and clamp it until the glue has set, for wet glue lets the upper block slide. Only then stick the paper on. Both pairs have to be equally high within 0.5 mm.
- **The board on the table's edge.** For steps 2 to 5 clamp the board's front half to the table, with its back sticking out 110 mm past the table's edge. The post then stands in its outline in plain sight, and the nail and the four screws come from below while the other hand holds the post.

1. **No glue yet:** set one foot of the Duck, switched off, on its outline on the paper. If the sole does not fill it, send a photograph, and the blocks wait. Then cut out the two foot rectangles. Then cut the sheet along the board's front and back edge lines, and lay it on the board with the front cut on the board's front edge. A board cut to size by post may be some millimetres longer or shorter: then the back does not meet, which does no harm. The sheet is 3 mm narrower than the board, 1.5 mm on each side. Stick it down with a glue stick, spray glue or double-sided tape, since wet wood glue wrinkles the paper. Stick each foot rectangle on a pair of blocks, one block on the other.
2. Drill the board at the four crosses, then cut the paper out inside the post's rectangle, so that the post is glued to the wood. Four 55 mm screws from below hold it. [Stand it upright](#an-ordinary-saw-cut-is-good-enough) before the glue sets.
3. Lay the beam on the post, flush with its back and its sides. Four 75 mm screws from above hold it, 15 and 75 mm from the beam's back end and 10 mm in from its sides.
4. Put the plate on the beam's front end, flush with it, 16 mm over on each side, with two 38 mm screws on its centreline, 15 mm from each end. Before the glue sets, [level it](#an-ordinary-saw-cut-is-good-enough) and set the beam straight ahead. Then tighten all four screws between the beam and the post. Do this before step 5, for the shelf covers two of them.
5. Put the shelf on the beam, 11 mm over on each side, its back edge 42 mm from the beam's back end, with two 55 mm screws on its centreline, 15 and 65 mm from its front edge. Draw that line across its whole top, front to back: stage 2 hangs a thread over it. The glue then sets for as long as its bottle says, mostly a night, before the robot goes on.
6. The tape, in 25 mm strips across, hooks and loops pressed together to about 4 mm. One pair goes on the plate's front end and one on its back end. Their upper sides stick to the belly when the robot is first set down. On the shelf's front edge goes a strip of the loops alone, about 2 mm.
7. Four 38 mm screws for the hold-down's cord, two on each side of the shelf: 27 and 78 mm behind its front edge, clear of the two on its centreline, 19 mm above its underside. Drill 2.5 mm, since this is end grain, and let them stand out by 12 mm. Cut 1.5 m of the 5 mm cord, and tie one end to the two screws on the left.
8. Four rubber feet under the board, their middles 15 mm in from both edges at each corner.
9. On the table, clamp the board at its two back corners before the robot goes on, each clamp over a rubber foot, and take the clamps off only after the robot is off. From stage 4 onward the stand is on the floor, unclamped ([why](../../BRINGUP.md)).

A length that is 1 to 2 mm off does no harm (below): stage 2's paths stay clear, and before the arm moves at stage 3 the legs go the last degrees by themselves.

### An ordinary saw cut is good enough

An end of the post that is not square makes the robot lean, and then stage 3 takes a sound leg for a wrong one. So the angle gauge from the purchase list decides, and not the saw. Set it to zero on the board, and check three things, while the glue is wet and the screws are only just tight:

1. **The post,** the gauge against its wide face, the 89 mm one, to read how it leans to the left or right: 90° within 0.3°. If not, push strips of printer paper under its foot, on the side that it leans towards. One sheet is about 0.1 mm, which turns it by 0.15°.
2. **The plate:** level within 0.3° from side to side, and from level to 0.5° nose down, never nose up. If not, the strips go between the post's top and the beam: there they turn the plate and the shelf together.
3. **The beam, straight ahead.** Stand both pairs of blocks in the holes that were cut out of the sheet. Seen from above, the plate's long sides are 14 mm from the blocks, at the front and at the back, and the same on both sides within 1 mm. If not, turn the beam on the post. The beam lies on only 89 mm of post: 1 mm out over those puts the plate's middle 2.5 mm to one side, and sets a leg some 1.8° off its twin.

Tighten the screws and look at all three again. Once the tape is on the plate the gauge no longer lies flat there from front to back: read it on the beam's top then, between the shelf and the plate. If the wood has moved by the day the robot goes on, card under the low side of the belly does the same: stage 3 asks for it when the gauge shows more than 0.3° from side to side, or the nose up.

| The wood | A leg joint against the model | Against its twin | Paths of stage 2 lost |
| --- | ---: | ---: | ---: |
| The post's foot cut 1 mm out over its 38 mm side, as it is | 3.3° | 6.5° | 0 of 21 |
| 2 mm out | 6.8° | 13.0° | 1 of 21 |
| An end 1 mm out over the 89 mm side, nose up | 3.2° | 0.0° | 4 of 21 |
| Packed, and still 0.3° out to one side at the post and at the plate | 0.9° | 1.9° | 0 of 21 |
| Packed, and still 0.5° out at both | 1.6° | 3.1° | 0 of 21 |
| Packed, and 0.5° nose down | 2.4° | 0.0° | 0 of 21 |

Stage 3 allows 8° against the model and 4° against the twin.

### Where the robot goes

- **Along:** the trunk's front edge 2 mm ahead of the plate's front edge.
- **Across:** the trunk's sides stick out 20 mm past the plate's edges, the same on the left and on the right. 3 mm to one side already sets a leg 2.1° off its twin.
- **Then the soles** into their outlines on the blocks, and the belly pressed onto the tape.
- **Last the cord,** and before the arm: it takes both hands, and it goes round the foot of the mount, which is there already. It stays on while the arm goes onto the mount and through stages 2 and 3. Lead it from the two screws on the robot's left up over the tail and forward beside the mount, outside the parking pad. Pass it behind the arm's lead, round the front of the mount's upright, back over the roof's right side and down over the tail. Pull it tight by hand, about as hard as lifting 4 kg, and wind it in one figure of eight round the two screws on the robot's right, and lock it with a hitch over one of them: more turns do not fit on screws that stand out by 12 mm. A cord of this kind creeps: pull it tight again before each stage.
- **To take the robot off,** unwind the right side and draw the cord out round the mount. It stays on the stand. The tether of stages 4 and 5 is another piece of the same roll.

### A cord holds it down

The stand held the robot by its weight and by two strips of tape whose pull is a guess (20 N each). That is enough for the program's own motions, but not for a hand or a cut of the power: once an edge has lifted, the tape is off and only the weight is left. All of this is from the model and hand formulas; no cord has been pulled yet.

| What happens, the arm upright | Loose on the plate | Held by the cord alone | The cord crept to half its pull |
| --- | --- | --- | --- |
| A sideways push at the gripper that lifts the belly | 1.4 N | 6.5 N | 4.0 N |
| The same at the shoulder yaw horn | 3.6 N | 16.6 N | 10.1 N |
| A push forward at the gripper | 3.0 N | 33.0 N | 18.0 N |
| A hand of 1 kg knocks the gripper sideways at 0.5 m/s | tips by 10.0° | tips by 1.5° | tips by 2.2° |
| The same at 1 m/s | goes over | tips by 5.0° | tips by 7.2° |
| The power is cut and the arm lands at its fastest | goes over | tips by 3.5° | tips by 5.2° |

- **The arm's own motions ask for almost nothing more than the arm at rest.** The program moves a joint at 30° a second at most, and speeds up slowly. But at the pickup the arm reaches so far to the right that the weight alone no longer holds the robot: 562 N mm are missing, and 903 if the arm stops dead there. The cord gives about 2,800, 1,400 once it has crept to half, and the tape 1,400 if it holds what is assumed.
- **Its place.** The cord is the tether's, on the purchase list already. It lies on the roof beside the mount and comes down behind the tail, where no leg comes within 54 mm. The turning arm stays 17 mm from it. Only the parked gripper lies closer, 0.8 mm beside the left run: it may touch the cord, which is soft, but the cord never lies on the parking pad.
- **Assumed:** a hand pulls it to 40 N, and it stretches by 1 % at 15 N, for the listed cord is a soft one of polypropylene whose page gives neither strength nor stretch. Such a cord creeps, so the last column has half the pull left. It is taken to slide freely round its corners, which holds least. The mount carries two such pulls at its foot, far less than in a fall.
- **It is no permission to lean on the arm.** A steady 10 N sideways at the gripper, the weight of 1 kg, tilts the robot by about 11°, and by 20° once the cord has crept.

## Clear of the legs and the arm

Over every stored motion of both stances and the moves between them, 28,934 postures, with the feet free:

| Piece | Nearest leg | Nearest arm |
| --- | ---: | ---: |
| Board | 15.7 mm | 120 mm |
| Post | 18.8 mm | 213 mm |
| Beam | 18.2 mm | 71 mm |
| Belly plate | 15.3 mm | 83 mm |
| Tail shelf | 28.2 mm | 128 mm |

Every posture is looked at. The run of 2026-12-23 took one in twelve. The figures come from points at most 3 mm apart on every mesh. Where the legs come nearest, the meshes themselves give the same to 0.1 mm. The clamps have 50 mm along, 50 mm across and 60 mm up at each back corner, and nothing comes within 69 mm of that room. Not checked: the legs while a policy walks them, which stage 3 never does on the stand, and the cables, which the model does not have. So the first slow motion of stage 3 is also watched for a cable that catches the stand.

**The robot set down a little crooked.** The trunk 5 mm too far forward, back, left or right, or turned 2° about any axis, over every third posture and with every choice of sides:

| Off its place | Nearest leg |
| --- | ---: |
| in one way | 10.6 mm |
| in two ways at once | 9.4 mm |
| in three ways at once | 7.6 mm |
| in all five ways at once | 2.5 mm |

**Setting it down and lifting it off.** Straight up and down, with the arm parked and the legs at either stance, the legs keep 18.9 mm.

**Legs without torque.** With the blocks out and the stop pressed, the legs swing down and hang 5.7 mm from the beam. On the way they may brush against it, which does no harm to either.

**The jogs up to the guard's limits** that stages 2 and 3 make are no stored motions, so they were checked on their own: the arm stays at least 111 mm from every piece and from the foot blocks ([`guard_jogs.txt`](guard_jogs.txt)). Stage 2's own sweeps of each joint and its load postures keep 170 mm.

**It does not tip by itself, but a hand can tip it.** The robot's weight stays at least 86 mm inside the lines through the board's rubber feet at every posture. With the stand's own 1.4 kg, estimated, it tips at 26° in the least posture, or when something pushes sideways with 12 N at the robot's centre of mass. A hand at the gripper has a longer lever: with the arm upright, 6.4 N sideways or 7.8 N forward tip a loose stand. That is why the board is clamped.

**The tape holds the robot on the plate.** Each strip is assumed to hold 20 N; nothing has been pulled. The weight passes the plate's side edge by up to 14 mm when the arm reaches far to one side: 4 N at the other edge, and 8 N with stage 3's 100 g in the gripper. Forward, the centre of mass stays behind the plate's front edge, also with those 100 g (x 30 of 44 mm). A hand that pushes the upright gripper forward tips the robot over that edge with 3.5 N if only the front strip holds, and with 6.1 N with both. So both strips stick to the belly. That is still little, so a [cord](#a-cord-holds-it-down) holds the robot down as soon as the arm is on it, and the other hand stays on the trunk while a hand moves the arm. While the arm is built on the robot, with both strips a sideways push of 5.4 N at the elbow lifts the belly off the plate, and a driver there pushes sideways. So the other hand holds the part from behind the screw, or the arm is put together on the table first.

**One post is enough.** Worked out by hand formulas, from stiffnesses assumed on the low side and with tight joints:

| Load | The belly sinks | The beam leans | Each rear screw of the post is pulled by |
| --- | ---: | ---: | ---: |
| The robot, its weight furthest forward | 1.1 mm | 0.24° | 39 N |
| The robot, its weight furthest back | 0.6 mm | 0.18° | 29 N |
| 100 N more, a hand pressing down on the plate's front edge | 7.1 mm | 1.49° | 237 N |

Nearly all of it is the board that bends, not the beam. While the arm moves, the trunk turns by less than 0.1° nose up and down, and by about 0.2° from side to side. The post's screws sit in end grain, the weaker way: old tests found it to hold [52 to 108 % of what side grain does](https://nvlpubs.nist.gov/nistpubs/nbstechnologic/nbstechnologicpapert319.pdf), and what the robot asks of them is small for screws of this size. The glue comes on top.

**Not quite in place.** With the soles on their outlines and the trunk 5 mm high or low, 5 mm forward or left, leaning or nose down by 2°, or 5 mm high, forward and left with 2° down and right, all 21 paths of stage 2 stay clear, and a leg joint is at most 7.4° from where the program has it. Nose up costs one path at 1° and four at 2°. So the tape goes on the plate, never into a recess, and a post that is cut too short is packed up at both edges alike.

### The legs' zeros

Stage 3 checks the ten zeros on this stand. How far the trunk's place spoils that check ([`stand.txt`](stand.txt)):

| The trunk off its place by | A leg joint against the model | Against its twin in the other leg |
| --- | ---: | ---: |
| 5 mm high | 6.3° | 0.0° |
| 5 mm forward | 2.7° | 0.4° |
| 2° nose down | 2.6° | 0.7° |
| 3 mm to the left | 1.1° | 2.1° |
| 2° leaning | 2.0° | 2.7° |
| 3 mm high, 5 back, 3 left, 1° up and 1° right | 4.6° | 1.2° |
| 5 mm high, 5 forward, 5 left, 2° down and 2° right | 7.4° | 1.9° |

So the stand cannot give a zero better than some degrees, and as long as the two legs agree the stage stores none. It holds each joint against its twin, within 4°, and against the model within 8°. Yaw and roll turn both legs about the same axes, so a trunk that leans or turns moves them alike, and twins read the same there (the other three joints of a trunk turned by 2° differ by 1.6° at the most); the pitches are mirrored. Until 2026-12-27 all ten were held as mirrored: a lean then counted twice, and two hips off in opposite ways, 7° between the soles, passed as twins. One joint that is 6° off shows; two that are off alike by less than 8° do not, for that would be the trunk. Off alike sideways the robot leans on the floor, and the slope that its soles read there stops it (stage 4); off alike in yaw nothing later shows it, so both feet turned the same way by more than 4° stop stage 3.

**Legs that were never trimmed** read further apart than that. A horn goes on by teeth of 14.4°, all 14 zeros in the owner's configuration are 0, and what each servo holds has not been read, so each joint may sit up to half a tooth off. If the legs read so at two seatings alike, within 2.5° a joint and between the soles, stage 3 offers to set all ten zeros from the stand, as the second seating reads them. A stand that leans reads as such legs too: with the post's foot 2 mm out a sound Duck's knees would take 6° each, and nothing later would show it, since the robot leans on the floor as it did there. So the offer first has you type what the gauge reads on the post and on the plate, and asks whether the belly lies down on the tape and the trunk's sides stick out 20 mm past the plate, left and right alike: a trunk 5 mm too high would be stored as two knees 5° crooked. More than 8° alike in both legs is such a trunk, and nothing is stored. Where both feet read turned alike, how the trunk lies along the plate's edge. Then a quarter of what both legs read alike is taken for the trunk's place, the rest for the horns' (call: the trunk lies within some 2° and 2 mm, a horn within some 3°). What is left of it stays, alike in both. With the new zeros the two legs have to agree at one more seating, within 2.5° and sideways within 2°. If they do not, or the run stops before it, the zeros from before go back. The record has each zero before and after. Tried on simulated legs with zeros up to 6° off. Counted on 400 made-up Ducks with every horn up to 7.2° off and the trunk up to 2° and 2 mm off its place in every direction: 94 of 100 have their zeros after one run of the stage, 97 after two, and the joint left furthest off is by 2.4° in the middle case and by 4.2° in 19 of 20. The others stop, most of them with "a horn is a tooth off" or a trunk to be looked at. Where the trunk is up to 3 mm off and lies a little otherwise at each seating, 84 pass at once and 96 after two runs, and in 2 of 100 a pair is left over 4° off alike. With zeros 2.5° off alike the simulated sound robot fell in 1 of 400 walks, with 4° in 13 of 240 ([walks](../walking/REPORT.md#leg-zeros-off-alike-in-both-legs)); one joint over 3.5° off alike reads as a floor that slopes, and the program does not walk on it.

## The tether of stages 4 and 5

A 5 mm cord, doubled and looped round the foot of the arm's mount where it leaves the roof, led over the roof's right rear corner, and held behind the robot to its right.

| The taut cord, 30° to the right of straight back | Nearest arm posture | Nearest leg |
| --- | ---: | ---: |
| level | 39.6 mm | 74 mm |
| 15° up | 39.4 mm | 74 mm |
| 30° up | 26.2 mm | 74 mm |
| 45° up | 0.1 mm | 74 mm |

At 45° to the right the figures are 39.6, 38.9, 21.3 and 0.1 mm. **So the hand stays low: no more than 30° above the robot's roof.** At stage 4 the robot only stands: the cord hangs slack, and a person standing holds it about a metre and a half behind the robot, lower than the hip. At stage 5 it walks: then the hand goes along close behind it, the cord in a loose bow, and never steers or slows the robot by it ([why](../../BRINGUP.md#stage-5-walking-on-a-tether)). The cord itself comes no nearer the arm than 11.2 mm at the mount's foot.

The older plan led one line steeply up and back from the tail's top. It needs an anchor on the shell, which nothing has been checked for. The mount is screwed into the trunk's socket with four screws, and the tether loads it less than the arm does: a 2.2 kg robot caught at once pulls with some tens of newtons, low on the mount, beside the plug. **The tether does not keep a falling robot off the floor.** Held this low it pulls more to the side than up: in a simulation of 48 falls (2026-12-26, its script is not kept here), with a hand that holds still 1.5 m away and the cord short or 5 cm slack, it pulled with 30 N at most and the robot landed in 44. It holds up the stop's lead, and it is what the hand is on when the body has to be taken hold of. What a fall meets is the floor.

## Reproducing

```
python scripts/restore_assets.py && python hollow/cad/build_parts.py --stock
python spikes/stand/stand.py --sheets > spikes/stand/stand.txt     # about 6 minutes on 4 cores
python spikes/stand/stand.py --guard-jogs > spikes/stand/guard_jogs.txt     # under 2 minutes
python spikes/stand/print_pdf.py
```

[`hollow/tests/test_stand.py`](../../hollow/tests/test_stand.py) holds this page and the sheets to `stand.txt`, and both runs to today's stored motions, model and guard: when one of them changes, the test fails until `stand.py` has run again.
