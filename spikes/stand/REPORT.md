# The stand, the feet's blocks and the tether

What holds the robot at bring-up stages 1 to 3, how the legs get the ten angles that stage 2 assumes, and where the tether of stages 4 and 5 goes. Checked on the model on 2026-12-25, with the stored motions and the printed parts of that day. **Simulation only: nothing has been built.** The figures are in [`stand.txt`](stand.txt), from [`stand.py`](stand.py).

## What it is

One wooden stand does for stages 1, 2 and 3. It replaces the two-line sling that stage 3 had, and its frame ([the older spike](../handling/REPORT.md)): the robot is set down and lifted off by hand, and no line comes near the arm.

![The stand from the side and from the front](stand.svg)

- **The post** stands behind the robot, where neither the legs nor the arm come.
- **The beam** runs forward from the post's top, along the trunk's centreline and under it, between the legs.
- **The belly plate** on the beam's front end carries the robot. A strip of hook-and-loop tape on its front edge holds the robot down. To lift the robot off, a hand raises the tail first, and the strip peels open.
- **The tail shelf** on the beam steadies the tail.
- **Two blocks under the feet**, loose. With them in place each sole stands in its outline at the study's stance, and that sets the ten leg angles by itself: nothing is measured, and no joint is set by hand. With the blocks pulled out, the feet hang free.
- **The board** has the A3 sheet glued on. The sheet shows where the post and the blocks go.

### Why it has no front post

Until 2026-12-25 a second post stood under the belly, at x 32 to 70 mm of the trunk. It was checked against the motions of 2026-12-23. Those of the walking stance have changed since, and with today's a leg runs into it on the way to targets 12 and 75.

No place for a front post is left ([`stand.txt`](stand.txt)):

- **Under the belly** a leg comes within 8.2 mm of the centreline. So over all the motions together only a strip 16 mm wide stays free there, and the timber is 38 mm wide.
- **In front**, from x 90 mm on, a 38 mm post would leave the legs 7 mm, but the arm runs into it on its way to the pickup.

So the stand's only post is the one behind, wider now, and the beam reaches forward from it at the height where the legs keep furthest from the centreline.

## To make it

Print [`print_a3.pdf`](print_a3.pdf) at 100 %. Page 2 is the stand's sheet, and page 1 the [floor template](../../hollow/template/floor_template.svg) of stages 4 to 6. The bar on each page must measure 100.0 mm.

| Piece | Cut | From |
| --- | --- | --- |
| Board | 390 × 300 × 12 mm | Plywood or MDF |
| Belly plate | 84 × 70 × 12 mm | The same board |
| Post | 150 mm, its 89 mm side fore and aft | 2×4 timber (38 × 89 mm) |
| Tail shelf | 60 mm, its 89 mm side fore and aft | 2×4 |
| Feet's blocks | four of 120 mm, in two pairs | 2×4 |
| Beam | 308 mm | 2×2 timber (38 × 38 mm) |

Wood glue goes in every joint, and every screw head below the surface. Drill 4 mm holes where a screw passes through, and 2.5 mm ones where it bites, so that nothing splits.

1. Cut the sheet along the board's front and back edge lines, and glue it on the board with those cuts on the board's edges. Its width is 3 mm less than the board's: leave 1.5 mm on each side. Cut out its two foot rectangles first, and stick each on a pair of blocks, one block on the other.
2. Drill the board at the four crosses, then cut the paper out inside the post's rectangle, so that the post is glued to the wood. Four 55 mm screws from below hold it.
3. Lay the beam on the post, flush with its back and its sides. Four 75 mm screws from above hold it, 15 and 75 mm from the beam's back end and 10 mm in from its sides.
4. Put the shelf on the beam, its back edge 42 mm from the beam's back end, with two 55 mm screws on its centreline, 15 and 65 mm from its front edge. Draw that line across its whole top, front to back: stage 2 hangs a thread over it.
5. Put the plate on the beam's front end, flush with it, with two 38 mm screws on its centreline, 15 mm from each end.
6. The tape, in 25 mm strips across, hooks and loops pressed together to about 4 mm. One pair goes on the plate's front end, and its upper side sticks to the belly when the robot is first set down. One goes on the plate's back end and does not stick to the belly. On the shelf's front edge goes a strip of the loops alone, about 2 mm.
7. Four rubber feet under the board, their middles 15 mm in from both edges at each corner.

A cut that is 1 to 2 mm off does no harm (below): stage 2's paths stay clear, and before the arm moves at stage 3 the legs go the last degrees by themselves. The post's length matters most.

## Clear of the legs and the arm

Over every stored motion of both stances and the moves between them, 29,021 postures, with the feet free:

| Piece | Nearest leg | Nearest arm |
| --- | ---: | ---: |
| Board | 15.7 mm | 120 mm |
| Post | 18.8 mm | 213 mm |
| Beam | 18.2 mm | 71 mm |
| Belly plate | 15.3 mm | 83 mm |
| Tail shelf | 27.0 mm | 128 mm |

Every posture is looked at. The run of 2026-12-23 took one in twelve. The figures come from points at most 3 mm apart on every mesh. Where the legs come nearest, the meshes themselves give the same to 0.1 mm. Not checked: the legs while a policy walks them. Stage 3 never walks them on the stand.

**The robot set down a little crooked.** The trunk 5 mm too far forward, back, left or right, or turned 2° about any axis, over every third posture and with every choice of sides:

| Off its place | Nearest leg |
| --- | ---: |
| in one way | 10.5 mm |
| in two ways at once | 9.3 mm |
| in three ways at once | 7.5 mm |
| in all five ways at once | 2.7 mm |

**Setting it down and lifting it off.** Straight up and down, with the arm parked and the legs at either stance, the legs keep 18.9 mm.

**Legs without torque.** With the blocks out and the stop pressed, the legs swing down and hang 5.7 mm from the beam. On the way they may brush against it, which does no harm to either.

**The jogs up to the guard's limits** that stages 2 and 3 make are no stored motions, so they were checked on their own: the arm stays at least 122 mm from every piece and from the foot blocks ([`guard_jogs.txt`](guard_jogs.txt)). Stage 2's own sweeps of each joint and its load postures keep 170 mm.

**It does not tip by itself.** The robot's weight stays at least 86 mm inside the lines through the board's rubber feet at every posture. With the stand's own 1.4 kg, estimated, it tips at 26° in the least posture, or when something pushes sideways with 12 N at the robot's centre of mass. That is little: a hand that swings a joint wants the other one on the trunk. The weight passes the belly plate's side edge by up to 14 mm when the arm reaches far to one side, which the tape has to hold: 4 N, and a 25 mm strip of such tape is taken to hold several times that.

**One post is enough.** Worked out by hand formulas, from stiffnesses assumed on the low side and with tight joints:

| Load | The belly sinks | The beam leans | Each rear screw of the post is pulled by |
| --- | ---: | ---: | ---: |
| The robot, its weight furthest forward | 1.0 mm | 0.24° | 38 N |
| The robot, its weight furthest back | 0.6 mm | 0.18° | 29 N |
| 100 N more, a hand pressing down on the plate's front edge | 7.0 mm | 1.48° | 236 N |

Nearly all of it is the board that bends, not the beam. While the arm moves, the trunk turns by less than 0.1° nose up and down, and by about 0.2° from side to side. The post's screws sit in end grain, the weaker way: old tests found it to hold [52 to 108 % of what side grain does](https://nvlpubs.nist.gov/nistpubs/nbstechnologic/nbstechnologicpapert319.pdf), and what the robot asks of them is small for screws of this size. The glue comes on top.

**Not quite in place.** With the soles on their outlines and the trunk 5 mm high or low, 5 mm forward or left, leaning or nose down by 2°, or 5 mm high, forward and left with 2° down and right, all 23 paths of stage 2 stay clear, and a leg joint is at most 7.4° from where the program has it. Nose up costs one path at 1° and four at 2°. So a pad goes on the plate, never into the wood, and a short post is packed up rather than left.

### The legs' zeros

Stage 3 checks the ten zeros on this stand. How far the trunk's place spoils that check ([`stand.txt`](stand.txt)):

| The trunk off its place by | A leg joint against the model | Against its twin in the other leg |
| --- | ---: | ---: |
| 5 mm high | 6.3° | 0.0° |
| 5 mm forward | 2.7° | 0.0° |
| 2° nose down | 2.6° | 0.0° |
| 3 mm to the left | 1.1° | 2.1° |
| 2° leaning | 2.0° | 3.9° |
| 3 mm high, 5 back, 3 left, 1° up and 1° right | 4.6° | 3.5° |
| 5 mm high, 5 forward, 5 left, 2° down and 2° right | 7.4° | 6.4° |

So the stand cannot give a zero better than some degrees, and the stage stores none. It holds each joint against its twin, within 4°, and against the model within 8°. A trunk as crooked as the last row is stopped by that too: then the robot is set down once more. One joint that is 6° off shows; two that are off alike by less than 8° do not.

## The tether of stages 4 and 5

A 5 mm cord, doubled and looped round the foot of the arm's mount where it leaves the roof, led over the roof's right rear corner, and held behind the robot to its right.

| The taut cord, 30° to the right of straight back | Nearest arm posture | Nearest leg |
| --- | ---: | ---: |
| level | 39.6 mm | 74 mm |
| 15° up | 39.4 mm | 74 mm |
| 30° up | 26.2 mm | 74 mm |
| 45° up | 0.1 mm | 74 mm |

At 45° to the right the figures are 39.6, 38.9, 21.3 and 0.1 mm. **So the hand stays low: no more than 30° above the robot's roof.** A person standing holds the cord about a metre and a half behind the robot, and lower than the hip. The cord itself comes no nearer the arm than 11.2 mm at the mount's foot.

The older plan led one line steeply up and back from the tail's top. It needs an anchor on the shell, which nothing has been checked for. The mount is screwed into the trunk's socket with four screws, and the tether loads it less than the arm does: a 2.2 kg robot caught at once pulls with some tens of newtons, low on the mount, beside the plug. **A tether catches a fall late.** It keeps the robot from the floor only when it is short, so a hand on the cord goes with every step of stage 5.

## Reproducing

```
python scripts/restore_assets.py && python hollow/cad/build_parts.py --stock
python spikes/stand/stand.py --sheets > spikes/stand/stand.txt     # about 6 minutes on 4 cores
python spikes/stand/stand.py --guard-jogs > spikes/stand/guard_jogs.txt     # under 2 minutes
python spikes/stand/print_pdf.py
```

[`hollow/tests/test_stand.py`](../../hollow/tests/test_stand.py) holds this page and the sheets to `stand.txt`, and both runs to today's stored motions, model and guard: when one of them changes, the test fails until `stand.py` has run again.
