# The stand, the feet's blocks and the tether

What holds the robot at bring-up stages 1 to 3, how the legs get the ten angles that stage 2 assumes, and where the tether of stages 4 and 5 goes. Checked on the model on 2026-12-23. **Simulation only: nothing has been built.** The figures are in [`stand.txt`](stand.txt), from [`stand.py`](stand.py).

## What it is

One wooden stand does for stages 1, 2 and 3. It replaces the two-line sling that stage 3 had, and its frame ([the older spike](../handling/REPORT.md)): the robot is set down and lifted off by hand, and no line comes near the arm.

![The stand from the side and from the front](stand.svg)

- **The front post and its bar** carry the belly, just ahead of the weight. Hook-and-loop tape between the bar and the belly holds the robot down.
- **The rear post and its shelf** carry the tail.
- **Two blocks under the feet**, loose. With them in place each sole stands in its outline at the study's stance, and that sets the ten leg angles by itself: nothing is measured, and no joint is set by hand. With the blocks pulled out, the feet hang free.
- **The board** has the A3 sheet glued on. The sheet shows where the posts and the blocks go.

## To make it

Print [`print_a3.pdf`](print_a3.pdf) at 100 %. Page 2 is the stand's sheet, and page 1 the [floor template](../../hollow/template/floor_template.svg) of stages 4 to 6. The bar on each page must measure 100.0 mm.

| Piece | Cut | From |
| --- | --- | --- |
| Board | 360 × 300 × 12 mm | Plywood or MDF, ordered at that size |
| Front post | 162 mm | 2×2 timber (38 × 38 mm) |
| Rear post | 186 mm | 2×2 |
| Front bar | 70 mm, its 89 mm side fore and aft | 2×4 timber (38 × 89 mm) |
| Rear shelf | 85 mm | 2×4 |
| Feet's blocks | four of 120 mm, in two pairs | 2×4 |

1. Glue the sheet on the board, the robot's front to the board's front edge. Cut out its two rectangles first, and stick each on a pair of blocks, one block on the other.
2. Drill the board at the four crosses. Two screws from below hold each post.
3. Two screws from above hold the bar, and two the shelf, their heads below the surface.
4. Hook tape over the bar's top, loop tape on the belly above it. On the shelf both, the loop strip pressed onto the hook strip, so that the tail lies at the height the model has (4 mm); nothing sticks to the tail. Four rubber feet under the board.

A cut that is 1 to 2 mm off does no harm (below): stage 2's paths stay clear, and before the arm moves at stage 3 the legs go the last degrees by themselves. The two posts matter most: both long or both short is better than one of each.

## Clear of the legs and the arm

**Not with today's motions.** The table is of the stored motions of 2026-12-23. Run again on 2026-12-25 with those that ship now (2,587 postures), a leg meets the front post on the way to targets 12 and 75 of the walking stance, and comes within 5 mm of it at 6, 14 and 46. The study's stance keeps its 6 mm. The front post has to change before the stand is made (B16 in [ROADMAP.md](../../ROADMAP.md)).

Over every stored motion of both stances and the moves between them as they were then, 3,590 postures, with the feet free:

| Piece | Nearest leg | Nearest arm |
| --- | ---: | ---: |
| Board | 13.7 mm | 118 mm |
| Front post | 6.1 mm | 45 mm |
| Front bar | 10.1 mm | 49 mm |
| Rear post | 40.7 mm | 182 mm |
| Rear shelf | 11.2 mm | 130 mm |

The figures come from points at most 3 mm apart on every mesh, so a true gap can be up to about 2 mm smaller. That leaves 4 mm at the front post. Not checked: the legs while a policy walks them. Stage 3 never walks them on the stand.

**The jogs up to the guard's limits** that stages 2 and 3 make are no stored motions, so they were checked on their own: the arm stays at least 115 mm from every piece and from the foot blocks ([`guard_jogs.txt`](guard_jogs.txt)).

**It does not tip.** The robot's weight stays at least 100 mm inside the board's edges at every posture. It passes the front bar's side edge by up to 14 mm when the arm reaches far to one side, which the tape has to hold: 4 N, where a 25 mm strip of such tape holds well over ten times that.

**Not quite in place.** With the soles on their outlines and the trunk 5 mm high, or 2° nose down, or both with 5 mm forward and left, all 27 paths that stage 2 then had stay clear (it has 23 of them now), and a leg joint is at most 7.4° from where the program has it. Too low or nose up costs up to five paths. So the pads go on the bar and the shelf, never into the wood, and a short post is packed up rather than left.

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
| level | 39.6 mm | 75 mm |
| 15° up | 39.4 mm | 75 mm |
| 30° up | 24.9 mm | 75 mm |
| 45° up | 0.3 mm | 75 mm |

At 45° to the right the figures are 39.6, 38.9, 17.1 and 0.2 mm. **So the hand stays low: no more than 30° above the robot's roof.** A person standing holds the cord about a metre and a half behind the robot, and lower than the hip. The cord itself comes no nearer the arm than 11.2 mm at the mount's foot.

The older plan led one line steeply up and back from the tail's top. It needs an anchor on the shell, which nothing has been checked for. The mount is screwed into the trunk's socket with four screws, and the tether loads it less than the arm does: a 2.2 kg robot caught at once pulls with some tens of newtons, low on the mount, beside the plug. **A tether catches a fall late.** It keeps the robot from the floor only when it is short, so a hand on the cord goes with every step of stage 5.

## Reproducing

```
python scripts/restore_assets.py && python hollow/cad/build_parts.py --stock
python spikes/stand/stand.py --sheets > spikes/stand/stand.txt     # about 4 minutes on 4 cores
python spikes/stand/stand.py --guard-jogs > spikes/stand/guard_jogs.txt     # about a minute
python spikes/stand/print_pdf.py
```

[`hollow/tests/test_stand.py`](../../hollow/tests/test_stand.py) holds this page and the sheets to `stand.txt`.
