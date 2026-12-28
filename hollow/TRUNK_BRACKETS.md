# The two brackets on the trunk

**The Duck's own neck socket cannot carry the walking arm. Two small printed brackets lead the load round it.** Upstream made the socket, a part of `trunk_top`, for a head. By the calculation that gives the mount its hours ([STRENGTH.md](STRENGTH.md#walking-tires-it)), it would crack within minutes of walking with the arm, and in about a third of the ordinary falls. With the brackets it lasts about as long as the mount or longer. Everything here is from simulation and CAD. Nothing has been printed or loaded.

## What they are

One bracket stands on each side of the mount, on the trunk's top plate, under the Duck's roof. Its upright lies against the flat side of the mount's saddle and is screwed to it with two M2 × 12. Its base lies on the plate over a hip yaw servo and is held by that servo's own four holes, with two M2 × 12 beside the mount and two M2 × 10 outside. The servo's two plugs come up through a slot in the plate, so the bracket reaches round them: a beam beside the mount, and from its front end a low arm to the fourth hole. On the outside the gap is open, and the plugs' cables go forward over the arm. So the arm's load goes from the saddle through the bracket into the servos' cases, which carry the robot's weight already, and only a small part of it through the socket. The mount's four neck screws stay: without the rear pair the trunk tires about twice as fast.

- **Printed solid,** 7.0 g each, standing on their rear ends. [Print file and settings](BUILD.md#printing), [screws](BUILD.md#screws-for-the-printed-parts), [assembly step 3](BUILD.md#assembly).
- **Nothing of the Duck is cut or printed again.** Upstream's `trunk_top` stays as it is.
- **The servos' own screws are too short,** some 6 mm where 9 to 10 mm are needed, so longer ones are on the [purchase list](../WIRING.md#purchase-list). The new ones go 2.8 and 3.0 mm into the case, whose holes are 5 mm deep in upstream's drawing.
- **The mount changed a little for them:** four pilot holes, solid plastic round these, and a plug whose underside stands 0.3 mm higher. The last is so that the saddle lies on the trunk's block before the plug meets the floor of the socket, which would crack if it were pushed down. Outside it is the same.

## How long they last, and what falls do

[`trunk_brackets.py`](trunk_brackets.py) solves the mount's foot, the trunk's plate and socket with the servos screwed under it, and one bracket, each for unit loads, and lets them share every load of every step. [Full output](trunk_brackets.txt). The hours are to the cautious limit that nine in ten parts outlast, at full stick with all commands together, as for the mount: 0.12 m/s ahead and back, as the program holds it since 2026-12-28. "The mount gives way" is the robot as designed. The other is the worst robot of the walking study.

| Robot | How the trunk is held | Trunk, hours | Its plate under the servo screws, hours | Brackets, hours | The mount's foot, hours |
| --- | --- | ---: | ---: | ---: | ---: |
| the mount gives way | both legs, gaps as drawn | 33 | 120 | 75 | 260 |
| the mount gives way | both legs, gaps closed | 170 | 180 | 33 | 300 |
| the mount gives way | one leg in every step, gaps as drawn | 4.9 | 33 | 72 | 240 |
| the mount gives way | one leg in every step, gaps closed | 42 | 69 | 10 | 230 |
| all together 3 | both legs, gaps as drawn | 4.8 | 21 | 12 | 38 |
| all together 3 | both legs, gaps closed | 20 | 33 | 5.6 | 43 |
| all together 3 | one leg in every step, gaps as drawn | 0.72 | 5 | 7 | 37 |
| all together 3 | one leg in every step, gaps closed | 3.9 | 10 | 1.5 | 35 |

The mount itself is good for about 5.8 hours as designed and 0.96 on the worst robot ([STRENGTH.md](STRENGTH.md#walking-tires-it)) and is changed after two, so on the robot as designed it goes before the trunk or a bracket tires. On the worst robot the socket can tire first. **The trunk's weakest spot is low in the neck socket: its two front corners, 16 mm either side of the middle, where the floor meets the side walls.** They can be seen from above whenever the mount is out, and that is when they are looked at ([BUILD.md](BUILD.md#changing-the-mount)).

**If that look finds nothing and the socket cracks later,** the brackets hold the arm alone: 11 hours as designed and 1.5 on the worst robot, with the trunk's plate good for longer. The arm then gives about 0.1° more per N m, which a hand hardly feels. So a crack is found at the next change of the mount, after two hours of walking, or four if the mount before was still whole when it was bent hard, and the arm does not depend on finding it sooner. On the worst robot a bracket could go before that, and then the arm knocks.

**Under the heads of the servo screws** bracket, plate and servo lie on each other. The solver joins them as if they were glued, and so it lets a lifting bracket pull the plate's layers apart. A screwed joint cannot do that: the steel pulls, and the plate is only pressed less. The record leaves that pull out, within 4.5 mm of each screw. With it the plate there would last only 2 to 6 hours as designed, which was the first result here.

**In falls,** all round, onto the floors that the mount is judged with:

| Floor's contacts | Part | Falls | Under 1 | Lowest factor |
| --- | --- | ---: | ---: | ---: |
| default | trunk | 213 | 0 | 2.00 |
| stiffer | trunk | 215 | 6 | 0.73 |
| default | bracket | 213 | 0 | 1.75 |
| stiffer | bracket | 215 | 1 | 0.97 |
| default | mount's foot | 213 | 0 | 2.65 |
| stiffer | mount's foot | 215 | 0 | 1.53 |

No ordinary fall cracks the trunk or a bracket. Of the harder ones, onto the floor that gives 2 to 13 mm, six crack the socket at a front corner low down and one just cracks a bracket beside its outer rear screw. So after such a fall both are [looked at](../MAINTENANCE.md#inside-the-body).

**The mount's own hours stay.** The walks behind them took the trunk as rigid. With the brackets it nearly is: under a sideways or forward moment the seat gives 0.01 to 0.02° per N m more than on a rigid trunk, and the mount itself 0.1 to 0.3°.

What the figures rest on (the hours in this list are of the walks before, 0.15 m/s ahead and back, and somewhat lower for it):

- **The trunk's print is not known.** It is taken as upstream says: PLA, 15 % infill, with two walls and three end layers. A Duck printed with more walls is stronger.
- **How far a screw's head clamps.** The bracket and the plate are one under each head, and less and less so out to 4.3 mm from the screw's axis. If the heads clamp only out to 3.5 mm, the brackets still last 2.1 hours as designed and 0.57 on the worst robot. Finer cubes give more hours, not fewer.
- **One leg in every step** lets the right hip servo go altogether, so that the left one takes everything. A walking robot has something between that and both.
- **Left out:** friction, the pull that no screwed joint passes on (above), and the plastic within 2.5 mm of a servo screw's axis, which its head presses.
- **If the servo screws lose their grip,** as plastic does under a screw in time, the brackets stand about half as stiff. The trunk then still lasts some 14 hours as designed with both legs, and 2.8 if one leg holds in every step; on the worst robot 2.5 and 0.4. New brackets come with every mount, and their screws are drawn again then.

## Do they get in the way?

| Of | Nearest, in the model |
| --- | --- |
| The roof, also while it is lowered | 1.3 mm |
| The hip yaw servos' cases, under the plate | 2.9 mm |
| The electronics in the body | 26 mm, the servo board where upstream has it |
| The hip yaw servos' plugs, which stand up through the plate | 1.0 mm, and their cables' way forward is free |
| The arm's lead on its way down into the body | 34 mm |
| The legs, over every stored motion and the walks | more than 20 mm |
| The stand and its cord, the tether | above or outside the roof, so never near |

The [look at the mount and the press on its bar](../MAINTENANCE.md#inspection) are at the holder's rear opening, 60 mm higher, and stay as they were. A screwdriver reaches all twelve screws while the roof is off, with the legs in and the other shells on: the two beside the mount with the driver leaning outward by 10°, for which their bores are widened. [`tests/test_trunk_brackets.py`](tests/test_trunk_brackets.py) holds the drawing to all of this.

The robot is heavier by 18 g with the mount's 2.4 g and the longer screws, at x −44, y 0, z 91 mm. The 85 covered targets stay. Target 60, over the load limit before and after, needed a new posture to keep its support margin ([README.md](README.md#shoulder-load-and-coverage)).

## How a crack shows

**The brackets are out of sight under the roof, so nobody sees one crack.** What shows is play: with a cracked bracket or a worn screw hole the arm knocks when it is rocked by hand, as the look after each walk asks ([MAINTENANCE.md](../MAINTENANCE.md#inspection)). It does not walk until the body has been opened. A bracket's weakest spot is on its underside beside the rear inner screw. The trunk's is at the front corners of its neck socket.

Both brackets are printed again with each new mount and changed with it ([BUILD.md](BUILD.md#changing-the-mount)), so they never get older than it does. **The trunk is not changed with them.** By the cautious limit it outlasts, as designed, one mount if a single leg holds in every step and ten or more if both do, and half of all trunks would last over ten times as long. So it is looked at whenever the mount is changed, and what is done if it has cracked is [on the owner's list](../OWNER_TASKS.md#only-if-something-is-found).

## What was tried instead

- **A new `trunk_top`, printed solid or with thick walls:** 31 to 46 g more, and the whole Duck has to come apart, because everything hangs on that part.
- **A base that covers the whole servo,** the first shape: it lay over the slot where the servo's plugs come up. It gave the trunk up to twice the hours.
- **A gap for the plugs without the arm round them:** three screws a side, and the brackets last two thirds as long.
- **The brackets printed flat,** or with a thinner upright: with the bracket flat on the bed the arm pulls the layers apart, and it lasts about a third to a tenth as long.
