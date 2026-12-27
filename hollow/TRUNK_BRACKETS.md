# The two brackets on the trunk

**The Duck's own neck socket cannot carry the walking arm. Two small printed brackets lead the load round it.** Upstream made the socket, a part of `trunk_top`, for a head. By the calculation that gives the mount its hours ([STRENGTH.md](STRENGTH.md#walking-tires-it)), it would crack within minutes of walking with the arm, and in about a third of the ordinary falls. With the brackets it lasts about as long as the mount does. Everything here is from simulation and CAD. Nothing has been printed or loaded.

## What they are

One bracket stands on each side of the mount, on the trunk's top plate, under the Duck's roof. Its upright lies against the flat side of the mount's saddle and is screwed to it with two M2 × 12. Its base lies on the plate over a hip yaw servo and is held by that servo's own four holes, with two M2 × 12 beside the mount and two M2 × 10 outside. The servo's two plugs come up through a slot in the plate, so the bracket reaches round them: a beam beside the mount, and from its front end a low arm to the fourth hole. On the outside the gap is open, and the plugs' cables go forward over the arm. So the arm's load goes from the saddle through the bracket into the servos' cases, which carry the robot's weight already, and only a small part of it through the socket. The mount's four neck screws stay: without the rear pair the trunk tires about twice as fast.

- **Printed solid,** 7.0 g each, standing on their rear ends. [Print file and settings](BUILD.md#printing), [screws](BUILD.md#screws-for-the-printed-parts), [assembly step 3](BUILD.md#assembly).
- **Nothing of the Duck is cut or printed again.** Upstream's `trunk_top` stays as it is.
- **The servos' own screws are too short,** some 6 mm where 9 to 10 mm are needed, so longer ones are on the [purchase list](../WIRING.md#purchase-list). The new ones go 2.8 and 3.0 mm into the case, whose holes are 5 mm deep in upstream's drawing.
- **The mount changed a little for them:** four pilot holes, solid plastic round these, and a plug whose underside stands 0.3 mm higher. The last is so that the saddle lies on the trunk's block before the plug meets the floor of the socket, which would crack if it were pushed down. Outside it is the same.

## How long they last, and what falls do

[`trunk_brackets.py`](trunk_brackets.py) solves the mount's foot, the trunk's plate and socket with the servos screwed under it, and one bracket, each for unit loads, and lets them share every load of every step. [Full output](trunk_brackets.txt). The hours are to the cautious limit that nine in ten parts outlast, at full stick with all commands together, as for the mount. "Mount gives way" is the robot as designed. The other is the worst robot of the walking study.

| Robot | How the trunk is held | Trunk, hours | Brackets, hours | The mount's foot, hours |
| --- | --- | ---: | ---: | ---: |
| mount gives way | both legs, gaps as drawn | 3.3 | 50 | 86 |
| mount gives way | both legs, gaps closed | 5 | 20 | 100 |
| mount gives way | one leg in every step, gaps as drawn | 2.5 | 42 | 81 |
| mount gives way | one leg in every step, gaps closed | 6.7 | 45 | 53 |
| all together 3 | both legs, gaps as drawn | 0.96 | 13 | 21 |
| all together 3 | both legs, gaps closed | 1.4 | 5.4 | 24 |
| all together 3 | one leg in every step, gaps as drawn | 0.24 | 6.3 | 21 |
| all together 3 | one leg in every step, gaps closed | 0.45 | 5.7 | 15 |

The mount itself is good for 2.8 hours as designed and 0.7 on the worst robot by the same calculation, so it is changed long before a bracket tires, and at about the time that the trunk gets to its limit. If the socket did crack and its screws let go, the brackets would hold on alone for 6.4 hours as designed, but the plate would then tear at their screws within 22 minutes: a knocking arm does not walk on.

**In falls,** all round, onto the floors that the mount is judged with:

| Floor's contacts | Part | Falls | Under 1 | Lowest factor |
| --- | --- | ---: | ---: | ---: |
| default | trunk | 212 | 0 | 1.76 |
| stiffer | trunk | 214 | 3 | 0.92 |
| default | bracket | 212 | 0 | 1.99 |
| stiffer | bracket | 214 | 0 | 1.51 |
| default | mount's foot | 212 | 0 | 2.63 |
| stiffer | mount's foot | 214 | 0 | 1.68 |

**The mount's own hours stay.** The walks behind them took the trunk as rigid. With the brackets it nearly is: under a sideways or forward moment the seat gives 0.01 to 0.02° per N m more than on a rigid trunk, and the mount itself 0.1 to 0.3°.

What the figures rest on:

- **The trunk's print is not known.** It is taken as upstream says: PLA, 15 % infill, with two walls and three end layers. A Duck printed with more walls is stronger.
- **How far a screw's head clamps.** The bracket and the plate are one under each head, and less and less so out to 4.3 mm from the screw's axis. If the heads clamp only out to 3.5 mm, the brackets still last 4 hours as designed and 1.1 on the worst robot. Finer cubes give more hours, not fewer.
- **One leg in every step** lets the right hip servo go altogether, so that the left one takes everything. A walking robot has something between that and both.
- **Left out:** friction, the screws' preload, and the plastic within 2.5 mm of a servo screw's axis, which its head presses.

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

The robot is heavier by 16 g with the mount's 2.4 g and the longer screws, at x −44, y 0, z 91 mm. The 85 covered targets stay. Target 60, which was over the load limit and never counted, loses its support margin ([README.md](README.md#shoulder-load-and-coverage)).

## How a crack shows

**The brackets are out of sight under the roof, so nobody sees one crack.** What shows is play: with a cracked bracket, a worn screw hole or a cracked socket, the arm knocks when it is rocked by hand, as the look after each walk asks ([MAINTENANCE.md](../MAINTENANCE.md#inspection)). It does not walk until the body has been opened. A bracket's weakest spot is on its underside beside the rear inner screw. The trunk's is the plate at that same screw.

Both brackets are printed again with each new mount and changed with it ([BUILD.md](BUILD.md#changing-the-mount)), so they never get older than it does. **The trunk is not changed with them.** By the cautious limit it is due after the second mount or so, though half of all trunks would last over ten times as long. So it is looked at whenever the mount is changed, and what is done if it has cracked is [on the owner's list](../OWNER_TASKS.md#only-if-something-is-found).

## What was tried instead

- **A new `trunk_top`, printed solid or with thick walls:** 31 to 46 g more, and the whole Duck has to come apart, because everything hangs on that part.
- **A base that covers the whole servo,** the first shape: it lay over the slot where the servo's plugs come up.
- **The brackets printed flat,** or with a thinner upright: with the bracket flat on the bed the arm pulls the layers apart, and it lasts about a third to a tenth as long.
