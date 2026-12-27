# Where the robot is held: lifted, hung and tethered

**Since 2026-12-23 only the places for the hands are in use.** The sling and its frame gave way to a wooden stand, and the tether goes from the foot of the arm's mount ([spikes/stand](../stand/REPORT.md)).

BUILD_PLAN section 4's checklist asks where the robot is held when it is lifted. Section 8 also has the robot hanging with its feet off the floor in stage 3, and on a tether in stages 4 and 5. BRINGUP.md leaves the places to stage 1, "from the body as converted".

This spike finds, from the model, places that stay clear of the arm and the legs in every stored posture. Stage 3 runs all of those postures with the robot hung, and stages 4 and 5 run them with the robot tethered. Simulation and model only, 2026-12-09. Stage 1 confirms the places on the body.

## What was measured

[`handling.py`](handling.py) works in the trunk's frame of `hollow/robot.xml`: x forward, y left, z up, in mm, with the neck socket (where the arm is mounted) at the origin. The trunk runs from x −154 at the tail to +46 at the front. Its sides are at y ±52 to 55 and its top at z 108.

- **Centre of mass.** The robot as converted (2.215 kg with the parts of 2026-12-27), in the walking stance with the arm parked: **x −40, y +12, z 64**. That is 40 mm behind the arm's mount and 12 mm to the left.
- **The parked arm.** It overhangs the trunk's left side by up to 97 mm (to y +152), and rises from z 112 to 357.
- **Envelopes.**
  - The arm over every stored posture: the 91 passing targets and the pickup, park, overhead and fold clips, 175 in all.
  - The legs over every stored stance: the targets' and the pickup's own legs, and upstream's initial posture, 173 in all.
  - Every vertex of every mesh is counted.

The nearest any of them comes to each place is in [`handling.txt`](handling.txt):

| Place | Arm, any posture | Arm parked | Legs |
| --- | --- | --- | --- |
| Hands on the sides' upper half (z 40–86) over the centre of mass (x −60 to −20) | 43–50 mm | 53 mm | **2–3 mm** |
| The same, behind the hips (x −110 to −70) | 38–70 mm | 38–72 mm | 8–9 mm |
| The same, at the tail (x −150 to −110) | 38–76 mm | 38–76 mm | **39–43 mm** |
| Sling lines from the sides' top edges over the centre of mass, 45° out from vertical | 18 mm (right) | 41 mm | 34 mm |
| The same, **60° out** | **37 mm** | 63 mm | **31 mm** |
| A line from the tail's top, **45° back** from vertical | **30 mm** | 52 mm | 124 mm |
| The same, 60° back | 43 mm | 53 mm | 125 mm |
| A line straight up over the centre of mass | 0 mm | 1 mm | 70 mm |
| A line from the front's top, 45° forward | 0 mm | 36 mm | 78 mm |
| A post straight down under the belly (x −40 to −120) | 154–161 mm | 154–162 mm | **10–14 mm** |

## What follows

- **Lifting and carrying**, with the arm parked and the legs held still: both hands on the upper half of the sides, over the centre of mass. That is 20 to 60 mm behind the arm's mount, below the shell's top edge.
  - The parked arm is 53 mm from the hands.
  - The legs come within 2 to 3 mm of these places in some stances: the hip assemblies sit just inside the sides there. So the legs must not move while the hands are there.
  - Never lift from above on the left, where the parked arm overhangs.
- **One grip since 2026-12-27** ([`high_grip.py`](high_grip.py), [`high_grip.txt`](high_grip.txt)). The legs change their stance on the stand, so no hand has to be clear of moving legs any more. The grip at the tail had the centre of mass 70 to 110 mm ahead of the hands: about 2 N·m, by friction on the sides some 100 N of squeeze a hand, on sides that narrow to the rear. With the hands above the middle of the sides (z 60 and up), thumbs over the roof's edge, over the centre of mass, the legs stay 14 mm away in the study stance and 17 mm in the walking one, and 6 mm if every leg joint stood 10° off.
- **Hanging, stage 3:** a two-line sling.
  - Each line runs from the top edge of a side over the centre of mass, and leaves at 60° out from vertical to a frame's two posts or a spreader bar.
  - At 60° the lines clear the arm by 37 mm and the legs by 31 mm in every stored posture.
  - At 45° the right line comes within 18 mm of the arm.
  - Each line carries about the robot's weight, 22 N, at 60°.
  - How the line holds on the trunk's edge is decided on the body in stage 1.
- **Not a post under the belly.** The legs pass within 10 to 14 mm of the centreline under the trunk, so a post of useful width touches them.
- **Not a line straight up**, or forward from the front. The arm's stored postures cross them.
- **The tether, stages 4 and 5:** one line from the top of the tail, leading up and back at 45° to 60° from vertical. It clears the arm by 30 to 43 mm in every stored posture and the legs by 124 mm. Slack while the robot stands or walks, it catches the robot by the tail if it falls.

## Limits

- **Vertices.** Distances are to mesh vertices, so they can overstate the clearance by up to the facet size, a few millimetres.
- **The legs.** The envelope holds the stored stances only.
  - The legs while walking, under the policy, are not in it. The tether's 124 mm leaves room for them. The sling's 31 mm is not checked against walking legs: if the policy is run on the hung robot in stage 3, the legs are first watched against the lines at a standstill and at the slowest command.
  - The paths between the two stances are not in it either; their end stances are.
- **Places on the body.** The places are on the model's surfaces. Whether the shell offers a grip, or an edge for a sling line, at those places is seen on the body in stage 1, as BRINGUP.md says.

## Reproduce

```
python spikes/handling/handling.py > spikes/handling/handling.txt
```

This needs MuJoCo and NumPy and takes about 6 minutes.
