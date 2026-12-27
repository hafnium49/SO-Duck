# The forearm link and the shoulder part: walking tires them, and falls crack the link

**As they were printed until 2026-12-27, both parts would have cracked within minutes of walking with the arm on.** The forearm link uses up its design life in 7 minutes and the SO-101's own shoulder part, `Rotation_Pitch_SO101`, in 10, or in 6 and 2 on the worst robot tried, by the calculation that gives the neck mount its hours ([STRENGTH.md](STRENGTH.md#walking-tires-it)). Both are now printed solid inside where their plastic works hardest, and the forearm link has rounder corners. They then last about as long as the mount. **A fall can still crack the forearm link,** about one ordinary fall in seven, so it is looked at after every one ([maintenance](../MAINTENANCE.md#inspection)). Everything here is from simulation and CAD. Nothing has been printed or loaded.

## What changed

| Part | Before | Now | Added |
| --- | --- | --- | ---: |
| `Rotation_Pitch_SO101`, the stock shoulder part, from the follower arm | Two walls, 15 % infill | The same shape, solid in its neck: two boxes ([settings](BUILD.md#printing)). Printed anew | 7.0 g |
| `elbow_to_forearm_roll` | Two walls, 8 % infill, corners of 4 mm between arms and web | 285 small solid boxes, 6 g in all ([`cad/forearm_zones.csv`](cad/forearm_zones.csv)). Corners of 7 and 10 mm, each arm runs out on the servo's holder in one slope, and its outer face stands 1.4 to 2 mm further out from the web on | 9.1 g |

The forearm link is still the under arm's Y fork, hollow, with the web behind the upper arm's swing. Where the gripper passes over the web with the wrist folded back, two shallow hollows, up to 1.7 mm deep, leave it the 5 mm that every stored motion keeps.

## How long they walk

Hours at full stick with all commands together, the arm at the carry posture, until the design life is used up, a limit that nine in ten parts outlast. "As designed" is the robot with every printed part giving as it does; the other is the worst robot of the walking study. The figures of today's parts are on cubes of 0.5 and 0.4 mm, those of the parts before on 0.5 mm cubes, by the same program and the same walks; that run's output is not kept.

| Part | Robot | Nine in ten last longer, hours | Half last longer, hours |
| --- | --- | ---: | ---: |
| `elbow_to_forearm_roll`, before | the mount gives way | 0.12 | 2.3 |
| `elbow_to_forearm_roll`, before | all together 3 | 0.094 | 1.8 |
| `elbow_to_forearm_roll`, now | nominal | 10 / 6.1 | 140 / 88 |
| `elbow_to_forearm_roll`, now | the mount gives way | 2.6 / 1.6 | 40 / 26 |
| `elbow_to_forearm_roll`, now | all together 1 | 3 / 2.1 | 47 / 33 |
| `elbow_to_forearm_roll`, now | all together 2 | 4.9 / 3.4 | 71 / 50 |
| `elbow_to_forearm_roll`, now | all together 3 | 1.9 / 1.3 | 29 / 21 |
| `elbow_to_forearm_roll`, now | all together 4 | 8.6 / 6.1 | 120 / 87 |
| `Rotation_Pitch_SO101`, before | the mount gives way | 0.16 | 2.9 |
| `Rotation_Pitch_SO101`, before | all together 3 | 0.026 | 0.57 |
| `Rotation_Pitch_SO101`, now | nominal | 130 / 51 | 1400 / 630 |
| `Rotation_Pitch_SO101`, now | the mount gives way | 8 / 5 | 110 / 72 |
| `Rotation_Pitch_SO101`, now | all together 1 | 1.2 / 0.82 | 20 / 14 |
| `Rotation_Pitch_SO101`, now | all together 2 | 2.2 / 1.5 | 35 / 23 |
| `Rotation_Pitch_SO101`, now | all together 3 | 1.2 / 0.82 | 20 / 14 |
| `Rotation_Pitch_SO101`, now | all together 4 | 1.7 / 1.2 | 27 / 20 |

**Where walking cracks the forearm link first:** in the round end on the elbow servo's horn, in two kinds of places that come within a factor of two of each other. One is the short front wall between the fork's two arms, 0.9 mm under its surface at (11.5, 0.5, -1.5) mm: 2.6 hours on the 0.5 mm cubes, 3.1 on the 0.4 mm ones. It is in plain view from the front and above, and a crack runs along the arm, so a paint line across the wall shows it. The other is the wall of the middle hole at (-4, 2, -12) mm and of the screw holes beside it: 5 hours and 1.6. The middle hole is open to the side. Such a crack drops nothing yet.

These are design hours, good to about a factor of two, with the limits that [STRENGTH.md](STRENGTH.md#walking-tires-it) names. The mount is changed after two hours. **The forearm link goes with it, and with every second mount the shoulder part** ([how](BUILD.md#changing-the-forearm-link-and-the-shoulder-part)).

## What falls do

The falls that the mount is judged with, twelve directions, three stances and three pushes, onto a floor that gives 5 to 25 mm (default contacts) or 2 to 14 mm (stiffer). The arm's printed parts give as springs do in these falls: between rigid links the blows come out half as large again.

| Part | Contacts | Falls | Lowest factor | Under 1 | Half are under |
| --- | --- | ---: | ---: | ---: | ---: |
| `elbow_to_forearm_roll`, before | default | 213 | 0.12 | 182 | 0.55 |
| `elbow_to_forearm_roll`, before | stiffer | 216 | 0.06 | 207 | 0.28 |
| `elbow_to_forearm_roll`, now | default | 213 | 0.58 | 31 | 2.06 |
| `elbow_to_forearm_roll`, now | stiffer | 216 | 0.30 | 98 | 1.06 |
| `Rotation_Pitch_SO101`, before | default | 213 | 0.83 | 2 | 1.85 |
| `Rotation_Pitch_SO101`, before | stiffer | 216 | 0.63 | 106 | 1.00 |
| `Rotation_Pitch_SO101`, now | default | 213 | 2.39 | 0 | 4.89 |
| `Rotation_Pitch_SO101`, now | stiffer | 216 | 1.55 | 0 | 2.60 |

- **The forearm link breaks first at an inner corner,** between the fork's arms, the web and the servo's holder: at (91, -38, -9) mm in the lowest ordinary fall and at (74, -22, 46) mm in the lowest harder one. The blow comes through the gripper or the wrist, and the servo's holder is levered out of the fork.
- **No solid filling cures that within the weight.** Printed solid throughout, about 145 g, the shape before still lost 44 of 215 ordinary falls: its sharp corner between fork and holder was the weak place. 9 or 12 g of filling hold no more ordinary falls than 6 g.
- **The shoulder part holds because the arm gives way.** Were the links and gears rigid, the lowest ordinary fall would come to 0.93 to 1.16 and the lowest harder one to 0.62, with one of 213 ordinary falls under 1 on the finer cubes and 11 to 14 of 215 harder ones. The table's falls count the give of the printed parts alone and not the gears' play, so they are still on the hard side.
- **What it costs.** With every cable aboard two of the 85 targets, 65 and 83, load the shoulder servo about 1 % beyond the limit, and 66 stands just at it ([README.md](README.md#shoulder-load-and-coverage)). A few grams more in the links and further targets go.

## How it was found

[`link_strength.py`](link_strength.py) solves each part with the servo in its seat as a stiff block and its round ends held by stiff discs on the horn's and the idler's faces, the idler taking no torque about the joint. The cubes, the solver, the average over a small ball and the fatigue curve are the mount's. The joints' loads come from the same falls and the same walks. [Full output](link_strength.txt). The loads of the walks come from the owner's private policy and are not in this repository.

The boxes in the link were chosen by the work they do: a piece of infill was made solid if the plastic round it was strained hard over all falls and walks, the part was solved again, and so on until the weakest place stopped rising. Then they were merged into blocks of 2 mm.

What the figures rest on:

- **Left out:** the 2 mm beside the horn's and the idler's faces, the screws' preload, and the play of the gears.
- **The layers.** Both parts print on their sides, so their layers lie along the arms, and the cautious model lets the layers part at 27 MPa where the plastic along them holds 50.8.
- **Putting them on.** The round ends open over the horn's 2 mm hub. In the model the shoulder part takes 94 N to open by 1 mm, a third more than the kit's own (70 N), and is then at 0.96 of its cautious strength, at the foot of its lower round end. So it is [pushed on straight and slowly](BUILD.md#assembly), never levered or twisted. The forearm link opens by 2 mm under 23 N, at a third of its strength.

## What was tried instead

- **Solid boxes in today's outer shape:** the sharp corner stays, and 44 or more ordinary falls crack it.
- **A stronger plastic.** No other filament is surely better in fatigue across its layers ([STRENGTH.md](STRENGTH.md#walking-tires-it)).
- **A quicker step or softer joints** change the walk and its falls more than they help.
