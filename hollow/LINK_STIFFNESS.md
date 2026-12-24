# The forearm's stiffness and the print model behind it

Settled on 2026-12-23, in simulation. **The cautious model of the printed skin is adopted, and a forearm with three kinds of filled corner passes it.** In that model the tool moves 0.61 mm under the carried weight, against a limit of 0.71 mm, at 47.9 g. No part has been printed or bent.

## Two models of one print

A slicer lays two different skins. The perimeters run round each layer, 0.45 mm each. The solid layers close the top and the bottom, 0.2 mm each. [`stiffness.py`](stiffness.py) used to give a part a skin as thick as its walls on every face. The [link comparison](LINK_PROFILES.md) showed that the forearm passed that way and failed when the end layers were counted apart. It left open which of the two is right.

[`path_stiffness.py`](path_stiffness.py) makes neither assumption. It takes every path of PrusaSlicer's G-code, spreads its plastic over the width and height of the line, and adds it to the cube of the mesh that it falls in. The clamps, loads and solver stay the same. On 1 mm cubes ([output](path_stiffness.txt)):

| Part | Skin | Worst seat rotation, deg/Nm | Tool, mm |
| --- | --- | ---: | ---: |
| elbow_to_forearm_roll | as thick as the walls on every face | 0.326 | 0.511 |
| elbow_to_forearm_roll | perimeters and end layers apart | 0.395 | 0.611 |
| elbow_to_forearm_roll | the slicer's paths | 0.365 | 0.565 |
| forearm_roll_to_wrist | as thick as the walls on every face | 0.234 | 0.302 |
| forearm_roll_to_wrist | perimeters and end layers apart | 0.310 | 0.404 |
| forearm_roll_to_wrist | the slicer's paths | 0.271 | 0.350 |

On these cubes the slicer's paths fall between the two models in both links. The mount was not compared this way. A skin of one thickness makes both links look stiffer than their paths do, by 10 % to 14 %. Counting the end layers apart makes them look softer, by 8 % to 15 %, because the slicer adds solid plastic under sloping faces that the model leaves out. So on this grid the cautious model errs on the safe side and the other does not, and `stiffness.py` now counts the perimeters and the end layers of the three printed parts apart, each at its real thickness and not rounded to the grid. The stock links keep the old model, because their settings are not known. That makes the comparison with them hard on the printed parts.

## Where the link gave way

The old forearm fails on its paths too: the tool moves 0.82 mm, with two walls, two solid layers at each end and 15 % infill. More walls or more infill would have made it pass, but the 48 g limit leaves no weight for that. Most of its flex sat in three kinds of inside corner, where a plate meets something else. Each is filled where nothing moves past it ([`cad/parts.py`](cad/parts.py)):

- **At the elbow:** the outer layer of each plate runs on round the round end, outside the recesses of the four horn screws.
- **At the end of the straight plates:** a 10 mm gusset at 45° where the plate widens.
- **At the servo seat:** four ribs of up to 11 mm at 45°, clear of the seat's screws.

The corners do more for the same grams than a thicker skin, so the infill could go from 15 % to 10 % and pay for a third solid layer at each end.

## The result

| Check | Limit | Forearm |
| --- | ---: | ---: |
| Printed mass | 48 g | 47.9 g |
| Tool movement under the carried weight and 100 g | 0.71 mm | 0.61 mm |
| Stiffness per gram against the short slabs of the first design | 1.08 | 1.14 |
| Seat rotation against twice the stock link's 0.257° per N m | 0.514° | 0.395° |

The limits are those of [`tests/test_stiffness.py`](tests/test_stiffness.py). They were set with the more lenient model and are kept. The wrist link has a wide margin in both models: 0.310° and 0.40 mm.

**On finer cubes** a part comes out softer, because thin sections are resolved better. The new forearm stays within 0.71 mm on every grid tried, in every model. The old one, [17-caps2](LINK_PROFILES.md), does so only on 1 mm cubes in the lenient model:

| Cubes | Model | Tool, old forearm | Tool, this forearm |
| ---: | --- | ---: | ---: |
| 1 mm | the slicer's paths | 0.82 mm | 0.56 mm |
| 1 mm | end layers apart (adopted) | 0.84 mm | 0.61 mm |
| 1 mm | one thickness | 0.69 mm | 0.51 mm |
| 0.75 mm | the slicer's paths | 0.83 mm | 0.57 mm |
| 0.75 mm | end layers apart (adopted) | 0.86 mm | 0.63 mm |
| 0.75 mm | one thickness | 0.73 mm | 0.54 mm |
| 0.5 mm | the slicer's paths | 0.95 mm | 0.63 mm |
| 0.5 mm | end layers apart (adopted) | 0.92 mm | 0.65 mm |

The [output on 0.75 mm cubes](path_stiffness_0.75_against.txt) comes from the command below. The 0.5 mm rows are too large for this repository's solver. A faster one, written for this study and not kept here, solved the same equations and gave the same figures on the coarser grids. The step to 0.5 mm softens the adopted model by 0.02 mm, and the slicer's paths by 0.06 mm. There the paths come out as soft as the adopted model, and for the old forearm a little softer. So the grid has not settled, and the margin left is 0.06 mm. The [1 mm rows](path_stiffness_against.txt) come from the same command without `--cubes`.

The limits on seat rotation and stiffness per gram were set on 1 mm cubes against figures from the same grid, and are read there.

The [link comparison](LINK_PROFILES.md) gives 0.777 mm for the old forearm with the end layers apart, and not 0.84 mm. It rounded the skin to the cells of the grid: 0.9 mm of wall counted as 1.0 mm, and 0.4 mm of end layers as 0.33 mm.

## Limits

- Solid PLA counts as uniform. The bond between lines and between layers is not modelled, and a real one is weaker across the layers.
- Infill counts by its density alone.
- Servos, horns, screws and gear play are left out. They move the tool more than the links do ([accuracy budget](../spikes/accuracy/REPORT.md)).

## Reproduce

```sh
python hollow/stiffness.py --check
python hollow/path_stiffness.py
python hollow/path_stiffness.py --against 96ac6f1
python hollow/path_stiffness.py --against 96ac6f1 --cubes 0.75
```

The last three need PrusaSlicer 2.7 or later. They take about ten minutes each, and the last up to an hour.
