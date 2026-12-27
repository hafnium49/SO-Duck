# The SO-Duck blueprint

The whole robot in one drawing: the Duck's body and legs, the three new printed parts, the trunk's two brackets and the parking pad, the SO-101 arm and gripper with its shoulder part printed anew, all 17 servos, the screws of the new parts, the electronics in the body, the cables, the independent stop and the stand. **Nothing has been built.** Every size and place comes from CAD, simulation or this repository's documents.

- **[blueprint.html](blueprint.html)** is the 3D page. Download it and open it in a browser. It needs no network. Turn it, take it apart with the slider, choose one of six stored postures, hide groups, look inside the body, and pick a part to see its size, mass, material and source.
- **[sheets/](sheets)** has six A3 sheets to print or read. A3 at 100 % gives the scale named on each.
- **[parts.csv](parts.csv)** is the parts list with the item numbers of the sheets and the page.

| Sheet | Shows |
| --- | --- |
| [1, general arrangement](sheets/1-general.svg) | Front, right side, top and three-quarter view at 1:4, and the robot's size in each posture |
| [2, exploded view](sheets/2-exploded.svg) | Every kind of part, numbered |
| [3, parts list](sheets/3-parts-list.svg) | 67 items with their files or part numbers |
| [4, on the stand](sheets/4-on-the-stand.svg) | The stand of bring-up stages 1 to 3 at 1:5, with its cut list |
| [5, inside the body](sheets/5-inside.svg) | Electronics, the arm's lead and the stop at 1:2, and what is wired to what |
| [6, the new printed parts](sheets/6-printed-parts.svg) | The three parts at 1:2 and a bracket at 1:1 |

![General arrangement: front, right side, top and three-quarter view with dimensions](sheets/1-general.svg)

![Exploded view with numbered parts](sheets/2-exploded.svg)

## How far to trust each part

| Drawn | From | Trust |
| --- | --- | --- |
| Body, legs, arm, gripper, servos, new parts, parking pad | [`hollow/robot.xml`](../hollow/robot.xml) and its meshes | The model itself. The page's lighter meshes lie within 0.2 mm |
| 40 screws of the new parts | [`hollow/cad/parts.py`](../hollow/cad/parts.py), with each head's seat found on the printed mesh | Place, thread and length. The heads are not drawn |
| Cells, holder, protection board, charger, switch, servo board, IMU | Upstream's CAD, in [`stock/robot.xml`](../stock/robot.xml) | **Not confirmed.** The robot was bought and differs from upstream's in places |
| Pi with its expansion board | [WIRING.md](../WIRING.md#the-pis-place) | **Provisional.** The box is the pocket kept free for them, not the boards |
| Speaker, regulator, foot switches, lever connectors, XT60 plug | [WIRING.md](../WIRING.md) and the [mass model](../spikes/handoff/handoff.json) | **Approximate.** Markers: the repository has no sizes. The regulator and the speaker are drawn beside the Pi, their exact places not settled |
| Independent stop | [WIRING.md](../WIRING.md#the-independent-stop) | **Approximate.** Its 81 × 48 mm outline, drawn closer than its 2 m lead lets it be |
| Arm cables, the arm's lead | [cable spike](../spikes/cables/REPORT.md), [mount spike](../spikes/mount_access/REPORT.md) | The plugs and the lead's first 111 mm are computed. The rest of each path is only drawn |
| Stand and foot blocks | [`stand.txt`](../spikes/stand/stand.txt) | The checked pieces. Tape, the cord, screws and rubber feet are left out |

**Not drawn:** the head with its shell, antennas, eyes and projector (it comes off, and the repository has no mesh of it), the Duck's own wires and screws, the screws of the stock SO-101 joints, the horns' centre screws, the stand's cord, the tether, the floor template and stage 2's supply.

## Two things the drawing showed

- **The Pi's pocket is free in upstream's CAD too.** The [search that found it](../spikes/ready-to-build/pi_space.py) had no cells or boards in its model. With upstream's seven electronics parts in place, none comes nearer to the pocket than 20 mm. The robot itself decides at the conversion's step 5.
- **The cable study has two servos in an old place.** [`cable_hops.py`](../spikes/cables/cable_hops.py) puts servos 43 and 44 where they sat before the arm was shortened. With the places of `hollow/robot.xml`, the least lengths of hops 42 → 43, 43 → 44 and 44 → 45 are 120, 150 and 70 mm, not 150, 150 and 80 mm. The 150 mm cables of the [purchase list](../WIRING.md#purchase-list) are long enough for either. The blueprint draws the plugs at the model's places, and the study's own files are unchanged.

## Building it again

```sh
python -m pip install -r crosswise/requirements.txt
python scripts/restore_assets.py
python hollow/cad/build_parts.py --stock
python blueprint/build.py            # about half a minute
python blueprint/build.py --check
```

[`hollow/tests/test_blueprint.py`](../hollow/tests/test_blueprint.py) fails when a printed part, the model, a posture or a figure in the documents has moved on and the blueprint, or the picture in the [README](../README.md) that it draws too, has not. It also holds the drawing to MuJoCo's own placement of every body, to the bus map and to the screw table of [BUILD.md](../hollow/BUILD.md#screws-for-the-printed-parts).

`bp_scene.py` reads the parts and their places, `bp_sheets.py` and `bp_set.py` draw the sheets, and `template.html` is the page without its data.

The geometry of the Duck comes from [Open Duck Mini](https://github.com/apirrone/Open_Duck_Mini), that of the arm and servos from [TheRobotStudio's SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100). Both are under Apache-2.0 ([licences](../LICENSES), [provenance](../docs/PROVENANCE.md)).
