# Upstream geometry and license provenance

This repository combines independently published mechanical and simulation models. **It is public because it is a research record, not because the entire content is original or patent-free.**

| Component | Upstream | Attribution / local files |
|---|---|---|
| Duck mechanical form, mounting and native meshes | [apirrone/Open_Duck_Mini, `v2`](https://github.com/apirrone/Open_Duck_Mini/tree/v2) | `collision/inputs/duck_meshes/`, head/terminal reference; original Apache-2.0 text under `LICENSES/` |
| Duck simulated links, mass and joint limits | [apirrone/Open_Duck_Playground](https://github.com/apirrone/Open_Duck_Playground) | `legs/duck.xml`, `collision/inputs/robot_motors.xml`; check source-specific license scope |
| SO-101 arm, wrist, jaw and servo models | [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) | `collision/inputs/arm_meshes/`, `cad/under_arm_so101_v1.step`, `collision/inputs/so101.xml`; seven STEP solids in `hollow/cad/donors/` from commit `141aea7bcac2744d92998e30268c413202a56f96`; Apache-2.0 source |
| Parametric CAD methodology / prior art | [yotown/gym](https://github.com/yotown/gym) | cited as separate precedent; **not asserted as the source** of these study meshes |
| Crosswise connector | SO-Duck fore–aft wrist CAD study, stock-forearm variant | `crosswise/connector_assembly.step` retains the original located yaw case, carrier, terminal case and SO-101 fork. The standalone carrier STEP/STL use Duck print coordinates in mm. Native wrist and jaw geometry retain TheRobotStudio attribution. |
| Derived hybrid forearm | This study, via `cad/build_forearm.py` | `cad/Case_mounted_forearm.step`, `.stl`, `collision/candidate_forearm.stl` |
| Hollow neck mount and two arm links | This study, via `hollow/cad/parts.py`. Each part includes regions of SO-101 solids: `Base_motor_holder_SO101` in the mount, `Under_arm_SO101` and `Motor_holder_SO101_Wrist` in both links. | `hollow/parts/*.step`, `*.stl`; derived from Apache-2.0 sources, so the TheRobotStudio attribution stays with them |
| The trunk's two brackets | This study, via `trunk_bracket` in `hollow/cad/parts.py`: drawn from nothing but the places of upstream's screw holes. `trunk_top` itself stays as upstream has it | `hollow/parts/trunk_bracket_*.step`, `*.stl` |
| The shoulder part printed stronger | TheRobotStudio's own `Rotation_Pitch_SO101` from [SO-ARM100 at 141aea7](https://github.com/TheRobotStudio/SO-ARM100/tree/141aea7bcac2744d92998e30268c413202a56f96), Apache-2.0, its shape unchanged; the solid zones are print settings | `hollow/parts/Rotation_Pitch_SO101.step`, `.stl` |
| The two print files | This study, via `hollow/print_project.py`: the printed parts named above and the parking pad, which this study drew, laid out with their settings | `hollow/parts/print_project.3mf`, `hollow/parts/print_second.3mf`; the attribution to TheRobotStudio stays with them |
| Walking loop | [apirrone/Open_Duck_Mini_Runtime](https://github.com/apirrone/Open_Duck_Mini_Runtime) at `c1876c5`, which publishes no licence. Its files are not in this repository: the program loads them from the owner's own copy | In `robot/soduck/walk.py` two methods follow upstream's step for step and are written anew here with the SO-Duck's changes: `goals_for` its walking script, `imu_worker` its IMU thread |
| Servo registers | The addresses and signs as [LeRobot v0.3.3](https://github.com/huggingface/lerobot/tree/v0.3.3) (Apache-2.0) lists them, checked against the makers' tables | `robot/soduck/feetech.py` |
| Blueprint page and sheets | This study, via `blueprint/build.py` | `blueprint/blueprint.html` and `blueprint/sheets/` hold simplified copies and pictures of the Duck, SO-101 and hollow-part geometry above; the Apache-2.0 attribution to Open Duck Mini and TheRobotStudio stays with them |
| Kinematic/collision/pose analysis | This study | scripts and CSV datasets in `search/`, `legs/`, `study/`, `collision/` |

The upstream license copies are in `LICENSES/`, and the original collision-input directory also retains duplicate copies for provenance. The original repositories may contain separate licenses for specific external or mechanical assets; upstream attribution should be retained when redistributing derived geometry. Original study contributions have **no blanket license declared** without a deliberately added top-level LICENSE.

Model geometry was gathered for research. No bench metrology, mechanical fatigue testing or tested motor thermal envelopes are implied.

## Stock-arm revision

The stock arm in `stock/robot.xml` uses the complete base subtree and actuators from the SO-101 follower simulation. The six supplemental arm/base STL files in `stock/assets/` are from [TheRobotStudio/SO-ARM100 at 141aea7](https://github.com/TheRobotStudio/SO-ARM100/tree/141aea7bcac2744d92998e30268c413202a56f96/Simulation/SO101). Seven original Duck torso electronics meshes in that directory are from [Open Duck Mini V2 at b23317a](https://github.com/apirrone/Open_Duck_Mini/tree/b23317a485b3cec7d8417f352478778b3475173c). The other donor meshes and source joint specifications use the archived inputs listed above. The one new mounting solid and the parametric CAD source are in `stock/`.
