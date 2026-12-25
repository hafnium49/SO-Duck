"""The arm's centre of mass as the program works it out on the robot (robot/soduck/com.py), against MuJoCo's on hollow/robot.xml.
The walking policy is told it at every step, and the policy's training had MuJoCo's."""
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "robot"))
from soduck import arm as armlib  # noqa: E402
from soduck import com, config, library  # noqa: E402

model = mujoco.MjModel.from_xml_path(str(REPO / "hollow" / "robot.xml"))
data = mujoco.MjData(model)
TRUNK, MOUNT = (model.body(n).id for n in ("trunk_assembly", "upper_mount"))
JOINTS = [model.joint(n).qposadr[0] for n in config.JOINTS_16]


def below(root):
    """The body and all that hangs on it."""
    out = {root}
    for b in range(root + 1, model.nbody):
        if model.body_parentid[b] in out:
            out.add(b)
    return out


def of_the_model(posture, jaw, with_mount):
    data.qpos[:] = model.qpos0
    data.qpos[JOINTS] = posture
    data.qpos[model.joint(config.JAW).qposadr[0]] = jaw
    mujoco.mj_kinematics(model, data)
    bodies = sorted(below(MOUNT) - (set() if with_mount else {MOUNT}))
    kg = model.body_mass[bodies]
    centre = kg @ data.xipos[bodies] / kg.sum()
    return (centre - data.xpos[TRUNK]) @ data.xmat[TRUNK].reshape(3, 3), kg.sum()


@pytest.mark.parametrize("bodies", com.BODIES)
def test_the_programs_centre_of_mass_is_the_models(bodies):
    arm, rng = armlib.load_arm(), np.random.default_rng(3)
    sets = library.load()[0]
    postures = [p for s in sets.values() for m in s.library.values() for p in m.postures[::7]][::5]
    low, high = np.array([config.arm_limits_rad()[n] for n in config.ARM]).T
    postures += [np.r_[sets["walking"].hub[:10], q] for q in rng.uniform(low, high, (200, 6))]
    assert len(postures) > 300
    for posture in postures:
        jaw = rng.uniform(0, 1.6)
        centre, mass = com.arm_centre(arm, posture[10:], jaw, bodies)
        theirs, kg = of_the_model(posture, jaw, bodies == "mount and arm")
        assert mass == pytest.approx(kg, abs=1e-6)
        assert np.abs(centre - theirs).max() < 1e-5, (centre, theirs)          # m: a hundredth of a millimetre

