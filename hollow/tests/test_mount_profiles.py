"""Independent mass and first moment checks for the print study."""
import json
import xml.etree.ElementTree as ET

import numpy as np
import pytest

import mount_profiles as profiles


@pytest.fixture
def inputs(root):
    node = ET.parse(root / "hollow/robot.xml").find(".//body[@name='upper_mount']/inertial")
    guard = json.loads((root / "robot/soduck/data/guard_data.json").read_text())
    return node, guard["mass"]


def test_mount_and_guard_gain_the_same_moment(inputs):
    node, mass = inputs
    kg = float(node.get("mass"))
    centre = np.fromstring(node.get("pos"), sep=" ")
    fixed = mass["fixed_m"]
    moment = fixed * np.array(mass["fixed_c"])
    point = np.array([-.026, .00002, .122])
    profiles.reweight(node, mass, kg - .055, .010, point)
    assert float(node.get("mass")) == pytest.approx(kg + .010)
    assert mass["fixed_m"] == pytest.approx(fixed + .010)
    xml_moment = float(node.get("mass")) * np.fromstring(node.get("pos"), sep=" ")
    np.testing.assert_allclose(xml_moment - kg * centre, .010 * point, atol=1e-10)
    np.testing.assert_allclose(mass["fixed_m"] * np.array(mass["fixed_c"]) - moment, .010 * point, atol=1e-12)


def test_stale_mount_mass_refused(inputs):
    node, mass = inputs
    with pytest.raises(ValueError, match="baseline"):
        profiles.reweight(node, mass, .080, .010, np.zeros(3))


def test_xml_and_support_model_must_agree(root, inputs):
    _, mass = inputs
    xml = root / "hollow/robot.xml"
    profiles.check_fixed(xml, mass)
    mass["fixed_c"][0] += .001
    with pytest.raises(ValueError, match="fixed"):
        profiles.check_fixed(xml, mass)
