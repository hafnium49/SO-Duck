"""The policy's contract file: what the walking script must know of a policy before it runs it (soduck/policy.py)."""

import hashlib
import json
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from conftest import ROBOT
from soduck import config, policy
from soduck.arm import load_arm
from soduck.com import HeadInputs, arm_centre

OFFICIAL = "3c606f9381a1710cc8fecdb7442787dcbfce3ee9bc02a6f1224774ab2b3a1067"      # DESIGN appendix A


def files(tmp_path, content=b"a policy", **changes):
    """A stand-in policy file and its contract beside it."""
    path = tmp_path / "walk.onnx"
    path.write_bytes(content)
    contract = {"policy_sha256": hashlib.sha256(content).hexdigest(), "source": "a test",
                "inputs": [["x", 2.0, -0.1], ["y", 3.0, 0.0], ["z", 4.0, -0.5], ["zero", 0.0, 0.0]],
                "frame": "trunk", "units": "m", "bodies": "mount and arm",
                "phase": "before the observation", "past_actions": "newest first", "target_speed_rad_s": 5.24}
    contract.update(changes)
    for key in [k for k, v in contract.items() if v is None]:
        del contract[key]
    (tmp_path / "walk.contract.json").write_text(json.dumps(contract), encoding="utf-8")
    return path


def test_the_contract_beside_the_policy_is_read(tmp_path):
    c = policy.load(files(tmp_path))
    assert c.phase_first and c.target_speed == 5.24 and c.head["bodies"] == "mount and arm"


def test_a_policy_without_a_contract_is_refused(tmp_path):
    path = files(tmp_path)
    (tmp_path / "walk.contract.json").unlink()
    with pytest.raises(policy.Refused, match="no contract"):
        policy.load(path)


def test_a_contract_for_another_file_is_refused(tmp_path):
    path = files(tmp_path)
    path.write_bytes(b"another policy")
    with pytest.raises(policy.Refused, match="another policy file"):
        policy.load(path)


@pytest.mark.parametrize("key", ["policy_sha256", "inputs", "bodies", "phase", "past_actions", "target_speed_rad_s", "frame", "units"])
def test_nothing_a_policy_depends_on_is_assumed(tmp_path, key):
    path = files(tmp_path, **{key: None})
    with pytest.raises(policy.Refused, match=key):
        policy.load(path)


@pytest.mark.parametrize("change", [
    {"past_actions": "oldest first"}, {"phase": "sometimes"}, {"bodies": "arm and trunk"}, {"frame": "world"}, {"units": "mm"},
    {"target_speed_rad_s": -1}, {"target_speed_rad_s": float("nan")}, {"target_speed_rad_s": True}, {"inputs": [["x", 1, 0]] * 3},
    {"inputs": [["speed", 1, 0]] * 4}, {"inputs": [["x", float("inf"), 0]] * 4}, {"inputs": [["x", 1]] * 4}])
def test_an_unknown_or_impossible_value_is_refused(tmp_path, change):
    with pytest.raises(policy.Refused):
        policy.load(files(tmp_path, **change))


@pytest.mark.parametrize("sha", [7, "", "abc", OFFICIAL[:-1], OFFICIAL.upper(), OFFICIAL[:-1] + "g"])
def test_a_contract_whose_checksum_is_none_is_refused(tmp_path, sha):
    with pytest.raises(policy.Refused, match="not a SHA-256"):
        policy.load(files(tmp_path, policy_sha256=sha))


@pytest.mark.parametrize("text, words", [("", "not read"), ('{"policy_sha256": ', "not read"), ("[1, 2]", "not a JSON object"), ("null", "not a JSON object")])
def test_a_contract_or_a_clearance_that_was_cut_off_is_refused(tmp_path, text, words):
    path = files(tmp_path)
    known = policy.load(path)
    (tmp_path / "walk.contract.json").write_text(text, encoding="utf-8")
    with pytest.raises(policy.Refused, match="contract .*" + words):
        policy.load(path)
    (tmp_path / "walk.cleared.json").write_text(text, encoding="utf-8")
    with pytest.raises(policy.Refused, match="clearance .*" + words):
        policy.load_cleared(path, known)


def test_a_policy_file_that_is_not_there_is_refused(tmp_path):
    path = files(tmp_path)
    known = policy.load(path)
    path.unlink()
    for load in (lambda: policy.load(path), lambda: policy.load_cleared(path, known)):
        with pytest.raises(policy.Refused, match="policy file .*walk.onnx: not read"):
            load()


def test_the_official_policys_contract_ships_with_the_program():
    c = policy.shipped()[OFFICIAL]
    assert not c.phase_first and c.target_speed is None
    assert np.array_equal(HeadInputs(c.head).values(load_arm(), np.zeros(6)), np.zeros(4))


def test_the_centre_of_mass_can_count_the_mount():
    """A contract may count everything on the trunk's neck socket as the arm, the mount included; without it the inputs are off by centimetres."""
    arm, q = load_arm(), np.array([-0.73, 0.23, -0.53, -0.15, -0.08, 0.54])
    alone, m_alone = arm_centre(arm, q)
    both, m_both = arm_centre(arm, q, bodies="mount and arm")
    body = ET.parse(ROBOT.parent / "hollow/robot.xml").getroot().find(".//body[@name='upper_mount']/inertial")
    mass, centre = float(body.get("mass")), np.array([float(v) for v in body.get("pos").split()])
    assert m_both == pytest.approx(m_alone + mass, abs=1e-6)
    assert np.allclose(both, (m_alone * alone + mass * centre) / (m_alone + mass), atol=1e-6)
    assert np.linalg.norm(both - alone) > 0.02


def test_the_mounts_mass_is_the_models():
    """robot/tools/export_mount.py must be run again when hollow/robot.xml changes."""
    import subprocess
    import sys
    assert subprocess.run([sys.executable, str(ROBOT / "tools/export_mount.py"), "--check"]).returncode == 0


FIRST_WALK = "1d051b88ef82c6c5636579ae129f4019be2c57b5517b8963f547b5f0de8dc1ea"      # spikes/walking/REPORT.md


def test_the_legs_ranges_are_the_models():
    joints = {j.get("name"): j.get("range") for j in ET.parse(ROBOT.parent / "hollow" / "robot.xml").iter("joint")}
    for name, held in zip(config.STUDY_LEGS, policy.LEG_RANGES, strict=True):
        assert held == pytest.approx([float(v) for v in joints[name].split()], abs=1e-3), name


def test_the_shipped_clearances_are_of_their_files_names_and_of_todays_body():
    """A clearance made for another body does not count: the masses have to lie inside the ones that were tried."""
    files = sorted(policy.CLEARED.glob("*.json"))
    assert FIRST_WALK in [f.stem for f in files] and OFFICIAL not in [f.stem for f in files]
    model = ET.parse(ROBOT.parent / "hollow" / "robot.xml").getroot()
    additions = json.loads((ROBOT.parent / "spikes" / "handoff" / "handoff.json").read_text())["additions"]
    now = sum(float(i.get("mass")) for i in model.iter("inertial")) + sum(a["grams"] for a in additions) / 1000
    for file in files:
        data = json.loads(file.read_text(encoding="utf-8"))
        cleared = policy.parse_cleared(data)
        assert cleared.policy_sha256 == file.stem and data["falls"] == 0 and data["trials"] > 800
        assert data["mass_kg"] == pytest.approx(now, rel=0.03)        # the trials tried the arm and the trunk 10 % off
        assert data["model_sha256"] == policy.digest(ROBOT.parent / "hollow" / "robot.xml")     # run spikes/walking again when the parts change
        assert data["additions_sha256"] == hashlib.sha256(json.dumps(additions, sort_keys=True).encode()).hexdigest()


def test_the_stored_walking_motions_start_where_the_first_walks_policy_stops():
    from soduck import library, walk
    sets, _, data = library.load()
    cleared = policy.parse_cleared(json.loads((policy.CLEARED / f"{FIRST_WALK}.json").read_text(encoding="utf-8")))
    assert walk.stop_check(sets, data, cleared)[2].endswith("where the stored motions expect it")


def test_stage_5_waits_for_the_policy_that_is_cleared():
    from types import SimpleNamespace
    from soduck import stage_robot
    gate = stage_robot.gate(SimpleNamespace())                       # Stop, if anything in it is missing
    cleared = json.loads((policy.CLEARED / f"{gate['policy_sha256']}.json").read_text(encoding="utf-8"))
    ways = {(c["axis"], c["sign"]) for c in gate["commands"]}
    assert all(gate[k] == cleared[k] for k in ("model_sha256", "contract_sha256"))        # walked with the parts and the contract it was cleared with
    assert gate["walked_at"] == {k: cleared[k] for k in ("x", "y", "yaw", "gait")}         # another range or gait wants the walks again
    assert gate["policy_sha256"] == FIRST_WALK and ways == {(a, s) for a in ("x", "y", "yaw") for s in (-1, 1)}
    assert cleared["policy_sha256"] == FIRST_WALK and gate["delay_ms_max"] <= 60      # the trials' 60 ms, REPORT.md
