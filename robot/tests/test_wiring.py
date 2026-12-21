"""Check the planned harness independently of the hardware interface's ID tables."""

import ast
import math
import os
from pathlib import Path
import re

import pytest

from soduck import config
from soduck.bus import Bus
from soduck.hwi import HWI
from soduck.simbus import duck

ROOT = Path(__file__).resolve().parents[2]
WIRING = (ROOT / "WIRING.md").read_text(encoding="utf-8")
ROWS = re.findall(r"^\| (Left leg|Right leg|Arm) \| (\d+) \| `(\w+)` \|$", WIRING, re.M)
IDS = {name: int(i) for _, i, name in ROWS}
NAMES = tuple(IDS)
HEAD = ("neck_pitch", "head_pitch", "head_yaw", "head_roll")
OLD = dict(zip(HEAD, range(30, 34)))
POLICY = NAMES[:5] + HEAD + NAMES[5:10]
OFFSETS = {n: -(k + 1) * .003 for k, n in enumerate(NAMES)}


def test_branch_order_and_build():
    diagram = WIRING.split("```mermaid")[1].split("```")[0]
    for branch in ("Left leg", "Right leg", "Arm"):
        lo, hi = re.search(branch + r"<br/>(\d+) to (\d+)", diagram).groups()
        assert [int(i) for b, i, _ in ROWS if b == branch] == list(range(int(lo), int(hi) + 1))
    assert len(ROWS) == len(IDS) == len(set(IDS.values())) == 17
    assert not set(OLD.values()).intersection(IDS.values())
    build = (ROOT / "hollow/BUILD.md").read_text(encoding="utf-8")
    table = re.findall(r"^\| (4\d) \| ([A-Za-z ]+) \|$", build, re.M)
    assert [(int(i), label.lower().replace(" ", "_").replace("elbow", "forearm_pitch"))
            for i, label in table] == list(zip(list(IDS.values())[10:], NAMES[10:]))
    assert config.ALL_IDS == config.LEG_IDS | config.ARM_IDS == IDS
    assert config.OLD_HEAD_IDS == tuple(OLD.values())
    assert config.POLICY_JOINTS == POLICY
    assert config.JOINTS_16 + (config.JAW,) == NAMES


def test_leg_source():
    upstream = os.environ.get("SODUCK_UPSTREAM_RUNTIME")
    if not upstream:
        pytest.skip("optional upstream checkout")
    source = Path(upstream) / "mini_bdx_runtime/mini_bdx_runtime/rustypot_position_hwi.py"
    tree = ast.parse(source.read_text(encoding="utf-8"))
    table, = [ast.literal_eval(node.value) for node in ast.walk(tree)
              if isinstance(node, ast.Assign) and isinstance(node.value, ast.Dict)
              and ast.unparse(node.targets[0]) == "self.joints"]
    assert list(table.items()) == [(n, OLD[n] if n in OLD else IDS[n]) for n in POLICY]


def rig(polarity=1):
    signs = {n: polarity * (-1)**k for k, n in enumerate(NAMES[10:])}
    port = duck(list(IDS.values()))
    hwi = HWI(bus=Bus(port), offsets={n: OFFSETS[n] for n in NAMES[:10]},
              arm_offsets={n: OFFSETS[n] for n in signs}, arm_signs=signs)
    return port, hwi, signs


def wrong_goals(polarity):
    port, hwi, signs = rig(polarity)
    angles = [.04 * (k + 1) for k in range(17)]
    hwi.set_legs(angles[:10])
    hwi.set_arm(angles[10:16], jaw=angles[-1])
    expected = {IDS[n]: 2048 + round((signs.get(n, 1) * angle + OFFSETS[n]) * 4096 / math.tau)
                for n, angle in zip(NAMES, angles)}
    assert len(set(expected.values())) == 17
    return {i for i, steps in expected.items() if port.servos[i].get("Goal_Position") != steps}


@pytest.mark.parametrize("polarity", [-1, 1])
def test_destinations(monkeypatch, polarity):
    assert not wrong_goals(polarity)
    with monkeypatch.context() as patch:
        patch.setitem(config.ARM_IDS, "forearm_pitch", 43)
        patch.setitem(config.ARM_IDS, "forearm_roll", 42)
        assert wrong_goals(polarity) == {42, 43}
    assert not wrong_goals(polarity)


@pytest.mark.parametrize("polarity", [-1, 1])
def test_feedback(polarity):
    port, hwi, signs = rig(polarity)
    angles = []
    for k, (name, i) in enumerate(IDS.items()):
        steps = 1920 + 21 * k
        port.servos[i].set("Present_Position", steps)
        angles.append(signs.get(name, 1) * ((steps - 2048) * math.tau / 4096 - OFFSETS[name]))
    assert hwi.read()
    assert hwi.posture16() == pytest.approx(angles[:-1])
    assert hwi.jaw() == pytest.approx(angles[-1])
    policy = list(hwi.get_present_positions())
    assert policy[:5] + policy[9:] == pytest.approx([round(a, 3) for a in angles[:10]])


@pytest.mark.parametrize("lost", [22, 42, 46])
def test_lost_feedback(lost):
    port, hwi, _ = rig()
    assert hwi.read()  # A cached position must not mask the loss.
    port.servos[lost].mute = True
    assert not hwi.read()
    assert set(hwi.missing) == {lost}
    assert (hwi.get_present_positions() is None) == (lost == 22)
    assert (hwi.posture16() is None) == (lost != 46)
    assert (hwi.jaw() is None) == (lost == 46)
