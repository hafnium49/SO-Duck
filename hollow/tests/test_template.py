"""The floor template (hollow/template) puts the soles and the cube where the study does, and is current."""
import json
import math
import re
import sys

import numpy as np
import pytest

NUMBER = re.compile(r"-?\d+(?:\.\d+)?")


@pytest.fixture(scope="module")
def template(root):
    sys.path.insert(0, str(root / "hollow" / "template"))
    import floor_template

    return floor_template


@pytest.fixture(scope="module")
def soles(template):
    return template.placed()


def same(stored, made, tol):
    """The same text, and numbers that differ by at most tol, so rounding on another platform passes."""
    assert NUMBER.sub("#", stored) == NUMBER.sub("#", made)
    a = np.array([float(x) for x in NUMBER.findall(stored)])
    b = np.array([float(x) for x in NUMBER.findall(made)])
    assert np.abs(a - b).max() <= tol


def test_template_is_current(template, soles):
    same(template.OUT.read_text(encoding="utf-8"), template.svg(soles), 0.002)
    same(template.TEXT.read_text(encoding="utf-8"), template.report(soles), 0.02)


def test_soles_are_the_studys(soles):
    """Feet 184 mm apart and turned out 10 deg each (DESIGN 7.6), the anchors those of study/pose_test.py."""
    assert np.linalg.norm(soles[0]["anchor"] - soles[1]["anchor"]) == pytest.approx(184.0, abs=0.1)
    for sole, sign in zip(soles, (1, -1)):
        assert math.degrees(math.atan2(sole["axis"][1], sole["axis"][0])) == pytest.approx(10.0 * sign, abs=0.05)
        assert sole["anchor"][1] * sign > 0


def test_cube_is_the_stored_pickups(template, root):
    pickup = json.loads((root / "spikes" / "accuracy" / "pickup.json").read_text(encoding="utf-8"))
    assert template.CUBE_TURN_DEG == pytest.approx(pickup["cube_turn_deg"], abs=1e-9)
    assert np.allclose(pickup["cube_centre_mm"][:2], template.params.CUBE_XY_MM, atol=0.001)


def test_drawing_fits_the_sheet(template):
    """Every line and outline at least 10 mm inside the A3 sheet, so a printer's margin cuts nothing."""
    w, h = template.PAGE
    drawn = template.OUT.read_text(encoding="utf-8")
    xs, ys = [], []
    for points in re.findall(r'points="([^"]+)"', drawn):
        for pair in points.split():
            x, y = map(float, pair.split(","))
            xs.append(x)
            ys.append(y)
    for x1, y1, x2, y2 in re.findall(r'<line x1="([-\d.]+)" y1="([-\d.]+)" x2="([-\d.]+)" y2="([-\d.]+)"', drawn):
        xs += [float(x1), float(x2)]
        ys += [float(y1), float(y2)]
    assert min(xs) >= 10 and max(xs) <= w - 10
    assert min(ys) >= 10 and max(ys) <= h - 10
