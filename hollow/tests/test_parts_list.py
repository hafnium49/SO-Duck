"""The planned kit and printed parts must agree across the three build references."""

from collections import Counter
import re

import pytest
import trimesh

import params


def test_assembly_hardware(root):
    build = (root / "hollow/BUILD.md").read_text(encoding="utf-8")
    plan = (root / "BUILD_PLAN.md").read_text(encoding="utf-8").split("## 6. Print and buy")[1].split("## 7.")[0]
    purchase = (root / "WIRING.md").read_text(encoding="utf-8").split("## Purchase list")[1].split("## ")[0]
    screws = Counter()
    for count, size in re.findall(r"^\| (\d+) × (M[23] × \d+)", build, re.M):
        screws[size] += int(count)
    assert screws == {"M2 × 10": 8, "M2 × 12": 8, "M2 × 8": 2, "M2 × 6": 10, "M3 × 6": 12}
    for size, count in screws.items():
        for text in (plan, purchase):
            assert f"{count} × {size}" in text
    stock = re.findall(r"^\| `(\w+_SO101(?:_Base)?)` \|", build, re.M)
    assert len(set(stock)) == 6 and all(f"`{name}`" in plan for name in stock)
    hops = re.findall(r"^\| (4\d) → (4\d) \| [^|]+ \| (\d+) mm \|", build, re.M)
    assert [(int(a), int(b)) for a, b, _ in hops] == [(i, i + 1) for i in range(40, 46)]
    lengths = [mm for _, _, mm in hops]
    assert ", ".join(lengths[:-1]) + " and " + lengths[-1] + " mm" in purchase
    assert "300 mm" in plan and "300 mm" in purchase
    assert "makes the arm's six and the signal cable, and has three of 40 cm" in purchase and "26 AWG" in plan


@pytest.mark.parametrize("part", [*params.PRINT_PROFILE, *params.BRACKET_PROFILE])
def test_print_settings(root, part):
    """The guide's table is the profile. test_print_project.py holds the project file to it as well."""
    build = (root / "hollow/BUILD.md").read_text(encoding="utf-8")
    profile = (params.PRINT_PROFILE | params.BRACKET_PROFILE)[part]
    if part in params.PRINT_PROFILE:
        assert params.part_wall_mm(part) == pytest.approx(params.LINE_MM * profile["walls"])
    assert f"| `{part}` | {profile['walls']} | {profile['caps']} | {100 * profile['infill']:g} % | {profile['up']} |" in build
    assert (root / f"hollow/parts/{part}.step").is_file()
    assert trimesh.load(root / f"hollow/parts/{part}.stl").is_volume


def test_two_plates_and_seat_trial(root):
    assert trimesh.load(root / "crosswise/park_pad.stl").is_volume
    job = (root / "OWNER_TASKS.md").read_text(encoding="utf-8").split("## 3. Print and buy")[1].split("## 4.")[0]
    first, second = (next(x for x in job.splitlines() if x.strip().startswith(f"- **The {plate} plate:**")) for plate in ("first", "second"))
    for part in ("neck_socket_mount", "elbow_to_forearm_roll", "forearm_roll_to_wrist", *params.BRACKET_PROFILE):
        assert f"`{part}`" in first
    assert "parking pad" in first and "`Rotation_Pitch_SO101`" in second and "needed to build the arm" in second
    assert "Slide a bare servo, one of the follower's or the new one, into both links' seats, into the shoulder part and into the mount before anything is assembled" in job
    checklist = (root / "hollow/BUILD.md").read_text(encoding="utf-8").split("### Print and fit checklist")[1]
    assert checklist.index("**The seats, before any assembly.**") < checklist.index("**The mount on the trunk.**")


def test_the_order_to_copy_is_the_table(root):
    """MonotaRO's codes, once to copy and once with what each has to be. A code in the table alone is another choice for a row, or named as no replacement."""
    shop = (root / "WIRING.md").read_text(encoding="utf-8").split("**MonotaRO** (ships free")[1].split("**Akizuki**")[0]
    order, table = re.search(r"```\n(.*?)```", shop, re.S)[1], shop.split("| Item | Count |")[1]
    lines = [line.split() for line in order.splitlines()]
    assert len({code for code, _ in lines}) == len(lines) and {n for code, n in lines if code == "49279413"} == {"2"}
    assert all(code in table for code, _ in lines)
    left = set(re.findall(r"\b\d{8}\b", table)) - {code for code, _ in lines}
    assert left == {"72054947", "64059924", "18768514", "05089493", "68436725", "75456703"}, left
