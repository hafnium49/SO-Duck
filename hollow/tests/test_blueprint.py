"""The 3D blueprint (blueprint/): the page, the sheets and the parts list show the models and the documents as they are now."""

import copy
import importlib.util
import re
import sys

import numpy as np
import pytest


@pytest.fixture(scope="module")
def build(root, robot):  # the robot fixture writes the stock meshes if they are missing
    sys.path.insert(0, str(root / "blueprint"))
    spec = importlib.util.spec_from_file_location("blueprint_build", root / "blueprint" / "build.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def scene(build):
    return build.bp.build()


@pytest.fixture(scope="module")
def page(build):
    return build.read_page()


@pytest.fixture(scope="module")
def parts(scene):
    return {p["id"]: p for p in scene["items"]}


def test_the_blueprint_is_current(build):
    assert build.check() == [], "run python blueprint/build.py"


def test_a_stale_blueprint_is_noticed(build, page, monkeypatch, tmp_path):
    old = copy.deepcopy(page)
    old["bodies"][5]["frame"][3] += 0.5
    old["parts"][0]["mass"] = "1 g"
    mesh = next(m for m in old["meshes"] if len(m["v"]) > 4000)
    v, f = build.unpack(mesh)
    mesh.update(build.pack(np.rint((v + [0.6, 0, 0]) / build.GRID).astype(int), f))
    monkeypatch.setattr(build, "read_page", lambda: old)
    (tmp_path / "so_duck.png").write_bytes(b"\x89PNG of an older arm")
    monkeypatch.setattr(build, "LOOK", tmp_path / "so_duck.png")
    found = " ".join(build.check())
    assert "bodies" in found and "parts" in found and "mm off" in found and "README's picture" in found


def test_every_body_is_where_mujoco_puts_it(build, scene, root):
    import mujoco

    model = mujoco.MjModel.from_xml_path(str(root / "hollow" / "robot.xml"))
    state = mujoco.MjData(model)
    for posture in scene["postures"]:
        state.qpos[:] = 0
        state.qpos[3] = 1
        for joint, angle in posture["q"].items():
            state.joint(joint).qpos[0] = angle
        mujoco.mj_kinematics(model, state)
        for body, frame in zip(scene["robot"].bodies, scene["robot"].frames(posture["q"])):
            assert np.allclose(1000 * state.body(body["name"]).xpos, frame[:3, 3], atol=0.01), body["name"]
            assert np.allclose(state.body(body["name"]).xmat.reshape(3, 3), frame[:3, :3], atol=1e-4), body["name"]


def test_the_figures_are_those_of_the_documents(build, scene, page):
    bp = build.bp
    readme, guide, wiring = (re.sub(r"\s+", " ", bp.text(n)) for n in ("hollow/README.md", "hollow/BUILD.md", "WIRING.md"))
    at = {p["id"]: p for p in page["postures"]}
    frames, base = bp.stands(scene["robot"], scene["postures"][0])
    index, tool = scene["robot"].index, np.r_[scene["robot"].tool, 1]
    assert f"the elbow {frames[index['forearm_pitch_linkage']][2, 3]:.0f} mm above the trunk's origin" in guide
    point = frames[index["gripper"]] @ tool
    assert f"the tool point {-point[0]:.0f} mm behind the trunk's origin and {point[2]:.0f} mm above it" in guide
    assert f"The parked robot is {at['parked']['high'][2]:.0f} mm tall" in readme
    frames, base = bp.stands(scene["robot"], next(p for p in scene["postures"] if p["id"] == "overhead"))
    assert f"The tool point reaches **{(base @ frames[index['gripper']] @ tool)[2]:.0f} mm** above the floor" in readme
    assert f"The robot comes to {page['grams'] / 1000:.3f} kg" in readme
    for part in ("neck_socket_mount", "elbow_to_forearm_roll", "forearm_roll_to_wrist"):
        entry = next(p for p in page["parts"] if p["number"] == part)
        assert f"| `{part}` | {entry['mass'].removesuffix(' as printed')} |" in guide
    pi = next(p for p in page["parts"] if p["id"] == "pi")
    assert pi["size"].split(" mm")[0] + " mm, centred at x −78 mm" in wiring


def test_both_soles_stand_on_the_floor_in_every_posture(build, scene):
    for posture in scene["postures"]:
        frames, base = build.bp.stands(scene["robot"], posture)
        for part in scene["items"]:
            if part["number"] == "foot_bottom_tpu":
                T = base @ frames[scene["robot"].index[part["body"]]]
                z = np.vstack([v for v, _, _ in build.bp.geometry(part)]) @ T[2, :3] + T[2, 3]
                assert abs(z.min()) < 0.25 and np.sum(z < 0.5) > 20, posture["id"]


def test_the_parts_are_the_buses_and_the_guides(build, scene, page):
    bus = {int(n): j.replace("`", "") for n, j in re.findall(r"^\| (?:Left leg|Right leg|Arm) \| (\d+) \| (\S+) \|$", build.bp.text("WIRING.md"), re.M)}
    servos = {int(p["number"][3:]): p for p in scene["items"] if p["group"] == "servos"}
    assert servos.keys() == bus.keys() and len(bus) == 17
    for number, part in servos.items():
        named = part["name"].split(", ")[1].replace(" ", "_")
        assert named == bus[number].replace("forearm_pitch", "elbow"), number
    wanted = re.findall(r"^\| (\d+) × (M\d) × (\d+)", build.bp.text("hollow/BUILD.md"), re.M)
    drawn = [p["number"] for p in scene["items"] if p["group"] == "screws"]
    for size in {(m, n) for _, m, n in wanted}:
        assert sum(int(c) for c, *s in wanted if tuple(s) == size) == drawn.count(" × ".join(size)), size
    assert sum(r["count"] for r in page["bill"] if r["group"] != "Cables and the stop") == sum(p["group"] != "wiring" for p in scene["items"])


def test_the_screws_go_through_their_holes(build, root):
    import trimesh

    carrier = {"trunk_assembly": "neck_socket_mount", "upper_mount": "neck_socket_mount", "forearm_pitch_linkage": "elbow_to_forearm_roll", "forearm_roll_linkage": "forearm_roll_to_wrist"}
    meshes = {name: trimesh.load(root / f"hollow/parts/{name}.stl") for name in {*carrier.values(), *build.bp.BRACKETS}}
    for _, length, body, what, head, tip, _ in build.bp.screws():
        way = (np.array(tip) - head) / length
        through = [carrier[body]]
        if what.startswith("Bracket screw"):
            bracket = "trunk_bracket_left" if head[1] > 0 else "trunk_bracket_right"
            through = [bracket, carrier[body]]  # its shank runs free in the bracket, and is held in what lies behind
        hits = meshes[through[0]].ray.intersects_location([np.array(head) - 0.5 * way], [way], multiple_hits=True)[0]
        reach = min(((h - head) @ way for h in hits), default=np.inf)
        assert abs(np.linalg.norm(np.array(tip) - head) - length) < 1e-6
        assert reach > length, f"{what}: plastic {reach:.1f} mm down the hole"


def test_what_is_not_modelled_is_marked(build, scene, parts):
    for part in scene["items"]:
        drawn = any("shape" in m for m in part["meshes"])
        assert part["approx"] == (drawn and part["group"] not in ("screws", "stand")), part["id"]
        if part["id"] in ("cell", "cell-2", "bms", "board", "bno055", "holder", "power-switch", "usb-c-charger"):
            assert part["confirm"] and "not confirmed" in part["note"]
    words = build.bp.text("blueprint/template.html")
    assert "Nothing is built yet" in words and "Coral is approximate" in words
    assert all("Nothing has been built" in s.read_text(encoding="utf-8") for s in build.SHEETS.glob("*.svg"))


def test_upstreams_boards_leave_the_pis_pocket_free(build, parts):
    """The page says so. It holds for upstream's CAD, which the owner's Duck need not match."""
    low, high = (f(np.asarray(parts["pi"]["meshes"][0]["shape"][0]), axis=0) for f in (np.min, np.max))
    for part in parts.values():
        if part.get("confirm"):
            v = np.vstack([v for v, _, _ in build.bp.geometry(part)])
            assert np.max(np.maximum(v.min(0) - high, low - v.max(0))) > 20, part["id"]


def test_the_plugs_are_the_cable_studys_but_for_the_shortened_links(build):
    """spikes/cables has servos 43 and 44 where they sat before the arm was shortened, so its plugs lie off by that much."""
    import json
    import params

    exits = build.bp.plug_exits()
    moved = {43: [-1000 * params.FOREARM_SHORTEN, 0, 0], 44: [1000 * params.WRIST_SIDE_SHORTEN, 0, -1000 * params.WRIST_AXIAL_SHORTEN]}
    for hop in json.loads(build.bp.text("spikes/cables/cables.json"))["hops"]:
        for number, plug, end in zip(hop["ids"], hop["plugs"], ("plug_a_mm", "plug_b_mm")):
            assert np.allclose(exits[number][0][plug], np.array(hop[end]) + moved.get(number, 0), atol=0.02), number


def test_the_page_stands_alone(build):
    html = build.PAGE.read_text(encoding="utf-8")
    code = re.sub(r'(<script id="data"[^>]*>).*?(</script>)', r"\1\2", html, flags=re.S)
    assert not re.search(r"<(?:script|link|img|iframe)[^>]*(?:src|href)=[\"']?(?:https?:)?//", code)
    assert not re.search(r"\b(?:fetch|XMLHttpRequest|WebSocket|importScripts)\b|@import|url\(", code)
    assert build.PAGE.stat().st_size < 4e6
