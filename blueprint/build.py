"""Build the SO-Duck blueprint: the 3D page, the drawing sheets and the parts list.

    python scripts/restore_assets.py && python hollow/cad/build_parts.py --stock    # once, for the meshes
    python blueprint/build.py            # writes blueprint.html, sheets/*.svg and parts.csv here, and docs/so_duck.png, about a minute
    python blueprint/build.py --check    # exit 1 if the page, the sheets, the list or the README's picture is not of the repository's models as they are now

Run from the repository root, with the packages of crosswise/requirements.txt. bp_scene.py reads the parts and their places,
bp_sheets.py draws the sheets, and template.html is the page without its data. Run it again after any change of a printed part,
of hollow/robot.xml or of another file named in bp_scene.INPUTS. The check, which hollow/tests/test_blueprint.py runs too, says
when that is needed: it compares every place, size, mass and word, and the meshes to 0.2 mm, but not the sheets' pictures.
"""

import argparse
import base64
import csv
import gzip
import io
import json
import multiprocessing
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bp_scene as bp  # noqa: E402
import bp_sheets as draw  # noqa: E402

GRID = 0.02             # mm, the page's vertices are whole multiples of this
DRAWN_WITHIN = 0.2      # mm, how far the page's lighter meshes may lie from the repository's
PAGE, LIST, SHEETS, LOOK = HERE / "blueprint.html", HERE / "parts.csv", HERE / "sheets", HERE.parent / "docs/so_duck.png"


def surface(vertices, faces):
    import vtk
    from vtk.util import numpy_support as ns

    poly = vtk.vtkPolyData()
    points = vtk.vtkPoints()
    points.SetData(ns.numpy_to_vtk(np.asarray(vertices, float), deep=1))
    cells = vtk.vtkCellArray()
    cells.SetCells(len(faces), ns.numpy_to_vtkIdTypeArray(np.c_[np.full(len(faces), 3), faces].astype(np.int64).ravel(), deep=1))
    poly.SetPoints(points)
    poly.SetPolys(cells)
    return poly


def gap(points, poly):
    """The largest distance from the points to a surface."""
    import vtk

    find = vtk.vtkCellLocator()
    find.SetDataSet(poly)
    find.BuildLocator()
    near, cell, sub, squared, worst = [0.0] * 3, vtk.reference(0), vtk.reference(0), vtk.reference(0.0), 0.0
    for p in points:
        find.FindClosestPoint(p, near, cell, sub, squared)
        worst = max(worst, float(squared))
    return worst ** 0.5


def samples(vertices, faces, count=2500):
    """Points spread evenly over a surface, the same each time, and some of its vertices."""
    a, b, c = (vertices[faces[:, k]] for k in range(3))
    area = np.linalg.norm(np.cross(b - a, c - a), axis=1).cumsum()
    rng = np.random.default_rng(0)
    pick = np.searchsorted(area, rng.random(count) * area[-1])
    u, v = rng.random((2, count, 1))
    flip = u + v > 1
    u, v = np.where(flip, 1 - u, u), np.where(flip, 1 - v, v)
    return np.vstack([a[pick] + u * (b[pick] - a[pick]) + v * (c[pick] - a[pick]), vertices[:: max(1, len(vertices) // 1500)]])


def lighter(vertices, faces):
    """The mesh with as few triangles as keep it within DRAWN_WITHIN of the original, both ways."""
    import vtk
    from vtk.util import numpy_support as ns

    full = surface(vertices, faces)
    points = samples(vertices, faces)
    for share in (0.02, 0.035, 0.06, 0.1, 0.17, 0.3, 0.5):
        if len(faces) * share < 60:
            continue
        less = vtk.vtkQuadricDecimation()
        less.SetInputData(full)
        less.SetTargetReduction(1 - share)
        less.Update()
        out = less.GetOutput()
        v = ns.vtk_to_numpy(out.GetPoints().GetData()).astype(float)
        f = ns.vtk_to_numpy(out.GetPolys().GetData()).reshape(-1, 4)[:, 1:]
        if len(f) and max(gap(samples(v, f), full), gap(points, out)) < DRAWN_WITHIN - GRID:
            break
    else:
        v, f = vertices, faces
    grid, back = np.unique(np.rint(v / GRID).astype(np.int64), axis=0, return_inverse=True)
    f = back.reshape(-1)[f]
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 2] != f[:, 0])]
    used, f = np.unique(f, return_inverse=True)
    return grid[used], f.reshape(-1, 3)


def _lighter(key):
    return lighter(*bp.mesh_mm(*key))


def pack(vertices, faces):
    assert len(vertices) < 65536 and np.abs(vertices).max() < 32768
    return dict(v=base64.b64encode(vertices.astype("<i2").tobytes()).decode(), f=base64.b64encode(faces.astype("<u2").tobytes()).decode())


def unpack(mesh):
    v = np.frombuffer(base64.b64decode(mesh["v"]), "<i2").reshape(-1, 3) * GRID
    return v, np.frombuffer(base64.b64decode(mesh["f"]), "<u2").reshape(-1, 3).astype(int)


def flat(matrix):
    return [round(float(v), 6) for v in np.asarray(matrix)[:3].ravel()]


def bill(scene):
    """The parts list: one row to a kind of part, numbered in the order of the groups."""
    rows, names = [], {}
    for group, title, _ in bp.GROUPS:
        if group == "links":
            continue
        for part in scene["items"]:
            if part["group"] != group:
                continue
            key = (group, part.get("bom", part["name"]))
            if key not in names:
                names[key] = len(rows)
                number = part["number"] if not re.match(r"ID \d", part["number"]) or group == "off" else ""
                rows.append(dict(item=0, count=0, name=key[1], group=title, number=number, material=part["material"], mass=part["mass"], source=part["source"],
                                 place="approximate" if part["approx"] else "upstream's, not confirmed" if part.get("confirm") else "from the model", ids=[]))
            rows[names[key]]["ids"].append(part["id"])
            rows[names[key]]["count"] += 1
        if group == "wiring":
            for length in ("150 mm", "200 mm"):
                them = [c for c in scene["cables"] if c["number"].startswith(length)]
                rows.append(dict(item=0, count=len(them), name=f"Servo cable, 3-pin, {length}", group=title, number="26 AWG", material="", mass="9.6 g for all six at their least lengths, assumed",
                                 source=them[0]["source"], place="plugs computed, path schematic", ids=[c["id"] for c in them]))
            rows.append(dict(item=0, count=1, name="The arm's lead", group=title, number="300 mm, from a 400 mm cable", material="", mass="1.5 g, assumed", source="WIRING.md, The arm's lead; spikes/mount_access",
                             place="first 111 mm computed, the rest schematic", ids=["lead"]))
    for n, row in enumerate(rows, 1):
        row["item"] = n
    return rows


def list_csv(rows):
    out = io.StringIO()
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(["item", "count", "name", "group", "part number or file", "material", "mass", "place in the drawing", "source"])
    writer.writerows([r["item"], r["count"], r["name"], r["group"], r["number"], r["material"], r["mass"], r["place"], r["source"]] for r in rows)
    return out.getvalue()


def dimensions(scene):
    """The dimensions that the page shows on the robot: two points, each on a body, and how they are measured.

    `along` is a world axis, or "true" for the straight distance. The page works each value out from the posture it shows.
    """
    r = scene["robot"]
    at = r.index

    def d(name, a, b, along, offset, *shows):
        return dict(name=name, a=[at[a[0]], *map(float, a[1])], b=[at[b[0]], *map(float, b[1])], along=along, offset=offset, shows=list(shows))

    zero, roof = (0, 0, 0), 107.8909
    return [
        d("Roof over the floor", ("left_foot", (0, 0, -2.6)), ("trunk_assembly", (-60, 50, roof)), "z", 120, "shell", "legs"),
        d("Hip pitch to knee", ("knee_and_ankle_assembly", zero), ("knee_and_ankle_assembly_2", zero), "true", 60, "legs"),
        d("Knee to ankle", ("knee_and_ankle_assembly_2", zero), ("foot_assembly", zero), "true", 60, "legs"),
        d("Shoulder pitch to elbow", ("shoulder_pitch_linkage", zero), ("forearm_pitch_linkage", zero), "true", 55, "arm", "printed"),
        d("Elbow to forearm roll", ("forearm_pitch_linkage", zero), ("forearm_pitch_linkage", (1000 * 0.1, -26, 18.2)), "true", 55, "arm", "printed"),
        d("Wrist flex to fingertips' middle", ("wrist_flex_linkage", zero), ("gripper", tuple(r.tool)), "true", 60, "arm"),
    ]


def world_points(scene, frames, base, dims):
    out = []
    for d in dims:
        ends = [(base @ frames[e[0]] @ np.r_[e[1:], 1])[:3] for e in (d["a"], d["b"])]
        gap = ends[1] - ends[0]
        out.append(np.linalg.norm(gap) if d["along"] == "true" else abs(gap["xyz".index(d["along"])]))
    return out


def describe(scene, meshes, keys, sheets):
    """Everything the page needs, as one plain object."""
    robot, apart, rows = scene["robot"], bp.explode(scene), bill(scene)
    number = {i: r["item"] for r in rows for i in r["ids"]}
    full = {}

    def size(part):
        if part.get("size"):
            return part["size"]
        every = []
        for m in part["meshes"]:
            v = m["shape"][0] if "shape" in m else bp.mesh_mm(m["file"], m["scale"])[0] @ m["frame"][:3, :3].T
            every.append(v if "shape" in m else v + m["frame"][:3, 3])
        if part["group"] == "servos" or part["id"] == "servo-30":
            return "45.4 × 24.8 × 39.6 mm with horns, from the SO-101 mesh"
        span = np.sort(np.ptp(np.vstack(every), axis=0))[::-1] if len(every) == 1 and "file" in part["meshes"][0] else np.ptp(np.vstack(every), axis=0)
        return " × ".join(f"{v:.0f}" if v >= 99.5 else f"{v:.1f}" for v in span) + " mm"

    parts = []
    for p in scene["items"]:
        entry = {k: p[k] for k in ("id", "name", "group", "number", "material", "mass", "source", "note")}
        entry.update(body=robot.index[p["body"]], item=number[p["id"]], size=size(p), apart=[round(float(v), 2) for v in apart[p["id"]]], approx=p["approx"], confirm=bool(p.get("confirm")),
                     meshes=[])
        for m in p["meshes"]:
            if "shape" in m:
                if ("shape", p["id"]) not in full:
                    v, f = m["shape"]
                    full["shape", p["id"]] = len(meshes)
                    meshes.append(pack(np.rint(np.asarray(v) / GRID).astype(np.int64), f))
                colour = [0.80, 0.62, 0.42] if p["group"] == "stand" else [0.78, 0.80, 0.83]
                entry["meshes"].append([full["shape", p["id"]], flat(np.eye(4)), colour])
            else:
                entry["meshes"].append([keys.index((m["file"], m["scale"])), flat(m["frame"]), m["colour"]])
        parts.append(entry)
    postures = []
    dims = dimensions(scene)
    for q in scene["postures"]:
        frames, base = bp.stands(robot, q)
        low, high = bp.extent(scene, q)
        postures.append(dict(id=q["id"], name=q["name"], note=q["note"], source=q["source"], cube=q.get("cube", False), q=[round(q["q"][j], 7) for j in robot.joints], base=flat(base),
                             low=[round(float(v), 2) for v in low], high=[round(float(v), 2) for v in high], size=[f"{v:.0f}" for v in high - low], dims=[round(float(v), 2) for v in world_points(scene, frames, base, dims)]))
    side, spot, turned = bp.cube()
    stands = bp.turn((0.0, 0.0, 1.0), np.radians(turned))
    stands[:3, 3] = [*spot, side / 2]
    meshes.append(pack(*[np.rint(a / k).astype(np.int64) for a, k in zip(bp.box([-side / 2] * 3, [side / 2] * 3), (GRID, 1))]))

    return dict(
        grid=GRID, within=DRAWN_WITHIN, inputs={name: bp.sha(name) for name in bp.INPUTS if name.endswith(".stl")}, grams=round(sum(b["grams"] for b in robot.bodies), 1),
        groups=[dict(id=g, name=n, note=w) for g, n, w in bp.GROUPS],
        bodies=[dict(name=b["name"], parent=b["parent"], frame=flat(b["frame"]), joint=robot.joints.index(b["joint"]) if b["joint"] else -1,
                     axis=[float(v) for v in b["axis"]] if b["joint"] else None) for b in robot.bodies],
        joints=robot.joints, postures=postures, dims=dims, parts=parts, meshes=meshes, cube=dict(mesh=len(meshes) - 1, frame=flat(stands)),
        cables=[dict({k: c[k] for k in ("id", "name", "number", "mass", "source", "note", "size")}, item=number[c["id"]], bodies=[robot.index[b] for b in c["bodies"]],
                     ends=[[round(float(v), 2) for v in e] for e in c["ends"]], out=[[round(float(v), 4) for v in o] for o in c["out"]]) for c in scene["cables"]],
        lead=dict(id="lead", item=number["lead"], name="The arm's lead", number="300 mm, 26 AWG", size="111 mm outside the trunk's frame, about 300 mm in all", mass="1.5 g, assumed",
                  source="spikes/mount_access/route.txt; WIRING.md, The arm's lead", note="The solid line is the computed route down to 38 mm over the trunk's origin. The dashed rest is only its direction.",
                  points=scene["lead"].tolist(), to=scene["lead_to"].tolist()),
        stop=[p.tolist() for p in scene["stop_run"]], links=[list(c) for c in bp.CONNECTIONS],
        bill=[{k: v for k, v in r.items()} for r in rows], sheets=sheets)


def make(jobs=None):
    """The page's data without the sheets, and what the sheets are drawn from."""
    scene = bp.build()
    keys = sorted({(m["file"], m["scale"]) for p in scene["items"] for m in p["meshes"] if "file" in m})
    with multiprocessing.Pool(jobs) as pool:
        light = pool.map(_lighter, sorted(keys, key=lambda k: -len(bp.mesh_mm(*k)[1])), chunksize=1)
        order = sorted(keys, key=lambda k: -len(bp.mesh_mm(*k)[1]))
        light = dict(zip(order, light))
        meshes = [pack(*light[k]) for k in keys]
        import bp_set

        sheets = bp_set.sheets(scene, {k: (v * GRID, f) for k, (v, f) in light.items()}, bill(scene), pool)
    return scene, keys, meshes, sheets


def read_page(path=PAGE):
    """The data inside the built page."""
    return json.loads(gzip.decompress(base64.b64decode(re.search(r'<script id="data"[^>]*>(.*?)</script>', path.read_text(encoding="utf-8"), re.S).group(1))))


def page(data):
    blob = base64.b64encode(gzip.compress(json.dumps(data, separators=(",", ":"), ensure_ascii=False).encode(), 9, mtime=0)).decode()
    template = (HERE / "template.html").read_text(encoding="utf-8")
    assert template.count("@DATA@") == 1
    return template.replace("@DATA@", blob)


def plain(data):
    """The page's data without meshes and sheets, which a different version of a library may shape a little differently."""
    return {k: v for k, v in data.items() if k not in ("meshes", "sheets")}


def check():
    """Problems of the committed page, sheets and list against the repository's models as they are now."""
    problems = []
    scene, stored = bp.build(), read_page()
    keys = sorted({(m["file"], m["scale"]) for p in scene["items"] for m in p["meshes"] if "file" in m})
    now = json.loads(json.dumps(describe(scene, [None] * len(keys), keys, []), ensure_ascii=False))      # shapes that are drawn here, such as the screws, are in it
    for key, value in plain(now).items():
        if stored.get(key) != value:
            wrong = [k for k in value if stored[key].get(k) != value[k]] if key == "inputs" else ""
            problems.append(f"the page's {key} differ from the repository's {', '.join(wrong)}".strip())
    if len(stored["meshes"]) == len(now["meshes"]):
        for key, mesh in zip(keys, stored["meshes"]):
            full, (v, f) = bp.mesh_mm(*key), unpack(mesh)
            worst = max(gap(samples(v, f, 400), surface(*full)), gap(samples(*full, 400), surface(v, f)))
            if worst > DRAWN_WITHIN + 0.02:
                problems.append(f"the page draws {key[0]} {worst:.2f} mm off")
    else:
        problems.append("the page has other meshes")
    import bp_set

    if b"Drawn from\0" + bp_set.drawn_from(scene).encode() not in LOOK.read_bytes():
        problems.append("docs/so_duck.png, the README's picture, was drawn from other parts")
    if LIST.read_text(encoding="utf-8") != list_csv(bill(scene)):
        problems.append("parts.csv is not the scene's parts list")
    files = sorted(SHEETS.glob("*.svg"))
    if [f.read_text(encoding="utf-8") for f in files] != [s["svg"] for s in stored["sheets"]]:
        problems.append("the sheets in sheets/ are not those of the page")
    if re.sub(r'(<script id="data"[^>]*>).*?(</script>)', r"\1@DATA@\2", PAGE.read_text(encoding="utf-8"), flags=re.S) != (HERE / "template.html").read_text(encoding="utf-8"):
        problems.append("blueprint.html is not template.html with its data")
    return problems


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--page", action="store_true", help="only put the stored data into a changed template.html")
    args = parser.parse_args()
    if args.check:
        problems = check()
        print("\n".join(problems) or "The blueprint is what the repository's models give.")
        if problems:
            print("Run python blueprint/build.py and look at the result.")
        return 1 if problems else 0
    if args.page:
        PAGE.write_text(page(read_page()), encoding="utf-8", newline="\n")
        return 0
    scene, keys, meshes, sheets = make()
    data = describe(scene, meshes, keys, sheets)
    PAGE.write_text(page(data), encoding="utf-8", newline="\n")
    LIST.write_text(list_csv(data["bill"]), encoding="utf-8", newline="\n")
    SHEETS.mkdir(exist_ok=True)
    for old in SHEETS.glob("*.svg"):
        old.unlink()
    for s in sheets:
        (SHEETS / s["file"]).write_text(s["svg"], encoding="utf-8", newline="\n")
    import bp_set

    LOOK.write_bytes(bp_set.look(scene))
    triangles = sum(len(base64.b64decode(m["f"])) // 6 for m in data["meshes"])
    print(f"{len(data['parts'])} parts, {len(data['bill'])} rows in the parts list, {triangles:,} triangles in {len(data['meshes'])} meshes, "
          f"{PAGE.stat().st_size / 1e6:.1f} MB, {len(sheets)} sheets")
    return 0


if __name__ == "__main__":
    sys.exit(main())
