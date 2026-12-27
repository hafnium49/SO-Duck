"""Write the printable parts, the stock meshes and the model.

    python hollow/cad/build_parts.py           # write hollow/parts/ and hollow/robot.xml
    python hollow/cad/build_parts.py --stock   # write only hollow/parts/stock/, the meshes the model needs besides the three parts
    python hollow/cad/build_parts.py --check   # exit 1 unless the committed STEP files are what parts.py draws
    python hollow/cad/build_parts.py --orientations   # overhang area of each part for the six ways to lay it on the bed

One part to print is a stock one, Rotation_Pitch_SO101: its STL here is the SO-101's own part, in its model body's frame,
which the print project prints solid in places (params.LINK_ZONES_MM).

hollow/parts/stock/ holds the stock SO-101 links and the servos as the model places them.
It is derived from cad/donors/ and is not committed.

Run from the repository root. STEP and STL are in millimetres, in the frame of the model
body that carries the part. A STEP file carries the time it was written, so --check
compares volume, bounding box and sampled surfaces.
"""

import argparse
import sys
import tempfile
from pathlib import Path

import cadquery as cq
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent), str(HERE.parents[1] / "coverage"), str(HERE.parents[1] / "crosswise")]

import assemble  # noqa: E402
import params  # noqa: E402
import parts  # noqa: E402
import stock  # noqa: E402

OUT = HERE.parent / "parts"
# Relative linear deflection and angular tolerance for the original stock meshes.
MESH_TOLERANCE = (0.05, 0.2)
PRINT_DEFLECTION_MM = 0.016
# The two printed parts that go onto the Duck's own trunk, by mesh and file name.
BRACKETS = {name: lambda side=side: parts.trunk_bracket(side) for name, side in zip(assemble.BRACKETS, (1, -1))}
# Geom name of each custom part: the function that draws it, its model body, its servo.
CUSTOM = {
    "shoulder_mount": (parts.neck_mount, "upper_mount", "shoulder_yaw_case"),
    "forearm_roll_link": (parts.forearm_link, "forearm_pitch_linkage", "forearm_roll_case"),
    "wrist_flex_link": (parts.wrist_link, "forearm_roll_linkage", "wrist_flex_case"),
}
# Stock parts printed anew, solid in places: their mesh in stock.py and the model body that carries them.
REPRINTED = {"Rotation_Pitch_SO101": ("shoulder_pitch_link", "shoulder_yaw_linkage")}


def reprinted(name):
    """A stock part in its model body's frame, millimetres, as a solid."""
    return stock.moved(params.donor(name), stock.placement(REPRINTED[name][0]))


def servo_frames():
    """Each servo in its body's frame, with the two that move with the chosen lengths."""
    frames = {name: stock.placement(name) for name in stock.SERVOS}
    frames["forearm_roll_case"] = parts.roll_servo_frame()
    frames["wrist_flex_case"] = parts.wrist_servo_frame()
    return frames


def measure(solid):
    box = solid.BoundingBox()
    return solid.Volume(), np.array([box.xmin, box.ymin, box.zmin, box.xmax, box.ymax, box.zmax])


def _same(drawn, stored):
    return abs(drawn[0] - stored[0]) < 1.0 and np.abs(drawn[1] - stored[1]).max() < 0.01  # 0.001 cm3, 0.01 mm


def _holds(step, solid):
    """Whether a STEP file holds this solid: same volume and box, and surfaces within 0.05 mm, as check() asks."""
    stored = cq.importers.importStep(str(step)).val()
    if not _same(measure(solid), measure(stored)):
        return False
    return surface_gap_mm(stock.tessellate(solid, 0.01, 0.1), stock.tessellate(stored, 0.01, 0.1)) < 0.05


def masses(solids):
    """Body name to (kg, centre m): each part as printed (params.part_grams), 55 g per servo, stock link inertials.

    A printed part's centre is that of the slicer's plastic (params.part_centre_mm).
    """
    frames = servo_frames()
    servo_centre = stock.servo_mesh().center_mass
    out = {}
    for body, entries in assemble.PRESENT_MASSES.items():
        entries = [(mass, np.array(centre)) for mass, centre in entries]
        for geom, (_, carrier, servo) in CUSTOM.items():
            if carrier == body:
                solid = solids[geom]
                name = assemble.CUSTOM[geom]
                entries = [
                    (params.part_grams(name, solid) / 1000, params.part_centre_mm(name, solid) / 1000),
                    (params.SERVO_KG, (frames[servo] @ np.r_[servo_centre, 1.0])[:3] / 1000),
                ]
        for name, (_, carrier) in REPRINTED.items():
            if carrier == body:  # what its solid places add to the stock part, which the link's inertial holds already
                grams, centre = params.REPRINT_ADDS[name]
                entries.append((grams / 1000, np.array(centre) / 1000))
        total = sum(mass for mass, _ in entries)
        out[body] = (total, sum(mass * centre for mass, centre in entries) / total)
    return out


def write_stock(out=OUT):
    """The stock links and the servos, in their body frames, as the model's meshes."""
    (out / "stock").mkdir(parents=True, exist_ok=True)
    for name, donor in stock.STOCK.items():
        link = stock.tessellate(params.donor(donor), *MESH_TOLERANCE)
        link.apply_transform(stock.placement(name))
        link.export(out / "stock" / f"{name}.stl")
    for name, frame in servo_frames().items():
        servo = stock.servo_mesh(name != "wrist_roll_case").copy()
        servo.apply_transform(frame)
        servo.export(out / "stock" / f"{name}.stl")


def print_mesh(solid):
    """Mesh in absolute millimetres. Relative deflection lets long edges exceed the print budget."""
    import trimesh
    from OCP.BRepTools import BRepTools

    BRepTools.Clean_s(solid.wrapped)
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "part.stl"
        if not solid.exportStl(str(path), PRINT_DEFLECTION_MM, 0.2, relative=False):
            raise ValueError("could not export printable STL")
        mesh = trimesh.load(path)
    # Close near-duplicate seams in the donor solids as in stock.tessellate.
    mesh.merge_vertices(digits_vertex=4)
    mesh.update_faces(mesh.nondegenerate_faces())
    if not mesh.is_volume:
        raise ValueError("print mesh must enclose a consistently oriented volume")
    return mesh


def write(out=OUT, model=True):
    solids = {geom: draw() for geom, (draw, _, _) in CUSTOM.items()}
    brackets = {name: draw() for name, draw in BRACKETS.items()}
    out.mkdir(parents=True, exist_ok=True)
    for name, solid in {**{assemble.CUSTOM[geom]: solid for geom, solid in solids.items()}, **brackets}.items():
        step = out / f"{name}.step"
        # A STEP file carries the time it was written. One that already holds this solid is kept.
        if not (step.exists() and _holds(step, solid)):
            cq.exporters.export(cq.Workplane("XY").add(solid), str(step))
        print_mesh(solid).export(out / f"{name}.stl")
    for name in REPRINTED:
        solid, step = reprinted(name), out / f"{name}.step"
        if not (step.exists() and _holds(step, solid)):
            cq.exporters.export(cq.Workplane("XY").add(solid), str(step))
        print_mesh(solid).export(out / f"{name}.stl")
    write_stock(out)
    if model:
        frames = params.joint_frames(params.FOREARM_SHORTEN, params.WRIST_SIDE_SHORTEN, params.WRIST_AXIAL_SHORTEN)
        assemble.write_model(HERE.parent / "robot.xml", frames, masses(solids), assemble.built_meshes(), params.RANGES_DEG, neck_servo=False,
                             on_trunk=[(params.bracket_grams(solid) / 1000, np.array(solid.Center().toTuple()) / 1000, name) for name, solid in brackets.items()])
    return solids


UP = {"+x": (1, 0, 0), "-x": (-1, 0, 0), "+y": (0, 1, 0), "-y": (0, -1, 0), "+z": (0, 0, 1), "-z": (0, 0, -1)}


def orientations(name):
    """For each body axis pointing up: overhang area steeper than 45 degrees, area on the bed (cm2), print height (mm)."""
    import trimesh

    mesh = trimesh.load(OUT / f"{name}.stl")
    out = {}
    for label, up in UP.items():
        up = np.array(up, dtype=float)
        height = mesh.triangles_center @ up
        down = mesh.face_normals @ -up > np.cos(np.radians(45))
        bed = down & (height < height.min() + 0.3)
        out[label] = (float(mesh.area_faces[down & ~bed].sum() / 100), float(mesh.area_faces[bed].sum() / 100), float(np.ptp(mesh.vertices @ up)))
    return out


def surface_gap_mm(a, b, samples=20000):
    """The largest distance from sample points on either mesh to the other mesh's surface."""
    import trimesh

    gap = 0.0
    for one, other in ((a, b), (b, a)):
        points = np.asarray(trimesh.sample.sample_surface(one, samples, seed=0)[0])
        gap = max(gap, float(trimesh.proximity.closest_point(other, points)[1].max()))
    return gap


def check():
    """Whether the committed STEP and STL of each part are what parts.py draws.

    Volume and bounding box alone would miss a hole moved by a millimetre, so the surfaces
    are compared as well: no point of one may lie further than 0.05 mm from the other.
    """
    import trimesh

    good = True
    for name, draw in {**{assemble.CUSTOM[geom]: draw for geom, (draw, _, _) in CUSTOM.items()}, **BRACKETS}.items():
        solid = draw()
        step = cq.importers.importStep(str(OUT / f"{name}.step")).val()
        sizes = measure(solid), measure(step)  # before any mesh exists: a meshed shape reports the mesh's box
        # Comparing two coarse exports can hide the same chord error in both.
        reference = stock.tessellate(step, 0.01, 0.08)
        stored = trimesh.load(OUT / f"{name}.stl")
        gaps = (
            surface_gap_mm(stock.tessellate(solid, 0.01, 0.08), reference),
            surface_gap_mm(print_mesh(solid), stored),
            surface_gap_mm(stored, reference),
        )
        same = stored.is_volume and _same(*sizes) and max(gaps) < 0.05
        print(f"{name}: {sizes[0][0] / 1000:.3f} cm3 drawn, {sizes[1][0] / 1000:.3f} cm3 stored, surfaces within {gaps[0]:.3f} mm (STEP), {gaps[1]:.3f} mm (STL), {gaps[2]:.3f} mm (STL to STEP): {'same' if same else 'DIFFERENT'}")
        good &= same
    for name in REPRINTED:
        stored = trimesh.load(OUT / f"{name}.stl")
        gap = surface_gap_mm(stock.tessellate(reprinted(name), 0.01, 0.08), stored)
        print(f"{name}: the stock part, surfaces within {gap:.3f} mm (STL): {'same' if gap < 0.05 and stored.is_volume else 'DIFFERENT'}")
        good &= gap < 0.05 and stored.is_volume
    return good


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--stock", action="store_true")
    parser.add_argument("--orientations", action="store_true")
    args = parser.parse_args()
    if args.check:
        sys.exit(0 if check() else 1)
    if args.orientations:
        for name in assemble.CUSTOM.values():
            print(name)
            for label, (overhang, bed, height) in sorted(orientations(name).items(), key=lambda item: item[1][0]):
                print(f"  {label} up: {overhang:.1f} cm2 of overhang, {bed:.1f} cm2 on the bed, {height:.0f} mm tall")
        return
    if args.stock:
        write_stock()
        print("Wrote hollow/parts/stock/")
        return
    solids = write()
    for geom, solid in solids.items():
        box = solid.BoundingBox()
        print(f"{assemble.CUSTOM[geom]}: {params.part_grams(assemble.CUSTOM[geom], solid):.1f} g, {box.xlen:.0f} x {box.ylen:.0f} x {box.zlen:.0f} mm")
    print("Wrote hollow/parts/ and hollow/robot.xml")


if __name__ == "__main__":
    main()
