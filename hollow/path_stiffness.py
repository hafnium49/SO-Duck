"""Which model of the printed skin do the slicer's own paths bear out? The record is LINK_STIFFNESS.md.

    python hollow/path_stiffness.py            # both links on 1 mm cubes, about 10 minutes; writes path_stiffness.txt
    python hollow/path_stiffness.py --against 96ac6f1 --cubes 0.75  # the forearm beside an earlier one, on finer cubes; writes path_stiffness_0.75_against.txt

stiffness.py can give a part a skin as thick as its walls on every face, or count the
perimeters and the solid end layers apart. This takes the plastic from where PrusaSlicer puts
it. Every extrusion of a part's G-code is cut into short pieces, spread over its width and
height, and added to the cube it falls in. Perimeters and solid layers count with the modulus
of solid PLA by the share of the cube they fill. Sparse infill counts by the square law that
stiffness.py uses, since its bending within a cell is far below the grid. The same clamps,
loads and solver then give the same two figures. Simulation only.
"""

import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

import seat_slices
import stiffness as s
from stiffness import params, parts, stock

EARLIER = {"walls": 2, "caps": 2, "infill": 0.15, "up": "+y"}  # 17-caps2 of LINK_PROFILES.md, the best print of the forearm before
STEP_MM = 0.15  # length of the pieces
ACROSS, UP = (-0.4, -0.2, 0.0, 0.2, 0.4), (-0.25, 0.25)  # places over the width and the height of a road, in shares of each


def roads(gcode):
    """Every extrusion but supports and brim: x, y at both ends, z of its middle, mm3, width, height, and whether it is sparse infill."""
    area = np.pi * (1.75 / 2) ** 2
    x = y = z = e = 0.0
    kind, width, height, out = "", params.LINE_MM, params.LAYER_MM, []
    for line in Path(gcode).read_text(encoding="utf-8").splitlines():
        if line.startswith(";TYPE:"):
            kind = line[6:]
        elif line.startswith(";WIDTH:"):
            width = float(line[7:])
        elif line.startswith(";HEIGHT:"):
            height = float(line[8:])
        elif line.startswith("G92 E"):
            e = float(line.split()[1][1:])
        elif line.startswith("G1 "):
            to = {f[0]: float(f[1:]) for f in line.split(";")[0].split()[1:] if f[0] in "XYZE"}
            z = to.get("Z", z)
            x1, y1, e1 = to.get("X", x), to.get("Y", y), to.get("E", e)
            if (x1, y1) != (x, y) and e1 > e and "upport" not in kind and kind not in ("Skirt/Brim", "Custom"):
                out.append((x, y, x1, y1, z - height / 2, (e1 - e) * area, width, height, kind == "Internal infill"))
            x, y, e = x1, y1, e1
    return np.array(out, float)


class Paths(s.Voxels):
    """stiffness.Voxels with the plastic taken from the slicer's paths."""

    def __init__(self, mesh, y_up, profile, h=s.ELEMENT_MM):
        with tempfile.TemporaryDirectory() as directory:
            model, gcode = Path(directory) / "part.stl", Path(directory) / "part.gcode"
            turned = mesh.copy()
            angle, axis = (np.pi / 2, [1, 0, 0]) if y_up else (-np.pi / 2, [0, 1, 0])
            turn = trimesh.transformations.rotation_matrix(angle, axis)
            turned.apply_transform(turn)
            turned.apply_translation(-turned.bounds[0] + [32, 32, 0])
            turned.export(model)
            subprocess.run(seat_slices.command("prusa-slicer", model, gcode, profile["walls"], 100 * profile["infill"], profile["caps"], params.LINE_MM),
                           check=True, stdout=subprocess.DEVNULL)
            road = roads(gcode)
        self.grams = float(road[:, 5].sum()) * params.DENSITY * 1e-6
        length = np.hypot(road[:, 2] - road[:, 0], road[:, 3] - road[:, 1])
        pieces = np.maximum(1, np.ceil(length / STEP_MM)).astype(int)
        at = np.repeat(np.arange(len(road)), pieces)
        share = (np.arange(len(at)) - np.repeat(np.cumsum(pieces) - pieces, pieces) + 0.5) / pieces[at]
        way = (road[:, 2:4] - road[:, :2]) / np.maximum(length, 1e-9)[:, None]
        middle = road[at, :2] + share[:, None] * (road[at, 2:4] - road[at, :2])
        bed = np.array([100, 100, turned.extents[2] / 2])
        low = np.floor(mesh.bounds[0] - 2 * h)
        count = np.ceil((mesh.bounds[1] + 2 * h - low) / h).astype(int)
        filled, stiff = np.zeros(count.prod()), np.zeros(count.prod())
        volume = road[at, 5] / pieces[at] / (len(ACROSS) * len(UP))
        sparse = road[at, 8] > 0
        for a in ACROSS:
            for b in UP:
                side = np.c_[-way[at, 1], way[at, 0]] * (a * road[at, 6])[:, None]
                points = np.c_[middle + side, road[at, 4] + b * road[at, 7]] - bed
                cells = np.floor((mesh.bounds.mean(axis=0) + points @ turn[:3, :3] - low) / h).astype(int)
                flat = np.ravel_multi_index(cells.T, count)
                filled += np.bincount(flat, volume, len(filled))
                stiff += np.bincount(flat, volume * np.where(sparse, profile["infill"], 1.0), len(stiff))
        filled, stiff = filled.reshape(count) / h**3, np.minimum(stiff.reshape(count) / h**3, 1)
        active = filled > 0.02
        label, pieces = s.ndimage.label(active)
        active = label == 1 + int(np.argmax(s.ndimage.sum(active, label, range(1, pieces + 1))))
        cells = np.argwhere(active)
        stride = np.array([1, count[0] + 1, (count[0] + 1) * (count[1] + 1)])
        used, where = np.unique((cells[:, None, :] + s.CORNERS[None]) @ stride, return_inverse=True)
        k, j, i = used // stride[2], (used % stride[2]) // stride[1], used % stride[1]
        self.nodes = low + h * np.c_[i, j, k]
        self.assemble((3 * where.reshape(-1, 8)[:, :, None] + np.arange(3)).reshape(-1, 24), s.E_PLASTIC_MPA * np.maximum(stiff[active], 1e-3), h)


def earlier_forearm(revision):
    """The forearm link of an earlier commit."""
    with tempfile.TemporaryDirectory() as directory:
        step = Path(directory) / "forearm.step"
        step.write_bytes(subprocess.run(["git", "show", f"{revision}:hollow/parts/elbow_to_forearm_roll.step"], cwd=s.HERE, check=True, capture_output=True).stdout)
        return cq.importers.importStep(str(step)).val()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--cubes", type=float, default=s.ELEMENT_MM, help="edge of the cubes, mm")
    parser.add_argument("--against", metavar="COMMIT", help="only the forearm, beside that of an earlier commit")
    args = parser.parse_args()
    size = ("" if args.cubes == s.ELEMENT_MM else f"_{args.cubes:g}") + ("_against" if args.against else "")
    out, lines = Path(__file__).with_name(f"path_stiffness{size}.txt"), []

    def say(text):
        print(text, flush=True)
        lines.append(text)

    say(f"The links by three models of the printed skin, {args.cubes:g} mm cubes, the settings of params.PRINT_PROFILE"
        + (f", that of {args.against} those of EARLIER" if args.against else "") + ". Simulation.")
    say("| Part | Skin | Worst seat rotation, deg/Nm | Tool, mm |")
    say("| --- | --- | ---: | ---: |")
    grams = {}
    todo = []
    for name, kind, solid, clamped, seat, load in s.cases(s.robot_model()):
        if kind == "stock" or name == "neck_socket_mount" or (args.against and name != "elbow_to_forearm_roll"):
            continue
        todo.append((name, solid, params.PRINT_PROFILE[name], clamped, seat, load))
        if args.against:
            todo.append((f"{name} of {args.against}", earlier_forearm(args.against), EARLIER, clamped, seat, load))
    for name, solid, profile, clamped, seat, load in todo:

        def from_paths(mesh, wall, infill):
            body = Paths(stock.tessellate(solid, 0.01, 0.1), profile["up"] == "+y", profile, args.cubes)
            grams[name] = body.grams
            return body

        def cubes(mesh, wall, infill, layers=None):
            return s.Voxels(mesh, wall, infill, args.cubes, layers)

        settings = (profile["walls"] * params.LINE_MM, profile["infill"])
        layers = ("xyz".index(profile["up"][1]), profile["caps"] * params.LAYER_MM)
        for skin, extra in (("as thick as the walls on every face", {"grid": cubes}), ("perimeters and end layers apart", {"grid": cubes, "layers": layers}), ("the slicer's paths", {"grid": from_paths})):
            _, worst, tool = s.measure(solid, clamped, seat, load, *settings, **extra)
            say(f"| {name} | {skin} | {worst:.3f} | {tool:.3f} |")
    say("")
    say("Sliced mass: " + ", ".join(f"{name} {value:.2f} g" for name, value in grams.items()))
    out.write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    sys.exit(main())
