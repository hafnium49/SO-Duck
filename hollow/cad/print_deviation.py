"""Check print mesh vertices and midpoints against STEP geometry in millimetres.

    python hollow/cad/print_deviation.py

This supplements the bidirectional random samples in build_parts.py --check.
"""
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh
import vtk
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray

import build_parts as build


def distances(points, reference):
    """Find the nearest triangle on the fine reference for each point."""
    data = vtk.vtkPolyData()
    vertices = vtk.vtkPoints()
    vertices.SetData(numpy_to_vtk(reference.vertices, deep=True))
    data.SetPoints(vertices)
    triangles = vtk.vtkCellArray()
    triangles.SetData(3, numpy_to_vtkIdTypeArray(reference.faces.ravel(), deep=True))
    data.SetPolys(triangles)
    locator = vtk.vtkStaticCellLocator()
    locator.SetDataSet(data)
    locator.BuildLocator()

    nearest = [0., 0., 0.]
    cell, sub, squared = vtk.reference(0), vtk.reference(0), vtk.reference(0.)
    values = np.empty(len(points))
    for i, point in enumerate(points):
        locator.FindClosestPoint(point, nearest, cell, sub, squared)
        values[i] = squared.get()
    return np.sqrt(values)


def check(directory: Path = build.OUT):
    passed = True
    for geom in build.CUSTOM:
        name = build.assemble.CUSTOM[geom]
        solid = cq.importers.importStep(str(directory / (name + ".step"))).val()
        reference = build.stock.tessellate(solid, .005, .05)
        mesh = trimesh.load(directory / (name + ".stl"))
        points = np.vstack([mesh.triangles_center, mesh.vertices[mesh.edges_unique].mean(1), mesh.vertices])
        gaps = distances(points, reference)
        index = np.argmax(gaps)
        point = points[index]
        # A point inside the solid has zero distance to its volume. Use the boundary.
        shell, = solid.Shells()
        query = BRepExtrema_DistShapeShape(cq.Vertex.makeVertex(*point).wrapped, shell.wrapped)
        if not query.IsDone():
            raise ValueError(f"distance to {name} failed")
        exact = query.Value()
        print(f"{name} {len(points)} points, largest mesh gap {gaps[index]:.6f} mm, "
              f"STEP at that point {exact:.6f} mm at {point.round(5)}")
        passed &= bool(np.isfinite(gaps).all() and gaps[index] < .05 and exact < .05 and mesh.is_volume)
    return passed


if __name__ == "__main__":
    raise SystemExit(0 if check() else 1)
