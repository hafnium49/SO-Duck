"""A coarse preview must not set the resolution of the subsequent print."""
import cadquery as cq
import numpy as np

import build_parts
import stock


def test_long_edge_uses_absolute_deflection_after_preview():
    cylinder = cq.Solid.makeCylinder(80., 20.)
    stock.tessellate(cylinder, *build_parts.MESH_TOLERANCE)
    mesh = build_parts.print_mesh(cylinder)
    assert mesh.is_volume
    midpoints = mesh.vertices[mesh.edges_unique].mean(axis=1)
    side = midpoints[np.isclose(midpoints[:, 2], 10.), :2]
    assert len(side)
    assert np.max(np.abs(np.linalg.norm(side, axis=1) - 80.)) < .05
