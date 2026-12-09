"""The floor template for the study's stance (DESIGN 7.9; BUILD_PLAN section 6; BRINGUP.md stage 4).

    python hollow/template/floor_template.py      # writes floor_template.svg and floor_template.txt here

The study's 85 covered targets and its pickup assume the soles exactly where the study put them: the
stance of study/pose_test.py (legs.sagittal_q(-0.40, 1.25, yaw 10 deg), feet 184 mm apart and turned out
10 deg each, trunk and soles level), and the 20 mm cube at hollow/cad/params.py's CUBE_XY_MM, turned as
the viewer's pickup clip stores it (read by spikes/accuracy/pickup.py into pickup.json). The accuracy budget's figures hold for soles
placed to 1 mm and 0.5 deg on a one-piece template (DESIGN 7.6).

The sheet is drawn at full size, in millimetres, for A3 paper (297 x 420 mm), portrait, the robot facing
the top edge. The layout needs 255 x 240 mm, more than A4 takes in one piece.
- Each foot's outline: the whole of legs/sole.stl, the study's own sole, seen from above, placed by the
  study's leg kinematics (as legs.leg_fk). Inside it, dashed, the flat face the study counts as contact.
- Each foot's long axis, its toe, and a cross at its anchor (study/pose_test.py's ANCHOR).
- The cube's square, its centre marked.
- The centreline and the origin of the study's floor frame, pose_test.ANCHOR's frame: the leg model's trunk
  frame moved down to the floor. The anchors and the cube are given in it.
- Two 100 mm scale bars, one each way, to check the print: printed at 100 %, each measures 100.0 mm.

floor_template.txt gives the same places as coordinates, to draw the template by hand at full size.

Print at 100 % ("actual size", no fit to page) and measure both bars before use.
"""

import math
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path[:0] = [str(REPO / "legs"), str(REPO / "hollow" / "cad"), str(REPO / "study")]
import legs  # noqa: E402
import params  # noqa: E402
import pose_test  # noqa: E402

STUDY_Q = pose_test.REF                                      # the study's leg angles
CUBE_SIDE_MM = 20.0
CUBE_TURN_DEG = -2.7897999410114243                          # the cube's stored placement (spikes/accuracy/pickup.json)
PAGE = (297.0, 420.0)                                        # A3 portrait, mm
OUT = HERE / "floor_template.svg"
TEXT = HERE / "floor_template.txt"


def sole_outlines():
    """In the sole geom's frame (m): the whole sole's footprint seen from above, and its flat contact face.

    Both are convex hulls. The footprint's hull is within 0.4 % of the area the sole's triangles cover
    in plan, so the hull is its outline; the contact face is the study's own (legs.read_sole).
    """
    records = np.frombuffer((REPO / "legs" / "sole.stl").read_bytes(), offset=84,
                            dtype=[("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    points = records["v"].reshape(-1, 3).astype(float)
    bottom = points[:, 2].min()
    def hull(p):                                         # anticlockwise, from the vertex furthest back, then right
        v = ConvexHull(p[:, :2]).vertices
        return p[np.roll(v, -int(np.lexsort((p[v, 1], p[v, 0]))[0]))]

    footprint = hull(points)
    footprint[:, 2] = bottom
    return footprint, hull(legs.SOLE)


def axes(xy):
    """Area centroid and long axis of a closed polygon (mm)."""
    x, y = xy[:, 0], xy[:, 1]
    xn, yn = np.roll(x, -1), np.roll(y, -1)
    cross = x * yn - xn * y
    area = cross.sum() / 2
    cx = ((x + xn) * cross).sum() / (6 * area)
    cy = ((y + yn) * cross).sum() / (6 * area)
    u, v = x - cx, y - cy
    un, vn = np.roll(u, -1), np.roll(v, -1)
    c = u * vn - un * v
    ixx = ((v * v + v * vn + vn * vn) * c).sum() / 12        # second moments about the centroid
    iyy = ((u * u + u * un + un * un) * c).sum() / 12
    ixy = ((u * vn + 2 * u * v + 2 * un * vn + un * v) * c).sum() / 24
    w, vecs = np.linalg.eigh(np.array([[iyy, ixy], [ixy, ixx]]))
    axis = vecs[:, int(np.argmax(w))]
    return np.array([cx, cy]), axis if axis[0] > 0 else -axis, abs(area)


def placed():
    """Each sole on the floor (mm, the study's frame: x forward, y left): footprint, contact face, anchor, centroid, axis."""
    footprint, contact = sole_outlines()
    out = []
    for k, (side, q) in enumerate(zip(legs.SIDES, STUDY_Q)):
        steps, _, _, geom, site = legs.specs(side)
        trans = np.eye(4)
        for step, angle in zip(steps, q):
            trans = trans @ step
            c, s = math.cos(angle), math.sin(angle)
            trans[:3, :3] = trans[:3, :3] @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        T = trans @ geom
        face = legs.point(T, contact) * 1000
        flat = np.ptp(face[:, 2])
        if flat > 0.5:
            raise RuntimeError(f"{side} sole is not level in the study's stance ({flat:.2f} mm)")
        anchor = 1000 * pose_test.ANCHOR[k][:2, 3]
        mine = 1000 * (trans @ site)[:2, 3]
        if np.linalg.norm(anchor - mine) > 0.01:
            raise RuntimeError(f"{side} sole's anchor differs from study/pose_test.py's by {np.linalg.norm(anchor - mine):.3f} mm")
        outline = legs.point(T, footprint)[:, :2] * 1000
        centre, axis, area = axes(outline)
        out.append({"side": side, "outline": outline, "contact": face[:, :2], "anchor": anchor,
                    "centre": centre, "axis": axis, "area": area})
    return out


def svg(soles):
    w, h = PAGE
    origin = np.array([w / 2, 300.0])                    # where the study's (0, 0) falls on the sheet, mm

    def page(p):                                         # study (x forward, y left) -> sheet (right, down)
        p = np.asarray(p, float)
        return np.array([origin[0] - p[..., 1], origin[1] - p[..., 0]]).T if p.ndim > 1 else \
            np.array([origin[0] - p[1], origin[1] - p[0]])

    def poly(points, **attrs):
        pts = " ".join(f"{x:.3f},{y:.3f}" for x, y in page(points))
        return f'<polygon points="{pts}" {" ".join(f"{k}={chr(34)}{v}{chr(34)}" for k, v in attrs.items())}/>'

    def line(a, b, **attrs):
        (x1, y1), (x2, y2) = page(a), page(b)
        return (f'<line x1="{x1:.3f}" y1="{y1:.3f}" x2="{x2:.3f}" y2="{y2:.3f}" '
                + " ".join(f'{k}="{v}"' for k, v in attrs.items()) + "/>")

    def text(p, s, size=4.0, anchor="middle"):
        x, y = page(p)
        return f'<text x="{x:.3f}" y="{y:.3f}" font-size="{size}" text-anchor="{anchor}" font-family="sans-serif">{s}</text>'

    parts = []
    for sole in soles:
        centre, axis = sole["centre"], sole["axis"]
        parts.append(poly(sole["outline"], fill="none", stroke="black", **{"stroke-width": "0.35"}))
        parts.append(poly(sole["contact"], fill="none", stroke="black", **{"stroke-width": "0.15", "stroke-dasharray": "1.5,1"}))
        along = (sole["outline"] - centre) @ axis
        parts.append(line(centre + axis * (along.min() - 6), centre + axis * (along.max() + 6), stroke="black",
                          **{"stroke-width": "0.15", "stroke-dasharray": "3,1.5"}))
        normal = np.array([-axis[1], axis[0]])
        anchor = sole["anchor"]
        parts.append(line(anchor - axis * 3, anchor + axis * 3, stroke="black", **{"stroke-width": "0.2"}))
        parts.append(line(anchor - normal * 3, anchor + normal * 3, stroke="black", **{"stroke-width": "0.2"}))
        tip = centre + axis * (along.max() + 10)
        parts.append(text(tip + axis * 3, "toe", 3.5))
        parts.append(text(centre + axis * (along.min() - 10), f"{sole['side']} foot", 4.0))
    cube = np.array(params.CUBE_XY_MM)
    turn = math.radians(CUBE_TURN_DEG)
    R = np.array([[math.cos(turn), -math.sin(turn)], [math.sin(turn), math.cos(turn)]])
    corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * CUBE_SIDE_MM / 2 @ R.T + cube
    parts.append(poly(corners, fill="none", stroke="black", **{"stroke-width": "0.3"}))
    parts.append(line(cube - (3, 0), cube + (3, 0), stroke="black", **{"stroke-width": "0.15"}))
    parts.append(line(cube - (0, 3), cube + (0, 3), stroke="black", **{"stroke-width": "0.15"}))
    parts.append(text(cube + (CUBE_SIDE_MM / 2 + 4, 0), "cube, 20 mm", 4.0))
    parts.append(line((-80, 0), (230, 0), stroke="grey", **{"stroke-width": "0.15", "stroke-dasharray": "4,2"}))
    parts.append(line((0, -6), (0, 6), stroke="grey", **{"stroke-width": "0.15"}))
    parts.append(text((-6, -4), "origin of the study's frame", 3.0, "start"))
    parts.append(text((235, 0), "forward", 4.0))
    # scale bars
    x0, y0 = 20.0, h - 25.0
    parts.append(f'<line x1="{x0}" y1="{y0}" x2="{x0 + 100}" y2="{y0}" stroke="black" stroke-width="0.4"/>')
    for k in range(11):
        tick = 3 if k % 5 == 0 else 1.5
        parts.append(f'<line x1="{x0 + 10 * k}" y1="{y0}" x2="{x0 + 10 * k}" y2="{y0 - tick}" stroke="black" stroke-width="0.2"/>')
    parts.append(f'<text x="{x0 + 50}" y="{y0 + 5}" font-size="3.5" text-anchor="middle" font-family="sans-serif">100 mm</text>')
    x1, y1 = w - 20.0, 170.0
    parts.append(f'<line x1="{x1}" y1="{y1}" x2="{x1}" y2="{y1 - 100}" stroke="black" stroke-width="0.4"/>')
    for k in range(11):
        tick = 3 if k % 5 == 0 else 1.5
        parts.append(f'<line x1="{x1}" y1="{y1 - 10 * k}" x2="{x1 - tick}" y2="{y1 - 10 * k}" stroke="black" stroke-width="0.2"/>')
    parts.append(f'<text x="{x1 - 4}" y="{y1 - 50}" font-size="3.5" text-anchor="end" font-family="sans-serif">100 mm</text>')
    notes = ["SO-Duck floor template: the study's stance (DESIGN 7.6, 7.9). Full size, A3 portrait.",
             "Print at 100 % (actual size, no fit to page). Both bars must measure 100.0 mm.",
             "Set each sole on its outline to 1 mm and 0.5 deg; the robot faces the top edge.",
             "The cross in each foot is its anchor; the dashed strip is the flat face the study counts as contact.",
             "The cube's square is the stored pickup's place; the cube sits inside it, as turned.",
             "Generated by hollow/template/floor_template.py; floor_template.txt has the coordinates."]
    for k, note in enumerate(notes):
        parts.append(f'<text x="15" y="{15 + 5.5 * k}" font-size="3.5" font-family="sans-serif">{note}</text>')
    body = "\n  ".join(parts)
    return (f'<?xml version="1.0" encoding="UTF-8"?>\n'
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}mm" height="{h}mm" viewBox="0 0 {w} {h}">\n'
            f'  <rect x="0" y="0" width="{w}" height="{h}" fill="white"/>\n  {body}\n</svg>\n')


def box(sole):
    """The footprint's rectangle along its own axes: corners (mm), length, width and how far the outline's
    corners are rounded off it."""
    centre, axis = sole["centre"], sole["axis"]
    normal = np.array([-axis[1], axis[0]])
    along = (sole["outline"] - centre) @ axis
    across = (sole["outline"] - centre) @ normal
    corners = np.array([centre + axis * a + normal * b for a, b in
                        ((along.max(), across.max()), (along.max(), across.min()),
                         (along.min(), across.min()), (along.min(), across.max()))])
    rounded = max(np.min(np.linalg.norm(sole["outline"] - c, axis=1)) for c in corners)
    return corners, np.ptp(along), np.ptp(across), rounded


def report(soles):
    def xy(p):
        return f"x {p[0]:8.2f}, y {p[1]:8.2f}"

    lines = ["The floor template for the study's stance, as coordinates (hollow/template/floor_template.py).",
             "Millimetres in the study's floor frame: x forward, y left, the origin on the centreline.",
             "To draw it by hand at full size: draw the centreline and mark the origin, then each point by its x and y.",
             ""]
    for sole in soles:
        corners, length, width, rounded = box(sole)
        axis = sole["axis"]
        lines += [f"{sole['side']} foot: turned {math.degrees(math.atan2(axis[1], axis[0])):+.2f} deg from forward "
                  f"(toe out); a rectangle {length:.1f} x {width:.1f} mm, its corners rounded off by up to {rounded:.1f} mm",
                  f"  anchor (the cross)   {xy(sole['anchor'])}",
                  f"  toe, outer corner    {xy(corners[0] if sole['anchor'][1] > 0 else corners[1])}",
                  f"  toe, inner corner    {xy(corners[1] if sole['anchor'][1] > 0 else corners[0])}",
                  f"  heel, inner corner   {xy(corners[2] if sole['anchor'][1] > 0 else corners[3])}",
                  f"  heel, outer corner   {xy(corners[3] if sole['anchor'][1] > 0 else corners[2])}",
                  ""]
    apart = np.linalg.norm(soles[0]["anchor"] - soles[1]["anchor"])
    cube = np.array(params.CUBE_XY_MM)
    turn = math.radians(CUBE_TURN_DEG)
    R = np.array([[math.cos(turn), -math.sin(turn)], [math.sin(turn), math.cos(turn)]])
    corners = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]]) * CUBE_SIDE_MM / 2 @ R.T + cube
    lines += [f"anchors {apart:.1f} mm apart",
              "",
              f"cube: a {CUBE_SIDE_MM:.0f} mm square turned {CUBE_TURN_DEG:+.2f} deg",
              f"  centre               {xy(cube)}"]
    lines += [f"  corner               {xy(c)}" for c in corners]
    return "\n".join(lines) + "\n"


def main():
    soles = placed()
    text = report(soles)
    print(text, end="")
    OUT.write_text(svg(soles), encoding="utf-8", newline="\n")
    TEXT.write_text(text, encoding="utf-8", newline="\n")
    print(f"written: {OUT.relative_to(REPO).as_posix()}, {TEXT.relative_to(REPO).as_posix()}")


if __name__ == "__main__":
    main()
