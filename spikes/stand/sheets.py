"""The stand's drawing and its A3 sheet, written by stand.py --sheets.

- stand.svg: side and front views with the pieces' sizes, to read, not to scale by a ruler.
- stand_sheet.svg: full size, A3 portrait. It is glued on the board; it marks where the post stands and where
  its screws go. The two rectangles with the soles' outlines are cut out of it and stuck on the feet's blocks.
"""

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path[:0] = [str(HERE), str(REPO / "hollow" / "template")]
import floor_template  # noqa: E402

from stand import CLEATS, SCREWS, hold_down  # noqa: E402

PAGE = (297.0, 420.0)
BOARD_FRONT = 20.0                      # mm from the page's top edge to the board's front edge


def _text(x, y, s, size=4.0, anchor="start"):
    return f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}" text-anchor="{anchor}" font-family="sans-serif">{s}</text>'


def _rect(x, y, w, h, width=0.35, dash=None, fill="none"):
    extra = f' stroke-dasharray="{dash}"' if dash else ""
    pts = f"{x:.2f},{y:.2f} {x + w:.2f},{y:.2f} {x + w:.2f},{y + h:.2f} {x:.2f},{y + h:.2f}"
    return f'<polygon points="{pts}" fill="{fill}" stroke="black" stroke-width="{width}"{extra}/>'


def _line(x1, y1, x2, y2, width=0.2, dash=None):
    extra = f' stroke-dasharray="{dash}"' if dash else ""
    return f'<line x1="{x1:.2f}" y1="{y1:.2f}" x2="{x2:.2f}" y2="{y2:.2f}" stroke="black" stroke-width="{width}"{extra}/>'


def _svg(w, h, parts):
    return (f'<?xml version="1.0" encoding="UTF-8"?>\n<svg xmlns="http://www.w3.org/2000/svg" width="{w}mm" height="{h}mm" '
            f'viewBox="0 0 {w} {h}">\n  <polygon points="0,0 {w},0 {w},{h} 0,{h}" fill="white" stroke="none" stroke-width="0"/>\n  '
            + "\n  ".join(parts) + "\n</svg>\n")


def sheet(stand, feet):
    front, half = stand["board"][1][0], PAGE[0] / 2

    def at(x, y):                                       # trunk frame -> page
        return half - y, BOARD_FRONT + front - x

    def area(box, **kw):
        x, y = at(box[1][0], box[1][1])
        return _rect(x, y, box[1][1] - box[0][1], box[1][0] - box[0][0], **kw)

    depth = front - stand["board"][0][0]
    parts = [_line(0, BOARD_FRONT, PAGE[0], BOARD_FRONT, 0.35), _line(0, BOARD_FRONT + depth, PAGE[0], BOARD_FRONT + depth, 0.35),
             _line(half, BOARD_FRONT, half, BOARD_FRONT + depth, 0.15, "4,2"),
             _text(half, 8, "SO-Duck stand: cut the sheet along the board's two edge lines, then glue it on the board. The robot faces this way.", 4.0, "middle"),
             _text(half, 14, "Print at 100 % (actual size). The bar beside the post must measure 100.0 mm.", 4.0, "middle"),
             _text(4, BOARD_FRONT + 4.5, "the board's front edge", 3.0), _text(4, BOARD_FRONT + depth - 2, "the board's back edge", 3.0)]
    box = stand["post"]
    parts.append(area(box))
    middle, (along, across) = (box[0][0] + box[1][0]) / 2, SCREWS
    for dx, dy in ((along, across), (along, -across), (-along, across), (-along, -across)):
        x, y = at(middle + dx, dy)
        parts += [_line(x - 3, y, x + 3, y), _line(x, y - 3, x, y + 3)]
    x, y = at(middle, box[0][1] - 3)
    parts += [_text(x, y - 2, f"the post, {box[1][2] - box[0][2]:.0f} mm long:", 3.0), _text(x, y + 2, "drill 4 mm at the four crosses, then cut", 3.0),
              _text(x, y + 6, "the paper out inside this rectangle:", 3.0), _text(x, y + 10, "the post is glued to the wood", 3.0)]
    x, y = at(stand["beam"][1][0], 19)
    parts.append(_rect(x, y, 38, stand["beam"][1][0] - box[1][0], width=0.2, dash="1,2"))
    parts.append(_text(*at(-95, -22), "the beam, overhead", 3.0))
    for name, box in feet.items():
        parts.append(area(box, width=0.5))
        x, y = at(box[0][0], (box[0][1] + box[1][1]) / 2)
        parts.append(_text(x, y + 4.5, f"{name}: cut this rectangle out,", 3.0, "middle"))
        parts.append(_text(x, y + 8.5, "stick it on the block; the block stands in the hole", 3.0, "middle"))
        parts.append(_text(x, y - 3, "back", 3.0, "middle"))
    for sole in floor_template.placed():
        pts = " ".join(f"{x:.3f},{y:.3f}" for x, y in (at(*p) for p in sole["outline"]))
        parts.append(f'<polygon points="{pts}" fill="none" stroke="black" stroke-width="0.35"/>')
    x0, y0 = 20.0, PAGE[1] - 40.0             # on the board, beside the post
    parts.append(_line(x0, y0, x0 + 100, y0, 0.4))
    parts += [_line(x0 + 10 * k, y0, x0 + 10 * k, y0 - (3 if k % 5 == 0 else 1.5)) for k in range(11)]
    parts.append(_text(x0 + 50, y0 + 5, "100 mm", 3.5, "middle"))
    parts.append(_text(PAGE[0] - 5, BOARD_FRONT + depth - 2, "spikes/stand/sheets.py", 3.0, "end"))
    return _svg(*PAGE, parts)


def drawing(stand, feet):
    """Side view (x to the right, z up) and front view (y to the left), at 1:2, with a cut list."""
    k = 0.5
    parts = [_text(10, 10, "The stand, seen from the right and from the front (1:2, mm)", 5)]
    top, low = 40.0, stand["board"][0][2]

    def side(box, **kw):
        return _rect(145 + k * box[0][0], 20 + k * (top - box[1][2]), k * (box[1][0] - box[0][0]), k * (box[1][2] - box[0][2]), **kw)

    def face(box, **kw):
        return _rect(305 - k * box[1][1], 20 + k * (top - box[1][2]), k * (box[1][1] - box[0][1]), k * (box[1][2] - box[0][2]), **kw)

    trunk = [(-154, -5), (-154, 63), (-119, 108), (46, 108), (46, -35), (-54, -35)]
    parts.append('<polygon points="' + " ".join(f"{145 + k * x:.1f},{20 + k * (top - min(z, top)):.1f}" for x, z in trunk)
                 + '" fill="none" stroke="black" stroke-width="0.2" stroke-dasharray="2,1.5"/>')
    parts.append(_text(145 - 30, 36, "the trunk", 4, "middle"))
    for name, box in stand.items():
        parts += [side(box), face(box, dash="2,1" if name in ("post", "tail shelf") else None)]
    for box in feet.values():
        parts += [side(box, dash="1,1"), face(box, dash="1,1")]
    # the hold-down: its cord as far as this drawing goes up, and its two screws on the shelf's side
    (x0, _, z0), (x1, _, _) = hold_down(stand)[:2]
    front, low_side = stand["tail shelf"][1][0], stand["tail shelf"][0][2] + CLEATS[2]
    parts.append(_line(145 + k * x0, 20 + k * (top - z0), 145 + k * x1, 20, 0.5))
    parts += [_line(145 + k * (front - back) - 1.5, 20 + k * (top - low_side) + t, 145 + k * (front - back) + 1.5, 20 + k * (top - low_side) - t, 0.4)
              for back in CLEATS[:2] for t in (1.5, -1.5)]
    parts.append(_text(145 + k * -160, 30, "the hold-down's cord", 4, "end"))
    size = {n: b[1] - b[0] for n, b in stand.items()}
    base = 20 + k * (top - low)
    post, beam, plate, shelf, board = (size[n] for n in ("post", "beam", "belly plate", "tail shelf", "board"))
    x = 145 + k * stand["board"][0][0]
    parts += [_text(x, base + 7.5, f"the post {post[0]:.0f} x {post[1]:.0f}, {post[2]:.0f} long; the beam {beam[0]:.0f} long", 3.5),
              _text(x, base + 13, f"on the beam: the belly plate {plate[0]:.0f} x {plate[1]:.0f} x {plate[2]:.0f} at its front end, the tail shelf {shelf[0]:.0f} x {shelf[1]:.0f} x {shelf[2]:.0f}", 3.5),
              _text(x, base + 18.5, f"the shelf {stand['tail shelf'][0][0] - stand['beam'][0][0]:.0f} from the beam's back end; dotted: the feet's blocks, for stage 2 and the start of stage 3", 3.5)]
    y = base + 30
    cuts = ["Cut list",
            f"Board, 12 mm plywood or MDF: one {board[0]:.0f} x {board[1]:.0f} mm, one {plate[0]:.0f} x {plate[1]:.0f} mm (the belly plate)",
            f"2x2 (38 x 38): one {beam[0]:.0f} mm (the beam)",
            f"2x4 (38 x 89): one {post[2]:.0f} mm (the post, its 89 mm side fore and aft), one {shelf[1]:.0f} mm (the shelf, its 89 mm side fore and aft), four 120 mm (the blocks, in pairs)",
            "Screws: four of 55 mm through the board into the post, four of 75 mm through the beam into the post, two of 55 mm through the shelf",
            "and two of 38 mm through the plate, both into the beam. All these heads sunk, wood glue in every joint.",
            f"For the hold-down's cord, four of 38 mm standing out by 12 mm: two on each side of the shelf, {CLEATS[0]:.0f} and {CLEATS[1]:.0f} mm behind its front edge, {CLEATS[2]:.0f} mm above its underside.",
            "Hook-and-loop tape, 25 mm strips across: hooks and loops closed on the plate's two ends, both stuck to the belly; loops alone on the shelf's front edge."]
    parts += [_text(10, y + 6 * n, c, 4.5 if n == 0 else 3.8) for n, c in enumerate(cuts)]
    return _svg(395.0, round(y + 46), parts)


def write(stand, feet):
    out = (HERE / "stand.svg", HERE / "stand_sheet.svg")
    for path, text in zip(out, (drawing(stand, feet), sheet(stand, feet))):
        path.write_text(text, encoding="utf-8", newline="\n")
    return out
