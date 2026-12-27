"""Blueprint sheets drawn from the parts: line views, dimensions and the parts list, as SVG. NumPy and the standard library only.

Each view is a parallel projection drawn to scale. A small rasteriser finds which part each point of the sheet shows; the white
lines are where that part, the surface's direction or its depth changes. Dimensions and words are vectors over it.
"""

import base64
import struct
import zlib

import numpy as np

FONT = "'DIN Alternate','Bahnschrift','Barlow Semi Condensed','Roboto Condensed','Arial Narrow',Arial,sans-serif"
PAPER, LINE, SOFT, APPROX = "#0f3f7f", "#ffffff", "#a9c8ec", "#ffb3a1"
# Rows: right, up and toward the viewer, in a world with x forward, y left, z up.
VIEWS = {
    "front": np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]], float),
    "side": np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float),      # the robot's right side, front to the right
    "top": np.array([[1, 0, 0], [0, 1, 0], [0, 0, 1]], float),        # front to the right, the robot's left up
}


def isometric(azimuth=35.0, elevation=22.0):
    a, e = np.radians([azimuth, elevation])
    toward = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    right = np.array([-np.sin(a), np.cos(a), 0])
    return np.array([right, np.cross(toward, right), toward])


def raster(meshes, view, scale, dots=10.0, pad=2.0):
    """Draw (vertices, faces) meshes. `scale` is sheet mm a robot mm, `dots` pixels a sheet mm.

    Returns the picture's box on the view plane (robot mm: left, bottom, right, top) and its part, normal and depth images.
    """
    px = scale * dots
    P = [np.asarray(v) @ view.T for v, _ in meshes]
    every = np.vstack(P)
    low, high = every.min(0)[:2] - pad / scale, every.max(0)[:2] + pad / scale
    W, H = np.ceil((high - low) * px).astype(int) + 1
    depth = np.full(W * H, -np.inf)
    part = np.full(W * H, -1, np.int32)
    normal = np.zeros((W * H, 3), np.float32)
    tri = np.concatenate([p[f] for p, (_, f) in zip(P, meshes)])
    of = np.concatenate([np.full(len(f), i, np.int32) for i, (_, f) in enumerate(meshes)])
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    size = np.linalg.norm(n, axis=1)
    keep = size > 1e-9
    tri, of, n = tri[keep], of[keep], n[keep] / size[keep, None]
    n[n[:, 2] < 0] *= -1
    xy = (tri[:, :, :2] - low) * px
    a = np.maximum(np.floor(xy.min(1)).astype(int), 0)
    span = (np.ceil(xy.max(1)).astype(int) - a).max(1) + 1
    done = 0
    for side in (2, 3, 4, 6, 8, 12, 16, 24, 32, 64, 128, 256, 512, 1024, 4096):
        pick = np.flatnonzero((span > done) & (span <= side))
        done = side
        gx, gy = (g.ravel() for g in np.meshgrid(np.arange(side), np.arange(side)))
        step = max(1, 3_000_000 // (side * side))
        for k in range(0, len(pick), step):
            t = pick[k:k + step]
            A, B, C = xy[t, 0], xy[t, 1], xy[t, 2]
            X, Y = a[t, 0, None] + gx, a[t, 1, None] + gy
            d = (B[:, 1] - C[:, 1]) * (A[:, 0] - C[:, 0]) + (C[:, 0] - B[:, 0]) * (A[:, 1] - C[:, 1])
            d = np.where(np.abs(d) < 1e-12, np.nan, d)[:, None]
            u = ((B[:, 1] - C[:, 1])[:, None] * (X - C[:, 0, None]) + (C[:, 0] - B[:, 0])[:, None] * (Y - C[:, 1, None])) / d
            v = ((C[:, 1] - A[:, 1])[:, None] * (X - C[:, 0, None]) + (A[:, 0] - C[:, 0])[:, None] * (Y - C[:, 1, None])) / d
            with np.errstate(invalid="ignore"):
                row, col = np.nonzero((u >= -1e-6) & (v >= -1e-6) & (u + v <= 1 + 1e-6) & (X < W) & (Y < H))
            if not len(row):
                continue
            u, v = u[row, col], v[row, col]
            z = tri[t[row], :, 2]
            z = u * z[:, 0] + v * z[:, 1] + (1 - u - v) * z[:, 2]
            at = Y[row, col] * W + X[row, col]
            order = np.lexsort((z, at))
            at, z, who = at[order], z[order], t[row][order]
            last = np.r_[at[1:] != at[:-1], True]
            at, z, who = at[last], z[last], who[last]
            nearer = z > depth[at]
            at, z, who = at[nearer], z[nearer], who[nearer]
            depth[at], part[at], normal[at] = z, of[who], n[who]
    shape = (H, W)
    return (low[0], low[1], low[0] + W / px, low[1] + H / px), part.reshape(shape), normal.reshape(*shape, 3), depth.reshape(shape)


def lines(part, normal, depth, px, soft=None):
    """The picture as brightness 0 to 1: part outlines full, edges on a part softer, faces a faint tint."""
    out = np.where(part >= 0, 0.10 + 0.16 * np.clip(normal @ np.array([-0.35, 0.55, 0.76]), 0, 1), 0.0)
    strong, weak = np.zeros(part.shape, bool), np.zeros(part.shape, bool)
    solid = np.where(np.isfinite(depth), depth, -1e6)
    for axis in (0, 1):
        A, B = [slice(None)] * 2, [slice(None)] * 2
        A[axis], B[axis] = slice(1, None), slice(None, -1)
        A, B = tuple(A), tuple(B)
        other = part[A] != part[B]
        jump = np.abs(solid[A] - solid[B]) > np.maximum(1.2, 4.0 / px)
        bend = np.einsum("...i,...i", normal[A], normal[B]) < 0.90
        for mask, edge in ((strong, other), (weak, ~other & (jump | bend) & (part[A] >= 0))):
            mask[A] |= edge
            mask[B] |= edge & (axis == 0)
    out[weak] = 0.55
    out[strong] = 1.0
    return out


def shaded(part, normal, depth, colours, px):
    """The picture in the parts' colours, twice as fine as it comes out: lit from above on the left, outlines dark, white where nothing is."""
    light = 0.45 + 0.6 * np.clip(normal @ np.array([-0.35, 0.55, 0.76]), 0, 1)
    out = np.where(part[..., None] >= 0, np.asarray(colours, float)[part] * light[..., None], 1.0)
    edge = lines(part, normal, depth, px)
    out[edge == 1.0] *= 0.35
    out[(edge == 0.55) & (part >= 0)] *= 0.75
    out = np.clip(out[:out.shape[0] // 2 * 2, :out.shape[1] // 2 * 2], 0, 1)
    out = (out[::2, ::2] + out[1::2, ::2] + out[::2, 1::2] + out[1::2, 1::2]) / 4
    return np.rint(255 * out).astype(np.uint8)


def rgb_png(pixels, words):
    """words: kept in the picture, as its text "Drawn from"."""
    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    up = pixels.astype(np.int16)                                     # each row as its difference from the one above: a third of the size
    rows = np.vstack([up[:1], np.diff(up, axis=0)]).astype(np.uint8).reshape(len(pixels), -1)
    data = np.hstack([np.full((len(rows), 1), 2, np.uint8), rows]).tobytes()
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", pixels.shape[1], pixels.shape[0], 8, 2, 0, 0, 0)) + chunk(b"tEXt", b"Drawn from\0" + words.encode()) + chunk(b"IDAT", zlib.compress(data, 9)) + chunk(b"IEND", b"")


def png(values, levels=24):
    """An indexed PNG, white over nothing, from brightness 0 to 1."""
    index = np.rint(np.clip(values, 0, 1) * (levels - 1)).astype(np.uint8)
    rows = np.hstack([np.zeros((len(index), 1), np.uint8), index]).tobytes()

    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    head = struct.pack(">IIBBBBB", index.shape[1], index.shape[0], 8, 3, 0, 0, 0)
    alpha = bytes(int(round(255 * i / (levels - 1))) for i in range(levels))
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", head) + chunk(b"PLTE", b"\xff" * 3 * levels) + chunk(b"tRNS", alpha) + chunk(b"IDAT", zlib.compress(rows, 9)) + chunk(b"IEND", b"")


def esc(words):
    return str(words).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


class Sheet:
    """One A3 landscape sheet, in millimetres with y down."""

    W, H = 420.0, 297.0

    def __init__(self, number, title, scale, foot):
        self.title, self.number, self.body = title, number, []
        self.text(16, 23, title, 8, weight=700)
        self.text(16, 29.5, f"SO-Duck blueprint, sheet {number}. {scale}", 4, SOFT)
        self.text(16, 286, foot, 3.4, SOFT)

    def add(self, words):
        self.body.append(words)

    def text(self, x, y, words, size=3.6, fill=LINE, anchor="start", weight=400, turn=0):
        spin = f' transform="rotate({turn} {x:.2f} {y:.2f})"' if turn else ""
        self.add(f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}" fill="{fill}" text-anchor="{anchor}" font-weight="{weight}"{spin}>{esc(words)}</text>')

    def line(self, a, b, colour=LINE, width=0.18, dash=""):
        self.add(f'<path d="M{a[0]:.2f} {a[1]:.2f}L{b[0]:.2f} {b[1]:.2f}" stroke="{colour}" stroke-width="{width}"' + (f' stroke-dasharray="{dash}"' if dash else "") + "/>")

    def shape(self, points, colour=APPROX, width=0.3, dash="1.2 0.8", fill="none"):
        self.add(f'<path d="M{"L".join(f"{x:.2f} {y:.2f}" for x, y in points)}Z" stroke="{colour}" stroke-width="{width}" stroke-dasharray="{dash}" fill="{fill}"/>')

    def view(self, picture, turned, scale, at):
        """Place a raster view so that the world point `at[0]` lies at the sheet point `at[1]`. Returns world to sheet."""
        (x0, y0, x1, y1), image = picture
        u, v = (turned @ np.asarray(at[0], float))[:2]
        ox, oy = at[1][0] - scale * u, at[1][1] + scale * v

        def to(p):
            a, b = (turned @ np.asarray(p, float))[:2]
            return ox + scale * a, oy - scale * b

        self.add(f'<image x="{ox + scale * x0:.3f}" y="{oy - scale * y1:.3f}" width="{scale * (x1 - x0):.3f}" height="{scale * (y1 - y0):.3f}" '
                 f'href="data:image/png;base64,{base64.b64encode(image).decode()}"/>')
        return to

    def arrow(self, tip, d):
        n = (-d[1], d[0])
        self.add(f'<path d="M{tip[0]:.2f} {tip[1]:.2f}l{-1.9 * d[0] + .45 * n[0]:.2f} {-1.9 * d[1] + .45 * n[1]:.2f}l{-.9 * n[0]:.2f} {-.9 * n[1]:.2f}Z" fill="{LINE}"/>')

    def across(self, a, b, y, label, colour=LINE):
        """A horizontal dimension between two sheet points, drawn at height y."""
        (ax, ay), (bx, by) = sorted((a, b))
        for x, s in ((ax, ay), (bx, by)):
            self.line((x, s + np.sign(y - s) * 0.8), (x, y + np.sign(y - s) * 1.2), SOFT, 0.12)
        room = bx - ax > 1.9 * len(label) + 3
        self.line((ax, y), (bx, y), colour)
        self.arrow((ax, y), (-1, 0))
        self.arrow((bx, y), (1, 0))
        self.text((ax + bx) / 2 if room else bx + 1.6, y - 1 if room else y + 1.2, label, 3.5, colour, "middle" if room else "start")

    def upright(self, a, b, x, label, colour=LINE):
        """A vertical dimension between two sheet points, drawn at x."""
        (ax, ay), (bx, by) = sorted((a, b), key=lambda p: p[1])
        for s, y in ((ax, ay), (bx, by)):
            self.line((s + np.sign(x - s) * 0.8, y), (x + np.sign(x - s) * 1.2, y), SOFT, 0.12)
        self.line((x, ay), (x, by), colour)
        self.arrow((x, ay), (0, -1))
        self.arrow((x, by), (0, 1))
        self.text(x - 1, (ay + by) / 2, label, 3.5, colour, "middle", turn=-90)

    def call(self, at, to, words, colour=LINE, size=3.3):
        """A note with a leader line from the sheet point `at`."""
        end = to[0] + (-1 if to[0] > at[0] else 1), to[1] - 1.1
        self.line(at, end, colour, 0.16)
        self.add(f'<circle cx="{at[0]:.2f}" cy="{at[1]:.2f}" r="0.5" fill="{colour}"/>')
        for k, row in enumerate(words.split("\n")):
            self.text(to[0], to[1] + k * size * 1.25, row, size, colour, "start" if to[0] > at[0] else "end")

    def svg(self):
        grid = "".join(f"M{x} 8V289" for x in range(18, 412, 10)) + "".join(f"M8 {y}H412" for y in range(18, 289, 10))
        return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {self.W:g} {self.H:g}" width="{self.W:g}mm" height="{self.H:g}mm" font-family="{FONT}" fill="none">'
                f'<title>SO-Duck blueprint, sheet {self.number}: {esc(self.title)}</title><rect width="{self.W:g}" height="{self.H:g}" fill="{PAPER}"/>'
                f'<path d="{grid}" stroke="{LINE}" stroke-opacity=".07" stroke-width=".15"/><rect x="8" y="8" width="404" height="281" stroke="{LINE}" stroke-width=".5"/>'
                + "".join(self.body) + "</svg>\n")


def picture(job):
    """(box, PNG) of one view, for a pool: (meshes, view, scale, dots)."""
    meshes, view, scale, dots = job
    where, part, normal, depth = raster(meshes, view, scale, dots)
    return where, png(lines(part, normal, depth, scale * dots)[::-1])
