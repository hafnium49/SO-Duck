"""mount_look.png: where to look at the neck mount after a walk (BRINGUP.md, stage 5), drawn from the printed part's own mesh.

    python hollow/mount_look.py            # once build_parts.py has made hollow/parts

The two corners are where the shaking of a simulated walk uses up the plastic first.
"""
import sys
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "blueprint"))
import bp_sheets  # noqa: E402

CORNERS = ((-66.0, 11.0, 173.5), (-66.0, -11.0, 173.5))      # mm, in the trunk's frame: the upper corners of the opening that the servo goes in through
RED, PX, TOP_MM = (200, 30, 30), 8, 66                       # pixels a mm; how much of the part from its top down


def picture():
    part = trimesh.load(ROOT / "hollow" / "parts" / "neck_socket_mount.stl")
    view = bp_sheets.isometric(197, 24)
    box, which, normal, depth = bp_sheets.raster([(part.vertices, part.faces)], view, PX / 2, 2)
    bright = bp_sheets.lines(which, normal, depth, PX)[::-1]
    image = Image.fromarray((255 * (1 - 0.95 * np.clip(bright, 0, 1))).astype(np.uint8)).convert("RGB")
    draw, font = ImageDraw.Draw(image), ImageFont.load_default(26)
    at = [((q[0] - box[0]) * PX, image.height - (q[1] - box[1]) * PX) for q in (view @ np.array(c) for c in CORNERS)]
    for x, y in at:
        draw.ellipse([x - 32, y - 32, x + 32, y + 32], outline=RED, width=6)
    image = image.crop((0, 0, image.width, TOP_MM * PX))
    out = Image.new("RGB", (image.width + 40, image.height + 60), "white")
    out.paste(image, (20, 50))
    ImageDraw.Draw(out).text((20, 10), "The neck mount from behind: look here", fill=RED, font=font)
    return out


if __name__ == "__main__":
    picture().save(ROOT / "hollow" / "mount_look.png", optimize=True)
