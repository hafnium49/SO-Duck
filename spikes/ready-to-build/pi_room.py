"""How high can the Pi and its expansion board stand in their place in the body?

    python scripts/restore_assets.py
    python spikes/ready-to-build/pi_room.py > spikes/ready-to-build/pi_room.txt     # some seconds, numpy only

pi_space.py looked for a place 12 mm high and knew neither the cells nor the boards. This one measures the room above
and around that place in upstream's own CAD (stock/robot.xml), with upstream's cells, protection board, charger, power
switch, servo board and IMU where upstream has them. The owner's Duck was bought and may differ. Cables are not in it.

In the trunk's frame, mm: x forward, y left, z up. Surfaces are taken as points at most 1 mm apart.
"""
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

STOCK = Path(__file__).resolve().parents[2] / "stock" / "robot.xml"
PLACE = (-78.0, 1.0)                     # WIRING.md, the Pi's place
FROM = -11.0                             # a height inside it
BOARD = (30.0, 65.0)                     # the Pi Zero 2 W's board, lying across the body


def rotation(q):
    w, x, y, z = np.array(q) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def frame(e):
    T = np.eye(4)
    T[:3, 3] = [float(v) for v in e.get("pos", "0 0 0").split()]
    T[:3, :3] = rotation([float(v) for v in e.get("quat", "1 0 0 0").split()])
    return T


def triangles(path):
    raw = path.read_bytes()
    kind = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    return np.frombuffer(raw, dtype=kind, offset=84, count=int.from_bytes(raw[80:84], "little"))["v"].astype(float)


def spread(t, step=1.0):
    """Points on the triangles, at most `step` apart."""
    n = np.maximum(1, np.ceil(np.linalg.norm(t - np.roll(t, 1, axis=1), axis=2).max(axis=1) / step)).astype(int)
    out = []
    for k in np.unique(n):
        i, j = np.meshgrid(np.arange(k + 1), np.arange(k + 1))
        keep = i + j <= k
        u, w = (i[keep] / k)[None, :, None], (j[keep] / k)[None, :, None]
        a = t[n == k]
        out.append((a[:, None, 0] * (1 - u - w) + a[:, None, 1] * u + a[:, None, 2] * w).reshape(-1, 3))
    return np.vstack(out)


def solids():
    """The trunk's own meshes and the legs', the legs straight; not the neck and the head, which come off."""
    root = ET.parse(STOCK).getroot()
    files = {m.get("name") or Path(m.get("file")).stem: STOCK.parent / m.get("file") for m in root.iter("mesh")}
    trunk = next(b for b in root.iter("body") if b.get("name") == "trunk_assembly")
    out = []

    def walk(body, T, place):
        for g in body.findall("geom"):
            if g.get("mesh"):
                G = T @ frame(g)
                out.append((g.get("mesh"), spread((triangles(files[g.get("mesh")]) @ G[:3, :3].T + G[:3, 3]) * 1000)))
        for b in body.findall("body"):
            if place or "hip" in b.get("name", ""):
                walk(b, T @ frame(b), True)
    walk(trunk, np.eye(4), False)
    return out


def room(parts, centre, size):
    """The free height through FROM over a footprint, and the nearest thing beside a box of that height."""
    lo, hi = np.array(centre) - np.array(size) / 2, np.array(centre) + np.array(size) / 2
    top, floor, side = (np.inf, "-"), (-np.inf, "-"), (np.inf, "-")
    over = {name + str(k): (name, p, ((p[:, :2] >= lo) & (p[:, :2] <= hi)).all(axis=1)) for k, (name, p) in enumerate(parts)}
    for name, p, inside in over.values():
        z = p[inside, 2]
        if (z > FROM).any():
            top = min(top, (float(z[z > FROM].min()), name))
        if (z <= FROM).any():
            floor = max(floor, (float(z[z <= FROM].max()), name))
    for name, p, _ in over.values():
        q = p[(p[:, 2] > floor[0] + 1) & (p[:, 2] < top[0] - 1)]
        if len(q):
            side = min(side, (float(np.linalg.norm(np.maximum(0, np.maximum(lo - q[:, :2], q[:, :2] - hi)), axis=1).min()), name))
    return top, floor, side


def main():
    parts = solids()
    wanted = {"bno055", "board", "cell", "bms", "holder", "power_switch", "usb_c_charger", "body_middle_bottom", "body_middle_top"}
    assert wanted <= {name for name, _ in parts}, "upstream's electronics or shell are missing from the model"
    print("The room for the Pi with its expansion board on it, in upstream's CAD. Trunk frame, mm. Simulation only")
    print(f"A {BOARD[0]:.0f} x {BOARD[1]:.0f} mm board lying across the body:\n")
    print(f"  {'centre x, y':14s} {'floor':>7s} {'roof':>7s} {'height':>7s}   {'what is above':22s} nearest beside it")
    for dx, dy in ((0, 0), (-6, 0), (6, 0), (0, -5), (0, 5)):
        c = (PLACE[0] + dx, PLACE[1] + dy)
        top, floor, side = room(parts, c, BOARD)
        print(f"  {c[0]:6.0f}, {c[1]:4.0f}   {floor[0]:7.1f} {top[0]:7.1f} {top[0] - floor[0]:7.1f}   {top[1]:22s} {side[0]:.1f} {side[1]}")


if __name__ == "__main__":
    main()
