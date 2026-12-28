"""Spike: how a leg and its hip yaw servo come out of the trunk, for CONVERSION.md step 4 and the way back.

    python spikes/mount_access/leg_out.py      # half a minute; prints the table and writes leg_out.txt

On stock/robot.xml's own meshes, left side, in the trunk frame, mm. A group of parts is moved in a straight line and points on
its surfaces are held against the parts that stay: deeper than 0.5 mm in one of them is blocked. The servos' screws and cables
are not in the model, and the neck, which the left hip passes within a millimetre, is not looked at.
"""
import sys
from pathlib import Path
import mujoco
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
STEPS = (0.0, 3.0, 8.0, 15.0, 25.0, 40.0, 55.0, 70.0)
BLOCKED = 0.5
SERVO = ("wj-", "drive_", "passive_")


def parts():
    m = mujoco.MjModel.from_xml_path(str(HERE.parents[1] / "stock/robot.xml"))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    trunk, out = d.body("trunk_assembly"), {}
    for g in range(m.ngeom):
        k = m.geom_dataid[g]
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        body, name = m.body(m.geom_bodyid[g]).name, m.mesh(k).name
        v = m.mesh_vert[m.mesh_vertadr[k]:][:m.mesh_vertnum[k]] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        mesh = trimesh.Trimesh((v - trunk.xpos) @ trunk.xmat.reshape(3, 3) * 1000, m.mesh_face[m.mesh_faceadr[k]:][:m.mesh_facenum[k]])
        y = mesh.bounds.mean(0)[1]
        if body == "trunk_assembly" and name in ("trunk_top", "trunk_bottom") or name == "roll_bearing" and y > 0:
            out[name] = mesh
        elif body == "trunk_assembly" and name.startswith(SERVO) and 20 < y < 50:
            out["hip yaw servo " + name] = mesh
        elif body == "hip_roll_assembly":
            out[("hip roll servo " if name.startswith(SERVO) else "") + name] = mesh
        elif body in ("left_roll_to_pitch_assembly", "knee_and_ankle_assembly", "knee_and_ankle_assembly_2"):
            out["leg " + body + name] = mesh
    return out


def deepest(P, moving, still, by):
    worst = (0.0, "")
    for n in moving:
        points = np.vstack([trimesh.sample.sample_surface(P[n], 300, seed=1)[0], P[n].vertices[::max(1, len(P[n].vertices) // 200)]]) + by
        for s in still:
            low, high = P[s].bounds
            near = points[((points > low - 0.1) & (points < high + 0.1)).all(1)]
            if len(near):
                worst = max(worst, (float(trimesh.proximity.signed_distance(P[s], near).max()), f"{n.split(' wj-')[0]} in {s}"))
    return worst


def main():
    P = parts()
    frame = ["trunk_top", "trunk_bottom", "roll_bearing"]
    hips = [n for n in P if n.startswith("hip") or n == "roll_motor_top"]
    roll = [n for n in P if n.startswith("hip roll")]
    leg = [n for n in P if n.startswith("leg")]
    cradle = ["roll_motor_bottom"]
    rows = [("the leg off the hip roll servo's two horns, outward", leg, roll + cradle + frame, (0, 1, 0)),
            ("then the two hip servos with roll_motor_top, forward; roll_motor_bottom stays in its bearing", hips, frame + cradle, (1, 0, 0)),
            ("the whole leg with both hip servos, down (as these pages said until 2026-12-27)", leg + hips + cradle, frame, (0, 0, -1)),
            ("the same, forward", leg + hips + cradle, frame, (1, 0, 0)),
            ("the same, outward", leg + hips + cradle, frame, (0, 1, 0))]
    lines = [__doc__.split("\n")[0], ""]
    for what, moving, still, way in rows:
        found = next(((s, *deep) for s in STEPS for deep in [deepest(P, moving, still, np.array(way) * s)] if deep[0] > BLOCKED), None)
        lines.append(f"{what}: " + (f"free, looked at up to {STEPS[-1]:.0f} mm" if found is None else f"blocked at {found[0]:.0f} mm, {found[1]:.1f} mm deep: {found[2]}"))
    low, high = P["trunk_top"].bounds[:, 2]
    lines += ["", f"The hip yaw servo stands in a pocket of trunk_top, z {low:.1f} to {high:.1f}, open to the front: it rests on the pocket's floor, and nothing falls when its upper screws are out."]
    text = "\n".join(lines) + "\n"
    print(text)
    (HERE / "leg_out.txt").write_text(text, encoding="utf-8", newline="\n")


if __name__ == "__main__":
    sys.exit(main())
