"""How the jog solver behaves near singularities, at joint limits and at the guard's boundary.

    python spikes/ik_guard/solver_demo.py

Every case runs Jogger.step from armguard.py at the study's reference stance, with steps of
2 mm or 1 degree (100 mm/s and 50 deg/s at 50 Hz). Joint steps are capped at 1.2 degrees.
Each case reports what the tool did against what was commanded, the largest joint step,
and the smallest singular value of the weighted Jacobian (position rows divided by 0.1 m).
"""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402
import armguard  # noqa: E402

OUT = common.SPIKE / "solver.txt"
STEP = 0.002
TURN = np.radians(1.0)


def weighted_sigma(arm, q):
    Rs, ps = arm.fk(q)
    J = arm.jacobian(Rs, ps)
    J[:3] /= 0.1
    return np.linalg.svd(J, compute_uv=False), J


def run(arm, q, move, turn, steps):
    jog = armguard.Jogger(arm, q)
    R0, p0 = arm.fk(jog.q)[0][7], arm.fk(jog.q)[1][7]
    biggest, sigmas, refused, reasons = 0.0, [], 0, set()
    for _ in range(steps):
        ok, why, dq = jog.step(move, turn)
        biggest = max(biggest, np.degrees(np.abs(dq).max()) if ok else 0.0)
        sigmas.append(jog.sigma_min)
        if not ok:
            refused += 1
            reasons.update(why)
    Rs, ps = arm.fk(jog.q)
    moved = ps[7] - p0
    turned = armguard.matrix_to_rotvec(Rs[7] @ R0.T)
    return jog, moved, turned, biggest, min(sigmas), refused, reasons


def main():
    import pose_test

    lines = []
    say = lambda text: (print(text, flush=True), lines.append(text))
    arm = armguard.load(common.SPIKE / "guard_data.json")
    arm.set_stance(pose_test.REF.ravel())
    names = ("x forward", "y left", "z up", "roll about x", "pitch about y", "yaw about z")

    # 1. The zero pose: forearm roll axis vertical, upper arm and forearm upright.
    q0 = np.zeros(6)
    s, J = weighted_sigma(arm, q0)
    U = np.linalg.svd(J)[0]
    say("1. Zero pose (all joints 0: upper arm and forearm upright, forearm roll axis vertical).")
    say(f"   Singular values of the weighted Jacobian: {np.array2string(s, precision=3)}; condition number {s[0] / s[-1]:.0f}.")
    say(f"   Direction the arm cannot move in (last left singular vector, position part in units of 0.1 m, then rotation): {np.array2string(U[:, -1], precision=2)}")
    Rs, ps = arm.fk(q0)
    ok, why = arm.check(q0, 0.0, Rs, ps, 0.005)
    say(f"   The guard {'accepts' if ok else 'refuses'} the zero pose{'' if ok else ' (' + ', '.join(why) + ')'}.")
    e = U[:, -1].copy()
    e[:3] *= 0.1
    e /= np.linalg.norm(np.r_[e[:3] / STEP, e[3:] / TURN])  # one step's worth: 2 mm and 1 deg weighted alike
    pinv = np.linalg.pinv(J) @ np.r_[e[:3] / 0.1, e[3:]]
    say(f"   An undamped pseudo-inverse would answer one step along that direction with a joint step of {np.degrees(np.abs(pinv).max()):.0f} deg.")
    jog = armguard.Jogger(arm, q0)
    ok, why, dq = jog.step(e[:3], e[3:])
    say(f"   The damped solver takes {np.degrees(np.abs(dq).max()):.2f} deg (accepted: {ok}).")
    for k, name in enumerate(names):
        for sign in (1, -1):
            move = np.zeros(3)
            turn = np.zeros(3)
            if k < 3:
                move[k] = sign * STEP
            else:
                turn[k - 3] = sign * TURN
            _, moved, turned, biggest, smin, refused, reasons = run(arm, q0, move, turn, 50)
            want = 50 * (STEP * 1000 if k < 3 else np.degrees(TURN))
            got = moved * 1000 if k < 3 else np.degrees(turned)
            stray = np.r_[np.linalg.norm(np.delete(moved * 1000, k)) if k < 3 else np.linalg.norm(moved * 1000), np.degrees(np.linalg.norm(turned)) if k < 3 else np.degrees(np.linalg.norm(np.delete(turned, k - 3)))]
            say(f"   50 steps {'+' if sign > 0 else '-'}{name:14s}: along it {got[k if k < 3 else k - 3]:+7.1f} of {sign * want:+6.0f} {'mm' if k < 3 else 'deg'}; "
                f"off it {stray[0]:5.1f} mm and {stray[1]:4.1f} deg; largest joint step {biggest:.2f} deg; smallest singular value {smin:.3f}; refused {refused}{' (' + ', '.join(sorted(reasons)) + ')' if refused else ''}")

    # 2. Stretching out: the edge of the workspace.
    import csv

    with (common.ROOT / "hollow" / "targets.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    # Start from the first stored posture the guard accepts at the reference stance: from one it
    # refuses, every step is refused and nothing below is tested.
    for row in rows:
        start = np.array([float(row[j + "_rad"]) for j in common.ARM_JOINTS])
        Rs, ps = arm.fk(start)
        if row["pass"] == "1" and arm.check(start, 0.0, Rs, ps, 0.005)[0]:
            break
    name = f"target {row['target']}"
    say(f"2. From {name}, the first passing stored posture the guard accepts at the reference stance (arm {np.array2string(np.degrees(start), precision=1)} deg), "
        f"jog straight up for 400 steps (800 mm commanded).")
    jog = armguard.Jogger(arm, start)
    p0 = arm.fk(start)[1][7]
    trace = []
    for i in range(400):
        ok, why, dq = jog.step(np.array([0, 0, STEP]), np.zeros(3))
        trace.append((ok, jog.sigma_min, np.degrees(np.abs(dq).max()), arm.fk(jog.q)[1][7][2] - p0[2], tuple(why)))
    rises = np.array([t[3] for t in trace]) * 1000
    smins = np.array([t[1] for t in trace])
    steps = np.array([t[2] for t in trace])
    stop = int(np.argmax(np.diff(np.r_[rises, rises[-1]]) < 0.05)) if np.any(np.diff(rises) < 0.05) else len(rises)
    say(f"   The tool rose {rises[-1]:.0f} mm in all; it rose less than 0.05 mm per step from step {stop}. Smallest singular value: {smins[0]:.3f} at the start, {smins.min():.4f} at the least.")
    say(f"   Largest joint step of all 400: {steps.max():.2f} deg; over the last 100 steps {steps[-100:].max():.3f} deg. Refused steps: {sum(not t[0] for t in trace)} {sorted({w for t in trace for w in t[4]})}.")
    say(f"   Final arm {np.array2string(np.degrees(jog.q), precision=1)} deg.")

    # 3. A step that would cross a joint limit.
    q = start.copy()
    q[2] = arm.high[2] - np.radians(0.5)  # elbow half a degree inside its limit
    Rs, ps = arm.fk(q)
    J = arm.jacobian(Rs, ps)
    e = J[:, 2] * np.radians(1.0)  # the tool motion the elbow alone would make in one degree
    e *= STEP / np.linalg.norm(e[:3])
    jog = armguard.Jogger(arm, q)
    start_ok = arm.check(q, 0.0, Rs, ps, 0.005)
    ok, why, dq = jog.step(e[:3], e[3:])
    Rn, pn = arm.fk(jog.q)
    say(f"3. From {name} with the elbow at {np.degrees(q[2]):.2f} deg, 0.5 deg inside its limit of {np.degrees(arm.high[2]):.1f} (start accepted: {start_ok[0]}{'' if start_ok[0] else ' ' + str(start_ok[1])}); "
        f"one step along the motion the elbow alone would make ({1000 * np.linalg.norm(e[:3]):.1f} mm, {np.degrees(np.linalg.norm(e[3:])):.2f} deg).")
    say(f"   Joint step (deg): {np.array2string(np.degrees(dq), precision=3)}; elbow now {np.degrees(jog.q[2]):.3f} deg; accepted: {ok}.")
    say(f"   The tool moved {1000 * np.linalg.norm(pn[7] - ps[7]):.2f} mm and turned {np.degrees(np.linalg.norm(armguard.matrix_to_rotvec(Rn[7] @ Rs[7].T))):.2f} deg; "
        f"position error against the command {1000 * np.linalg.norm(pn[7] - ps[7] - e[:3]):.2f} mm.")
    held = 0
    for _ in range(50):
        jog.step(e[:3], e[3:])
        held += abs(jog.q[2] - arm.high[2]) < 1e-9
    Rn, pn = arm.fk(jog.q)
    say(f"   50 more such steps: the elbow sits exactly at its limit after {held} of them, never beyond ({np.degrees(jog.q[2]):.3f} deg). "
        f"The tool moved {1000 * np.linalg.norm(pn[7] - ps[7]):.1f} mm of {50 * 1000 * STEP + 1000 * STEP:.0f} mm commanded; the other joints did what they could.")

    # 4. The wrist-roll band.
    q = start.copy()
    q[5] = np.radians(-110.0)
    jog = armguard.Jogger(arm, q)
    Rs, ps = arm.fk(q)
    start_ok = arm.check(q, 0.0, Rs, ps, 0.005)
    axis = Rs[5][:, 2]  # wrist roll axis in the trunk frame
    refused = 0
    for _ in range(20):
        refused += not jog.step(np.zeros(3), -axis * TURN)[0]
    say(f"4. From {name} with the wrist roll at -110 deg (start accepted: {start_ok[0]}{'' if start_ok[0] else ' ' + str(start_ok[1])}), 20 steps of 1 deg turning it toward the band "
        f"the guard refuses ({np.degrees(arm.band[0]):.1f} to {np.degrees(arm.band[1]):.1f} deg): it stops at {np.degrees(jog.q[5]):.2f} deg; {refused} steps refused.")

    # 5. Into the body: jog the tool down from the zero pose's neighbourhood toward the roof.
    from check_guard import Exact

    robot = common.robot()
    exact = Exact(robot, arm)
    for label, q, move in (("down onto the roof behind the mount", np.radians([0, -30, 70, 0, 50, 0]), np.array([0, 0, -STEP])),
                           ("down in front of the body", start, np.array([0, 0, -STEP]))):
        jog = armguard.Jogger(arm, q)
        Rs, ps = arm.fk(jog.q)
        ok0, why0 = arm.check(jog.q, 0.0, Rs, ps, 0.005)
        first = None
        for i in range(400):
            ok, why, dq = jog.step(move, np.zeros(3))
            if not ok and first is None:
                first = (i, why)
        Rs, ps = arm.fk(jog.q)
        frames, _ = robot.placements(np.c_[np.degrees(jog.q)[None], [[0.0]]], pose_test.REF.ravel()[None])
        static_b = np.zeros((7, len(exact.pieces)))
        between_b = np.zeros((7, 7))
        # Pairs two joints apart that near_pairs.py proved never closer than the clearance are not
        # checked at run time; leave them out of the exact figure too, so the two compare like for like.
        tables = {tuple(sorted(map(int, b))) for b in arm.between_bodies[len(arm.pair_i):]}
        for b in range(5):
            if (b, b + 2) not in tables:
                between_b[b, b + 2] = np.inf
        es, eb, ef = exact.posture(frames, 0, static_b, between_b)
        _, _, info = arm.check(jog.q, 0.0, Rs, ps, 0.005, details=True)
        say(f"5. Jog {label}: start accepted {ok0}{'' if ok0 else ' ' + str(why0)}; first refusal at step {first[0] if first else None} ({', '.join(first[1]) if first else ''}). "
            f"Where it stopped: guard bound {1000 * min(info['obstacle'], info['self'], info['floor']):.1f} mm; exact mesh distance to body and legs {1000 * es:.1f} mm, between the arm links the guard checks {1000 * eb:.1f} mm, floor {1000 * ef:.1f} mm.")
    OUT.write_text("\n".join(lines) + "\n")
    print("Wrote", OUT)


if __name__ == "__main__":
    main()
