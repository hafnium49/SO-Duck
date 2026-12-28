"""What the record of a bring-up says: every try of every stage, and what stopped the last one beside a sound robot's readings.

    python robot/tools/read_record.py for_a_session.zip           # what a stop leaves: every small file, and the newest recordings
    python robot/tools/read_record.py ~/so-duck-record            # the whole, on the PC that ran the stages, or a folder in it
    python robot/tools/read_record.py ~/so-duck-record --stage 3  # another stage than the one that stopped last

For the session that a STOP was brought to. It only reads. The sound robot is the simulated one of the rehearsal
(spikes/rehearsal/sound.json): legs without load, made-up IMU, clock and supply, so a figure beside it is a hint and no limit.
The code's lines are found by the reading's own words.
"""
import argparse
import io
import json
import math
import os
import re
import statistics
import subprocess
import sys
import tarfile
import tempfile
import time
import zipfile
from collections import Counter
from pathlib import Path

ROBOT = Path(__file__).resolve().parents[1]
SOUND = ROBOT.parent / "spikes" / "rehearsal" / "sound.json"
sys.path[:0] = [str(ROBOT), str(ROBOT / "tools")]

import latency  # noqa: E402
import numpy as np  # noqa: E402
from soduck import config, stage, watches  # noqa: E402

CLOSE = 0.7                       # of its limit: a reading worth a look although it passed
JOINTS = {i: n for n, i in config.ALL_IDS.items()}


def tries(folder):
    """{stage: [(the file, what it holds), ...], the oldest first} under this folder. A file that cannot be read is told and left out."""
    found = {}
    for path in sorted(Path(folder).expanduser().rglob("stage[1-6]_*.json"), key=lambda p: p.name):
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            if path.parent.parent.name != "gamepad":         # stage 1's steps for another gamepad, with a count of their own
                found.setdefault(int(data["stage"]), []).append((path, data))
        except (ValueError, KeyError, TypeError, OSError) as why:
            print(f"cannot be read, and left out: {path} ({why})")
    for files in found.values():                          # by the count of what was written down: a Pi without a network has no clock to go by
        files.sort(key=lambda f: (f[1].get("count") or 0, f[0].name))
    return found


def last_stop(found):
    """The stage that stopped last. Stage 2 ran on the PC, with a count and a clock of its own."""
    ends = {number: files[-1][1] for number, files in found.items()}
    pi = max((n for n in ends if n != 2), key=lambda n: (ends[n].get("count") or 0, ends[n].get("began") or ""), default=None)
    stopped = [n for n in (pi, 2) if n in ends and ends[n].get("verdict") != "PASS"] or [n for n in ends if ends[n].get("verdict") != "PASS"]
    return max(stopped, key=lambda n: ends[n].get("began") or "") if stopped else max(found)


def revision_of(digest, most=60):
    """The commit of this copy's history whose program that was, or None. Another branch or changed files: None too."""
    def git(*args, **more):
        return subprocess.run(["git", "-C", str(ROBOT.parent), *args], capture_output=True, check=True, **more).stdout
    try:
        for commit in git("log", "--all", f"-{most}", "--format=%h", "--", "robot/soduck").decode().split():
            with tempfile.TemporaryDirectory() as folder:
                with tarfile.open(fileobj=io.BytesIO(git("archive", commit, "robot/soduck"))) as files:
                    files.extractall(folder, filter="data")
                if stage.program_digest(Path(folder) / "robot" / "soduck") == digest:
                    return commit
    except (OSError, TypeError, subprocess.CalledProcessError, tarfile.TarError):       # TypeError: a Python older than the filter
        pass
    return None


def share(row):
    """How much of its limit a reading used, 1 at the limit; None if it has no limit or no value."""
    value, low, high = row.get("value"), row.get("low"), row.get("high")
    if not isinstance(value, (int, float)) or low is None and high is None:
        return None
    if value != value:
        return float("inf")
    if low is not None and high is not None and low < 0 < high:          # each side has its own
        return value / high if value >= 0 else value / low
    if low is not None and high is not None and low != 0:                # in a band: from its middle
        return abs(value - (low + high) / 2) / ((high - low) / 2)
    if high is not None:
        return abs(value) / abs(high) if high else (0.0 if value <= 0 else float("inf"))
    return low / value if value > 0 else float("inf")


def told(row, sound):
    value, unit = row.get("value"), f" {row['unit']}" if row.get("unit") else ""
    if value is None:
        text = ("yes" if row.get("ok") else "NO") + (f" ({row['seen']})" if row.get("seen") else "")
    if value is None and (row.get("low") is not None or row.get("high") is not None):
        value, unit = "no number", ""
    if value is not None:
        limits = [f"at least {row['low']:g}" if row.get("low") is not None else "", f"at most {row['high']:g}" if row.get("high") is not None else ""]
        limits = " and ".join(t for t in limits if t)
        text = (f"{value:.3g}" if isinstance(value, (int, float)) else str(value)) + unit + (f", {limits} wanted" if limits else "")
        if isinstance(sound.get(row["name"]), (int, float)):
            text += f"; the rehearsal's sound robot: {sound[row['name']]:.3g}"
    return f"{row.get('step')}: {row['name']}: {text}"


def lines_of(name, files=("stage*.py",)):
    """Where the program judges this: the lines whose own words, between the parts that change, are all in the name."""
    out = []
    for path in sorted({p for f in files for p in (ROBOT / "soduck").glob(f)}):
        for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
            for text in re.findall(r"""(?:reading|check|note|Stop)\(f?"([^"]+)\"""" if len(files) == 1 else r"""f?"([^"]+)\"""", line):
                fixed = [t.strip(" :,") for t in re.split(r"\{[^{}]*\}", text)]
                fixed = [t for t in fixed if t]
                if sum(map(len, fixed)) >= 6 and all(t in name for t in fixed):
                    out.append((sum(map(len, fixed)), f"robot/soduck/{path.name}:{number}"))
    return [where for size, where in sorted(out, reverse=True) if size == max(out)[0]]


def posture_of(rows, gaps):
    """The trunk, the feet, the command and the loop: what a fall or a stumble shows in."""
    out, begun = [], rows[0]["t"]
    imu, lean, watch = [(r["t"], r["imu"]) for r in rows if r.get("imu") is not None], [], watches.FallWatch()
    for k, (t, reading) in enumerate(imu):                                # with the gyro, as FallWatch does it: a step alone moves the accelerometer by 40 deg
        watch.update(config.LOOP_S, np.mean([i[3:6] for _, i in imu[:2]], axis=0) if k == 0 else np.array(reading[3:6]), False, gyro=np.array(reading[:3]))
        if watch.up is not None and np.isfinite(watch.up).all():
            lean.append((t, *(math.degrees(math.asin(max(-1.0, min(1.0, -float(v))))) for v in watch.up[:2])))
    if lean:
        worst = max(lean, key=lambda e: math.hypot(*e[1:]))

        def words(e):
            return f"{abs(e[1]):.0f} deg nose {'down' if e[1] > 0 else 'up'}, {abs(e[2]):.0f} deg to its {'left' if e[2] > 0 else 'right'}, {e[0] - begun:.1f} s after its start"
        out.append(f"   the trunk: at the most {words(worst)}; at the end {words(lean[-1])}; {len(rows) - len(imu)} cycles without a reading")
    for foot, side in enumerate(("left", "right")):
        seen = [bool(r["feet"][foot]) for r in rows if r.get("feet") is not None]
        if seen:
            out.append(f"   the {side} foot's switch closed for {100 * sum(seen) / len(seen):.0f} % of it, opened {sum(a and not b for a, b in zip(seen, seen[1:]))} times")
    if gaps:
        late = sorted(range(len(gaps)), key=lambda k: -gaps[k])[:3]
        out.append(f"   the loop: 95 % of its turns within {1000 * sorted(gaps)[int(0.95 * len(gaps))]:.0f} ms, the longest " + ", ".join(f"{1000 * gaps[k]:.0f} ms at {rows[k]['t'] - begun:.1f} s" for k in late))
    turns = [r["turn_s"] for r in rows if r.get("turn_s") is not None]
    if turns:
        out.append(f"   of it the program's own work, the policy included: {1000 * statistics.median(turns):.0f} ms in the middle, {1000 * max(turns):.0f} ms at the most")
    walks = [r["command"] for r in rows if r.get("policy") and r.get("command")]
    if walks:
        out.append(f"   the policy walked in {len(walks)} cycles; the last command: {', '.join(f'{v:.2f}' for v in walks[-1])}")
    return out


def of_servo(i, rows, at_stop):
    """The servo that a stop names, up to the stop: whether it let go, was held, hung or only missed an answer shows here."""
    config_of, k = {**{v: ("leg_goal", n) for n, v in enumerate(config.LEG_IDS[j] for j in config.STUDY_LEGS)}, **{v: ("arm_goal", n) for n, v in enumerate(config.ARM_IDS[j] for j in config.ARM)}}, str(i)
    rows = rows[:next((n for n, r in enumerate(rows) if r.get("stopped")), len(rows)) + 1]            # after the stop the program looks on for a second or three
    out, end = [f"\nServo {i} ({JOINTS.get(i, '?')}), which the stop names:"], rows[-1]["t"]

    def get(r, key):
        return (r.get(key) or {}).get(k)

    def angle(r, key):
        where, n = config_of.get(i, (None, 0))
        values = r.get(where) if key == "goal" else r.get("present")
        return None if values is None or where is None else 57.29578 * float(values[n if key == "goal" or where == "leg_goal" else 10 + n])
    out.append("  s before the stop: goal, angle (deg), load (0.1 %), current, warmth (C), silent, asked twice")
    for r in [*rows[-250:-10:40], *rows[-10:]]:
        shown = [angle(r, "goal"), angle(r, "present"), get(r, "load"), get(r, "current_raw"), get(r, "temperature")]
        out.append(f"  {end - r['t']:5.2f}: " + ", ".join("-" if v is None else f"{v:.1f}" if isinstance(v, float) else str(v) for v in shown)
                   + (", SILENT" if i in (r.get("missing") or []) else "") + (", asked twice" if isinstance(r.get("asked_again"), list) and i in r["asked_again"] else ""))
    loads = [(r["t"], get(r, "load")) for r in rows if get(r, "load") is not None]
    if loads:
        limit = (at_stop.get(k) or {}).get("Torque_Limit")
        out.append(f"  its largest load in these {end - rows[0]['t']:.0f} s: {max(abs(v) for _, v in loads)}" + (f" of the {limit} that it may push with" if limit else ""))
        zeros = next((n for n, (_, v) in enumerate(reversed(loads)) if v), len(loads))
        if 3 <= zeros < len(loads):
            out.append(f"  its load fell to 0 {end - loads[-zeros][0]:.2f} s before the stop and stayed there: it let go")
    state = [(angle(r, "present"), get(r, "load"), get(r, "current_raw")) for r in rows if get(r, "load") is not None]
    same = next((n for n, s in enumerate(reversed(state)) if s != state[-1]), len(state))
    if state and same >= 25 and state[-1][1] and state[-1][0] is not None:
        out.append(f"  angle, load and current are the same in its last {same} answers: it hangs, or something holds it that it does not push against")
    if at_stop:
        now = at_stop.get(k) or {}
        out.append("  right after the stop it " + ("did not answer" if now.get("Torque_Enable") is None else "answered, its torque " + ("on" if now["Torque_Enable"] else "OFF")))
        ids = [n for n in ((i - 1, i + 1) if i % 10 else (i + 1,)) if str(n) in at_stop]
        out.append("  its neighbours by number: " + ", ".join(f"{n} {'silent' if at_stop[str(n)].get('Torque_Enable') is None else 'answered'}" for n in ids))
    return out


def motion(path):
    """One recording in a few lines: what its servos did."""
    broken = []
    try:
        rows = latency.load(path, broken=broken)
    except OSError as why:
        return [f"{path.name}: cannot be read ({why})"]
    if not rows:
        return [f"{path.name}: " + (f"cannot be read ({broken[0]})" if broken else "empty")]
    out = [f"{path.name}: damaged after its first {len(rows)} cycles ({broken[0]}); these are read"] if broken else []
    out += [f"{path.name}: {len(rows)} cycles, {rows[-1]['t'] - rows[0]['t']:.1f} s, " + ", ".join(sorted({str(r.get('mode')) for r in rows}))]
    if run := rows[0].get("run"):
        out.append(f"   a walk that ended {run['ended']}, with the program {run['program']} and the policy {run['policy_sha256'][:12]}; the last it said: {' | '.join(run['said'][-6:]) or '-'}")
    gaps = [0.0 if b.get("gap") else b["t"] - a["t"] for a, b in zip(rows, rows[1:])]
    out += [f"   {r['gap']:.0f} s are left out before {r['t'] - rows[0]['t']:.1f} s: nothing happened there, as a rule it lay parked" for r in rows if r.get("gap")]
    missing = {}
    for r in rows:
        for i in r.get("missing") or []:
            missing[i] = missing.get(i, 0) + 1
    out += [f"   servo {i} ({JOINTS.get(int(i), '?')}) silent in {n} cycles" + (", the last one among them" if i in (rows[-1].get("missing") or []) else "") for i, n in sorted(missing.items())]
    asked = [r.get("asked_again") or 0 for r in rows]                    # a number, before 2026-12-28
    ids = Counter(i for a in asked if isinstance(a, list) for i in a)
    if any(asked):
        out.append(f"   cycles with an answer asked for twice: {sum(map(bool, asked))}" + (", most often of servo " + ", ".join(f"{i} ({n})" for i, n in ids.most_common(3)) if ids else ""))
    errors = Counter((i, e) for r in rows for i, e in (r.get("errors") or {}).items())
    out += [f"   servo {i} ({JOINTS.get(int(i), '?')}) reported status {e:#04x} in {n} cycles" for (i, e), n in errors.most_common(5)]
    out += posture_of(rows, gaps)
    for key, word, worst in (("temperature", "warmest", max), ("voltage_by_id", "lowest supply", min)):
        seen = {i: worst(r[key][i] for r in rows if (r.get(key) or {}).get(i) is not None) for i in {i for r in rows for i in r.get(key) or {}}}
        if seen:
            i = worst(seen, key=seen.get)
            out.append(f"   {word}: servo {i} ({JOINTS.get(int(i), '?')}) {seen[i]:g} {'C' if key == 'temperature' else 'V'}, the middle one {statistics.median(seen.values()):g}")
    _, goal, present = latency.series(rows)
    off = abs(present - goal)
    whole = off[~(off != off).any(axis=1)]
    if len(whole):
        most = [float(v) * 57.29578 for v in whole.max(axis=0)]
        for k in sorted(range(16), key=lambda k: -most[k])[:3]:
            out.append(f"   {latency.JOINTS[k]} behind its goal, as it was sent, by at most {most[k]:.1f} deg, at the end by {float(whole[-1][k]) * 57.29578:.1f}")
    return out


def by_name(notes):
    out = {}
    for r in notes:
        out.setdefault((r.get("step"), r["name"]), []).append(r["value"])
    return out


def around(folder):
    """What the program kept beside a stop's readings: the servos' registers, the Pi, and its last words."""
    out = []
    try:
        servos = json.loads((folder / "at_stop.json").read_text(encoding="utf-8"))
        out.append("\nThe servos as it stopped:")
        for name in ("Torque_Enable", "P_Coefficient", "Lock"):
            by = {}
            for i, row in servos.items():
                by.setdefault(row.get(name), []).append(i)
            out.append(f"  {name}: " + "; ".join(f"{'no answer' if v is None else v}: {', '.join(ids)}" for v, ids in sorted(by.items(), key=lambda e: -len(e[1]))))
        out.append("  Status: " + (", ".join(f"servo {i} {row['Status']:#04x}" for i, row in servos.items() if row.get("Status")) or "nothing to report"))
        if len({row.get("Torque_Enable") for row in servos.values()} - {None}) > 1:
            out.append("  Torque_Enable 0 where others have 1: it let go by itself, or lost its supply for a moment. The registers do not tell which: the program sends goals anew in every turn.")
        if any(servos.get(str(i), {}).get("P_Coefficient") == 2 for i in config.LEG_IDS.values()):
            out.append("  P 2 at the legs: the soft start after the torque comes on, and no fault")
    except (OSError, ValueError):
        pass
    try:
        loads, changed = json.loads((folder / "loads.json").read_text(encoding="utf-8")), []
        for motion_of, times in loads.items():
            for joint, now in times[0].items():
                then = times[-1].get(joint)
                if joint != "at" and now and then and abs(now[0] - then[0]) > max(40.0, 0.25 * abs(then[0])):
                    changed.append((abs(now[0] - then[0]), f"  {motion_of}, {joint}: load {then[0]:g} on {times[-1]['at']}, {now[0]:g} on {times[0]['at']}; behind its goal {then[2]:g} and {now[2]:g} deg"))
        if changed:
            out += ["\nThe same posture, another load than before (0.1 % of the servo's largest torque): a part that gives, a horn that slipped, or another weight:"]
            out += [t for _, t in sorted(changed, reverse=True)[:8]]
    except (OSError, ValueError):
        pass
    try:
        pi = json.loads((folder / "pi.json").read_text(encoding="utf-8"))
        out.append("\nThe Pi as it stopped: " + ", ".join(f"{k} {pi[k]}" for k in ("throttled", "temperature", "load", "up_s", "card_free_mb") if pi.get(k) not in (None, "") and "No such file" not in str(pi[k])))
        out += [f"  its state was not read: {pi['failed']}"] if pi.get("failed") else []
        out += [f"  {t}" for t in [t for t in pi.get("kernel") or [] if re.search("error|fail|reset|disconnect|under|timed? ?out|thrott|read-only", t, re.I)][-6:]]
    except (OSError, ValueError):
        pass
    try:
        out += ["\nThe last it said and was told (seconds, by the recordings' clock); the whole is in said.txt:"]
        out += [f"  {t}" for t in (folder / "said.txt").read_text(encoding="utf-8").splitlines()[-20:]]
    except OSError:
        out.pop()
    return out


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("folder")
    p.add_argument("--stage", type=int, choices=range(1, 7))
    p.add_argument("--notes", action="store_true", help="the figures without a limit too")
    args = p.parse_args(argv)
    if zipfile.is_zipfile(Path(args.folder).expanduser()):
        folder = Path(tempfile.mkdtemp(prefix="so-duck-record-"))
        with zipfile.ZipFile(Path(args.folder).expanduser()) as pack:
            for info in pack.infolist():                                  # the order of the recordings is in their times
                at = time.mktime(info.date_time + (0, 0, -1))
                os.utime(pack.extract(info, folder), (at, at))
        args.folder = folder
    if re.search(r"\.jsonl(\.gz)?$", str(args.folder)) and Path(args.folder).expanduser().is_file():       # a walk's, or one motion of a stage
        print("\n".join(motion(Path(args.folder).expanduser())))
        return 0
    found = tries(args.folder)
    if not found and (walks := sorted(Path(args.folder).expanduser().glob("*.jsonl*"), key=lambda p: p.name)):
        print("\n".join(motion(walks[-1])))
        return 0
    if not found:
        print(f"no stage's record under {args.folder}")
        return 2
    mine, sounds = stage.program_digest(), json.loads(SOUND.read_text(encoding="utf-8")) if SOUND.exists() else {}
    print("Every try, by the clock of the computer that ran it:")
    for number in sorted(found):
        for path, data in found[number]:
            print(f"  stage {number}  {data.get('began')}  {data.get('verdict')}" + (f" at \"{data.get('stopped_at')}\": {data.get('what')}" if data.get("verdict") != "PASS" else "")
                  + ("" if data.get("program") == mine else f"   [another program than this copy's: {data.get('program')}]"))
    number = args.stage or last_stop(found)
    if number not in found:
        print(f"no record of stage {number}")
        return 2
    path, data = found[number][-1]
    sound, rows = sounds.get(str(number), {}), data.get("readings") or []
    print(f"\nStage {number}, the last try: {data.get('verdict')} ({path})")
    if data.get("program") != mine:
        commit = revision_of(data.get("program"))
        print("  It ran another program than this copy's: " + (f"that of {commit}, so look at the code there (git worktree add ../then {commit})" if commit else
                                                               "of none of this history's last commits. git fetch may bring it"))
    if data.get("verdict") != "PASS":
        print(f"  stopped at \"{data.get('stopped_at')}\": {data.get('what')}\n  it told to do: {data.get('do')}")
        watch = not rows or rows[-1].get("ok") is not False                # no reading was outside: a watch of the program's own ended it
        for where in (lines_of(str(data.get("what")), ("controller.py", "watches.py", "modes.py", "drive.py")) if watch else [])[:3] or lines_of(str(data.get("what"))) or lines_of(str(data.get("what")), ("armprep.py", "servotools.py", "bus.py", "hwi.py"))[:3]:
            print(f"  judged in {where}")
        last = path.parent / stage.LAST
        ids = [int(i) for i in re.findall(r"\d+", " ".join(re.findall(r"servos? \d+|\[[\d, ]+\]", str(data.get("what"))))) if int(i) in JOINTS]
        if ids and last.is_file():
            try:
                at_stop = json.loads((path.parent / "at_stop.json").read_text(encoding="utf-8"))
            except (OSError, ValueError):
                at_stop = {}
            cycles = latency.load(last, broken=[])
            for i in ids[:2] if cycles else ():
                print("\n".join(of_servo(i, cycles, at_stop)))
    bad = [r for r in rows if r.get("ok") is False]
    print("\nOutside its limit:" if bad else "\nNo reading outside its limit.")
    for r in bad:
        print("  " + told(r, sound))

    def as_sound(r):
        """No nearer to its limit than the sound robot's: no news."""
        return isinstance(sound.get(r["name"]), (int, float)) and share(r) is not None and share(r) <= 1.02 * share(r | {"value": sound[r["name"]]})
    close = sorted((r for r in rows if r.get("ok") and (share(r) or 0) >= CLOSE and not as_sound(r)), key=share, reverse=True)
    if close:
        print(f"\nWithin its limit, but over {CLOSE:.0%} of it:")
        for r in close[:12]:
            print("  " + told(r, sound))
    unlike = [(abs(r["value"] - sound[r["name"]]), r) for r in rows if share(r) is not None and share(r) < CLOSE and isinstance(sound.get(r["name"]), (int, float)) and not as_sound(r)]
    unlike = sorted(((d / (r["high"] if r.get("high") else r["low"]), r) for d, r in unlike if (r.get("high") or r.get("low"))), key=lambda e: -e[0])
    unlike = [r for d, r in unlike if d > 0.25]
    if unlike:
        print("\nFar from the rehearsal's sound robot, though inside its limit:")
        for r in unlike[:12]:
            print("  " + told(r, sound))
    notes = [r for r in rows if "ok" not in r]
    if notes and not args.notes:
        print(f"\n{len(by_name(notes))} figures were noted without a limit: --notes shows them")
    if notes and args.notes:
        print("\nNoted, without a limit:")
        for (step, name), values in by_name(notes).items():
            print(f"  {step}: {name}: {', '.join(map(str, values[-8:]))}")
    before = {r["name"]: (r, d.get("began")) for _, d in found[number][:-1] for r in d.get("readings") or [] if share(r) is not None}
    before = sorted((e for n, e in before.items() if n not in {r["name"] for r in rows}), key=lambda e: -share(e[0]))
    if before:
        print("\nFrom its earlier tries, the readings that this one did not take again, those nearest to their limits first:")
        for r, began in before[:8]:
            print(f"  {began}  {told(r, sound)}")
    if data.get("first"):
        print(f"\nBefore it was found that no servo answers, the stop was: {data['first']}")
    if data.get("verdict") != "PASS" and data.get("what") != stage.BY_HAND:      # else what lies there is of another try
        print("\n".join(around(path.parent)))
    recordings = sorted((f for f in path.parent.glob("*.jsonl.gz") if not f.name.startswith("new_")), key=lambda f: (f.name == stage.LAST, f.stat().st_mtime))
    if recordings:
        print(f"\nIts {len(recordings)} recordings; the last written:")
        for f in recordings[-2:]:
            for line in motion(f):
                print("  " + line)
        print("  the others: motion() in this file, or python robot/tools/latency.py FILE")
    return 0


if __name__ == "__main__":
    sys.exit(main())
