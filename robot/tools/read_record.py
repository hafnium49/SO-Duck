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
import os
import re
import statistics
import subprocess
import sys
import tarfile
import tempfile
import time
import zipfile
from pathlib import Path

ROBOT = Path(__file__).resolve().parents[1]
SOUND = ROBOT.parent / "spikes" / "rehearsal" / "sound.json"
sys.path[:0] = [str(ROBOT), str(ROBOT / "tools")]

import latency  # noqa: E402
from soduck import config, stage  # noqa: E402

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


def lines_of(name):
    """Where the program judges this: the lines whose own words, between the parts that change, are all in the name."""
    out = []
    for path in sorted((ROBOT / "soduck").glob("stage*.py")):
        for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
            for text in re.findall(r"""(?:reading|check|note|Stop)\(f?"([^"]+)\"""", line):
                fixed = [t.strip(" :,") for t in re.split(r"\{[^{}]*\}", text)]
                fixed = [t for t in fixed if t]
                if sum(map(len, fixed)) >= 6 and all(t in name for t in fixed):
                    out.append((sum(map(len, fixed)), f"robot/soduck/{path.name}:{number}"))
    return [where for size, where in sorted(out, reverse=True) if size == max(out)[0]]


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
    gaps = [b["t"] - a["t"] for a, b in zip(rows, rows[1:])]
    if gaps and max(gaps) > 0.1:
        k = gaps.index(max(gaps))
        out.append(f"   the longest wait for a cycle {max(gaps):.2f} s, {rows[k]['t'] - rows[0]['t']:.1f} s after its start")
    missing = {}
    for r in rows:
        for i in r.get("missing") or []:
            missing[i] = missing.get(i, 0) + 1
    out += [f"   servo {i} ({JOINTS.get(int(i), '?')}) silent in {n} cycles" for i, n in sorted(missing.items())]
    asked = sum(r.get("asked_again") or 0 for r in rows)
    if asked:
        out.append(f"   answers asked for twice: {asked}")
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
            out.append(f"   {latency.JOINTS[k]} behind its goal by at most {most[k]:.1f} deg, at the end by {float(whole[-1][k]) * 57.29578:.1f}")
    return out


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("folder")
    p.add_argument("--stage", type=int, choices=range(1, 7))
    args = p.parse_args(argv)
    if zipfile.is_zipfile(Path(args.folder).expanduser()):
        folder = Path(tempfile.mkdtemp(prefix="so-duck-record-"))
        with zipfile.ZipFile(Path(args.folder).expanduser()) as pack:
            for info in pack.infolist():                                  # the order of the recordings is in their times
                at = time.mktime(info.date_time + (0, 0, -1))
                os.utime(pack.extract(info, folder), (at, at))
        args.folder = folder
    found = tries(args.folder)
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
        for where in lines_of(str(data.get("what"))):
            print(f"  judged in {where}")
    bad = [r for r in rows if r.get("ok") is False]
    print("\nOutside its limit:" if bad else "\nNo reading outside its limit.")
    for r in bad:
        print("  " + told(r, sound))
    close = sorted((r for r in rows if r.get("ok") and (share(r) or 0) >= CLOSE), key=share, reverse=True)
    if close:
        print(f"\nWithin its limit, but over {CLOSE:.0%} of it:")
        for r in close[:12]:
            print("  " + told(r, sound))
    unlike = [(abs(r["value"] - sound[r["name"]]), r) for r in rows if share(r) is not None and share(r) < CLOSE and isinstance(sound.get(r["name"]), (int, float))]
    unlike = sorted(((d / (r["high"] if r.get("high") else r["low"]), r) for d, r in unlike if (r.get("high") or r.get("low"))), key=lambda e: -e[0])
    unlike = [r for d, r in unlike if d > 0.25]
    if unlike:
        print("\nFar from the rehearsal's sound robot, though inside its limit:")
        for r in unlike[:12]:
            print("  " + told(r, sound))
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
