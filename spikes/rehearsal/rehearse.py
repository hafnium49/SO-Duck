"""The bring-up from the arm's servos to the floor pickup, one stage after the other, as the owner will type it.

    python spikes/rehearsal/rehearse.py --upstream CLONE [--stages prepare,1,2] [--room FOLDER] [--slips] [--write]

`bash robot/stage.sh prepare`, then 1 to 6, each a real run of that command against a stand-in Duck: ssh and scp reach a
made-up home folder, and the Python that they start there runs the program that stage.sh has sent, on the simulated bus
(in_the_room.py). Nothing is carried over by hand: what stage 3 knows of the arm's zeros is what stage 2 measured, on servos
that `prepare` has written, and every posture is reached. --upstream: a clone of Open_Duck_Mini_Runtime that has c1876c5.
--room: where the made-up homes are kept. After a run that was broken off, `--room FOLDER --stages 4,5,6` goes on from stage 4.
--slips: each stage is ended by hand half way and started again, as somebody will who is called to the door.
--write: the summary goes into rehearsal.txt.
"""

import argparse
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
ROBOT, TESTS = ROOT / "robot", ROOT / "robot" / "tests"
sys.path[:0] = [str(TESTS), str(ROBOT)]

import numpy as np  # noqa: E402
import test_stage_command as desk  # noqa: E402
from test_walk import POLICY_JOINTS  # noqa: E402
from made_up_policy import policy_of  # noqa: E402

LEGS_OFF = {"left_knee": 0.05, "right_ankle": -0.02, "left_hip_roll": 0.03}         # rad: the seller's own offsets in the Duck's configuration


class Room:
    """The PC's home folder, the Duck's, and what stands between them (as test_stage_command.py's desk)."""

    def __init__(self, folder, upstream):
        self.folder, self.pc, self.pi, self.upstream = folder, folder / "pc", folder / "pi", Path(upstream).resolve()
        self.home = self.pi / "home"
        if not (folder / "made").exists():
            self.make()
            (folder / "made").touch()

    def make(self):
        python = f'exec {sys.executable} {HERE / "in_the_room.py"} "$@"'
        write = desk.write
        for name, text in (("ssh", desk.SSH), ("scp", desk.SCP), ("sleep", "#!/bin/bash\nexec /bin/sleep 0.1\n")):
            write(self.folder / "bin" / name, text)
        for name, text in desk.PI.items():
            write(self.pi / "bin" / name, text)
        write(self.home / ".virtualenvs/open-duck-mini-runtime/bin/python",
              f'#!/bin/bash\ncase $* in *"-m soduck stage"* | *"soduck_walk.py"*) {python};; *"import serial"*) exit 0;; *) exec {sys.executable} "$@";; esac\n')
        write(self.pc / ".so-duck/venv/bin/python",
              f'#!/bin/bash\ncase $* in *"-m soduck stage"* | *"-m soduck prepare"*) {python};; *"import "*) exit 0;; *) exec {sys.executable} "$@";; esac\n')
        write(self.home / ".bashrc", desk.BASHRC)
        write(self.home / ".profile", '. "$HOME/.bashrc"\n')
        write(self.home / "duck_config.json", json.dumps({"joints_offsets": dict.fromkeys(POLICY_JOINTS, 0.0) | LEGS_OFF, "start_paused": True, "imu_upside_down": False,
                                                          "expression_features": {}}))
        theirs = self.home / "Open_Duck_Mini_Runtime"
        subprocess.run(["git", "clone", "--quiet", str(self.upstream), str(theirs)], check=True)
        subprocess.run(["git", "-C", str(theirs), "checkout", "--quiet", "--detach", "c1876c5"], check=True)
        rng = np.random.default_rng(5)
        (theirs / "scripts/BEST_WALK_ONNX_2.onnx").write_bytes(policy_of(rng.normal(0, 0.1, (101, 14)), np.zeros((101, 14)), rng.normal(0, 0.1, 14)))
        write(theirs / "imu_calib_data.pkl", "the seller's calibration")
        write(self.pi / "boot", "first\n")
        (self.pi / "walking").touch()
        write(self.pi / "networks", "802-11-wireless\nloopback\n")
        write(self.pc / ".so-duck/sitting.env", 'SODUCK_TARGET="test@old test@pi"\n')
        self.policy()

    def policy(self):
        """A policy that stands at the walking hub, with a contract, a clearance and a gate of its own. On a command it steps as far as a stage
        can see: both hips turn to and fro, and the soles stay flat. The gate's limits and commands are those of the file in the program."""
        from soduck import config, library
        from soduck.hwi import HWI
        from test_walk import policy_files
        first, hub = HWI(bus=SimpleNamespace()).init_pos, dict(zip(config.STUDY_LEGS, library.load()[0]["walking"].hub[:10]))
        stands = np.array([(hub.get(n, first[n]) - first[n]) / 0.25 for n in config.POLICY_JOINTS])
        path = self.pc / "Downloads" / "walk.onnx"
        path.parent.mkdir(parents=True)
        stride, told = np.zeros((101, 14)), np.zeros((101, 14))
        for n in ("left_hip_yaw", "right_hip_yaw"):      # the observation holds the command at 6 to 8, and ends with the stride's cosine and sine
            stride[100, config.POLICY_JOINTS.index(n)] = 1.0
            told[6:9, config.POLICY_JOINTS.index(n)] = 2.5, 2.5, 0.5
        path.write_bytes(policy_of(stride, told, stands))
        gate = json.loads((ROBOT / "soduck/data/walk_gate.json").read_text())
        real = json.loads((ROBOT / f"soduck/data/cleared/{gate['policy_sha256']}.json").read_text())
        contract, cleared = policy_files(path, cleared={k: real[k] for k in ("x", "y", "yaw", "fast_gait") if k in real} | {"model_sha256": gate["model_sha256"]})
        sha = hashlib.sha256(path.read_bytes()).hexdigest()
        gate |= {"policy_sha256": sha, "contract_sha256": hashlib.sha256(contract.read_bytes()).hexdigest()}
        desk.write(self.folder / "gate/walk_gate.json", json.dumps(gate, indent=1))
        desk.write(self.folder / f"gate/cleared/{sha}.json", json.dumps(json.loads(cleared.read_text()), indent=1))
        shutil.move(cleared, self.pc / ".so-duck/policy.cleared.json")

    def run(self, what, typed, slip="", answers=(), first=""):
        """first: typed at once. answers: typed one by one, each after another "Type y or n" is there, for what is typed ahead is no answer. `typed` comes after them."""
        for name in ("down",):                           # the Duck is switched on again
            (self.pi / name).unlink(missing_ok=True)
        env = os.environ | {"HOME": str(self.pc), "PATH": f"{self.folder / 'bin'}:{os.environ['PATH']}", "PI": str(self.pi), "FAULT": "", "SODUCK_WAIT": "1",
                            "SODUCK_UPSTREAM": str(self.upstream), "SODUCK_POLL": "0.2", "SODUCK_BOOT_WAIT": "5", "SODUCK_BOOT_WATCH": "1", "SODUCK_OFF_WAIT": "40",
                            "SODUCK_GATE": str(self.folder / "gate/walk_gate.json"), "REHEARSAL_GATE": str(self.folder / "gate/walk_gate.json"),
                            "REHEARSAL_ROOM": str(self.folder), "REHEARSAL_TESTS": str(TESTS), "REHEARSAL_LEGS_OFF": json.dumps(LEGS_OFF), "REHEARSAL_SLIP": slip, "OPENBLAS_NUM_THREADS": "1"}
        log = self.folder / f"{what.replace(' ', '_')}.log"
        had = log.read_text().count("Type y or n") if log.exists() else 0
        with open(log, "a") as out:
            command = subprocess.Popen(["bash", str(ROBOT / "stage.sh"), *what.split()], stdin=subprocess.PIPE, stdout=out, stderr=subprocess.STDOUT, text=True, env=env)
            command.stdin.write(first)
            command.stdin.flush()
            for n, answer in enumerate(answers, had + 1):
                while command.poll() is None and log.read_text().count("Type y or n") < n:
                    time.sleep(0.05)
                if command.poll() is not None:        # it has ended, with fewer questions
                    break
                time.sleep(0.2)
                command.stdin.write(answer)
                command.stdin.flush()
            command.communicate(typed)
        return command.returncode, log.read_text()


TYPED = {"prepare": "", "1": "\n\ny\n", "2": "\n", "3": "\ny\n", "4": "\ny\n", "5": "\ny\n", "6": "\ny\n", "walk": "\n\nn\n"}         # after stage.sh's own prompts; y: switch the Duck off


# with --slips: where the person ends each stage by hand, before starting the same command again
SLIPS = {"1": "Back to level", "2": "wrist_flex: take hold", "3": "Let the weight hang", "4": "Set it down on the floor", "5": "The robot is to walk", "6": "Pickup 3 of 5"}


NOT_ALWAYS = {"The gamepad's link is lost",               # only if it falls asleep
              "press the stop and leave it pressed"}        # only if it was not pressed as stage 2 began


def readings(room, stage):
    """The stage's last record, as the PC holds it."""
    folder = room.pc / "so-duck-record" / ("arm" if stage == "2" else "stages") / f"stage{stage}"
    files = sorted(folder.glob(f"stage{stage}_*.json"))
    return json.loads(files[-1].read_text()) if files else None


def nearest(rows, count=3):
    """The readings that came nearest to their limits: [(share of the limit used, name, value, limit)]."""
    out = {}
    for r in rows:
        if r.get("high") and r.get("value") is not None and r.get("low") in (None, 0):
            share, name = abs(r["value"]) / abs(r["high"]), re.sub(r"(study|walking) \S+:", r"\1 posture:", re.sub(r"^posture \S+:", "posture:", r["name"]))
            if share > out.get(name, (0,))[0]:
                out[name] = share, name, r["value"], r["high"], r.get("unit", "")
    return sorted(out.values(), reverse=True)[:count]


def plain(rows):
    """{a reading's name: its value}, what robot/tools/read_record.py holds a real robot's record against."""
    return {r["name"]: float(f"{r['value']:.3g}") for r in rows if isinstance(r.get("value"), (int, float)) and "ok" in r}


def upkeep(room):
    """The commands that stand between two walks (MAINTENANCE.md), one after the other. 0 if each says what it should."""
    for what, wanted, words in (("inspection", 0, "warmest servo"), ("inspected", 0, "Nothing was changed, so every pass stands"), ("changed mount 1", 0, "Now stage 1"), ("walk", 1, "STOP: not walking: ")):
        log = room.folder / f"{what.replace(' ', '_')}.log"
        before = len(log.read_text()) if log.exists() else 0
        code, said = room.run(what, "\n\n", **{"inspected": {"answers": ("y\n",) * 6}, "changed mount 1": {"answers": ("y\n",) * 6}, "walk": {"first": "\n", "answers": ("n\n",)}}.get(what, {}))      # to the walk: stage 1 has not been taken since the new mount went on
        if code != wanted or words not in said[before:]:
            print(what, code, said[before:][-1500:])
            return 1
    code, said = room.run("1", TYPED["1"])           # what stage 3 has left on the Duck by now must not stop it
    if code:
        print("stage 1 once more", code, said[-1500:])
    return code


def walked(folder, code, before):
    """The walk after the stages (robot/OPERATOR.md, A walk): the Duck has walked, was parked and switched itself off."""
    seen = [json.loads(t) for t in (folder / "seen.jsonl").read_text().splitlines()][before:]
    walk_s = seen[-1]["walked_s"] if seen else 0
    off = "shutdown -h now" in (folder / "pi/sudo.log").read_text()
    ok = code == 0 and seen and walk_s > 40 and off and not seen[-1]["torque_left"] and list((folder / "pc/so-duck-record/walks").glob("*.jsonl"))
    return (0 if ok else code or 1), f"walk: {'it walked twice, parked and switched itself off' if ok else 'NOT to its end'}, {seen[-1]['simulated_s'] / 60 if seen else 0:.0f} minutes on the robot's clock."


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--upstream", required=True)
    p.add_argument("--stages", default="prepare,1,2,3,4,5,6,walk,upkeep")
    p.add_argument("--room")
    p.add_argument("--slips", action="store_true", help="each stage is ended by hand half way, with Ctrl-C, and started again")
    p.add_argument("--write", action="store_true")
    p.add_argument("--by-the-clock", nargs="?", const="as it is", choices=("as it is", "slow"),
                   help="in real time, on the real serial library: three hours. slow: at about the Pi's pace (robot/tests/by_the_clock.py)")
    args = p.parse_args()
    os.environ["REHEARSAL_BY_THE_CLOCK"] = args.by_the_clock or ""
    folder = Path(args.room or tempfile.mkdtemp(prefix="so-duck-rehearsal-")).resolve()
    folder.mkdir(parents=True, exist_ok=True)
    room = Room(folder, args.upstream)
    revision = subprocess.run(["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"], capture_output=True, text=True).stdout.strip()
    lines, failed = [f"The bring-up rehearsed on the simulated bus, program {revision}. Nothing here is hardware.", ""], 0
    sound = {}
    for what in args.stages.split(","):
        before = len((folder / "seen.jsonl").read_text().splitlines()) if (folder / "seen.jsonl").exists() else 0
        began = time.time()
        slipped = ""
        if args.slips and what in SLIPS:
            code, _ = room.run(what, TYPED[what], SLIPS[what])
            slipped = f", after an end by hand at \"{SLIPS[what]}\"" if code else ", though it was to be ended by hand"
            before += 1
        if what == "upkeep":
            code = upkeep(room)
            lines.append(f"the commands after a walk: {'an inspection, a new mount, no walk on it before its stages, and stage 1 once more' if code == 0 else 'NOT as they should be'}.")
            print(lines[-1], f"({time.time() - began:.0f} s)", flush=True)
            failed += code
            continue
        code, said = room.run(what, TYPED[what])
        if what == "walk":
            code, line = walked(folder, code, before)
            lines.append(line)
            print(line, f"({time.time() - began:.0f} s)", flush=True)
            if code == 0:
                continue
        verdict = [t.strip() for t in said.splitlines() if re.match(r"\s*(PASS|STOP): ", t)][-1:] or ["no verdict"]
        lines.append(f"{what if what == 'prepare' else 'stage ' + what}: {verdict[0].rstrip('.')}{slipped}.")
        print(lines[-1], f"({time.time() - began:.0f} s)", flush=True)
        if what != "prepare" and (folder / "seen.jsonl").exists():
            seen, record = [json.loads(t) for t in (folder / "seen.jsonl").read_text().splitlines()][before:], readings(room, what)
            if seen and record:
                rows = record["readings"]
                sound[what] = plain(rows)
                judged = [r for r in rows if "ok" in r]
                lines.append(f"    {len(judged)} readings held against a limit; {len(seen[-1]['prompts'])} prompts end with Enter, {seen[-1]['without_enter']} without; "
                             f"{seen[-1]['simulated_s'] / 60:.0f} minutes on the robot's clock; torque left on: {seen[-1]['torque_left'] or 'none'}")
                for share, name, value, high, unit in nearest(rows):
                    lines.append(f"    nearest to its limit: {name} {value:.2f} of {high:.3g} {unit}".rstrip())
        if code != 0:
            failed += 1
            print("\n".join(said.splitlines()[-25:]))
            break
    if not failed and {"3", "4", "5", "6"} <= set(args.stages.split(",")):         # an act that waits for words no prompt says any more is an act not done
        acts = [json.loads(t)["acts"] for t in (folder / "seen.jsonl").read_text().splitlines()]
        never = sorted(k for k in set().union(*acts) - NOT_ALWAYS if not any(a.get(k) for a in acts))
        failed += bool(never)
        lines.append(f"What the person of the rehearsal can do and was never asked for: {'; '.join(never) or 'nothing'}.")
    text = "\n".join(lines) + "\n"
    print("\n" + text)
    print(f"the room: {folder}")
    if args.write and not failed:
        (HERE / "rehearsal.txt").write_text(text, encoding="utf-8")
        if len(sound) == 6:
            (HERE / "sound.json").write_text(json.dumps(sound, indent=0, sort_keys=True) + "\n", encoding="utf-8")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
