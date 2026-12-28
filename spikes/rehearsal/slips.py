"""What the stages do when the person slips. On the simulated bus, stages 3 to 6, each case a run of its own.

    python spikes/rehearsal/slips.py [--processes 4] [--only WORDS] [--write]

not done: Enter at a prompt, without doing what it asks. Only prompts that the simulation can tell apart from done ones.
again:    after each stop that the stages' tests bring about, the same command in a new process, with the fault put right.
--write: the outcomes go into slips.txt.
"""

import argparse
import re
import sys
import tempfile
from collections import Counter
from multiprocessing import Pool
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parents[1] / "robot" / "tests"), str(HERE.parents[1] / "robot")]

import test_stage_robot as tests  # noqa: E402

FEET_ON_BLOCKS = (True, True)


def start(folder, stage):
    rig, _ = tests.duck(folder, stage, targets=("20", "29", "19") if stage == 3 else ("20",))
    rig.body.feet = FEET_ON_BLOCKS
    if stage == 5:
        tests.cleared(rig)
    if stage == 6:
        rig.pickups = 1
    return rig


def verdict(rig):
    return " ".join([t for t in rig.said if re.match(r"\s*(PASS|STOP): ", t)][-1].split()).replace(" Then run the same command again: it goes on from here.", "")


def not_done(stage, key):
    with tempfile.TemporaryDirectory() as folder:
        rig, met = start(Path(folder), stage), []
        where = rig.hands.answers if key in rig.hands.answers else rig.on_say
        where[key] = lambda _: met.append(1)
        tests.take(rig, stage)
        return verdict(rig) if met else None


def cases():
    """{(stage, name): (the steps taken, the fault)} of every stop that the tests bring about."""
    out = {(3, name): (keys, change) for name, keys, change, _ in tests.STAGE_3}
    for stage, test in ((4, tests.test_stage_4_stops), (5, tests.test_stage_5_stops), (5, tests.test_stage_5_stops_on_what_only_the_walk_shows), (6, tests.test_stage_6_stops)):
        out |= {(stage, p.id): ((), p.values[0]) for m in test.pytestmark if m.name == "parametrize" for p in m.args[1]}
    return out


def again(stage, name):
    keys, change = cases()[stage, name]
    with tempfile.TemporaryDirectory() as folder:
        rig = start(Path(folder), stage)
        if name == "a foot switch open":                 # with the feet on their blocks nobody has to press them
            rig.body.feet = (False, False)
        change(rig)
        if tests.take(rig, stage, *keys) != 1:
            return "did not stop: " + verdict(rig)
        steps, fell = (rig.record / "stages.json").read_text(), rig.progress.fell() is not None
        stored = rig.config.read_text()
        rig = start(Path(folder), stage)                 # the fault is gone, and the steps that passed stay passed, as they do for the person
        (rig.record / "stages.json").write_text(steps)
        rig.config.write_text(stored)
        if fell:
            tests.looked_over(rig)
        tests.take(rig, stage)
        return verdict(rig)


def run(job):
    kind, stage, name = job
    try:
        return job, (not_done if kind == "not done" else again)(stage, name)
    except Exception as exc:                             # shown, and counted as neither
        return job, f"failed: {type(exc).__name__}: {exc}"


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--processes", type=int, default=4)
    p.add_argument("--only", default="")
    p.add_argument("--write", action="store_true")
    args = p.parse_args()
    jobs = []
    for stage in (3, 4, 5, 6):
        with tempfile.TemporaryDirectory() as folder:
            rig = start(Path(folder), stage)
            jobs += [("not done", stage, key) for key in [*rig.hands.answers, *rig.on_say]]
    jobs += [("again", stage, name) for stage, name in cases()]
    jobs = [j for j in jobs if args.only in " ".join(map(str, j))]
    with Pool(args.processes) as pool:
        found = {}
        for job, said in pool.imap_unordered(run, jobs):
            if said is not None:
                found[job] = said
                print(*job, "|", said[:200], flush=True)
    lines = ["Slips of the person in stages 3 to 6, on the simulated bus. Nothing here is hardware."]
    for kind, title in (("not done", "Enter, without doing what the prompt asks"), ("again", "The same command again after a stop, the fault put right")):
        mine = [(job, said) for job in jobs if job[0] == kind and (said := found.get(job)) is not None]
        count = Counter("PASS" if said.startswith("PASS") else "STOP" if said.startswith("STOP") else "failed" for _, said in mine)
        lines += ["", f"{title}: {len(mine)} runs, {', '.join(f'{n} {what}' for what, n in sorted(count.items()))}"]
        lines += [f"  stage {stage}, {name}: {said if kind == 'not done' or not said.startswith('PASS') else 'PASS'}" for (_, stage, name), said in mine]
    text = "\n".join(lines) + "\n"
    print("\n" + text)
    if args.write:
        (HERE / "slips.txt").write_text(text, encoding="utf-8")
    # a jaw whose zero was off needs a new zero, from stage 2, and says so: the one stop that a second try may have
    return 1 if any(k[0] == "again" and not v.startswith("PASS") and "take stage 2 again" not in v for k, v in found.items()) else 0


if __name__ == "__main__":
    sys.exit(main())
