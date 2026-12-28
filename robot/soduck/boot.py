"""The seller's walking program at boot, switched off and shown to be off (BRINGUP.md stage 1). robot/stage.sh runs it on the Pi.

    python -m soduck.boot off       the lines of the login files that start it are switched off, each file copied first
    python -m soduck.boot check     after a restart: nothing walks, and a login starts nothing
    python -m soduck.boot look      before a later stage: nothing walks now
    python -m soduck.boot on        the login files as they were (the way back to the seller's program)

On the owner's Duck the console logs in by itself and a line in ~/.bashrc starts the program (DESIGN 7.12). Only the line is
switched off: the automatic login may stay, because it then starts nothing. A line is switched off by a `:` in front, the
shell's command that does nothing, so that an `if` around it stays whole. Whatever else could start the program is found by
the check, after a restart.
"""

import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

HOME = Path.home()
LOGIN = (".bashrc", ".profile", ".bash_profile", ".bash_login")
WALK = re.compile(r"v2_rl_walk|rl_walk_mujoco|Open_Duck_Mini_Runtime\S*\.(py|sh)\b|open-duck-mini-runtime/bin/python|(python3?|bash|sh|\./)\s*\S*(walk|duck)\S*\.(py|sh)\b")
OFF = ":  # switched off for the SO-Duck: "
KEPT = ".before-soduck"
WALKING = "v2_rl_walk"
RUNS = "the seller's program runs on the Duck"       # stage.sh knows these words
SETTLE_S = 40.0                         # the console has logged in by then
WATCH_S = float(os.environ.get("SODUCK_BOOT_WATCH", 30.0))     # and what waits for the network has started


def switched_off(text):
    """(text with every line that starts the walk switched off, those lines). A line continued with a backslash goes as one."""
    out, found, lines = [], [], text.splitlines()
    n = 0
    while n < len(lines):
        block = [lines[n]]
        while block[-1].endswith("\\") and n + len(block) < len(lines):
            block.append(lines[n + len(block)])
        n += len(block)
        whole = " ".join(line.rstrip("\\").strip() for line in block)
        if WALK.search(whole) and not whole.startswith(("#", ":")):
            found.append(whole)
            indent = block[0][:len(block[0]) - len(block[0].lstrip())]
            out += [indent + OFF + whole]
        else:
            out += block
    return "\n".join(out) + "\n", found


def off(home=HOME, say=print):
    """True when every login file that started the walk no longer does, and still reads as a shell file."""
    any_found = False
    for name in LOGIN:
        path = home / name
        if not path.is_file():
            continue
        text = path.read_text(encoding="utf-8", errors="surrogateescape")
        new, found = switched_off(text)
        if not found:
            continue
        any_found = True
        kept = path.with_name(name + KEPT)
        if not kept.exists():
            shutil.copy2(path, kept)
        trial = path.with_name(name + ".soduck-new")
        shutil.copy2(path, trial)
        trial.write_text(new, encoding="utf-8", errors="surrogateescape")
        good = subprocess.run(["bash", "-n", str(trial)], capture_output=True, text=True, stdin=subprocess.DEVNULL)
        if good.returncode != 0:
            trial.unlink()
            say(f"~/{name} would not read as a shell file afterwards; it is as it was: {good.stderr.strip()}")
            return False
        trial.replace(path)
        say(f"switched off in ~/{name}: {len(found)} line{'s' * (len(found) != 1)}; the file as it was is ~/{kept.name}")
    if not any_found:
        say("no login file starts the walking program")
    return True


def on(home=HOME, say=print):
    for name in LOGIN:
        path, kept = home / name, home / (name + KEPT)
        if not kept.exists():
            continue
        text = path.read_text(encoding="utf-8", errors="surrogateescape") if path.is_file() else ""
        if path.is_file() and text != switched_off(kept.read_text(encoding="utf-8", errors="surrogateescape"))[0]:
            path.write_text(text.replace(OFF, ""), encoding="utf-8", errors="surrogateescape")
            say(f"~/{name} starts what it started before, and what was written into it since stays. "
                f"The file as it was before is ~/{kept.name}")
            continue
        kept.replace(path)
        say(f"~/{name} is as it was")
    return True


def walking():
    code = subprocess.run(["pgrep", "-f", WALKING], capture_output=True, stdin=subprocess.DEVNULL).returncode
    if code not in (0, 1):                  # it failed: that says nothing of what runs
        raise RuntimeError(f"pgrep could not look for the seller's program (its code: {code})")
    return code == 0


def up_for():
    return float(Path("/proc/uptime").read_text().split()[0])


def check(say=print, walking=walking, wait=time.sleep, uptime=up_for):
    """True when nothing walks for half a minute once the console has logged in, nor after a login of its own."""
    while uptime() < SETTLE_S:
        wait(1.0)
    for _ in range(max(1, round(WATCH_S))):
        if walking():
            say("the seller's program still starts at boot")
            return False
        wait(1.0)
    try:                                # what the login files do, with nobody typing
        subprocess.run(["bash", "-lic", ":"], capture_output=True, stdin=subprocess.DEVNULL, timeout=20)
    except subprocess.TimeoutExpired:
        pass
    wait(2.0)
    if walking():
        subprocess.run(["pkill", "-INT", "-f", WALKING], stdin=subprocess.DEVNULL)
        say("a login still starts the seller's program")
        return False
    say("nothing walks after a restart, nor after a login")
    return True


def look(say=print, walking=walking, wait=time.sleep, uptime=up_for):
    """True when nothing walks now, nor starts in the first minute after the Duck was switched on: ssh answers before the console has
    logged in. What starts later still is seen when the stage looks again, before the servos get their power (stage_robot.the_stop)."""
    while True:
        if walking():
            say(RUNS)
            return False
        if uptime() >= SETTLE_S + WATCH_S:
            say("nothing walks on the Duck")
            return True
        wait(1.0)


if __name__ == "__main__":
    what = {"off": off, "on": on, "check": check, "look": look}.get(sys.argv[1] if len(sys.argv) == 2 else None)
    sys.exit("python -m soduck.boot off | on | check | look" if what is None else 0 if what() else 1)
