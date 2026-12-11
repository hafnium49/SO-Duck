"""The time walked between inspections, and the start-up message that one is due (MAINTENANCE.md).

MAINTENANCE.md inspects the robot after its first hour of walking, then every five hours of walking,
and before any session that follows a fall or a transport. The walking script counts the time the
policy runs and adds it to a small file, ~/soduck_hours.json: every minute of walking, so a cut
power loses at most a minute, and again at the end of the run. A fall that the controller's fall
watch found is marked there too. A recording (--record) keeps only the last two minutes, so the
count is kept apart from it, and kept whether or not the run is recorded.

At start-up the walking script says how long the robot has walked since the last inspection, and
says plainly when one is due. It does not refuse to start: the inspection is the operator's.

    python -m soduck hours                   the count and whether an inspection is due
    python -m soduck inspected [--interval H]
        an inspection was done: the count starts again from here. The first interval is 1 h and
        the next ones 5 h; --interval sets this and the following ones, as MAINTENANCE.md's
        adjusting rule says (double it after two clean inspections, halve it after a finding).

A transport cannot be seen by the program; the operator inspects after one, as MAINTENANCE.md says.
A file that cannot be read, or holds a figure that is not a finite number of hours, counts as an
inspection due: the count is the evidence that none is, and without it none can be said. So does a
file that cannot be written: the walking script says so once and goes on walking, rather than
stopping the controller while the servos hold the robot up.
"""

import json
import math
import os
import time
from pathlib import Path

PATH = Path.home() / "soduck_hours.json"
FIRST_INTERVAL_H = 1.0          # MAINTENANCE.md: after the first hour of walking
INTERVAL_H = 5.0                # then every 5 hours of walking
SAVE_EVERY_S = 60.0             # walked seconds between writes of the file
LONGEST_CYCLE_S = 0.1           # a cycle longer than this (a pause, a stall) counts as this much


def _finite(x, low=0.0):
    """x as a float if it is a finite number not below low, else None."""
    if isinstance(x, bool) or not isinstance(x, (int, float)):
        return None
    x = float(x)
    return x if math.isfinite(x) and not (x < low) else None


class Hours:
    """The count in one file. problem is set, and every inspection is due, when the file cannot be trusted."""

    def __init__(self, path=None):
        self.path = Path(path) if path is not None else PATH      # PATH read here, so a test can move it
        self.problem = None
        self.unsaved_s = 0.0
        self.data = self._load()

    # ------------------------------------------------------------ the file
    def _load(self):
        empty = {"walked_s": 0.0, "fall": False, "inspections": []}
        if not self.path.exists():
            return empty
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            self.problem = f"the count of hours walked ({self.path}) cannot be read: {type(exc).__name__}"
            return empty
        walked = _finite(data.get("walked_s")) if isinstance(data, dict) else None
        inspections = data.get("inspections") if isinstance(data, dict) else None
        good = (walked is not None and isinstance(inspections, list) and isinstance(data.get("fall"), bool)
                and all(isinstance(i, dict) and _finite(i.get("walked_s")) is not None
                        and _finite(i.get("interval_h")) is not None and i["interval_h"] > 0
                        and not (i["walked_s"] > walked) for i in inspections))
        if not good:
            self.problem = f"the count of hours walked ({self.path}) holds a figure that is not a number of hours"
            return empty
        return data

    def save(self):
        """Write the file whole and then put it in place, so a cut power leaves the old one or the new one.

        True when written. A write that fails (a full or read-only disk) never raises, because the walking
        script calls this while the servos hold the robot up: problem is set instead, so every inspection
        is due and nothing more is written this run, and False is returned.
        """
        if self.problem:
            return False                             # never overwrite a file that could not be read
        tmp = self.path.with_name(self.path.name + ".tmp")
        try:
            tmp.write_text(json.dumps(self.data, indent=1) + "\n", encoding="utf-8")
            os.replace(tmp, self.path)
        except OSError as exc:
            self.problem = f"the count of hours walked ({self.path}) cannot be written: {type(exc).__name__}"
            try:
                tmp.unlink()
            except OSError:
                pass
            return False
        self.unsaved_s = 0.0
        return True

    # ------------------------------------------------------------ counting
    def add(self, seconds):
        """Add a cycle of walking. Not a finite, non-negative number of seconds: nothing is added."""
        s = _finite(seconds)
        if s is None:
            return
        s = min(s, LONGEST_CYCLE_S)
        self.data["walked_s"] += s
        self.unsaved_s += s
        if not (self.unsaved_s < SAVE_EVERY_S):
            self.save()

    def fell(self):
        if not self.data["fall"]:
            self.data["fall"] = True
            self.save()

    def inspected(self, interval_h=None, now=time.time):
        """Record an inspection at the count as it stands. Returns the interval to the next one, in hours."""
        if self.problem:
            raise ValueError(self.problem + "; it is not overwritten. Move it aside to start the count again.")
        if interval_h is None:
            interval_h = self.data["inspections"][-1]["interval_h"] if self.data["inspections"] else INTERVAL_H
        h = _finite(interval_h)
        if h is None or not (h > 0):
            raise ValueError(f"interval: a positive number of hours, not {interval_h!r}")
        self.data["inspections"].append({"walked_s": self.data["walked_s"], "interval_h": h,
                                         "time": time.strftime("%Y-%m-%d %H:%M", time.localtime(now()))})
        self.data["fall"] = False
        if not self.save():
            raise ValueError(self.problem)
        return h

    # ------------------------------------------------------------ the message
    def since_h(self):
        last = self.data["inspections"][-1]["walked_s"] if self.data["inspections"] else 0.0
        return (self.data["walked_s"] - last) / 3600.0

    def interval_h(self):
        return self.data["inspections"][-1]["interval_h"] if self.data["inspections"] else FIRST_INTERVAL_H

    def status(self):
        """(due, message). Due when the file cannot be trusted, after a fall, or once the interval is walked."""
        after = "inspect it as MAINTENANCE.md says, then type: python -m soduck inspected"
        if self.problem:
            return True, f"INSPECTION DUE: {self.problem}; {after}"
        since, interval = self.since_h(), self.interval_h()
        first = "" if self.data["inspections"] else " (no inspection recorded yet)"
        if self.data["fall"]:
            return True, f"INSPECTION DUE: the robot fell since the last inspection{first}; {after}"
        if not (since < interval):
            return True, (f"INSPECTION DUE: walked {since:.1f} h since the last inspection{first}, "
                          f"the interval is {interval:.1f} h; {after}")
        return False, (f"walked {since:.1f} h since the last inspection{first}; "
                       f"the next is due after {interval:.1f} h")
