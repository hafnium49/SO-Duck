"""The time walked between inspections, and the start-up message that one is due (MAINTENANCE.md).

MAINTENANCE.md inspects the robot after its first hour of walking, then every five hours of walking,
and before any session that follows a fall or a transport. The walking script counts the time the
policy runs and adds it to a small file, ~/soduck_hours.json: every minute of walking, so a cut
power loses at most a minute, and again at the end of the run. A fall that the controller's fall
watch found is marked there too. A recording (--record) keeps only the last two minutes, so the
count is kept apart from it, and kept whether or not the run is recorded.

At start-up the walking script says how long the robot has walked since the last inspection, and
says plainly when one is due. The shaking of the walk tires the neck mount (hollow/STRENGTH.md), so the
script asks for a look at it: at start-up when no inspection is due, after a new mount's first three minutes,
after every five minutes walked, and at the end of every run that walked. A printed part that has walked its
hours is to be changed (PARTS). The count runs while the policy has the legs, standing included: more than was walked, never
less. It does not refuse to start: the inspection is the operator's. In a stage the looks are left out
(quiet), since the stage has prompts and a look of its own.

    python -m soduck hours                   the count and whether an inspection or a new part is due
    python -m soduck hours --kept FILE        first the owner's PC's copy of the count is taken, if the Duck's is gone, cannot be read
        or has walked less: a card that was written anew. robot/stage.sh copies it both ways
    python -m soduck changed all|mount|forearm|shoulder [--limit H]
        a new one of these parts is on: its hours start from here. --limit sets how many it may walk, as
        MAINTENANCE.md's look at the old one says
    python -m soduck inspected [--interval H]
        an inspection was done: the count starts again from here. The first interval is 1 h and
        the next ones 5 h; --interval sets this and the following ones, as MAINTENANCE.md's
        adjusting rule says (double it after two clean inspections, halve it after a finding).

The same file sums up what the runs since the last inspection found, so that nobody reads a
recording for it: each servo's highest temperature, how often each watch stopped the arm, and how
often the battery's voltage did. `hours` shows it beside what the inspection before had, and says
what to look at first. An inspection files the summary and starts a new one.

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

from . import config

PATH = Path.home() / "soduck_hours.json"
FIRST_INTERVAL_H = 1.0          # MAINTENANCE.md: after the first hour of walking
INTERVAL_H = 5.0                # then every 5 hours of walking
SAVE_EVERY_S = 60.0             # walked seconds between writes of the file
HOTTER_C = 5.0                  # (call) a servo this much hotter than before the last inspection is looked at first
LOOK = ("look at the mount from behind, at the two upper corners of the opening that holds the servo: a crack, a white line or a broken paint line means no walking. "
        "Press the bar forward beside each corner with your thumb, a fingernail across the corner: nothing may move. Then rock the mount gently at the servo: it may give, but not knock (MAINTENANCE.md)")
LOOK_FIRST_S = 180.0            # (call) walked seconds until a new mount's first look
LOOK_EVERY_S = 300.0            # (call) and between those after it. Under half the holder's shortest life in hollow/walk_strength.txt, since those hours are good to a factor of two. Two lives in
                                # the other outputs are hardly longer: 5.8 minutes on the worst command for a mount that gives half as much (walk_variants.txt), and 5.5 for the worst screw's hole
                                # (walk_foot.txt). A bar that has cracked through still holds the arm for longer than this, and a worn hole only knocks (hollow/STRENGTH.md)
# The printed parts that walking tires, by the name that is typed: what it is, and (call) the hours of walking until it is changed even if nothing shows. They are
# those of its design life as designed, or fewer (hollow/STRENGTH.md, hollow/LINK_STRENGTH.md). On the worst robot tried the mount's and the shoulder part's design lives are
# shorter than this: there the looks find what the clock does not.
PARTS = {"mount": ("neck mount", 2.0), "forearm": ("forearm link", 4.0), "shoulder": ("shoulder part", 4.0)}
CHANGING = "hollow/BUILD.md, from Changing the mount on"
LONGEST_CYCLE_S = 0.1           # a cycle longer than this (a pause, a stall) counts as this much


def _finite(x, low=0.0):
    """x as a float if it is a finite number not below low, else None."""
    if isinstance(x, bool) or not isinstance(x, (int, float)):
        return None
    x = float(x)
    return x if math.isfinite(x) and not (x < low) else None


def _summary(x):
    """x as a summary of the runs, or None if it is not one."""
    if x is None:
        return {"hottest": {}, "trips": {}, "voltage_stops": 0}
    counts = [*x["trips"].values(), x["voltage_stops"]] if isinstance(x, dict) and isinstance(x.get("trips"), dict) and "voltage_stops" in x else None
    if counts is None or not isinstance(x.get("hottest"), dict) or not all(isinstance(n, int) and n >= 0 for n in counts) \
            or not all(_finite(c, -50.0) is not None for c in x["hottest"].values()):
        return None
    return x


def _kind(why):
    """A trip's words without its figure, so that the same trip counts as one."""
    for kind in ("at its torque limit", "behind its target"):
        if kind in why:
            return kind
    return why


class Hours:
    """The count in one file. problem is set, and every inspection is due, when the file cannot be trusted."""

    def __init__(self, path=None):
        self.path = Path(path) if path is not None else PATH      # PATH read here, so a test can move it
        self.problem = None
        self.unsaved_s, self.unsaved_events, self.saved_t = 0.0, False, -math.inf
        self.unlooked_s = 0.0                                     # each start asks for a look, so this begins anew
        self.walked = False                                       # in this run
        self.quiet = False                                        # a stage asks for its own looks
        self.data = self._load()
        self.data["since"] = _summary(self.data.get("since"))
        self.trips, self.critical = {}, False

    # ------------------------------------------------------------ the file
    def _load(self):
        empty = {"walked_s": 0.0, "fall": False, "inspections": [], "count": os.urandom(4).hex()}         # count: tells an old copy of this one from another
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
                        and not (i["walked_s"] > walked) and _summary(i.get("found")) is not None for i in inspections)
                and _summary(data.get("since")) is not None and self._parts(data.get("parts", {}), walked))
        if not good:
            self.problem = f"the count of hours walked ({self.path}) holds a figure that is not a number of hours"
            return empty
        return data

    @staticmethod
    def _parts(x, walked):
        """Whether x says when each part was put on, and how many hours it may walk. A part that it does not name is the robot's first."""
        return isinstance(x, dict) and all(
            part in PARTS and isinstance(on, dict) and _finite(on.get("walked_s")) is not None and not (on["walked_s"] > walked)
            and _finite(on.get("limit_h")) is not None and on["limit_h"] > 0 for part, on in x.items())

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
        self.unsaved_s, self.unsaved_events, self.saved_t = 0.0, False, time.monotonic()
        return True

    def take_kept(self, path):
        """The owner's PC's copy, if it knows more: the count is gone or cannot be read, as on a card written anew, or has walked less.
        The words that say so, or None. A count that has walked less has walked all the same, with a new card or beside another PC: its
        hours are added, for too many hours cost a part early and too few a fall. ValueError: the copy cannot be used."""
        theirs = Hours(path)
        if theirs.problem or not theirs.path.exists():
            raise ValueError(theirs.problem or "there is no copy")
        gone, mine, data = not self.path.exists(), self.data, theirs.data
        if not (data["walked_s"] > 0 or data["inspections"] or data.get("parts")) or not gone and not self.problem and not (mine["walked_s"] < data["walked_s"]):
            return None
        if self.problem and not gone:
            os.replace(self.path, self.path.with_name(self.path.name + ".unreadable"))
        why = "the Duck had no count of the hours walked" if gone else "the Duck's count of the hours walked could not be read" if self.problem else \
            f"the Duck's count of the hours walked had only {mine['walked_s'] / 3600:.1f} h, which are added"
        if not gone and not self.problem:
            before = data["walked_s"]
            data["walked_s"] = before + mine["walked_s"]
            if mine.get("count") != data.get("count"):       # begun anew: what was changed or inspected since is newer than all that the copy knows
                data["parts"] = data.get("parts", {}) | {part: {**on, "walked_s": before + on["walked_s"]} for part, on in mine.get("parts", {}).items()}
                data["inspections"] = data["inspections"] + [{**i, "walked_s": before + i["walked_s"]} for i in mine["inspections"]]
                if mine["inspections"]:
                    data["fall"], data["since"] = False, mine["since"]
            data["fall"] = data["fall"] or mine["fall"]
        self.problem, self.data = None, data
        if not self.save():
            raise ValueError(self.problem)
        return f"{why}: this PC's copy is put back, {data['walked_s'] / 3600:.1f} h in all. The last walk may be missing, if the Duck switched itself off after it"

    # ------------------------------------------------------------ counting
    def add(self, seconds):
        """Add a cycle of walking. Not a finite, non-negative number of seconds: nothing is added."""
        s = _finite(seconds)
        if s is None:
            return
        s = min(s, LONGEST_CYCLE_S)
        self.data["walked_s"] += s
        self.unsaved_s += s
        self.unlooked_s += s
        self.walked = True
        if not (self.unsaved_s < SAVE_EVERY_S):
            self.save()

    def look(self):
        """The words that ask for a look at the mount, once after every LOOK_EVERY_S walked in this run. None until then.
        A part that has walked less than that in all is looked at after LOOK_FIRST_S."""
        if self.quiet or self.unlooked_s < (LOOK_FIRST_S if 3600 * min(map(self.part_h, PARTS)) < LOOK_EVERY_S else LOOK_EVERY_S):
            return None
        walked, self.unlooked_s = self.unlooked_s / 60, 0.0
        return f"walked {walked:.0f} minutes since the last look: let it stand, press Y, then hold Y until the arm is on its pad. Set it on its stand, press the stop, and {LOOK}. Then give the walk's command again"

    # ------------------------------------------------------------ the printed parts that walking tires
    def part_h(self, part):
        """The hours that this part has walked: since it was put on, or since the robot's first."""
        return (self.data["walked_s"] - self.data.get("parts", {}).get(part, {"walked_s": 0.0})["walked_s"]) / 3600.0

    def part_limit_h(self, part):
        return self.data.get("parts", {}).get(part, {"limit_h": PARTS[part][1]})["limit_h"]

    def parts_status(self):
        """(names due, message) of the parts' own hours. With a file that cannot be read nothing is known of them, and status() says so."""
        due = [] if self.problem else [part for part in PARTS if not self.part_h(part) < self.part_limit_h(part)]
        if not due:
            return due, "; ".join(f"{PARTS[part][0]}: {self.part_h(part):.1f} h of its {self.part_limit_h(part):.1f} h" for part in PARTS)
        what = " and ".join(filter(None, (", ".join(PARTS[part][0] for part in due[:-1]), PARTS[due[-1]][0])))
        return due, (f"NEW PARTS DUE: the {what} {'has' if len(due) == 1 else 'have'} walked {min(map(self.part_h, due)):.1f} h. Change {'it' if len(due) == 1 else 'them'} "
                     f"even if nothing shows ({CHANGING}{'; behind the mount goes 4 or 1, as the bent old one says' if 'mount' in due else ''}), then type on the PC: " + ", then ".join(f"bash robot/stage.sh changed {name}" for name in (["all"] if len(due) == len(PARTS) else due)))

    def changed(self, part, limit_h=None):
        """A new part is on, or all of them. Returns {part: the hours that it may walk}. With all of them limit_h is the mount's: only its old one is tried by hand."""
        if self.problem:
            raise ValueError(self.problem + "; it is not overwritten. Move it aside to start the count again.")
        which = list(PARTS) if part == "all" else [part]
        hours = {p: PARTS[p][1] for p in which}
        if limit_h is not None:
            h = _finite(limit_h)
            if h is None or not (h > 0):
                raise ValueError(f"limit: a positive number of hours, not {limit_h!r}")
            hours[which[0]] = h                  # the mount is the first of them all
        self.data.setdefault("parts", {}).update({p: {"walked_s": self.data["walked_s"], "limit_h": h} for p, h in hours.items()})
        if not self.save():
            raise ValueError(self.problem)
        return hours

    def fell(self):
        if not self.data["fall"]:
            self.data["fall"] = True
            self.save()

    def saw(self, temperatures, trips, battery_critical):
        """One cycle: temperatures (C) and trips by servo ID. A trip or a low battery counts once, when it begins."""
        since = self.data["since"]
        for i, celsius in temperatures.items():
            if _finite(celsius, -50.0) is not None and not celsius <= since["hottest"].get(str(i), -99.0):
                since["hottest"][str(i)] = celsius
        began = [i for i in trips if i not in self.trips]
        for i in began:
            key = f"{i}: {_kind(trips[i])}"
            since["trips"][key] = since["trips"].get(key, 0) + 1
        since["voltage_stops"] += battery_critical and not self.critical
        self.unsaved_events |= bool(began or (battery_critical and not self.critical))
        if self.unsaved_events and time.monotonic() - self.saved_t >= 1.0:       # a plug that comes and goes would write the card at every cycle
            self.save()
        self.trips, self.critical = dict(trips), battery_critical

    def summary(self):
        """(clean, lines): what the runs since the last inspection found, against what the one before had."""
        since = self.data["since"]
        before = _summary(self.data["inspections"][-1].get("found")) if self.data["inspections"] else _summary(None)
        name = {str(i): n.replace("_", " ") for n, i in config.ALL_IDS.items()}
        lines, look = [], []
        if since["hottest"]:
            top = max(since["hottest"], key=since["hottest"].get)
            lines.append(f"warmest servo: {name.get(top, top)}, {since['hottest'][top]:.0f} C")
        for i, celsius in since["hottest"].items():
            was = before["hottest"].get(i)
            if was is not None and not celsius - was < HOTTER_C:
                look.append(f"{name.get(i, i)} ran {celsius - was:.0f} C hotter than before the last inspection")
        for key, n in sorted(since["trips"].items()):
            i, why = key.split(": ", 1)
            lines.append(f"{name.get(i, i)} {why}: {n} time{'s' * (n != 1)}, {before['trips'].get(key, 0)} before the last inspection")
            if n > before["trips"].get(key, 0):
                look.append(f"{name.get(i, i)}: {why}")
        if since["voltage_stops"]:
            lines.append(f"stopped by a low battery: {since['voltage_stops']} time{'s' * (since['voltage_stops'] != 1)}")
            look.append("the battery: charge it, and if a full one stops the robot again, do not walk")
        if not lines:
            lines.append("no run recorded since the last inspection")
        return not look, lines + [f"LOOK AT THIS FIRST: {what}" for what in look]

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
                                         "time": time.strftime("%Y-%m-%d %H:%M", time.localtime(now())), "found": self.data["since"]})
        self.data["fall"], self.data["since"] = False, _summary(None)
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
        after = "inspect it as MAINTENANCE.md says, then type on the PC: bash robot/stage.sh inspected"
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
                       f"the next is due after {interval:.1f} h" + ("" if self.quiet else f". Before you walk, {LOOK}"))
