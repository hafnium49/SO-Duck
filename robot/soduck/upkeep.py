"""The time walked between inspections, and the start-up message that one is due (MAINTENANCE.md).

MAINTENANCE.md inspects the robot after its first hour of walking, then every five hours of walking,
and before any session that follows a fall or a transport. The walking script counts the time the
policy runs and adds it to a small file, ~/soduck_hours.json: at the first pause after each
minute of walking, so a cut power loses the walk that it cut, and again at the end of the run. A fall that the controller's fall
watch found is marked there too. A recording (--record) keeps only the last two minutes, so the
count is kept apart from it, and kept whether or not the run is recorded.

At start-up the walking script says how long the robot has walked since the last inspection, and
says plainly when one is due. The shaking of the walk tires the neck mount (hollow/STRENGTH.md), so the
script asks for a look at it: at start-up when no inspection is due, after the first three minutes on a new part,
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
from .files import stored

PATH = Path.home() / "soduck_hours.json"
FIRST_INTERVAL_H = 1.0          # MAINTENANCE.md: after the first hour of walking
INTERVAL_H = 5.0                # then every 5 hours of walking
SAVE_EVERY_S = 60.0             # walked seconds between writes of the file
HOTTER_C = 5.0                  # (call) a servo this much hotter than before the last inspection is looked at first
LOOK = ("look at the mount from behind, at the two upper corners of the opening that holds the servo: a crack, a white line or a broken paint line means no walking. "
        "Press the bar forward beside each corner with your thumb, a fingernail across the corner: if anything moves there, no walking. Then rock the mount gently at the servo: it may give, but a knock means no walking and no pickup either (MAINTENANCE.md)")
LOOK_FIRST_S = 180.0            # (call) walked seconds until a new mount's first look
LOOK_EVERY_S = 300.0            # (call) and between those after it. Under half the holder's shortest life in hollow/walk_strength.txt, since those hours are good to a factor of two. Two lives in
                                # the other outputs are hardly longer: 6.6 minutes on the worst command for a mount that gives half as much (walk_variants.txt), and 5.3 for the worst screw's hole
                                # (walk_foot.txt). A bar that has cracked through still holds the arm for longer than this, and a worn hole only knocks (hollow/STRENGTH.md)
# The printed parts that walking tires, by the name that is typed: what it is, and (call) the hours of walking until it is changed even if nothing shows. They are
# those of its design life as designed, or fewer (hollow/STRENGTH.md, hollow/LINK_STRENGTH.md). On the worst robot tried the mount's and the shoulder part's design lives are
# shorter than this: there the looks find what the clock does not.
PARTS = {"mount": ("neck mount", 2.0), "forearm": ("forearm link", 4.0), "shoulder": ("shoulder part", 2.0)}      # none is told to walk longer: a mount that is whole after two hours says little of the next
CHANGING = "hollow/BUILD.md, from Changing the mount on"
PLATE_H = 1.25                  # (call) hours of walking before a change from which on the next plate is asked for: it takes a day to print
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


def _knows(a, b):
    """Whether what the cards had counted in a is all that they had in b, or more."""
    return all(a.get(card, 0.0) >= n for card, n in b.items())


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
        card = os.urandom(4).hex()
        empty = {"walked_s": 0.0, "fall": False, "inspections": [], "card": card, "cards": {card: 0.0}}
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
        cards = data.setdefault("cards", {data.setdefault("card", "first"): walked})
        stamps = [*inspections, *data.get("parts", {}).values()]
        for stamp in stamps:
            stamp.setdefault("at", {c: stamp["walked_s"] for c in cards} if isinstance(cards, dict) and len(cards) == 1 else {})
        if not (all(isinstance(x, dict) and all(_finite(n) is not None for n in x.values()) for x in (cards, *(stamp["at"] for stamp in stamps)))
                and data.get("card") in cards and abs(sum(cards.values()) - walked) < 1.0):
            self.problem = f"the count of hours walked ({self.path}) does not add up"
            return empty
        return data

    @staticmethod
    def _parts(x, walked):
        """Whether x says when each part was put on, and how many hours it may walk. A part that it does not name is the robot's first."""
        return isinstance(x, dict) and all(
            part in PARTS and isinstance(on, dict) and _finite(on.get("walked_s")) is not None and not (on["walked_s"] > walked)
            and _finite(on.get("limit_h")) is not None and on["limit_h"] > 0 and _finite(on.get("typed", 0)) is not None for part, on in x.items())

    def save(self, sync=True):
        """Write the file whole and then put it in place, so a cut power leaves the old one or the new one.

        True when written. A write that fails (a full or read-only disk) never raises, because the walking
        script calls this while the servos hold the robot up: problem is set instead, so every inspection
        is due and nothing more is written this run, and False is returned.
        """
        if self.problem:
            return False                             # never overwrite a file that could not be read
        try:
            stored(self.path, json.dumps(self.data, indent=1) + "\n", sync)
        except OSError as exc:
            self.problem = f"the count of hours walked ({self.path}) cannot be written: {type(exc).__name__}"
            return False
        self.unsaved_s, self.unsaved_events, self.saved_t = 0.0, False, time.monotonic()
        return True

    # The count is kept by the memory card that counted it, for a robot can walk with a new card, an old one put back, or beside another
    # PC. "cards" says how much each has counted, and a stamp's "at" what they had counted then. So two files are joined without
    # dropping an hour or counting one twice: for each card the higher figure is the later one.
    def stamp(self):
        return {"walked_s": self.data["walked_s"], "at": dict(self.data["cards"])}

    def join(self, theirs):
        """The data of both files in one."""
        cards = {c: max(x.data["cards"].get(c, 0.0) for x in (self, theirs)) for c in {**self.data["cards"], **theirs.data["cards"]}}
        total = sum(cards.values())

        def since(stamp):
            return sum(max(0.0, n - stamp["at"].get(c, 0.0)) for c, n in cards.items())

        def later(a, b):
            """The stamp that knew all that the other did. Neither did: the one with more hours since."""
            if a is None or b is None:
                return a or b
            if _knows(a["at"], b["at"]) != _knows(b["at"], a["at"]):
                return a if _knows(a["at"], b["at"]) else b
            return min((a, b), key=lambda x: (-since(x), -x.get("typed", 0), x.get("limit_h", 0.0)))      # with no walk between them, the one typed last

        def now(stamp):
            return {**stamp, "walked_s": total - since(stamp)}

        parts = {part: now(later(*(x.data.get("parts", {}).get(part) for x in (self, theirs)))) for part in PARTS if any(part in x.data.get("parts", {}) for x in (self, theirs))}
        last = later(*((x.data["inspections"] or [None])[-1] for x in (self, theirs)))
        inspected = next((x.data["inspections"] for x in (self, theirs) if x.data["inspections"] and x.data["inspections"][-1] is last), [])
        # what one file found or saw fall is over if the other's inspection came after all that it knew
        live = [x.data for x in (self, theirs) if last is None or x.data["inspections"] is inspected or
                x.data["inspections"] and (x.data["inspections"][-1]["at"], x.data["inspections"][-1].get("typed")) == (last["at"], last.get("typed")) or not _knows(last["at"], x.data["cards"])]
        found = [x["since"] for x in live]
        return {"walked_s": total, "fall": any(x["fall"] for x in live), "inspections": [now(i) for i in inspected], "parts": parts, "card": self.data["card"], "cards": cards,
                "since": {"hottest": {i: max(f["hottest"].get(i, -99.0) for f in found) for f in found for i in f["hottest"]},
                          "trips": {k: max(f["trips"].get(k, 0) for f in found) for f in found for k in f["trips"]},
                          "voltage_stops": max((f["voltage_stops"] for f in found), default=0)}}

    def take_kept(self, path):
        """What the owner's PC's copy knows and this file does not is taken into it: all of it on a card written anew. The words that
        say so, or None. ValueError: the copy cannot be used. OSError: the count cannot be written."""
        theirs = Hours(path)
        if theirs.problem or not theirs.path.exists():
            raise ValueError(theirs.problem or "there is no copy")
        gone, mine, data = not self.path.exists(), self.data, self.join(theirs)

        def knows(x):
            return x["cards"], [(i["at"], i["interval_h"]) for i in x["inspections"]][-1:], {p: (o["at"], o["limit_h"]) for p, o in x.get("parts", {}).items()}, x["fall"]
        if not self.problem and knows(data) == knows({**mine, "cards": {c: n for c, n in mine["cards"].items()} | {c: 0.0 for c, n in data["cards"].items() if n == 0.0}}):
            return None
        if self.problem and not gone:                # a copy: should the new count not be written, the next look finds it unreadable still, and not none
            try:
                self.path.with_name(self.path.name + ".unreadable").write_bytes(self.path.read_bytes())
            except OSError:                          # a bad block of the card, or a full one: the new count is written whole or not at all
                pass
        more = (data["walked_s"] - mine["walked_s"]) / 3600
        why = "the Duck had no count of the hours walked" if gone else "the Duck's count of the hours walked could not be read" if self.problem else \
            f"the Duck did not know of {more:.1f} h walked" if more > 0 else "the Duck did not know the last inspection, fall or new part"
        data["card"] = os.urandom(4).hex()          # it counts on under a name of its own: the copy may come from this very card, or from its twin
        data["cards"][data["card"]] = 0.0
        self.problem, self.data = None, data
        if not self.save():
            raise OSError(self.problem)
        return f"{why}: taken from this PC's copy, {data['walked_s'] / 3600:.1f} h in all. The last walk may be missing, if the Duck switched itself off after it"

    # ------------------------------------------------------------ counting
    def add(self, seconds):
        """Add a cycle of walking. Not a finite, non-negative number of seconds: nothing is added."""
        s = _finite(seconds)
        if s is None:
            return
        s = min(s, LONGEST_CYCLE_S)
        self.data["walked_s"] += s
        self.data["cards"][self.data["card"]] += s
        self.unsaved_s += s
        self.unlooked_s += s
        self.walked = True

    def file(self):
        """Between two walks, not in one: a card that takes a second to write would hold up the loop in mid-stride. A cut power loses that walk's count."""
        if not (self.unsaved_s < SAVE_EVERY_S) or self.unsaved_events and time.monotonic() - self.saved_t >= 1.0:     # a plug that comes and goes would write at every cycle
            self.save(sync=False)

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
        if self.problem:
            return [], "how long the printed parts have walked is not known"
        due = [part for part in PARTS if not self.part_h(part) < self.part_limit_h(part)]
        if not due:
            left = min(self.part_limit_h(part) - self.part_h(part) for part in PARTS)
            return due, "; ".join(f"{PARTS[part][0]}: {self.part_h(part):.1f} h of its {self.part_limit_h(part):.1f} h" for part in PARTS) + (
                f". The next parts are due in {60 * left:.0f} minutes of walking: print the second plate again now, if you have not since the last change (it takes a day)" if left <= PLATE_H else "")
        names = ["all"] if len(due) == len(PARTS) else due
        what = " and ".join(filter(None, (", ".join(PARTS[part][0] for part in due[:-1]), PARTS[due[-1]][0])))
        return due, (f"NEW PARTS DUE: the {what} {'has' if len(due) == 1 else 'have'} walked {min(map(self.part_h, due)):.1f} h. Change {'it' if len(due) == 1 else 'them'} "
                     f"even if nothing shows ({CHANGING}), then type on the PC: " + ", then ".join(f"bash robot/stage.sh changed {name}" for name in names) + (
                         f". If the old mount cracks as you bend it, bash robot/stage.sh changed {names[0]} 1 instead of changed {names[0]}" if "mount" in due else ""))

    def changed(self, part, limit_h=None):
        """A new part is on, or all of them. Returns {part: the hours that it may walk}. With all of them limit_h is the mount's: only its old one is tried by hand."""
        if self.problem:
            raise ValueError(self.problem + "; it is not overwritten. Start a session on this repository and show it this line: it reads the count from the PC's copy, or moves the file aside to start the count again.")
        which = list(PARTS) if part == "all" else [part]
        hours = {p: PARTS[p][1] for p in which}
        if limit_h is not None:
            h = _finite(limit_h)
            if h is None or not (h > 0):
                raise ValueError(f"limit: a positive number of hours, not {limit_h!r}")
            if h > hours[which[0]]:
                raise ValueError(f"limit: {hours[which[0]]:g} hours at the most for the {PARTS[which[0]][0]}, not {h:g} (MAINTENANCE.md)")
            hours[which[0]] = h                  # the mount is the first of them all
        on = self.data.setdefault("parts", {})
        if limit_h is None:                      # typed again with no walk between: the shorter life that was given to it stays, and a number of hours says otherwise
            hours.update({p: min(h, on[p]["limit_h"]) for p, h in hours.items() if p in on and self.data["walked_s"] - on[p]["walked_s"] < LOOK_EVERY_S})
        on.update({p: {**self.stamp(), "limit_h": h, "typed": on.get(p, {}).get("typed", 0) + 1} for p, h in hours.items()})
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
            raise ValueError(self.problem + "; it is not overwritten. Start a session on this repository and show it this line: it reads the count from the PC's copy, or moves the file aside to start the count again.")
        if interval_h is None:
            walked_h = self.data["walked_s"] / 3600.0         # one after an early fall or a trip does not take away the one that the first hour asks for
            given = [i["interval_h"] for i in self.data["inspections"] if abs(i["walked_s"] / 3600.0 + i["interval_h"] - FIRST_INTERVAL_H) > 1e-3]
            interval_h = given[-1] if given else FIRST_INTERVAL_H - walked_h if walked_h < FIRST_INTERVAL_H - 0.1 else INTERVAL_H
        h = _finite(interval_h)
        if h is None or not (h > 0):
            raise ValueError(f"interval: a positive number of hours, not {interval_h!r}")
        self.data["inspections"].append({**self.stamp(), "interval_h": h, "typed": (self.data["inspections"] or [{}])[-1].get("typed", 0) + 1,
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
            return True, (f"INSPECTION DUE: the robot fell since the last inspection{first}; {after}. If it was looked over after that fall, "
                          "and the stages have passed since, that command alone is missing")
        if not (since < interval):
            return True, (f"INSPECTION DUE: walked {since:.1f} h since the last inspection{first}, "
                          f"the interval is {interval:.1f} h; {after}")
        return False, (f"walked {since:.1f} h since the last inspection{first}; "
                       f"the next is due after {interval:.1f} h" + ("" if self.quiet else f". Before you walk, {LOOK}"))
