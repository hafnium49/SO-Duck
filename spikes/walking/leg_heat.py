"""How long the legs may walk before their warmest servo is stopped, between two bounds. By hand from leg_load.txt; nothing was measured on this robot.

    python spikes/walking/leg_heat.py > spikes/walking/leg_heat.txt

A servo is taken as one lump that the winding heats and the air cools. Its two figures come from one published test of the STS3215's 12 V model
(robonine.com/testing-of-feetech-sts3215-servomotor-backlash-repeatability-and-torque): holding 15 kg cm it rose to 48 C within ten minutes and stayed there
for an hour. That model stalls at 30 kg cm and 2.7 A, 12 V. How warm the room was is not said, nor how much of the load the gears' friction held.

- Least heating: 8.1 W in that test (no friction) for 23 C over the room, the servo's 55 g at 0.9 J/gK (metal and plastic by halves), in the open air.
- Most heating: 3.4 W (friction holds a third) for 28 C, 0.5 J/gK (metal alone), and a printed leg that lets half as much heat out as the open bracket.
"""

import math
from pathlib import Path

ROOM_C, STOPS_C, SETS_OFF_C = 25.0, 60.0, 45.0         # the last two as robot/soduck/watches.py has them for a servo with a limit of 70
STANDING_W = 0.7
BOUNDS = {"least": (23 / 8.1, 0.9 * 55), "most": (2 * 28 / 3.4, 0.5 * 55)}      # K/W, J/K


def after(minutes, start_c, watts, bound):
    resistance, capacity = BOUNDS[bound]
    end = ROOM_C + watts * resistance
    return end + (start_c - end) * math.exp(-60 * minutes / (resistance * capacity))


def until(target_c, start_c, watts, bound):
    """Minutes from start_c to target_c, or None if it never gets there."""
    resistance, capacity = BOUNDS[bound]
    end = ROOM_C + watts * resistance
    share = (target_c - end) / (start_c - end)
    return -resistance * capacity / 60 * math.log(share) if 0 < share < 1 else None


def walking_w():
    """The warmest servo's heat in the worst command of the nominal SO-Duck."""
    rows = [line.split("|") for line in (Path(__file__).parent / "leg_load.txt").read_text(encoding="utf-8").splitlines() if line.startswith("| SO-Duck |") and line.count("|") == 10]
    return max(float(row[8].split(",")[0]) for row in rows)


def main():
    watts, told = walking_w(), lambda m: "never" if m is None else f"{m:.1f} min"
    print(f"The warmest leg servo, {watts} W in the worst command, in a room of {ROOM_C:.0f} C. By hand from one published test of another model of the servo.\n")
    print("| | Least heating | Most heating |\n| --- | ---: | ---: |")
    for title, tell in [(f"After {m} min of walking", lambda b, m=m: f"{after(m, ROOM_C, watts, b):.0f} C") for m in (1, 3, 5, 10)] + [
            (f"The program ends the walk, at {STOPS_C:.0f} C, after", lambda b: told(until(STOPS_C, ROOM_C, watts, b))),
            (f"From there to {SETS_OFF_C:.0f} C, standing", lambda b: told(until(SETS_OFF_C, STOPS_C, STANDING_W, b))),
            (f"From {SETS_OFF_C:.0f} C to {STOPS_C:.0f} C on the next walk", lambda b: told(until(STOPS_C, SETS_OFF_C, watts, b)))]:
        print(f"| {title} | {tell('least')} | {tell('most')} |")


if __name__ == "__main__":
    main()
