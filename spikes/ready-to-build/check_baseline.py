"""Check the records before and after the original Duck's walk. No device access."""
import json
import math
import pickletools
import sys
from pathlib import Path

# Two legs and the original four head servos. The conversion uses a different map.
IDS = set(range(10, 15)) | set(range(20, 25)) | set(range(30, 34))
STORED = ("homing_offset_raw", "min_angle_limit_raw", "max_angle_limit_raw")


def read(path):
    with open(path, encoding="utf-8") as stream:
        return json.load(stream)


def reading(value):
    # A zero register is evidence too. Reject booleans, failed reads and NaN.
    return type(value) in (float, int) and math.isfinite(value)


def check(folder):
    bus = read(folder / "capture_bus.json")["bus"]
    if bus.get("skipped") or not IDS.issubset(bus.get("ids_answering", [])):
        raise ValueError("incomplete servo capture")

    for servo in sorted(IDS):
        row = bus["servos"][str(servo)]
        if not any(reading(row.get(key)) for key in ("homing_offset", "offset")):
            raise ValueError("missing calibration offset for ID %d" % servo)
        pair = row.get("angle_limit")
        combined = isinstance(pair, list) and len(pair) == 2 and all(map(reading, pair))
        if not combined and not all(reading(row.get(key)) for key in ("min_angle_limit", "max_angle_limit")):
            raise ValueError("missing calibration limits for ID %d" % servo)

    for name in ("probe_rustypot.json", "probe_registers.json"):
        probe = read(folder / name)
        if (set(probe["answering"]) != IDS or probe["missing_at_start"] != []
                or probe["missing_at_end"] != []):
            raise ValueError("incomplete presence check in " + name)
        if name == "probe_rustypot.json":
            if not probe["loops"] or probe["summary"]["loops"] != len(probe["loops"]):
                raise ValueError("incomplete timing record")
        else:
            for servo in sorted(IDS):
                row = probe["registers"][str(servo)]
                if (not isinstance(row, dict) or row.get("id") != servo
                        or type(row.get("return_delay_raw")) is not int
                        or not 0 <= row["return_delay_raw"] <= 255):
                    raise ValueError("missing or mismatched register read for ID %d" % servo)
                # The capture's angles pass through pypot's conversion. These are the calibration as stored.
                if any(type(row.get(key)) is not int for key in STORED):
                    raise ValueError("missing stored calibration for ID %d" % servo)


def recorded(path):
    # A pickled list, read as opcodes to its end: nothing in it is loaded or run. A cut file raises ValueError.
    with path.open("rb") as stream:
        return sum(code.name in ("APPEND", "APPENDS") for code, _, _ in pickletools.genops(stream)) > 0


def check_walk(folder):
    # The seller writes a pickle of a list, which is empty if the walk never left pause.
    start = (folder / ".walk-start").stat().st_mtime_ns
    for name in ("robot_saved_obs.pkl", "pi.log", "capture_after_walk.json"):
        saved = (folder / name).stat()
        if not saved.st_size or saved.st_mtime_ns <= start:
            raise ValueError("stale or empty " + name)
    if not recorded(folder / "robot_saved_obs.pkl"):
        raise ValueError("no observations in robot_saved_obs.pkl")
    with (folder / "walk.log").open(errors="replace") as stream:
        if any("Traceback" in line for line in stream):
            raise ValueError("walking program reported a traceback")
    with (folder / "pi.log").open(errors="replace") as stream:
        if not any("temp=" in row and "throttled=" in row for row in stream):
            raise ValueError("missing temperature or throttling log")
    bus = read(folder / "capture_after_walk.json")["bus"]
    for servo in sorted(IDS):
        temperature = bus["servos"][str(servo)]["present_temperature"]
        if isinstance(temperature, bool) or not math.isfinite(float(temperature)):
            raise ValueError("invalid temperature for ID %d" % servo)


if __name__ == "__main__":
    try:
        if sys.argv[1:] == ["--after-walk"]:
            check_walk(Path.cwd())
        elif not sys.argv[1:]:
            check(Path.cwd())
        else:
            sys.exit("expected no arguments or --after-walk")
    except (OSError, KeyError, TypeError, AttributeError, ValueError, OverflowError) as exc:
        sys.exit("Incomplete baseline reads (%s)" % exc)
