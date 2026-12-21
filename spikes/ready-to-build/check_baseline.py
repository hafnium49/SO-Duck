"""Check step 1 records before the original Duck's walk. No device access."""
import json
import sys
from pathlib import Path

# Two legs and the original four head servos. The conversion uses a different map.
IDS = set(range(10, 15)) | set(range(20, 25)) | set(range(30, 34))


def read(path):
    with open(path, encoding="utf-8") as stream:
        return json.load(stream)


def check(folder):
    bus = read(folder / "capture_bus.json")["bus"]
    if bus.get("skipped") or not IDS.issubset(bus.get("ids_answering", [])):
        raise ValueError("incomplete servo capture")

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


if __name__ == "__main__":
    try:
        check(Path.cwd())
    except (OSError, KeyError, TypeError, AttributeError, ValueError) as exc:
        sys.exit("STOP: incomplete baseline reads (%s)" % exc)
