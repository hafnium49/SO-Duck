#!/usr/bin/env python3
"""Time per 50 Hz loop on the SO-Duck's one servo bus: an estimate from frame lengths (DESIGN 7.3).

Nothing here touches hardware. Every parameter can be replaced by a measured one, for example
from bus_probe.py, and the tables are computed again:

    python spikes/bus_timing/model.py                          # the tables in REPORT.md
    python spikes/bus_timing/model.py --gap-us 40 --usb-ms 0.6 --call-ms 0.15 --infer-ms 1.8
    python spikes/bus_timing/model.py --from-probe probe.json  # gap and fixed cost from a probe sweep
    python spikes/bus_timing/model.py --json                   # the same numbers, machine-readable

What one loop of upstream's walking program does on the bus (Open_Duck_Mini_Runtime c1876c5,
rustypot 0.1.0; file and line in REPORT.md): one SYNC READ of present position (2 bytes per
servo), one SYNC READ of present speed (2 bytes per servo), one SYNC WRITE of goal position
(2 bytes per servo, no answer). Nothing else.

Frame lengths (Feetech protocol, as rustypot builds them; checked against rustypot's own tests):
    instruction  = 0xFF 0xFF ID LEN INSTR params... CHECKSUM      -> params + 6 bytes
    SYNC READ    params = addr, length, id_1..id_N                  -> N + 8 bytes
    status       = 0xFF 0xFF ID LEN ERROR data... CHECKSUM          -> data + 6 bytes, one per servo
    SYNC WRITE   params = addr, length, (id, data...) x N           -> N * (data + 1) + 8 bytes
At 1 Mbaud and 10 bits a byte (8N1), one byte is 10 us on the wire.

Times off the wire are not in any source read for this spike; they are ranges (REPORT.md).
"""
import argparse
import json
import sys
from dataclasses import asdict, dataclass, field, replace

BUDGET_MS = 20.0  # 50 Hz, upstream's control_freq


# ---------------------------------------------------------------- frames (bytes)
def sync_read_instruction_bytes(n):
    return n + 8


def status_bytes(data_len):
    return data_len + 6


def sync_write_bytes(n, data_len):
    return n * (data_len + 1) + 8


# ---------------------------------------------------------------- parameters
@dataclass
class Params:
    baud: float = 1_000_000          # source: upstream rustypot_position_hwi.py:77
    bits_per_byte: int = 10          # 8N1: source: Waveshare protocol page
    reads: tuple = (2, 2)            # data bytes of each SYNC READ per loop: position, speed
    write_bytes: int = 2             # goal position, one SYNC WRITE per loop
    gap_us: float = 10.0             # ASSUMED: per answer, return delay + the servo's own reaction
    delay_once: bool = False         # ASSUMED False: the gap is paid by every answer, not once per read
    usb_ms: float = 1.0              # ASSUMED: USB and serial-chip latency per request-response
    call_ms: float = 0.2             # ASSUMED: Python + pyo3 + rustypot + syscalls per read call
    write_call_ms: float = 0.2       # ASSUMED: same for the write call (it returns once queued)
    infer_ms: float = 2.0            # ASSUMED: onnxruntime, one call of the 101 -> 28 MLP
    other_ms: float = 1.0            # ASSUMED: the rest of the loop's Python (obs, filters, dicts)
    budget_ms: float = BUDGET_MS

    @property
    def byte_us(self):
        return self.bits_per_byte / self.baud * 1e6


OFF_WIRE = {  # three cases of everything off the wire; ranges argued in REPORT.md
    "best":    dict(usb_ms=0.25, call_ms=0.1, write_call_ms=0.1, infer_ms=1.0, other_ms=0.5),
    "nominal": dict(usb_ms=1.0,  call_ms=0.2, write_call_ms=0.2, infer_ms=2.0, other_ms=1.0),
    "worst":   dict(usb_ms=2.0,  call_ms=0.5, write_call_ms=0.5, infer_ms=4.0, other_ms=2.0),
}
GAPS = {  # per-answer gap cases, in us
    "return delay 0 (LeRobot writes this)": 10.0,
    "return delay 50 = 100 us (SMS table floor)": 100.0,
    "return delay 250 = 500 us (LeRobot: factory)": 500.0,
}


# ---------------------------------------------------------------- the model
def read_wire_ms(n, data_len, p):
    """One SYNC READ of n servos: instruction, then n answers in turn, each after its gap."""
    b = p.byte_us
    gaps = p.gap_us if p.delay_once else n * p.gap_us
    return (sync_read_instruction_bytes(n) * b + n * status_bytes(data_len) * b + gaps) / 1000.0


def write_wire_ms(n, data_len, p):
    return sync_write_bytes(n, data_len) * p.byte_us / 1000.0


def loop(n, p):
    """Components of one loop, in ms. The write's wire time is counted in full although the call
    returns before the bytes are out: they occupy the bus before the next loop's first read can
    start, so counting them is conservative by at most that much."""
    reads = [p.call_ms + p.usb_ms + read_wire_ms(n, L, p) for L in p.reads]
    write = p.write_call_ms + write_wire_ms(n, p.write_bytes, p)
    bus = sum(reads) + write
    wire = sum(read_wire_ms(n, L, p) for L in p.reads) + write_wire_ms(n, p.write_bytes, p)
    total = bus + p.infer_ms + p.other_ms
    return {
        "servos": n,
        "reads_ms": reads,
        "write_ms": write,
        "wire_ms": wire,
        "off_wire_bus_ms": bus - wire,
        "bus_ms": bus,
        "infer_ms": p.infer_ms,
        "other_ms": p.other_ms,
        "total_ms": total,
        "margin_ms": p.budget_ms - total,
        "left_for_bus_ms": p.budget_ms - p.infer_ms - p.other_ms,
    }


def break_even_gap_us(n, p):
    """The per-answer gap at which the loop takes exactly the budget."""
    zero = loop(n, replace(p, gap_us=0.0))["total_ms"]
    per_us = (loop(n, replace(p, gap_us=1.0))["total_ms"] - zero)  # ms per us of gap
    return (p.budget_ms - zero) / per_us if per_us > 0 else float("inf")


def variants(n, p, hub_ms=0.5, legs=10):
    """Ways to change the loop, each as its total time in ms."""
    out = {}
    out["upstream pattern: 2 sync reads + 1 sync write"] = loop(n, replace(p, reads=(2, 2)))["total_ms"]
    out["one sync read of 4 bytes (position and speed together)"] = loop(n, replace(p, reads=(4,)))["total_ms"]
    out["one sync read of 8 bytes (+ load, voltage, temperature)"] = loop(n, replace(p, reads=(8,)))["total_ms"]
    out["one sync read of 15 bytes (recording with current)"] = loop(n, replace(p, reads=(15,)))["total_ms"]
    out["positions only (speed not read; changes the observation)"] = loop(n, replace(p, reads=(2,)))["total_ms"]
    # Two boards, legs on one and arm on the other.
    arm = n - legs
    if arm > 0:
        a = loop(legs, replace(p, usb_ms=p.usb_ms + hub_ms))
        b = loop(arm, replace(p, usb_ms=p.usb_ms + hub_ms, infer_ms=0.0, other_ms=0.0))
        # rustypot 0.1.0 holds the GIL through each blocking call, so threads do not overlap.
        out["two boards behind a hub, rustypot 0.1.0 (calls run one after the other)"] = a["total_ms"] + b["bus_ms"]
        # A library that releases the GIL, one thread per board: the two buses overlap.
        out["two boards behind a hub, reads overlapped (needs another library)"] = (
            max(a["bus_ms"], b["bus_ms"]) + p.infer_ms + p.other_ms)
    return out


# ---------------------------------------------------------------- from a probe
def params_from_probe(path, p):
    """Turn a bus_probe.py sweep into parameters. The sweep fits t(k) = a + b k for SYNC READs of
    2 bytes from k servos. The model says a = call + usb + 8 bytes and b = (2 + 7) bytes + gap."""
    with open(path) as f:
        rec = json.load(f)
    sweep = rec.get("sweep") or {}
    if "a_ms" not in sweep or "b_us" not in sweep:
        sys.exit("%s has no sweep fit; run bus_probe.py with --sweep" % path)
    b = p.byte_us
    gap = sweep["b_us"] - (2 + 7) * b
    fixed = sweep["a_ms"] - 8 * b / 1000.0
    # The sweep stays at two bytes even when the timed loop reads the electrical registers.
    reads = (15,) if rec.get("electrical") else (2, 2) if rec.get("both_reads", True) else (2,)
    q = replace(p, reads=reads, gap_us=max(gap, 0.0), usb_ms=max(fixed - p.call_ms, 0.0))
    infer = (rec.get("summary") or {}).get("infer_ms", {}).get("median")
    if infer:
        q = replace(q, infer_ms=infer)
    return q, {"gap_us_measured": gap, "fixed_ms_measured": fixed, "infer_ms_measured": infer}


# ---------------------------------------------------------------- report
def table(rows, header):
    widths = [max(len(str(r[i])) for r in [header] + rows) for i in range(len(header))]
    line = lambda r: "  ".join(str(c).rjust(w) if i else str(c).ljust(w) for i, (c, w) in enumerate(zip(r, widths)))
    return "\n".join([line(header), line(["-" * w for w in widths])] + [line(r) for r in rows])


def f(x):
    return "%.2f" % x


def report(p, extra=None):
    out = []
    b = p.byte_us
    out.append("Frames at %.0f baud, %d bits a byte (%.1f us a byte)" % (p.baud, p.bits_per_byte, b))
    rows = []
    for n in (14, 17):
        rows.append([n, sync_read_instruction_bytes(n), "%d x %d" % (n, status_bytes(p.reads[0])),
                     sync_write_bytes(n, 2), f(read_wire_ms(n, p.reads[0], replace(p, gap_us=0))),
                     f(write_wire_ms(n, 2, p))])
    out.append(table(rows, ["servos", "SYNC READ bytes", "answers, bytes", "SYNC WRITE bytes",
                            "one read, no gaps, ms", "write, ms"]))
    out.append("")
    if extra:
        out.append("Parameters from the probe: " + json.dumps(extra))
        out.append("Data bytes per timed read " + str(list(p.reads)))
        out.append("")

    out.append("Loop time, ms, for each per-answer gap (rows) and each off-wire case (columns).")
    out.append("Gap applied to %s." % ("each sync read once" if p.delay_once else "every answer"))
    for n in (14, 17):
        rows = []
        for gname, g in list(GAPS.items()) + ([("as given: %g us" % p.gap_us, p.gap_us)]
                                               if p.gap_us not in GAPS.values() else []):
            r = [gname]
            for case in OFF_WIRE.values():
                lp = loop(n, replace(p, gap_us=g, **case))
                r.append("%s (%+.1f)" % (f(lp["total_ms"]), lp["margin_ms"]))
            r.append(f(loop(n, replace(p, gap_us=g))["wire_ms"]))
            rows.append(r)
        out.append("%d servos: total (margin to 20 ms)" % n)
        out.append(table(rows, ["gap"] + list(OFF_WIRE) + ["on the wire"]))
        out.append("")

    out.append("Break-even gap per answer (us): above it the loop exceeds 20 ms")
    rows = []
    for n in (14, 17):
        rows.append([n] + ["%.0f" % break_even_gap_us(n, replace(p, **c)) for c in OFF_WIRE.values()])
    out.append(table(rows, ["servos"] + list(OFF_WIRE)))
    out.append("")

    out.append("Nominal case in detail, ms")
    rows = []
    for gname, g in GAPS.items():
        for n in (14, 17):
            lp = loop(n, replace(p, gap_us=g, **OFF_WIRE["nominal"]))
            rows.append([gname, n, *map(f, lp["reads_ms"]), f(lp["write_ms"]),
                         f(lp["wire_ms"]), f(lp["bus_ms"]), f(lp["left_for_bus_ms"]), f(lp["total_ms"]),
                         "%+.2f" % lp["margin_ms"]])
    labels = ["read 15 bytes"] if p.reads == (15,) else ["read pos", "read speed"][:len(p.reads)]
    out.append(table(rows, ["gap", "servos", *labels, "write", "of which wire",
                            "bus", "left for bus", "total", "margin"]))
    out.append("")

    out.append("Ways to change it, 17 servos, nominal off-wire case, total ms (margin)")
    for gname, g in GAPS.items():
        q = replace(p, gap_us=g, **OFF_WIRE["nominal"])
        out.append("  " + gname)
        for name, t in variants(17, q).items():
            out.append("    %-72s %6.2f (%+.2f)" % (name, t, p.budget_ms - t))
    out.append("")
    q = replace(p, **OFF_WIRE["nominal"])
    for g in (10.0, 500.0):
        d = loop(17, replace(q, gap_us=g))["total_ms"] - loop(14, replace(q, gap_us=g))["total_ms"]
        out.append("Cost of the arm's 3 extra servos at a gap of %g us: %.2f ms a loop" % (g, d))
    out.append("If the gap is paid once per sync read instead of by every answer (--delay-once):")
    for n in (14, 17):
        lp = loop(n, replace(q, gap_us=500.0, delay_once=True))
        out.append("  %d servos, return delay 500 us, nominal: %.2f ms (%+.2f)" % (n, lp["total_ms"], lp["margin_ms"]))
    return "\n".join(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p0 = Params()
    for name in ("gap_us", "usb_ms", "call_ms", "write_call_ms", "infer_ms", "other_ms", "baud", "budget_ms"):
        ap.add_argument("--" + name.replace("_", "-"), type=float, default=getattr(p0, name))
    ap.add_argument("--delay-once", action="store_true", help="the gap is paid once per sync read")
    ap.add_argument("--from-probe", help="a JSON file written by bus_probe.py --sweep")
    ap.add_argument("--servos", type=int, nargs="*", default=[14, 17])
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args(argv)
    p = Params(baud=a.baud, gap_us=a.gap_us, usb_ms=a.usb_ms, call_ms=a.call_ms, write_call_ms=a.write_call_ms,
               infer_ms=a.infer_ms, other_ms=a.other_ms, budget_ms=a.budget_ms, delay_once=a.delay_once)
    extra = None
    if a.from_probe:
        p, extra = params_from_probe(a.from_probe, p)
    if a.json:
        print(json.dumps({"params": asdict(p), "probe": extra,
                          "loops": [loop(n, p) for n in a.servos],
                          "break_even_gap_us": {n: break_even_gap_us(n, p) for n in a.servos},
                          "variants_17": variants(17, p)}, indent=1))
        return
    print(report(p, extra))
    print()
    print("With the parameters as given (%s):" % ", ".join(
        "%s=%s" % (k, v) if isinstance(v, bool) else "%s=%g" % (k, v) for k, v in asdict(p).items()
        if isinstance(v, (int, float)) and k not in ("bits_per_byte", "write_bytes")))
    for n in a.servos:
        lp = loop(n, p)
        print("  %d servos: total %.2f ms, margin %+.2f ms; bus %.2f ms of which %.2f on the wire; "
              "break-even gap %.0f us" % (n, lp["total_ms"], lp["margin_ms"], lp["bus_ms"], lp["wire_ms"],
                                          break_even_gap_us(n, p)))


if __name__ == "__main__":
    main()
