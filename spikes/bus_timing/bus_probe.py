#!/usr/bin/env python3
"""Read-only timing probe for a Feetech servo bus, for the SO-Duck's bus check (DESIGN 7.3).

It reads present position and present speed from a list of servo IDs at 50 Hz, the two reads the
Open Duck walking program makes each loop, and reports how long the reads take, how the loop time
is spread, and every answer that did not come. It never writes to a servo:

- It sends no goal, gain, mode, torque, ID, offset or limit. Torque stays as it is: a servo that
  holds a pose keeps holding it, a limp servo stays limp. Nothing moves.
- Default backend (rustypot, the library the walking program uses): it calls only
  read_present_position and read_present_velocity, through a wrapper that offers nothing else.
  It never creates rustypot's FeetechController, whose constructor writes a mode.
- Raw backend (--backend raw, needs pyserial): it sends only SYNC READ instructions (0x82) to the
  broadcast ID, built here and checked byte by byte before each send. It also reads, once, the
  model, ID, baud, return-delay, status-level and angle-limit registers (addresses 3 to 12) and
  the position offset (31 and 32) of each servo, as the servo stores them.
- It refuses to start while another process holds the serial port or the walking program runs.

Run it on the Pi as ONE ssh command, never from an interactive login: on the owner's Duck an
interactive login starts the walking program. Use the runtime's virtualenv python, which has
rustypot 0.1.0:

    scp bus_probe.py <duck>:
    ssh <duck> '<runtime venv>/bin/python bus_probe.py --preset duck14 --sweep --seconds 60'
    ssh <duck> '<runtime venv>/bin/python bus_probe.py --preset duck14 --backend raw --registers --sweep'

It writes bus_probe_<date-time>.json in the current directory and prints a summary. Feed the
file to model.py:  python model.py --from-probe bus_probe_<...>.json

Without hardware:  python bus_probe.py --self-test          (checks itself against fake buses)
                   python bus_probe.py --fake --preset soduck17 --seconds 5
"""
import argparse
import ast
import glob
import json
import math
import os
import platform
import random
import re
import sys
import time

TOOL = "so-duck bus_probe, read-only, 2026-12-07"

# ------------------------------------------------------------------ protocol constants
HEADER = (0xFF, 0xFF)
BROADCAST = 0xFE
SYNC_READ = 0x82          # the ONLY instruction this file ever sends
ADDR = {"position": 56, "velocity": 58}   # STS3215: present position, present speed (2 bytes each)
DATA_LEN = 2
REG_BLOCK = (3, 10)       # model (2 bytes), id, baud, return delay, status level, min and max angle limit (2 bytes each)
OFFSET_BLOCK = (31, 2)    # position offset in steps, with its sign in bit 11

PRESETS = {
    # upstream's order (rustypot_position_hwi.py:14-31): left leg, head, right leg
    "duck14": [20, 21, 22, 23, 24, 30, 31, 32, 33, 10, 11, 12, 13, 14],
    "legs10": [20, 21, 22, 23, 24, 10, 11, 12, 13, 14],
    "arm7": [40, 41, 42, 43, 44, 45, 46],
    "soduck17": [20, 21, 22, 23, 24, 10, 11, 12, 13, 14, 40, 41, 42, 43, 44, 45, 46],
}
WALKING = re.compile(r"v2_rl_walk|head_puppet")
ROBOTISH = re.compile(r"v2_rl_walk|head_puppet|duck|rustypot|pypot|feetech|lerobot|scservo", re.I)


def checksum(body):
    return (~sum(body)) & 0xFF


def sync_read_packet(ids, addr, length):
    ids = [int(i) for i in ids]
    if not ids or any(not 0 <= i <= 253 for i in ids):
        raise ValueError("bad id list %r" % ids)
    body = [BROADCAST, len(ids) + 4, SYNC_READ, addr, length] + ids
    return bytes(list(HEADER) + body + [checksum(body)])


def check_read_only(packet):
    """The last gate before bytes reach the port: a well-formed SYNC READ to the broadcast ID."""
    p = bytes(packet)
    ok = (len(p) >= 8 and p[0:2] == bytes(HEADER) and p[2] == BROADCAST and p[4] == SYNC_READ
          and p[3] == len(p) - 4 and p[-1] == checksum(p[2:-1]))
    if not ok:
        raise ValueError("refused to send a packet that is not a SYNC READ: %s" % p.hex(" "))
    return p


def parse_status_stream(data, ids, length):
    """Status packets in a byte stream -> {id: (error_byte, payload)}; junk is skipped."""
    found, i, data = {}, 0, bytes(data)
    while i + 6 <= len(data):
        if data[i] == 0xFF and data[i + 1] == 0xFF and data[i + 3] == length + 2:
            n = 4 + data[i + 3]
            pkt = data[i:i + n]
            if len(pkt) == n and pkt[-1] == checksum(pkt[2:-1]) and pkt[2] in ids:
                found[pkt[2]] = (pkt[4], pkt[5:5 + length])
                i += n
                continue
        i += 1
    return found


def pos_rad(raw):   # as rustypot 0.1.0 converts it (feetech_sts3215.rs, conv)
    return 2 * math.pi * int.from_bytes(raw, "little", signed=True) / 4096.0 - math.pi


def speed_rad_s(raw):
    v = int.from_bytes(raw, "little")
    if v > (1 << 15):
        v = -(v - (1 << 15))
    return 2 * math.pi * v / 4095.0


class BusError(Exception):
    def __init__(self, message, missing=None):
        super().__init__(message)
        self.missing = missing  # list of IDs, or None when the library does not say


# ------------------------------------------------------------------ backends
class RustypotBus:
    """Upstream's path. Exposes the two reads and nothing else."""
    name = "rustypot"
    _READS = {"position": "read_present_position", "velocity": "read_present_velocity"}

    def __init__(self, port, baud, io=None):
        if io is None:
            import rustypot
            io = rustypot.feetech(port, int(baud))  # opens the port; rustypot 0.1.0 sets a 1 s timeout
        self._io = io

    def read(self, what, ids):
        try:
            return list(getattr(self._io, self._READS[what])(list(ids))), {}
        except Exception as e:  # rustypot 0.1.0 does not say which servo failed
            raise BusError("%s: %s" % (type(e).__name__, e))

    def close(self):
        self._io = None


class RawBus:
    """SYNC READ only, built here. Names each servo that does not answer."""
    name = "raw"
    electrical = False

    def __init__(self, port, baud, timeout_s, ser=None):
        if ser is None:
            import serial
            ser = serial.Serial(port, int(baud), timeout=timeout_s)
        self._ser = ser

    def sync_read(self, ids, addr, length):
        packet = check_read_only(sync_read_packet(ids, addr, length))
        self._ser.reset_input_buffer()
        self._ser.write(packet)  # a SYNC READ instruction: checked above
        data = self._ser.read(len(ids) * (length + 6))
        found = parse_status_stream(data, set(ids), length)
        missing = [i for i in ids if i not in found]
        return found, missing

    def read(self, what, ids):
        length = 15 if self.electrical and what == "position" else DATA_LEN
        found, missing = self.sync_read(ids, ADDR[what], length)
        if missing:
            raise BusError("no answer from %s" % missing, missing)
        conv = pos_rad if what == "position" else speed_rad_s
        errors = {i: found[i][0] for i in ids if found[i][0]}
        return [conv(found[i][1][:2]) for i in ids], errors

    def registers(self, ids):
        out = {}
        for i in ids:
            found, missing = self.sync_read([i], *REG_BLOCK)
            stored, missing_offset = self.sync_read([i], *OFFSET_BLOCK)
            if missing or missing_offset:
                out[i] = "no answer"
                continue
            (err, d), (offset_err, o) = found[i], stored[i]
            offset = int.from_bytes(o, "little")
            out[i] = {"model": int.from_bytes(d[0:2], "little"), "id": d[2], "baud_code": d[3],
                      "return_delay_raw": d[4], "return_delay_us_if_2us_units": 2 * d[4],
                      "status_level": d[5], "min_angle_limit_raw": int.from_bytes(d[6:8], "little"),
                      "max_angle_limit_raw": int.from_bytes(d[8:10], "little"), "homing_offset_raw": offset,
                      "homing_offset_steps": -(offset & 0x7FF) if offset & 0x800 else offset & 0x7FF,
                      "error_byte": err | offset_err}
            time.sleep(0.002)
        return out

    def close(self):
        try:
            self._ser.close()
        except Exception:
            pass


# ------------------------------------------------------------------ fakes (no hardware)
def _wait_until(t):
    while True:
        left = t - time.perf_counter()
        if left <= 0:
            return
        if left > 0.003:
            time.sleep(left - 0.002)


class FakeBusModel:
    """Timing of a simulated bus: USB latency split between the way out and the way back, each
    answer after a gap, 10 bits a byte. Missing servos skip their slot; later ones still answer."""

    def __init__(self, ids, gap_us=10.0, usb_ms=1.0, baud=1_000_000, missing=(), drop=0.0, seed=1):
        self.ids, self.gap, self.usb = set(ids), gap_us / 1e6, usb_ms / 1e3
        self.byte = 10.0 / baud
        self.missing, self.drop = set(missing), drop
        self.rng = random.Random(seed)
        self.instructions = []  # every instruction byte that reached the fake port

    def answers(self, ids):
        return [i for i in ids if i in self.ids and i not in self.missing and self.rng.random() >= self.drop]


class FakeSerial:
    """Enough of pyserial's Serial for RawBus. Raises on anything but a SYNC READ."""

    def __init__(self, model, timeout_s):
        self.m, self.timeout = model, timeout_s
        self._queue = []  # (time available, bytes)
        self.ticks = {i: 2048 + 7 * i for i in model.ids}

    def reset_input_buffer(self):
        now = time.perf_counter()
        self._queue = [q for q in self._queue if q[0] > now]

    def write(self, data):
        data = bytes(data)
        self.m.instructions.append(data[4] if len(data) > 4 else None)
        check_read_only(data)  # a fake servo bus that accepts only reads
        addr, length, ids = data[5], data[6], list(data[7:-1])
        t = time.perf_counter() + self.m.usb / 2 + len(data) * self.m.byte
        answering = set(self.m.answers(ids))
        for i in ids:
            if i not in answering:
                continue
            if addr == REG_BLOCK[0]:  # model 777, return delay 0, limits 0 and 4095
                payload = bytes([0x09, 0x03, i, 0, 0, 1, 0x00, 0x00, 0xFF, 0x0F])[:length]
            elif addr == OFFSET_BLOCK[0]:  # +100 steps on servo 20, -100 on 21, none on the others
                payload = {20: 100, 21: 0x800 | 100}.get(i, 0).to_bytes(2, "little")
            else:
                payload = (self.ticks[i] if addr == ADDR["position"] else 0).to_bytes(2, "little")[:length].ljust(length, b"\0")
            body = [i, length + 2, 0] + list(payload)
            pkt = bytes([0xFF, 0xFF] + body + [checksum(body)])
            t += self.m.gap + len(pkt) * self.m.byte
            self._queue.append((t + self.m.usb / 2, pkt))
        return len(data)

    def read(self, size):
        deadline = time.perf_counter() + self.timeout
        out = b""
        while True:
            now = time.perf_counter()
            while self._queue and self._queue[0][0] <= now and len(out) < size:
                out += self._queue.pop(0)[1]
            if len(out) >= size or now >= deadline:
                return out
            nxt = self._queue[0][0] if self._queue else deadline
            _wait_until(min(nxt, deadline))

    @property
    def in_waiting(self):
        now = time.perf_counter()
        return sum(len(b) for t, b in self._queue if t <= now)

    def close(self):
        pass


class FakeRustypotIO:
    """Stands in for rustypot 0.1.0's IO object. Its write methods are tripwires."""

    def __init__(self, model, timeout_s=0.05):
        self.m, self.timeout, self.violations = model, timeout_s, []

    def _read(self, ids):
        b, n = self.m.byte, len(ids)
        t = time.perf_counter() + self.m.usb + (n + 8) * b + n * (self.m.gap + 8 * b)
        ok = len(self.m.answers(ids)) == n
        _wait_until(t if ok else time.perf_counter() + self.timeout)
        if not ok:
            raise IOError("Timeout error (simulated)")
        return [0.0] * n

    def read_present_position(self, ids):
        return self._read(ids)

    def read_present_velocity(self, ids):
        return self._read(ids)

    def _tripwire(self, name):
        self.violations.append(name)
        raise AssertionError("bus_probe called %s, which writes to servos" % name)

    def write_goal_position(self, *a):
        self._tripwire("write_goal_position")

    def set_kps(self, *a):
        self._tripwire("set_kps")

    def set_kds(self, *a):
        self._tripwire("set_kds")

    def set_mode(self, *a):
        self._tripwire("set_mode")

    def enable_torque(self, *a):
        self._tripwire("enable_torque")

    def disable_torque(self, *a):
        self._tripwire("disable_torque")

    def set_goal_time(self, *a):
        self._tripwire("set_goal_time")


# ------------------------------------------------------------------ the port must be free
def _cmdline(pid):
    try:
        with open("/proc/%d/cmdline" % pid, "rb") as f:
            return f.read().replace(b"\0", b" ").decode(errors="replace").strip()
    except OSError:
        return ""


def in_the_way(port):
    """Reasons not to touch the bus now. Linux only; elsewhere it says it cannot check."""
    if not sys.platform.startswith("linux"):
        return ["cannot check other processes on %s; make sure nothing else uses %s" % (sys.platform, port)]
    reasons, real, me = [], os.path.realpath(port), os.getpid()
    for d in glob.glob("/proc/[0-9]*"):
        pid = int(d.rsplit("/", 1)[1])
        if pid == me:
            continue
        cmd = _cmdline(pid)
        if WALKING.search(cmd) and "bus_probe" not in cmd:
            reasons.append("the walking program runs (pid %d)" % pid)
            continue
        try:
            fds = os.listdir(d + "/fd")
        except PermissionError:
            if ROBOTISH.search(cmd):
                reasons.append("pid %d may hold the port and only sudo can tell: %s" % (pid, cmd[:80]))
            continue
        except OSError:
            continue
        for fd in fds:
            try:
                if os.path.realpath("%s/fd/%s" % (d, fd)) == real:
                    reasons.append("pid %d holds %s: %s" % (pid, port, cmd[:80]))
                    break
            except OSError:
                continue
    return reasons


# ------------------------------------------------------------------ measurements
def stats(xs):
    xs = sorted(x for x in xs if x is not None)
    if not xs:
        return {}
    pick = lambda q: xs[min(len(xs) - 1, max(0, int(math.ceil(q * len(xs))) - 1))]
    return {"n": len(xs), "min": xs[0], "median": pick(0.5), "p90": pick(0.9), "p99": pick(0.99),
            "max": xs[-1], "mean": sum(xs) / len(xs)}


def presence(bus, ids):
    ok, missing = [], []
    for i in ids:
        try:
            bus.read("position", [i])
            ok.append(i)
        except BusError:
            missing.append(i)
        time.sleep(0.005)
    return ok, missing


def sweep(bus, ids, repeats):
    """Median time of a SYNC READ of positions from the first k servos, k = 1..N, and the line
    t(k) = a + b k through them. b is the cost of one more servo; a is the fixed cost of a read."""
    points = []
    for k in range(1, len(ids) + 1):
        ts, fails = [], 0
        for _ in range(repeats):
            t0 = time.perf_counter()
            try:
                bus.read("position", ids[:k])
                ts.append((time.perf_counter() - t0) * 1e3)
            except BusError:
                fails += 1
            time.sleep(0.001)
        s = stats(ts)
        points.append({"k": k, "median_ms": s.get("median"), "min_ms": s.get("min"), "failed": fails})
    pts = [(p["k"], p["median_ms"]) for p in points if p["median_ms"] is not None]
    out = {"what": "SYNC READ of present position, 2 bytes", "repeats": repeats, "points": points}
    if len(pts) >= 2:
        n = len(pts)
        mx, my = sum(k for k, _ in pts) / n, sum(t for _, t in pts) / n
        sxx = sum((k - mx) ** 2 for k, _ in pts)
        b = sum((k - mx) * (t - my) for k, t in pts) / sxx
        a = my - b * mx
        resid = [t - (a + b * k) for k, t in pts]
        out.update({"a_ms": a, "b_us": b * 1e3, "max_residual_ms": max(abs(r) for r in resid),
                    "gap_us_if_10_bits": b * 1e3 - 90.0})
    return out


def load_policy(path):
    import onnxruntime
    sess = onnxruntime.InferenceSession(path, providers=["CPUExecutionProvider"])
    inp = sess.get_inputs()[0]
    size = inp.shape[-1] if isinstance(inp.shape[-1], int) else 101
    try:
        import numpy as np
        obs = np.zeros(size, dtype=np.float32)
    except ImportError:
        obs = [0.0] * size
    return lambda: sess.run(None, {inp.name: [obs]})


def run_loop(bus, ids, seconds, rate, both=True, infer=None):
    """Upstream's pattern each loop: read all positions, read all speeds (even if the first read
    failed, as upstream does), optionally run the policy, then sleep to the next period."""
    period = 1.0 / rate
    loops, failures, spread = [], [], {i: [None, None] for i in ids}
    t_end = time.perf_counter() + seconds
    k = 0
    try:
        while time.perf_counter() < t_end:
            t = time.perf_counter()
            row = {"t": t, "ok": True}
            for what in (("position", "velocity") if both else ("position",)):
                t0 = time.perf_counter()
                try:
                    values, errors = bus.read(what, ids)
                    values = [round(v - 0.0, 3) for v in values]  # the kind of work upstream's wrapper does
                    if what == "position":
                        for i, v in zip(ids, values):
                            lo, hi = spread[i]
                            spread[i] = [v if lo is None else min(lo, v), v if hi is None else max(hi, v)]
                    if errors:
                        row.setdefault("servo_errors", {}).update({str(i): e for i, e in errors.items()})
                except BusError as e:
                    row["ok"] = False
                    failures.append({"loop": k, "read": what, "after_s": round(t - (t_end - seconds), 3),
                                     "took_ms": round((time.perf_counter() - t0) * 1e3, 2), "error": str(e),
                                     "missing": e.missing})
                row[what + "_ms"] = (time.perf_counter() - t0) * 1e3
            if infer is not None:
                t0 = time.perf_counter()
                infer()
                row["infer_ms"] = (time.perf_counter() - t0) * 1e3
            took = time.perf_counter() - t
            row["loop_ms"] = took * 1e3
            loops.append(row)
            k += 1
            time.sleep(max(0.0, period - took))
    except KeyboardInterrupt:
        print("stopped by Ctrl+C after %d loops" % k)
    return loops, failures, spread


def summarize(loops, failures, spread, ids, rate):
    period_ms = 1e3 / rate
    starts = [r["t"] for r in loops]
    periods = [(b - a) * 1e3 for a, b in zip(starts, starts[1:])]
    n = len(ids)
    write_ms = (3 * n + 8) * 0.010 + 0.2  # model: SYNC WRITE wire time at 1 Mbaud + an assumed 0.2 ms call
    loop_ms = [r["loop_ms"] for r in loops]
    s = {
        "loops": len(loops),
        "loops_with_a_failed_read": sum(1 for r in loops if not r["ok"]),
        "failed_reads": len(failures),
        "position_ms": stats(r.get("position_ms") for r in loops if r["ok"]),
        "velocity_ms": stats(r.get("velocity_ms") for r in loops if r["ok"]),
        "infer_ms": stats(r.get("infer_ms") for r in loops),
        "loop_ms": stats(loop_ms),
        "period_ms": stats(periods),
        "loops_over_%g_ms" % period_ms: sum(1 for x in loop_ms if x > period_ms),
        "write_ms_modelled": write_ms,
        "loop_plus_modelled_write_ms": stats(x + write_ms for x in loop_ms),
        "position_spread_deg": {str(i): (None if spread[i][0] is None else
                                         round(math.degrees(spread[i][1] - spread[i][0]), 3)) for i in ids},
        "servo_error_bytes_seen": sorted({k for r in loops for k in r.get("servo_errors", {})}),
    }
    return s


def fmt(st):
    if not st:
        return "-"
    return "median %.2f, p90 %.2f, p99 %.2f, max %.2f (n=%d)" % (st["median"], st["p90"], st["p99"], st["max"], st["n"])


# ------------------------------------------------------------------ self-test
FORBIDDEN_CALLS = {"write_goal_position", "set_kps", "set_kds", "set_kp", "set_mode", "enable_torque",
                   "disable_torque", "set_goal_time", "FeetechController", "turn_on", "turn_off",
                   "set_position", "set_position_all", "sync_write", "write_packet"}


def static_scan(path=__file__, source=None):
    """No call anywhere in this file to a name that writes to servos."""
    if source is None:
        with open(path, encoding="utf-8") as fh:
            source = fh.read()
    tree = ast.parse(source)
    bad = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call):
            f = node.func
            name = f.attr if isinstance(f, ast.Attribute) else getattr(f, "id", None)
            if name in FORBIDDEN_CALLS:
                bad.append("line %d: %s" % (node.lineno, name))
    return bad


def self_test():
    results = []

    def check(name, cond, detail=""):
        results.append(bool(cond))
        print("%s  %s %s" % ("PASS" if cond else "FAIL", name, detail))

    # 1. packets against published bytes
    check("sync read packet matches rustypot's own test vector",
          sync_read_packet([11, 12], 30, 2) == bytes([0xFF, 0xFF, 0xFE, 0x06, 0x82, 0x1E, 0x02, 0x0B, 0x0C, 0x42]))
    check("sync read packet matches Waveshare's protocol example",
          sync_read_packet([1, 2], 0x38, 8) == bytes.fromhex("FFFFFE06823808010236"))
    refused = 0
    for forged in (bytes([255, 255, 10, 4, 3, 24, 1, 213]),              # WRITE to id 10 (rustypot test)
                   bytes.fromhex("FFFFFE0A831E020B00000C0A141F")):      # SYNC WRITE (rustypot test)
        try:
            check_read_only(forged)
        except ValueError:
            refused += 1
    check("the send gate refuses WRITE and SYNC WRITE packets", refused == 2)
    check("status parser reads rustypot's example answer",
          parse_status_stream(bytes([0xFF, 0xFF, 0x01, 0x03, 0x00, 0x20, 0xDB]), {1}, 1) == {1: (0, b"\x20")})

    # 2. no writing call anywhere in this file
    bad = static_scan()
    check("no call in this file to a method that writes to servos", not bad, "; ".join(bad))

    ids = PRESETS["soduck17"]
    # 3. raw backend on a fake bus: the sweep recovers the simulated gap and fixed cost
    m = FakeBusModel(ids, gap_us=40.0, usb_ms=0.5)
    bus = RawBus(None, 1e6, 0.02, ser=FakeSerial(m, 0.02))
    sw = sweep(bus, ids, repeats=15)
    check("raw sweep recovers the gap per answer (40 us simulated)",
          abs(sw["gap_us_if_10_bits"] - 40.0) < 15, "fitted %.1f us" % sw["gap_us_if_10_bits"])
    check("raw sweep recovers the fixed cost (0.58 ms simulated)",
          abs(sw["a_ms"] - 0.58) < 0.25, "fitted %.3f ms" % sw["a_ms"])
    loops, fails, spread = run_loop(bus, ids, 1.0, 50)
    s = summarize(loops, fails, spread, ids, 50)
    expect = 2 * (0.5 + (25 + 17 * 8) * 0.01 + 17 * 0.040)
    check("raw loop of 17 servos: no failures, reads as simulated",
          not fails and abs(s["loop_ms"]["median"] - expect) < 0.6,
          "median %.2f ms, simulated %.2f ms" % (s["loop_ms"]["median"], expect))
    bus.electrical = True
    values, errors = bus.read("position", ids)
    check("recording block decodes positions", len(values) == len(ids) and not errors)
    bus.electrical = False
    regs = bus.registers(ids[:3])
    check("raw register read returns model 777, return delay 0 and limits 0 and 4095",
          all(isinstance(r, dict) and r["model"] == 777 and r["return_delay_raw"] == 0
              and (r["min_angle_limit_raw"], r["max_angle_limit_raw"]) == (0, 4095) for r in regs.values()))
    check("raw register read gives an offset's sign", [regs[i]["homing_offset_steps"] for i in ids[:3]] == [100, -100, 0])
    check("the fake port saw only SYNC READ instructions", set(m.instructions) == {SYNC_READ})

    # 4. raw backend names a missing servo
    m = FakeBusModel(ids, gap_us=10.0, usb_ms=0.5, missing=[44])
    bus = RawBus(None, 1e6, 0.01, ser=FakeSerial(m, 0.01))
    ok, missing = presence(bus, ids)
    loops, fails, spread = run_loop(bus, ids, 0.3, 50)
    check("raw backend names the missing servo", missing == [44] and fails and fails[0]["missing"] == [44],
          "presence missing %s" % missing)

    # 5. rustypot backend on a fake library: dropouts counted, no write method touched
    m = FakeBusModel(ids, gap_us=10.0, usb_ms=1.0, drop=0.002, seed=3)
    io = FakeRustypotIO(m, timeout_s=0.05)
    bus = RustypotBus(None, 1e6, io=io)
    loops, fails, spread = run_loop(bus, ids, 2.0, 50)
    s = summarize(loops, fails, spread, ids, 50)
    check("rustypot-path loop runs at 50 Hz and counts dropped answers",
          70 <= s["loops"] <= 101 and s["failed_reads"] >= 1 and s["failed_reads"] == len(fails),
          "%d loops, %d failed reads, loop %s" % (s["loops"], s["failed_reads"], fmt(s["loop_ms"])))
    check("no write method of the fake library was called", not io.violations, str(io.violations))
    print("%d of %d checks passed" % (sum(results), len(results)))
    return 0 if all(results) else 1


# ------------------------------------------------------------------ main
def parse_ids(text):
    out = []
    for part in text.split(","):
        part = part.strip()
        if "-" in part:
            a, b = part.split("-")
            out += list(range(int(a), int(b) + 1))
        elif part:
            out.append(int(part))
    return out


def library_versions():
    try:
        from importlib import metadata
    except ImportError:
        return {}
    out = {}
    for name in ("rustypot", "pyserial", "onnxruntime", "numpy"):
        try:
            out[name] = metadata.version(name)
        except Exception:
            out[name] = None
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description="Read-only timing probe for a Feetech servo bus. "
                                             "It never writes to a servo.")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=1_000_000)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--preset", choices=sorted(PRESETS), help="ID lists: duck14 is upstream's 14 servos")
    g.add_argument("--ids", help="for example 10-14,20-24,40-46")
    ap.add_argument("--seconds", type=float, default=60.0, help="length of the 50 Hz run; 0 skips it")
    ap.add_argument("--rate", type=float, default=50.0)
    ap.add_argument("--electrical", action="store_true", help="raw backend: time one 15-byte recording read per loop")
    ap.add_argument("--only-positions", action="store_true", help="one read a loop instead of upstream's two")
    ap.add_argument("--sweep", action="store_true", help="time reads of 1..N servos and fit a line")
    ap.add_argument("--repeats", type=int, default=50, help="reads per point of the sweep")
    ap.add_argument("--backend", choices=("rustypot", "raw"), default="rustypot")
    ap.add_argument("--timeout", type=float, default=0.02, help="raw backend: seconds to wait for all answers")
    ap.add_argument("--registers", action="store_true", help="raw backend: read registers 3-12, 31 and 32 of each servo")
    ap.add_argument("--onnx", help="also run this policy on a zero observation each loop, to load the CPU "
                                   "as the walking program does and time the inference")
    ap.add_argument("--drop-missing", action="store_true", help="go on with the servos that answer")
    ap.add_argument("--out", help="JSON file to write (default bus_probe_<date-time>.json)")
    ap.add_argument("--fake", action="store_true", help="simulated bus, no hardware")
    ap.add_argument("--fake-gap-us", type=float, default=10.0)
    ap.add_argument("--fake-usb-ms", type=float, default=1.0)
    ap.add_argument("--fake-missing", default="", help="IDs the simulated bus leaves out")
    ap.add_argument("--self-test", action="store_true", help="check this script against fake buses")
    a = ap.parse_args(argv)

    if a.self_test:
        return self_test()
    if a.electrical:
        if a.backend != "raw" or a.only_positions:
            ap.error("--electrical requires --backend raw without --only-positions")
        a.only_positions = True
    ids = PRESETS[a.preset] if a.preset else parse_ids(a.ids or ",".join(map(str, PRESETS["duck14"])))
    if len(set(ids)) != len(ids):
        sys.exit("an ID is listed twice")

    print(TOOL)
    print("It reads only. It sends no goal, gain, mode or torque command; nothing moves.")
    if not a.fake:
        reasons = in_the_way(a.port)
        if reasons and sys.platform.startswith("linux"):
            for r in reasons:
                print("IN THE WAY:", r)
            print("Not started. Stop the walking program with one ssh command first; run with sudo "
                  "if another user's process may hold the port.")
            return 2
        for r in reasons:
            print("NOTE:", r)

    if a.fake:
        m = FakeBusModel(ids, a.fake_gap_us, a.fake_usb_ms, a.baud, parse_ids(a.fake_missing))
        bus = (RawBus(None, a.baud, a.timeout, ser=FakeSerial(m, a.timeout)) if a.backend == "raw"
               else RustypotBus(None, a.baud, io=FakeRustypotIO(m)))
    else:
        bus = RawBus(a.port, a.baud, a.timeout) if a.backend == "raw" else RustypotBus(a.port, a.baud)

    port_shown = "a /dev/serial/by-id path (masked)" if "by-id" in a.port else a.port
    record = {"tool": TOOL, "made": time.strftime("%Y-%m-%d %H:%M:%S"), "fake": a.fake,
              "backend": bus.name, "port": port_shown, "baud": a.baud, "rate_hz": a.rate,
              "ids": ids, "both_reads": not a.only_positions, "electrical": a.electrical,
              "platform": {"system": platform.system(), "machine": platform.machine(),
                           "python": platform.python_version()},
              "libraries": library_versions()}
    out = a.out or time.strftime("bus_probe_%Y%m%d-%H%M%S.json")

    def save():
        with open(out, "w") as fh:
            json.dump(record, fh, indent=1, default=str)
        print("written:", out)

    try:
        ok, missing = presence(bus, ids)
        record["answering"], record["missing_at_start"] = ok, missing
        print("answering: %s" % ok)
        if missing:
            print("NO ANSWER at start: %s" % missing)
            if not a.drop_missing:
                print("Stopped. Check wiring and IDs, or add --drop-missing to measure the others.")
                save()
                return 3
        run_ids = ok
        if a.registers:
            if isinstance(bus, RawBus):
                record["registers"] = bus.registers(run_ids)
                for i, r in record["registers"].items():
                    print("  id %s: %s" % (i, r))
            else:
                print("--registers needs --backend raw; skipped")
        if a.sweep:
            record["sweep"] = sweep(bus, run_ids, a.repeats)
            sw = record["sweep"]
            if "a_ms" in sw:
                print("sweep: a read of k servos takes %.3f ms + %.1f us x k (largest residual %.3f ms); "
                      "per-answer gap if 10 bits a byte: %.1f us"
                      % (sw["a_ms"], sw["b_us"], sw["max_residual_ms"], sw["gap_us_if_10_bits"]))
        if a.seconds > 0:
            infer = load_policy(a.onnx) if a.onnx else None
            print("running %g s at %g Hz over %d servos ..." % (a.seconds, a.rate, len(run_ids)))
            if a.electrical:
                bus.electrical = True  # presence checks and the sweep keep their original two-byte read
                print("recording pattern: 15 bytes per servo, 56 through 70")
            loops, failures, spread = run_loop(bus, run_ids, a.seconds, a.rate, not a.only_positions, infer)
            s = summarize(loops, failures, spread, run_ids, a.rate)
            record["summary"], record["failures"] = s, failures[:200]
            t0 = loops[0]["t"] if loops else 0.0
            record["loops"] = [{k: (round(v - t0, 5) if k == "t" else round(v, 4) if isinstance(v, float) else v)
                                for k, v in r.items()} for r in loops]
            print("loops: %d; loops with a failed read: %d; failed reads: %d"
                  % (s["loops"], s["loops_with_a_failed_read"], s["failed_reads"]))
            print("read positions, ms:  " + fmt(s["position_ms"]))
            if not a.only_positions:
                print("read speeds, ms:     " + fmt(s["velocity_ms"]))
            if infer:
                print("inference, ms:       " + fmt(s["infer_ms"]))
            print("loop, ms:            " + fmt(s["loop_ms"]))
            print("loop + modelled write (%.2f ms), ms: %s" % (s["write_ms_modelled"], fmt(s["loop_plus_modelled_write_ms"])))
            print("period, ms:          " + fmt(s["period_ms"]))
            print("loops over %g ms: %d" % (1e3 / a.rate, s["loops_over_%g_ms" % (1e3 / a.rate)]))
            moved = {i: d for i, d in s["position_spread_deg"].items() if d is not None and d > 1.0}
            print("servos whose reading changed by more than 1 degree: %s" % (moved or "none"))
            for f in failures[:10]:
                print("  failed:", f)
        ok_end, missing_end = presence(bus, run_ids)
        record["missing_at_end"] = missing_end
        if missing_end:
            print("NO ANSWER at the end: %s" % missing_end)
    finally:
        bus.close()
    save()
    return 0


if __name__ == "__main__":
    sys.exit(main())
