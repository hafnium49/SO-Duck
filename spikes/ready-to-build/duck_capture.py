#!/usr/bin/env python3
"""Read-only record of an Open Duck Mini v2 as it is, for the SO-Duck preparation.

Run it ON THE DUCK'S RASPBERRY PI, with the walking program stopped:

    python3 duck_capture.py            # system and files only
    python3 duck_capture.py --bus      # also read the servos (run inside the runtime's virtualenv)

It writes ~/so_duck_capture.json and prints a summary. It changes nothing:
- it never writes to a servo, never switches torque on or off, never moves a joint;
- it reads four status registers of the IMU and writes none;
- it leaves out host name, network names, addresses and serial numbers.
Read the file before you pass it on.
"""
import glob, hashlib, json, os, subprocess, sys, time

OUT = os.path.expanduser("~/so_duck_capture.json")
PORT = "/dev/ttyACM0"
IDS = list(range(1, 7)) + list(range(10, 15)) + list(range(20, 25)) + list(range(30, 34)) + list(range(40, 47))
READERS = [  # only get_* calls; the first eight are the ones upstream's own scripts use
    "get_present_position", "get_present_voltage", "get_P_coefficient", "get_I_coefficient", "get_D_coefficient",
    "get_maximum_acceleration", "get_acceleration", "get_mode",
    "get_present_temperature", "get_present_load", "get_present_current", "get_present_speed", "get_torque_enable",
    "get_lock", "get_return_delay_time", "get_angle_limit", "get_min_angle_limit", "get_max_angle_limit",
    "get_max_torque", "get_torque_limit", "get_homing_offset", "get_offset", "get_firmware", "get_model",
    "get_max_temperature_limit", "get_min_voltage_limit", "get_max_voltage_limit", "get_unloading_condition",
    "get_protective_torque", "get_protection_time", "get_overload_torque", "get_protection_current",
]


def run(cmd, timeout=20):
    try:
        r = subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=timeout)
        return (r.stdout + r.stderr).strip()
    except Exception as e:  # a missing tool is a finding, not a failure
        return "not available: %s" % type(e).__name__


def git(repo, *args):
    try:
        r = subprocess.run(["git", "-C", repo] + list(args), capture_output=True, text=True, timeout=20)
        return (r.stdout + r.stderr).strip()
    except Exception as e:
        return "not available: %s" % type(e).__name__


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def system():
    s = {}
    s["board"] = run("tr -d '\\0' < /proc/device-tree/model")
    s["os"] = run("grep -E '^(PRETTY_NAME|VERSION_CODENAME)=' /etc/os-release")
    s["kernel"] = run("uname -srm")
    s["python"] = sys.version.split()[0]
    s["memory_mb"] = run("free -m | sed -n 2p")
    s["disk"] = run("df -h / | sed -n 2p")
    s["temperature"] = run("vcgencmd measure_temp")
    s["throttled"] = run("vcgencmd get_throttled")
    s["boot_config"] = run("grep -vE '^\\s*(#|$)' /boot/firmware/config.txt 2>/dev/null || grep -vE '^\\s*(#|$)' /boot/config.txt")
    s["i2c_devices"] = run("ls /dev/i2c-* 2>&1")
    s["serial_ports"] = run("ls /dev/ttyACM* /dev/ttyUSB* 2>&1")
    s["usb"] = run("lsusb | sed -E 's/Bus [0-9]+ Device [0-9]+: //'")
    s["udev_rules"] = run("ls /etc/udev/rules.d/ 2>&1")
    s["services"] = run("systemctl list-unit-files --no-pager 2>/dev/null | grep -iE 'duck|bdx|walk|puppet'")
    s["bluetooth_paired_names"] = run("bluetoothctl devices Paired 2>/dev/null | cut -d' ' -f3- || true")
    s["walk_program_running"] = run("pgrep -af 'v2_rl_walk|head_puppet' | grep -v duck_capture || true")
    return s


def software():
    s = {}
    home = os.path.expanduser("~")
    hits = [p for p in glob.glob(home + "/**/v2_rl_walk_mujoco.py", recursive=True) if "/site-packages/" not in p]
    s["runtime_copies"] = []
    for p in hits[:4]:
        repo = os.path.dirname(os.path.dirname(p))
        s["runtime_copies"].append({
            "path": repo.replace(home, "~"),
            "commit": git(repo, "rev-parse", "HEAD"),
            "branch": git(repo, "rev-parse", "--abbrev-ref", "HEAD"),
            "remote": git(repo, "remote", "get-url", "origin"),
            "local_changes": git(repo, "status", "--short"),
            "local_diff_stat": git(repo, "diff", "--stat"),
        })
    s["policies"] = [{"path": p.replace(home, "~"), "bytes": os.path.getsize(p), "sha256": sha256(p)}
                     for p in glob.glob(home + "/**/*.onnx", recursive=True)[:12]]
    cfg = os.path.join(home, "duck_config.json")
    try:
        s["duck_config"] = json.load(open(cfg))
    except Exception as e:
        s["duck_config"] = "not read: %s" % e
    s["imu_calibration_files"] = [p.replace(home, "~") for p in glob.glob(home + "/**/imu_calib_data.pkl", recursive=True)[:6]]
    s["pip_freeze"] = run(sys.executable + " -m pip freeze 2>/dev/null | grep -iE 'rustypot|pypot|onnx|numpy|scipy|pygame|adafruit|bno|lgpio|RPi|openai|picam|smbus'")
    return s


def imu():
    """Chip id, system status, system error, calibration status of a BNO055 at 0x28. Reads only."""
    regs = {"chip_id (expect 0xa0)": 0x00, "calib_stat": 0x35, "sys_status": 0x39, "sys_err": 0x3A, "opr_mode": 0x3D}
    try:
        try:
            from smbus2 import SMBus
        except ImportError:
            from smbus import SMBus
        with SMBus(1) as bus:
            return {name: hex(bus.read_byte_data(0x28, reg)) for name, reg in regs.items()}
    except Exception as e:
        out = {name: run("i2cget -y 1 0x28 %s" % hex(reg)) for name, reg in regs.items()}
        out["note"] = "python smbus not usable (%s); tried i2cget" % type(e).__name__
        return out


def bus():
    b = {"port": PORT}
    if run("pgrep -af 'v2_rl_walk|head_puppet' | grep -v duck_capture || true"):
        b["skipped"] = "the walking program is running; stop it first"
        return b
    try:
        from pypot.feetech import FeetechSTS3215IO
        io = FeetechSTS3215IO(PORT, baudrate=1000000, use_sync_read=True)
    except Exception as e:
        b["skipped"] = "could not open the bus through pypot: %r" % e
        return b
    b["pypot_readers_available"] = sorted(n for n in dir(io) if n.startswith("get_"))
    found = []
    for i in IDS:
        try:
            io.get_present_position([i])
            found.append(i)
        except Exception:
            pass
    b["ids_answering"] = found
    b["servos"] = {}
    for i in found:
        row = {}
        for name in READERS:
            fn = getattr(io, name, None)
            if fn is None:
                continue
            try:
                value = fn([i])
                row[name[4:]] = value[0] if isinstance(value, (list, tuple)) and len(value) == 1 else value
            except Exception as e:
                row[name[4:]] = "error: %s" % type(e).__name__
        b["servos"][str(i)] = row
    try:
        io.close()
    except Exception:
        pass
    try:  # what the loop's own library offers; nothing is called on it
        import rustypot
        from importlib import metadata
        b["rustypot_version"] = metadata.version("rustypot")
        time.sleep(0.2)
        r = rustypot.feetech(PORT, 1000000)
        b["rustypot_calls_available"] = sorted(n for n in dir(r) if not n.startswith("_"))
    except Exception as e:
        b["rustypot"] = "not listed: %r" % e
    return b


def main():
    record = {"made": time.strftime("%Y-%m-%d %H:%M"), "tool": "so-duck capture, read-only", "system": system(), "software": software(), "imu": imu()}
    if "--bus" in sys.argv:
        record["bus"] = bus()
    with open(OUT, "w") as f:
        json.dump(record, f, indent=1, default=str)
    print("written:", OUT)
    print("board:", record["system"]["board"])
    for c in record["software"]["runtime_copies"]:
        print("runtime:", c["path"], c["commit"][:12], "| local changes:", "yes" if c["local_changes"] else "none")
    print("imu:", record["imu"])
    if "bus" in record:
        print("servos answering:", record["bus"].get("ids_answering", record["bus"].get("skipped")))
        for i, row in record["bus"].get("servos", {}).items():
            print(" ", i, {k: row[k] for k in ("present_voltage", "present_temperature", "P_coefficient", "mode") if k in row})
    else:
        print("servos: not read (add --bus, inside the runtime's virtualenv)")


if __name__ == "__main__":
    main()
