#!/usr/bin/env python3
"""Read-only record of an Open Duck Mini v2 as it is, for the SO-Duck preparation.

Run it ON THE DUCK'S RASPBERRY PI, with the walking program stopped, as one ssh command
and not from an interactive login: some Ducks start the walking program from ~/.bashrc,
so every interactive login starts it again. The owner's Duck does.

    scp duck_capture.py <duck>:
    ssh <duck> 'python3 duck_capture.py'                             # system and files only
    ssh <duck> '<runtime virtualenv>/bin/python duck_capture.py --bus'  # also read the servos

It writes ~/so_duck_capture.json and prints a summary. It changes nothing:
- it never writes to a servo, never switches torque on or off, never moves a joint;
- it reads five registers of the IMU and writes none;
- it reads neither the servos nor the IMU while the walking program runs or another
  process holds the servo port, and says so in the record. Another user's process, whose
  open files only sudo can read, counts as holding the port if its command line looks
  like a robot program; run it with sudo to have every process inspected;
- it leaves out host name, network names and serial numbers, masks addresses in the text
  it keeps, and withholds any start-up or process line that looks as if it holds a key,
  token or password. It does keep the names of paired Bluetooth devices, to show the gamepad.
Read the file before you pass it on.
"""
import glob, hashlib, json, os, re, shlex, shutil, subprocess, sys, time

PORT = "/dev/ttyACM0"
WALKING = "v2_rl_walk|head_puppet"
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
STARTS = re.compile(r"python|v2_rl_walk|head_puppet|duck|workon|activate", re.I)
# Wide on purpose: a line withheld by mistake costs nothing, a key in the record does.
SECRET = re.compile(r"key|token|pass|pwd|secret|auth|credential|bearer|sk-|ghp_|github_pat_|hf_[a-z0-9]", re.I)
ADDRESS = re.compile(r"\b\d{1,3}(?:\.\d{1,3}){3}\b"            # IPv4
                     r"|\b(?:[0-9a-f]{2}:){5}[0-9a-f]{2}\b"     # MAC
                     r"|[\w.+-]+@[\w.-]+"                       # user@host, e-mail
                     r"|\b[\w-]+\.(?:local|lan|home)\b"         # mDNS and home-network names
                     r"|(?<=--host[ =])\S+", re.I)
OWN_FILES = re.compile(r"tty(?:ACM|USB)|rustypot|pypot|feetech|duck|bdx|walk|puppet", re.I)
NOT_INTERACTIVE = re.compile(r"case \$- in|\[\[? -z \"?\$PS1\"? \]\]?|\$- != \*i\*")
SKIP_DIRS = {".git", "__pycache__", "node_modules", ".mypy_cache", ".pytest_cache"}


def home():
    """The home of the user who runs it, also under sudo."""
    user = os.environ.get("SUDO_USER")
    if user and getattr(os, "geteuid", lambda: 1)() == 0:
        return os.path.expanduser("~" + user)
    return os.path.expanduser("~")


HOME = home()
OUT = os.path.join(HOME, "so_duck_capture.json")


def shorten(text):
    return text.replace(HOME, "~") if isinstance(text, str) else text


def redact(text):
    """Free text fit for the record, line by line: withheld if it may hold a secret, addresses masked."""
    return "\n".join("[withheld: may hold a secret]" if SECRET.search(line) else ADDRESS.sub("<address>", shorten(line))
                     for line in text.splitlines())


def run(cmd, timeout=20):
    try:
        r = subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=timeout)
        return (r.stdout + r.stderr).strip()
    except Exception as e:  # a missing tool is a finding, not a failure
        return "not available: %s" % type(e).__name__


def git(repo, *args):
    """(worked, output) of a git command in repo."""
    try:
        r = subprocess.run(["git", "-C", repo] + list(args), capture_output=True, text=True, timeout=20)
        return r.returncode == 0, (r.stdout + r.stderr).strip()
    except Exception as e:
        return False, "not available: %s" % type(e).__name__


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def read_lines(path):
    try:
        with open(path, errors="replace") as f:
            return f.read().splitlines()
    except OSError:
        return None


def command_line(pid):
    try:
        with open("/proc/%d/cmdline" % pid, "rb") as f:
            return shorten(f.read().replace(b"\0", b" ").decode(errors="replace").strip())
    except OSError:
        return "pid %d" % pid


def may_hold_port(cmd):
    """Whether a process whose open files cannot be read may be a robot program: by its command line,
    which every user can read. A Python script outside the system's own directories counts; a
    module run with -m counts only by its name."""
    words = cmd.split()
    if OWN_FILES.search(cmd):
        return True
    if words and os.path.basename(words[0]).startswith("python") and "-m" not in words:  # a module: by its name only
        script = next((w for w in words[1:] if not w.startswith("-")), "")
        return not script.startswith(("/usr/", "/lib/", "/opt/", "/snap/"))
    return False


def port_holders(device=None):
    """(holding, unsure): command lines of the processes that hold the servo port open, and of those
    of other users that cannot be inspected without sudo but may be robot programs."""
    device = device or PORT
    found, unsure = [], []
    for fd_dir in glob.glob("/proc/[0-9]*/fd"):
        pid = int(fd_dir.split("/")[2])
        if pid == os.getpid():
            continue
        try:
            fds = os.listdir(fd_dir)
        except PermissionError:  # another user's process: fail closed if it may be a robot program
            cmd = command_line(pid)
            if may_hold_port(cmd):
                unsure.append(cmd)
            continue
        except OSError:  # one that has ended
            continue
        for fd in fds:
            try:
                if os.readlink(os.path.join(fd_dir, fd)) == device:
                    found.append(command_line(pid))
                    break
            except OSError:
                continue
    return found, unsure


def busy():
    """Why the hardware must not be read now; empty if nothing is in the way."""
    reasons = []
    if shutil.which("pgrep") is None:  # fail closed: without pgrep a running walk cannot be ruled out
        reasons.append("pgrep is not installed, so a running walking program cannot be ruled out")
    else:
        walking = run("pgrep -af '%s' | grep -v duck_capture || true" % WALKING)
        if walking:
            reasons.append("the walking program is running: " + redact(walking))
    holders, unsure = port_holders()
    if holders:
        reasons.append("%s is held open by: %s" % (PORT, redact("; ".join(holders))))
    if unsure:
        reasons.append("processes of another user, whose open files only sudo can read, may hold %s: %s"
                       % (PORT, redact("; ".join(unsure))))
    return reasons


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
    s["in_the_way"] = busy()
    return s


def startup_lines(lines):
    """The lines of a shell file that can start a program, numbered; secrets withheld."""
    hits = []
    for n, line in enumerate(lines, 1):
        text = line.strip()
        if text and not text.startswith("#") and STARTS.search(text):
            hits.append("%d: %s" % (n, redact(text)))
    return hits


def autostart():
    """The usual ways a program starts at login or at boot: login files, crontabs, systemd units,
    desktop autostart and automatic login on the console or a serial line. Not proof that there is no other."""
    a = {"login_files": {}}
    files = [os.path.join(HOME, name) for name in (".bashrc", ".profile", ".bash_profile", ".bash_login")]
    files += ["/etc/rc.local", "/etc/profile", "/etc/bash.bashrc"] + sorted(glob.glob("/etc/profile.d/*.sh"))
    for path in files:
        lines = read_lines(path)
        if lines is None:
            continue
        hits = startup_lines(lines)
        if not hits:
            continue
        entry = {"lines": hits}
        if path.endswith(".bashrc"):  # does a one-command ssh session stop before these lines?
            first = int(hits[0].split(":")[0])
            entry["returns_early_when_not_interactive"] = any(NOT_INTERACTIVE.search(l) for l in lines[:first - 1])
        a["login_files"][shorten(path)] = entry
    a["crontab"] = startup_lines(run("crontab -l 2>/dev/null || true").splitlines())
    if os.geteuid() == 0:
        a["root_crontab"] = startup_lines(run("crontab -l -u root 2>/dev/null || true").splitlines())
    else:
        a["root_crontab"] = "not read: needs sudo"
    a["other_start_files"] = {}  # system crontabs, systemd units and desktop autostart files that start such a program
    others = ["/etc/crontab"] + sorted(glob.glob("/etc/cron.d/*"))
    others += sorted(glob.glob("/etc/systemd/system/*.service") + glob.glob("/etc/systemd/system/*/*.service"))
    others += sorted(glob.glob(HOME + "/.config/systemd/user/*.service") + glob.glob(HOME + "/.config/systemd/user/*/*.service"))
    others += sorted(glob.glob("/etc/xdg/autostart/*.desktop") + glob.glob(HOME + "/.config/autostart/*.desktop"))
    others += sorted(glob.glob("/etc/xdg/lxsession/*/autostart") + glob.glob(HOME + "/.config/lxsession/*/autostart"))
    for path in dict.fromkeys(others):
        hits = startup_lines(read_lines(path) or [])
        if hits:
            a["other_start_files"][shorten(path)] = hits
    autologin = []  # on the console (getty@) or on a serial line (serial-getty@)
    for path in sorted(glob.glob("/etc/systemd/system/*getty@*.service.d/*.conf")):
        if any("--autologin" in l for l in (read_lines(path) or [])):
            autologin.append(path)
    a["console_autologin"] = autologin  # with autologin, the login files above also run at boot
    return a


def runtime_files(repo, limit=800):
    """Size and checksum of each file of a runtime copy, so that it can be compared with upstream's."""
    files = []
    for root, dirs, names in os.walk(repo):
        dirs[:] = sorted(d for d in dirs if d not in SKIP_DIRS and not d.startswith(".") and not d.endswith(".egg-info")
                         and not os.path.exists(os.path.join(root, d, "pyvenv.cfg")))
        for name in sorted(names):
            path = os.path.join(root, name)
            if len(files) >= limit:
                return files + [{"path": "...", "note": "stopped after %d files" % limit}]
            try:
                files.append({"path": os.path.relpath(path, repo), "bytes": os.path.getsize(path), "sha256": sha256(path)})
            except OSError as e:
                files.append({"path": os.path.relpath(path, repo), "error": type(e).__name__})
    return files


def runtime_root(script):
    """The directory of the runtime copy that holds a walking script, or None when the script lies
    loose in the home directory. Upstream keeps the script in the copy's scripts/ directory; anywhere
    else its own directory is taken. Never the home directory or anything above it."""
    here = os.path.dirname(os.path.realpath(script))
    root = os.path.dirname(here) if os.path.basename(here) == "scripts" else here
    home = os.path.realpath(HOME)
    if root == home or not root.startswith(home + os.sep):
        root = here if here != home and here.startswith(home + os.sep) else None
    return root


def software():
    s = {}
    hits = [p for p in glob.glob(HOME + "/**/v2_rl_walk_mujoco.py", recursive=True) if "/site-packages/" not in p]
    s["runtime_copies"] = []
    for p in hits[:4]:
        repo = runtime_root(p)
        if repo is None:
            s["runtime_copies"].append({"path": shorten(p), "git": "a loose script, not in a runtime directory",
                                        "files": [{"path": os.path.basename(p), "bytes": os.path.getsize(p), "sha256": sha256(p)}]})
            continue
        copy = {"path": shorten(repo)}
        worked, top = git(repo, "rev-parse", "--show-toplevel")
        worked = worked and os.path.realpath(top) == repo  # not a checkout that merely encloses the copy
        head = git(repo, "rev-parse", "HEAD")[1] if worked else ""
        if worked:
            copy["commit"] = head
            copy["branch"] = git(repo, "rev-parse", "--abbrev-ref", "HEAD")[1]
            copy["remote"] = re.sub(r"//[^/@]+@", "//", git(repo, "remote", "get-url", "origin")[1])  # no credentials
            copy["local_changes"] = git(repo, "status", "--short")[1]
            copy["local_diff_stat"] = git(repo, "diff", "--stat")[1]
        else:
            copy["git"] = "not a git checkout of its own"
        copy["files"] = runtime_files(repo)
        s["runtime_copies"].append(copy)
    s["policies"] = [{"path": shorten(p), "bytes": os.path.getsize(p), "sha256": sha256(p)}
                     for p in glob.glob(HOME + "/**/*.onnx", recursive=True)[:12]]
    cfg = os.path.join(HOME, "duck_config.json")
    try:
        with open(cfg) as f:
            s["duck_config"] = json.load(f)
    except Exception as e:
        s["duck_config"] = "not read: %s" % type(e).__name__
    s["imu_calibration_files"] = [shorten(p) for p in glob.glob(HOME + "/**/imu_calib_data.pkl", recursive=True)[:6]]
    pythons = [sys.executable] + sorted(glob.glob(HOME + "/.virtualenvs/*/bin/python")) + sorted(glob.glob(HOME + "/*/.venv/bin/python"))
    s["libraries"] = {}
    for py in dict.fromkeys(pythons):  # each environment once, in order
        s["libraries"][shorten(py)] = run(shlex.quote(py) + " -m pip freeze 2>/dev/null | grep -iE "
                                          "'rustypot|pypot|onnx|numpy|scipy|pygame|adafruit|bno|lgpio|RPi|openai|picam|smbus'")
    return s


def imu():
    """Chip id, calibration, system status, system error and mode of a BNO055 at 0x28. Reads only."""
    reasons = busy()
    if reasons:
        return {"skipped": reasons}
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
    reasons = busy()
    if reasons:
        b["skipped"] = reasons
        return b
    try:
        from pypot.feetech import FeetechSTS3215IO
        io = FeetechSTS3215IO(PORT, baudrate=1000000, use_sync_read=True)
    except Exception as e:
        b["skipped"] = "could not open the bus through pypot: %r" % e
        return b
    b["units"] = ("as this pypot converts them: it gives offsets and angle limits in degrees about step 2048, so a stored "
                  "offset of 0 reads -180. probe_registers.json has the registers as stored")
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
    record = {"made": time.strftime("%Y-%m-%d %H:%M"), "tool": "so-duck capture, read-only"}
    if "--bus" in sys.argv:
        record["bus"] = bus()  # first: after a walk the servos cool while the software below is listed
    record.update({"system": system(), "autostart": autostart(), "software": software(), "imu": imu()})
    with open(OUT, "w") as f:
        json.dump(record, f, indent=1, default=str)
    print("written:", shorten(OUT))
    print("board:", record["system"]["board"])
    for reason in record["system"]["in_the_way"]:
        print("IN THE WAY:", reason)
    for path, entry in record["autostart"]["login_files"].items():
        print("starts at login:", path, entry["lines"])
    if record["autostart"]["console_autologin"]:
        print("console autologin: on, so the login files run at boot too")
    for c in record["software"]["runtime_copies"]:
        state = ("commit " + c["commit"][:12] + ", local changes: " + ("yes" if c["local_changes"] else "none")) if "commit" in c else c["git"]
        print("runtime:", c["path"], "|", state, "|", len(c["files"]), "files hashed")
    print("imu:", record["imu"])
    if "bus" in record:
        print("servos answering:", record["bus"].get("ids_answering", record["bus"].get("skipped")))
        for i, row in record["bus"].get("servos", {}).items():
            print(" ", i, {k: row[k] for k in ("present_voltage", "present_temperature", "P_coefficient", "mode", "offset") if k in row})
    else:
        print("servos: not read (add --bus, with the runtime's virtualenv python)")


if __name__ == "__main__":
    main()
