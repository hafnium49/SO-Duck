"""What the Duck's computer is, before anything is taken apart: `bash robot/stage.sh off` sends this to the Pi's own Python, once, while the program of this
repository is not on it. It reads, writes nothing, touches neither the servos nor the program that runs, and ends within some seconds.

It prints one line of facts, and a line that begins with "- " for each thing that stage 1 takes for granted and does not find. Exit status 0: all found, 3: something differs.
Nothing private is printed: no names, addresses or networks."""
import json
import os
import re
import shutil
import subprocess
import sys

ROOT = "/"                               # another folder in the tests
HOME = os.environ.get("HOME", "/")
RUNTIME = os.path.join(HOME, "Open_Duck_Mini_Runtime")
PYTHON = os.path.join(HOME, ".virtualenvs", "open-duck-mini-runtime", "bin", "python")
LIBRARIES = ("numpy", "onnxruntime", "pygame", "rustypot", "adafruit_bno055", "RPi")
ROOM_MB = 1500                          # (call) the program twice, the records of a bring-up and a home folder's copy


def read(path):
    try:
        with open(path, "rb") as stream:
            return stream.read().replace(b"\0", b" ").decode("utf-8", "replace").strip()
    except OSError:
        return ""


def answer(*command):
    """Its exit status and what it said, or None where it does not exist or takes long."""
    try:
        done = subprocess.run(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=8)
        return done.returncode, done.stdout.decode("utf-8", "replace").strip()
    except (OSError, subprocess.SubprocessError):
        return None


def look():
    facts, other = [], []

    def expect(ok, words):
        if not ok:
            other.append(words)
    model = read(ROOT + "proc/device-tree/model") or "a computer that does not say its model"
    system = dict(line.split("=", 1) for line in read(ROOT + "etc/os-release").splitlines() if "=" in line)
    facts += [model, system.get("PRETTY_NAME", "an unknown system").strip('"'), os.uname().machine]
    expect("Zero 2" in model, "it is no Raspberry Pi Zero 2 W: " + model)
    expect(os.uname().machine in ("aarch64", "armv7l"), "its system is made for another kind of processor: " + os.uname().machine)
    expect(answer("systemctl", "--version"), "it has no systemd, which switches the seller's program off and the Pi too")

    expect(os.path.isfile(os.path.join(RUNTIME, "scripts", "v2_rl_walk_mujoco.py")), "upstream's program is not in ~/Open_Duck_Mini_Runtime")
    expect(os.path.isfile(os.path.join(RUNTIME, "scripts", "BEST_WALK_ONNX_2.onnx")), "upstream's walking policy BEST_WALK_ONNX_2.onnx is not beside its program")
    expect(any(os.path.isfile(os.path.join(RUNTIME, *place, "imu_calib_data.pkl")) for place in (("scripts",), ())), "the IMU's calibration imu_calib_data.pkl is not beside upstream's program")
    said = answer(PYTHON, "-c", "import sys, importlib.util as u; print('%d.%d' % sys.version_info[:2], *(n for n in sys.argv[1:] if u.find_spec(n) is None))", *LIBRARIES)
    if said is None or said[0] != 0:
        other.append("the program's own Python does not answer in ~/.virtualenvs/open-duck-mini-runtime")
    else:
        version, *missing = said[1].split()
        facts.append("Python " + version)
        expect(tuple(map(int, version.split("."))) >= (3, 9), "its Python is " + version + ", and the program needs 3.9 or later")
        expect(not missing, "its Python lacks " + ", ".join(missing))

    try:
        with open(os.path.join(HOME, "duck_config.json"), encoding="utf-8") as stream:
            settings = json.load(stream)
        offsets = settings.get("joints_offsets") or {}
        legs = [side + "_" + joint for side in ("left", "right") for joint in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle")]
        expect(all(isinstance(offsets.get(n), (int, float)) for n in legs), "duck_config.json does not give the ten legs' zeros")
        facts.append("IMU upside down: " + ("yes" if settings.get("imu_upside_down") else "no"))
    except (OSError, ValueError, AttributeError):
        other.append("duck_config.json is not in the home folder, or cannot be read")

    expect(os.path.exists(ROOT + "dev/ttyACM0"), "the servo board is not at /dev/ttyACM0: " + (", ".join(n for n in sorted(os.listdir(ROOT + "dev")) if re.match("tty(ACM|USB)", n)) or "no USB port for servos"))
    expect(os.path.exists(ROOT + "dev/i2c-1"), "the IMU's bus /dev/i2c-1 is not switched on")
    free = shutil.disk_usage(HOME).free // 1000000
    facts.append("%.1f GB free on the card" % (free / 1000))
    expect(free >= ROOM_MB, "only %d MB are free on its card" % free)
    expect(os.access(HOME, os.W_OK), "its card cannot be written")
    sudo = answer("timeout", "5", "sudo", "-n", "true")          # subprocess may not end another user's program
    facts.append("sudo without a password: " + ("yes" if sudo is not None and sudo[0] == 0 else "no, so the restart and the switching off are done by hand, and the card's copy is of the home folder"))
    print("   " + ", ".join(facts))
    for words in other:
        print("- " + words)
    return 3 if other else 0


if __name__ == "__main__":
    sys.exit(look())
