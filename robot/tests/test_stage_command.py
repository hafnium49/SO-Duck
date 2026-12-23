"""robot/stage.sh from the owner's PC, whole, against a stand-in Duck: ssh and scp that reach a made-up home folder."""

import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROBOT = Path(__file__).resolve().parents[1]
pytestmark = pytest.mark.skipif(sys.platform == "win32" or not shutil.which("git"), reason="needs bash, git and the Linux tools")

SSH = """#!/bin/bash
while [[ $1 == -* ]]; do case $1 in -o|-i) shift 2;; *) shift;; esac; done
host=$1; shift
[[ $host != *@old ]] || exit 255
[[ ! -e $PI/down ]] || exit 255
export HOME=$PI/home PATH=$PI/bin:$PATH
cd "$HOME"
exec bash -c "$*"
"""
SCP = """#!/bin/bash
args=()
while (($#)); do case $1 in -o|-i) shift 2;; -q) shift;; -r) args+=(-r); shift;; test@pi:*) args+=($PI/home/${1#test@pi:}); shift;; *) args+=("$1"); shift;; esac; done
[[ ! -e $PI/down ]] || exit 255
exec cp "${args[@]}"
"""
PI = {
    "sudo": """#!/bin/bash
shift
case $1 in
    true) [[ $FAULT != no-sudo ]];;
    dd) [[ $FAULT != card ]] || { printf part; exit 1; }; head -c 100000 /dev/zero;;
    reboot) [[ $FAULT == no-restart ]] || echo second > "$PI/boot"; [[ $FAULT != starts-again ]] || touch "$PI/walking";;
    poweroff) touch "$PI/down";;
    nmcli) [[ $FAULT != network ]] || exit 4; "$@";;
esac
""",
    "systemctl": "#!/bin/bash\nexit 1\n",
    "cat": "#!/bin/bash\n[[ $1 != /proc/sys/kernel/random/boot_id ]] || { exec /bin/cat $PI/boot; }\nexec /bin/cat \"$@\"\n",
    "pgrep": "#!/bin/bash\n[[ -e $PI/walking ]]\n",
    "pkill": "#!/bin/bash\n[[ $FAULT == walks-on ]] || rm -f $PI/walking\n",
    "sleep": "#!/bin/bash\nexit 0\n",
    "python": "#!/bin/bash\ntouch $PI/walking\n",                    # what the login file starts
    "vcgencmd": "#!/bin/bash\necho stand-in\n",
    "nmcli": """#!/bin/bash
case $* in
    *"TYPE connection show") /bin/cat "$PI/networks";;
    *"connection add"*) printf '%s\\n' "$@" > "$PI/added";;
    *"-g connection.autoconnect"*) echo yes;;
esac
""",
}
VENV = """#!/bin/bash
case $* in
    *"-m soduck stage"*) echo "$*" > "$PI/asked"; n=$(sed 's/.*soduck stage \\([0-9]\\).*/\\1/' <<<"$*")
        cp "$HOME/so_duck_record/stage1/pc.json" "$PI/pc.json" 2>/dev/null
        mkdir -p ~/so_duck_record/stage$n; echo '{}' > ~/so_duck_record/stage$n/reading.json; echo '{}' > ~/so_duck_record/stages.json
        echo "the program's own words"; [[ $FAULT != lost ]] || exit 255; [[ $FAULT != stopped ]] || exit 1;;
    *"-m soduck hours"*) echo "walked 0.0 h";;
    *"-m soduck inspected"*) echo "$*";;
    *"import serial"*) exit 0;;
    *) exec python3 "$@";;
esac
"""
BASHRC = "case $- in *i*) ;; *) return;; esac\npython v2_rl_walk_mujoco.py --x &\n"


def write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    path.chmod(0o755)


@pytest.fixture
def desk(tmp_path):
    """The PC's home folder and the Duck's, and what stands between them. desk(stage, typed) runs the command."""
    pc, pi = tmp_path / "pc", tmp_path / "pi"
    write(tmp_path / "bin" / "ssh", SSH)
    write(tmp_path / "bin" / "scp", SCP)
    write(tmp_path / "bin" / "sleep", "#!/bin/bash\nexec /bin/sleep 0.1\n")
    for name, text in PI.items():
        write(pi / "bin" / name, text)
    home = pi / "home"
    write(home / ".virtualenvs/open-duck-mini-runtime/bin/python", VENV)
    write(home / ".bashrc", BASHRC)
    write(home / ".profile", '. "$HOME/.bashrc"\n')
    write(home / "duck_config.json", "{}")
    write(home / "Open_Duck_Mini_Runtime/scripts/BEST_WALK_ONNX_2.onnx", "the official policy")
    write(home / "Open_Duck_Mini_Runtime/imu_calib_data.pkl", "the seller's calibration")
    (pi / "boot").write_text("first\n")
    (pi / "walking").touch()
    (pi / "networks").write_text("802-11-wireless\nloopback\n")
    write(pc / ".so-duck" / "sitting.env", 'SODUCK_TARGET="test@old test@pi"\n')
    up = tmp_path / "upstream"
    write(up / "scripts" / "v2_rl_walk_mujoco.py", "upstream's\n")
    write(up / "mini_bdx_runtime" / "setup.txt", "upstream's\n")
    git = ["git", "-C", str(up), "-c", "user.name=t", "-c", "user.email=t@example.invalid"]
    for command in (["init", "-q"], ["add", "."], ["commit", "-qm", "base"], ["tag", "c1876c5"]):
        subprocess.run(git + command, check=True)

    def run(what, typed="", fault="", **more):
        env = os.environ | {"HOME": str(pc), "PATH": f"{tmp_path / 'bin'}:{os.environ['PATH']}", "PI": str(pi), "FAULT": fault, "SODUCK_WAIT": "1",
                            "SODUCK_UPSTREAM": str(up), "SODUCK_POLL": "0.2", "SODUCK_BOOT_WAIT": "1", "SODUCK_OFF_WAIT": "40"} | more
        done = subprocess.run(["bash", str(ROBOT / "stage.sh"), *what.split()], input=typed, capture_output=True, text=True, env=env, timeout=110)
        return done.returncode, done.stdout + done.stderr

    run.pc, run.pi, run.home = pc, pi, home
    return run


def test_stage_1_from_the_card_to_the_verdict(desk):
    code, out = desk("1", "\nmy phone's\nhot spot 1\nn\n")
    assert code == 0, out
    assert not (desk.pi / "walking").exists() and "python v2_rl_walk_mujoco.py --x &" in (desk.home / ".bashrc.before-soduck").read_text()
    copies = list((desk.pc / "so-duck-record").glob("card-*/sd_card.img.gz"))
    assert len(copies) == 1 and subprocess.run(["gzip", "-t", copies[0]]).returncode == 0
    assert json.loads((desk.pi / "pc.json").read_text()) == {
        "copy": "ok", "copied": "sd_card.img.gz, 0 MB", "boot": "ok", "boot_seen": "nothing walks after a restart, nor after a login",
        "network": "a second network is stored; the Duck joins it when the first is not there"}
    scripts = desk.home / "so_duck/runtime/scripts"
    assert (scripts / "imu_calib_data.pkl").read_text() == "the seller's calibration" and (scripts / "BEST_WALK_ONNX_2.onnx").exists()
    assert (scripts / "soduck_walk.py").exists() and (scripts / "v2_rl_walk_mujoco.py").read_text() == "upstream's\n"
    assert (desk.home / "so_duck/robot/soduck/stage.py").exists()
    added = (desk.pi / "added").read_text().splitlines()
    assert "my phone's" in added and "hot spot 1" in added and added[added.index("connection.autoconnect-priority") + 1] == "-10"
    kept = "".join(p.read_text(errors="replace") for p in (desk.pc / "so-duck-record").rglob("*") if p.is_file() and p.suffix != ".gz")
    assert "hot spot" not in kept and "hot spot" not in out and "my phone" not in kept          # nothing private in the record
    record = desk.pc / "so-duck-record/stages"
    assert (record / "stage1/reading.json").exists() and (record / "stage1/so_duck_capture.json").exists() and record.stat().st_mode & 0o77 == 0
    assert "--record" in (desk.pi / "asked").read_text()

    # Once more: the card is not copied again, the Pi not restarted, and a calibration made since is kept.
    (scripts / "imu_calib_data.pkl").write_text("made in stage 1")
    (desk.pi / "networks").write_text("802-11-wireless\n802-11-wireless\n")
    code, out = desk("1", "\n\n")
    assert code == 0 and "copying the Pi's card" not in out and "restarting" not in out, out
    assert (scripts / "imu_calib_data.pkl").read_text() == "made in stage 1"
    assert (desk.pi / "down").exists() and "Switch the power off now" in out


@pytest.mark.parametrize("fault, words", [
    ("walks-on", "did not stop within 30 s"),
    ("card", "the card is not copied, so nothing on it was changed"),
    ("starts-again", "the seller's program still starts at boot"),
    ("no-restart", "the Pi did not come back after its restart"),
    ("stopped", "the program's own words"),
    ("lost", "the connection to the Duck was lost"),
])
def test_stage_1_stops(desk, fault, words):
    code, out = desk("1", "\n\n\n\n", fault)
    assert code == 1 and words in out, out
    assert "PASS" not in out and (fault == "stopped" or "STOP" in out)
    if fault in ("walks-on", "card"):                                   # nothing on the card has changed yet
        assert (desk.home / ".bashrc").read_text() == BASHRC and not (desk.home / "so_duck").exists()
    if fault == "card":
        assert not list((desk.pc / "so-duck-record").rglob("sd_card.img.gz"))


def test_a_damaged_copy_of_the_card_is_not_counted_and_no_network_stops_nothing(desk):
    write(desk.pc / "so-duck-record/20261201/sd_card.img.gz", "not a copy")
    code, out = desk("1", "\nname\npassword\nn\n", "network")
    assert code == 0 and "damaged" in out and "copying the Pi's card" in out and "the Pi refused it" in out, out


def test_without_the_right_to_read_the_card_the_home_folder_is_copied(desk):
    code, out = desk("1", "\n\nn\n", "no-sudo")
    assert code == 0 and "home.tar.gz" in json.loads((desk.pi / "pc.json").read_text())["copied"], out


def test_a_later_stage_brings_the_program_up_to_date_and_takes_the_cleared_policy(desk):
    write(desk.pc / ".so-duck/policy.onnx", "the cleared policy")
    (desk.home / "so_duck").mkdir()
    code, out = desk("3", "\nn\n")
    assert code == 0 and "voltmeter" in out and "Before anything is plugged" in out, out
    assert (desk.home / "so_duck/policy.onnx").read_text() == "the cleared policy"
    assert "stage 3" in (desk.pi / "asked").read_text() and "--policy" in (desk.pi / "asked").read_text()
    assert (desk.pc / "so-duck-record/stages/stage3/reading.json").exists() and not (desk.home / ".bashrc.before-soduck").exists()


def test_a_silent_duck_and_a_missing_address(desk):
    (desk.pi / "down").touch()
    code, out = desk("2", "\n")
    assert code == 1 and "does not answer" in out
    (desk.pc / ".so-duck/sitting.env").unlink()
    code, out = desk("2")
    assert code == 2 and "No Duck address" in out


def test_the_inspection_and_the_help(desk):
    (desk.home / "so_duck/robot").mkdir(parents=True)
    code, out = desk("inspection")
    assert code == 0 and "walked 0.0 h" in out, out
    code, out = desk("inspected 2.5")
    assert code == 0 and "inspected --interval 2.5" in out
    assert desk("inspected")[0] == 0 and desk("inspected 5;reboot")[0] == 1
    code, out = desk("")
    assert code == 2 and "stage.sh 1" in out


def test_the_servos_are_prepared_on_this_pc(desk, tmp_path):
    write(desk.pc / ".so-duck/venv/bin/python", '#!/bin/bash\n[[ $* != *"soduck prepare"* ]] || { echo "$*"; [[ $FAULT != servo ]]; }\n')
    code, out = desk("prepare")
    assert code == 0 and "PASS" in out and "so-duck-record/servos" in out
    code, out = desk("prepare", fault="servo")
    assert code == 1 and "STOP" in out and "PASS" not in out
