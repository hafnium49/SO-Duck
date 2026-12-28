"""robot/stage.sh from the owner's PC, whole, against a stand-in Duck: ssh and scp that reach a made-up home folder."""

import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from soduck import stage

ROBOT = Path(__file__).resolve().parents[1]
WINDOWS = sys.platform == "win32"
BASH = shutil.which("bash")                              # by its whole path: Windows itself looks for another bash first
pytestmark = pytest.mark.skipif(not BASH or not shutil.which("git") or (WINDOWS and "MSYSTEM" not in os.environ),
                                reason="needs bash, git and the Linux tools; on Windows, Git Bash has them")

SSH = """#!/bin/bash
options=
while [[ $1 == -* ]]; do case $1 in -o|-i) options+="$2 "; shift 2;; *) shift;; esac; done
host=$1; shift
printf '%s| %s\\n' "$options" "${1%%$'\\n'*}" >> "$PI/ssh.log"
[[ $host != *@old* ]] || exit 255
[[ ! -e $PI/down ]] || exit 255
export HOME=$PI/home PATH=$PI/bin:$PATH
cd "$HOME"
exec bash -c "$*"
"""
SCP = """#!/bin/bash
args=()
while (($#)); do case $1 in -o|-i) shift 2;; -q) shift;; -r | -p) args+=("$1"); shift;; test@pi:*) args+=("$PI/home/${1#test@pi:}"); shift;; *) args+=("$1"); shift;; esac; done
[[ ! -e $PI/down ]] || exit 255
exec cp "${args[@]}"
"""
PI = {
    "sudo": """#!/bin/bash
printf '%s\\n' "$*" >> "$PI/sudo.log"
shift
case $1 in
    true) [[ $FAULT != no-sudo ]];;
    dd) [[ $FAULT != card ]] || { printf part; exit 1; }; [[ $FAULT != slow ]] || { head -c 3000000 /dev/urandom; /bin/sleep 1; }; head -c 100000 /dev/zero;;
    reboot) [[ $FAULT == no-restart ]] || date +%N > "$PI/boot"; [[ $FAULT != starts-again ]] || touch "$PI/walking";;
    poweroff) touch "$PI/down";;
    nmcli | bash) [[ $FAULT != network ]] || exit 4; "$@";;
esac
""",
    "systemctl": "#!/bin/bash\nexit 1\n",
    "cat": "#!/bin/bash\n[[ $1 != /proc/sys/kernel/random/boot_id ]] || { exec /bin/cat \"$PI/boot\"; }\nexec /bin/cat \"$@\"\n",
    "pgrep": "#!/bin/bash\n[[ -e $PI/walking ]]\n",
    "pkill": "#!/bin/bash\n[[ $FAULT == walks-on ]] || rm -f \"$PI/walking\"\n",
    "sleep": "#!/bin/bash\nexit 0\n",
    "python": "#!/bin/bash\ntouch \"$PI/walking\"\n",                    # what the login file starts
    "df": """#!/bin/bash
echo "Filesystem 1024-blocks Used Available Capacity Mounted on"
if [[ $FAULT == full ]]; then echo "/dev/root 15000000 14900000 23456 100% /"; else echo "/dev/root 15000000 5000000 9900000 34% /"; fi
""",
    "touch": "#!/bin/bash\n[[ $FAULT != read-only || $1 != */.so_duck_room ]] || { echo 'Read-only file system' >&2; exit 1; }\nexec /bin/touch \"$@\"\n",
    "vcgencmd": "#!/bin/bash\necho stand-in\n",
    "nmcli": """#!/bin/bash
file() { if [[ $1 == so-duck-second ]]; then echo "$PI/added"; else echo "$PI/net.$1"; fi; }
case $* in
    *"NAME,TYPE connection show") printf 'the shop:802-11-wireless\\nlo:loopback\\nhome 5:802-11-wireless\\n';;
    *"NAME connection show") [[ ! -e $PI/added ]] || echo so-duck-second;;
    *"TYPE connection show") /bin/cat "$PI/networks";;
    *"802-11-wireless.ssid connection show"*) grep -A1 -x ssid "$PI/added" | tail -1;;
    *"connection add"*) [[ $* != *wifi-sec.psk* || $(printf %s "${@: -1}" | wc -c) -ge 8 ]] || exit 2; printf '%s\\n' "$@" > "$(file "$6")";;
    "connection delete"*) rm -f "$(file "$3")";;
    "connection modify"*) mv "$(file "$3")" "$(file "$5")";;
    *"-g connection.autoconnect"*) echo yes;;
esac
""",
}
# On Windows there is no Linux Python for the stand-in Duck. What the program there answers is made up, and what is tried is this PC's part.
if WINDOWS:
    PI["python3"] = """#!/bin/bash
case $* in
    duck_capture.py) echo '{}' > ~/so_duck_capture.json;;
    *"soduck.boot off") cp ~/.bashrc ~/.bashrc.before-soduck; sed -i 's/^python v2/# &/' ~/.bashrc;;
    *"soduck.boot check") if [[ $FAULT == starts-again ]]; then echo "the seller's program still starts at boot"; exit 1; fi; echo "nothing walks after a restart, nor after a login";;
    *"soduck.boot look") if pgrep -f v2_rl_walk; then echo "the seller's program runs on the Duck"; exit 1; fi;;
    *) said=; [[ $* != - ]] || said=$(/bin/cat)
        if [[ $said == *"computer is, before anything is taken apart"* ]]; then       # first_look.py asks what only a Linux has
            echo "   a stand-in"; echo "- upstream's program is not in ~/Open_Duck_Mini_Runtime"; exit 3
        fi
        export USERPROFILE=$(cygpath -w "$HOME" 2> /dev/null || echo "$HOME") PYTHONUTF8=1
        "THIS_PYTHON" "$@" <<<"$said" | tr -d '\\r'; exit ${PIPESTATUS[0]};;
esac
"""
VENV = """#!/bin/bash
case $* in
    *"-m soduck stage"*) echo "$*" > "$PI/asked"; n=$(sed 's/.*soduck stage \\([0-9]\\).*/\\1/' <<<"$*")
        cp "$HOME/so_duck_record/stage1/pc.json" "$PI/pc.json" 2>/dev/null
        mkdir -p ~/so_duck_record/stage$n; echo '{}' > ~/so_duck_record/stage$n/reading.json; [[ $n != 3 ]] || cp ~/so_duck_record/stage2/for_the_duck.json "$PI/handed"; grep -q saved ~/so_duck_record/stages.json 2>/dev/null || echo '{}' > ~/so_duck_record/stages.json
        echo "the program's own words"; [[ $FAULT != lost ]] || exit 255; [[ $FAULT != stopped ]] || { echo pack > ~/so_duck_record/stage$n/for_a_session.zip; exit 1; }; [[ $FAULT != killed ]] || exit 137;;
    *"-m soduck hours --kept"*) exec python3 "$@";;
    *"-m soduck holds"*) [[ -s $PI/holds ]] || exit 0; sed -i 1d "$PI/holds"; exit 4;;
    *"-m soduck hours"*) echo "walked 0.0 h";;
    *not_brought_up*) [[ $FAULT != not-passed ]] || echo "stage 4 has not passed";;
    *soduck_walk.py*) echo "$PWD $*" > "$PI/walked"; [[ $FAULT != refused ]] || { echo "not walking: stage 4 has not passed"; exit 2; }
        [[ $FAULT != held-B ]] || { touch "$PI/down"; exit 255; }; echo '{}' > ~/so_duck_record/walk.jsonl; [[ $FAULT != broke ]] || exit 1;;
    *"-m soduck inspected"* | *"-m soduck changed"*) echo "$*";;
    *"-m soduck gamepad"*) echo learned; [[ $FAULT != stopped ]] || { mkdir -p ~/so_duck_record/gamepad/stage1; echo pack > ~/so_duck_record/gamepad/stage1/for_a_session.zip; exit 1; };;
    *"import serial"*) exit 0;;
    *undone_by_this*) [[ $FAULT != other-program ]] || { echo "passed: 3"; exit 0; }; exec python3 "$@";;
    *) exec python3 "$@";;
esac
"""
BASHRC = "case $- in *i*) ;; *) return;; esac\npython v2_rl_walk_mujoco.py --x &\n"


def write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8", newline="\n")
    path.chmod(0o755)


def as_bash_has_it(path):
    return subprocess.run(["cygpath", "-u", str(path)], capture_output=True, text=True, check=True).stdout.strip() if shutil.which("cygpath") else str(path)


@pytest.fixture
def desk(tmp_path):
    """The PC's home folder and the Duck's, and what stands between them. desk(stage, typed) runs the command."""
    pc, pi = tmp_path / "Taro Yamada", tmp_path / "pi"          # a home folder with a space in its name, as Windows makes them
    write(tmp_path / "bin" / "ssh", SSH)
    write(tmp_path / "bin" / "scp", SCP)
    write(tmp_path / "bin" / "sleep", "#!/bin/bash\nexec /bin/sleep 0.1\n")
    for name, text in PI.items():
        write(pi / "bin" / name, text.replace("THIS_PYTHON", as_bash_has_it(sys.executable)) if "THIS_PYTHON" in text else text)      # `python` there is the login file's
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
        env = os.environ | {"HOME": as_bash_has_it(pc), "PATH": f"{tmp_path / 'bin'}{os.pathsep}{os.environ['PATH']}", "PI": as_bash_has_it(pi), "FAULT": fault, "SODUCK_WAIT": "1",
                            "SODUCK_UPSTREAM": as_bash_has_it(up), "SODUCK_POLL": "0.2", "SODUCK_BOOT_WAIT": "1", "SODUCK_BOOT_WATCH": "1", "SODUCK_OFF_WAIT": "40",
                            "SODUCK_GATE": as_bash_has_it(tmp_path / "no policy is cleared")} | more      # the tests that need one bring their own
        done = subprocess.run([BASH, str(ROBOT / "stage.sh"), *what.split()], input=typed.encode(), capture_output=True, env=env, timeout=110)      # as bytes: Windows' Python else types CR LF
        return done.returncode, (done.stdout + done.stderr).decode().replace("\r\n", "\n")

    run.pc, run.pi, run.home = pc, pi, home
    return run


def test_stage_1_from_the_card_to_the_verdict(desk):
    write(desk.pi.parent / "bin" / "tar", '#!/bin/bash\n[[ $1 != -c* || $COPYFILE_DISABLE == 1 ]] || touch "$PI/doubled"\nexec /usr/bin/tar "$@"\n')       # a Mac's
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
    assert (desk.home / "so_duck/robot/soduck/stage.py").exists() and not (desk.pi / "doubled").exists()
    added = (desk.pi / "added").read_text().splitlines()
    assert "my phone's" in added and "hot spot 1" in added and added[added.index("connection.autoconnect-priority") + 1] == "-10"
    kept = "".join(p.read_text(errors="replace") for p in (desk.pc / "so-duck-record").rglob("*") if p.is_file() and p.suffix != ".gz")
    assert "hot spot" not in kept and "hot spot" not in out and "my phone" not in kept          # nothing private in the record
    record = desk.pc / "so-duck-record/stages"
    assert (record / "stage1/reading.json").exists() and (record / "stage1/so_duck_capture.json").exists() and (WINDOWS or record.stat().st_mode & 0o77 == 0)
    assert "--record" in (desk.pi / "asked").read_text()

    # Once more: the card is not copied again, the Pi not restarted, and a calibration made since is kept.
    (scripts / "imu_calib_data.pkl").write_text("made in stage 1")
    (desk.pi / "networks").write_text("802-11-wireless\n802-11-wireless\n")
    code, out = desk("1", "\n\ny\n")
    assert code == 0 and "copying the Pi's card" not in out and "restarting" not in out, out
    assert (scripts / "imu_calib_data.pkl").read_text() == "made in stage 1"
    assert (desk.pi / "down").exists() and "Switch the power off now" in out


def test_a_calibration_outlives_a_power_cut_between_the_two_moves_of_the_program(desk):
    assert desk("1", "\n\nn\n")[0] == 0
    (desk.home / "so_duck/runtime/scripts/imu_calib_data.pkl").write_text("made in stage 1")
    (desk.home / "so_duck").rename(desk.home / "so_duck.old")
    code, out = desk("1", "\n\nn\n")
    assert code == 0 and (desk.home / "so_duck/runtime/scripts/imu_calib_data.pkl").read_text() == "made in stage 1", out


@pytest.mark.parametrize("status, said, words", [(255, "", "the connection to the Duck was lost"), (1, "", "ended with an error (1)"),
                                                 (1, "~/.bashrc is not ours", "STOP: ~/.bashrc is not ours")])
def test_a_look_at_the_boot_that_does_not_end_well_says_whether_the_link_or_the_look_failed(desk, status, said, words):
    write(desk.pi / "bin" / "python3", f"""#!/bin/bash
case $* in *"soduck.boot off") [[ -z "{said}" ]] || echo "{said}"; exit {status};; duck_capture.py) echo '{{}}' > ~/so_duck_capture.json;; *) exec {sys.executable} "$@";; esac
""")
    code, out = desk("1", "\n\nn\n")
    assert code == 1 and words in out and "STOP: \n" not in out, out


def test_the_networks_password_is_no_argument_of_sudo_and_keeps_its_blanks(desk):
    """sudo writes its arguments into the Pi's log."""
    code, out = desk("1", "\n my phone \n  hot spot 1 \nn\n")
    assert code == 0, out
    log = (desk.pi / "sudo.log").read_text()
    assert "nmcli" in log and "hot spot" not in log and "my phone" not in log, log
    added = (desk.pi / "added").read_text().splitlines()
    assert added[added.index("ssid") + 1] == " my phone " and added[added.index("wifi-sec.psk") + 1] == "  hot spot 1 "


def test_the_shops_own_network_is_not_taken_for_the_owners_second_one(desk):
    """A bought Duck may know the seller's network beside the one at home. Counted as the second it hid the question, and the robot was found nowhere else."""
    (desk.pi / "networks").write_text("802-11-wireless\nloopback\n802-11-wireless\n")
    code, out = desk("1", "\nphone\nsecret 123\nn\n")
    assert code == 0 and "      the shop\n      home 5\n" in out and "loopback" not in out and "a second network is stored" in out, out
    added = (desk.pi / "added").read_text()
    code, out = desk("1", "\n\nn\n")                                               # it asks once, and shows then what it was told
    assert code == 0 and "The Duck knows these" not in out and "a second Wi-Fi network from you: phone." in out and (desk.pi / "added").read_text() == added, out


def test_a_refused_password_is_not_shown(desk):
    """NetworkManager names the value that it refuses, and the lines after a STOP are what a session is shown. A reader found it."""
    write(desk.pi / "bin/nmcli", PI["nmcli"].replace("|| exit 2;", "|| { echo \"Error: '${@: -1}' is not a valid PSK.\" >&2; exit 2; };"))
    code, out = desk("1", "\nphone\nhunter2\nn\n")
    assert code == 0 and "the Pi refused it" in out and "hunter2" not in out, out


def test_a_mistyped_password_of_the_second_network_can_be_typed_anew(desk):
    """No stage noticed it, stage 1 never asked again, and in the other building it looked as if the phone kept its guests apart."""
    assert desk("1", "\nphone\nsecret 132\nn\n")[0] == 0
    code, out = desk("1", "\nphone\nsecret 123\nn\n")
    added = (desk.pi / "added").read_text().splitlines()
    assert code == 0 and "a second network is stored" in out and added[added.index("wifi-sec.psk") + 1] == "secret 123", out
    for typed in ("\nphone\nshort\nn\n", "\ny\nn\n"):            # one that the Pi refuses took the good one with it, and a y became a network's name
        code, out = desk("1", typed)
        assert code == 0 and (desk.pi / "added").read_text().splitlines()[1:] == added[1:] and ("the Pi refused it" in out) == ("short" in typed), out


def test_a_later_stage_stops_when_the_sellers_program_runs(desk):
    (desk.home / "so_duck_record/stage1").mkdir(parents=True)
    (desk.home / "so_duck_record/stage1/boot_checked").touch()
    assert (desk.pi / "walking").exists()
    code, out = desk("3", "\nn\n")
    assert code == 1 and "STOP: the seller's program runs on the Duck" in out and "bash robot/stage.sh 1" in out, out
    assert "take the arm off" in out and "MAINTENANCE.md" in out, out        # stage 1 tips the robot
    assert not (desk.pi / "asked").exists() and not (desk.home / "so_duck_record/stage1/boot_checked").exists()


def test_a_lost_connection_is_not_taken_for_the_sellers_program(desk):
    (desk.pi / "walking").unlink()
    write(desk.pi / "bin" / "pgrep", "#!/bin/bash\ntouch $PI/down\nkill -9 $PPID\n")          # the look breaks off, and nothing answers any more
    code, out = desk("4", "\nn\n")
    assert code == 1 and "STOP: the Duck could not be asked" in out and "take the arm off" not in out and "Run the same command again" in out, out


@pytest.mark.parametrize("fault, words", [
    ("walks-on", "did not stop within 30 s"),
    ("card", "the card is not copied, so nothing on it was changed"),
    ("starts-again", "the seller's program still starts at boot"),
    ("no-restart", "the Pi did not come back after its restart"),
    ("stopped", "the program's own words"),
    ("lost", "the connection to the Duck was lost"),
    ("killed", "the program on the Duck ended by itself (137)"),
])
def test_stage_1_stops(desk, fault, words):
    code, out = desk("1", "\n\n\n\n", fault)
    assert code == 1 and words in out, out
    assert "PASS" not in out and (fault == "stopped" or "STOP" in out)
    if fault in ("walks-on", "card"):                                   # nothing on the card has changed yet
        assert (desk.home / ".bashrc").read_text() == BASHRC and not (desk.home / "so_duck").exists()
    if fault == "card":
        assert not list((desk.pc / "so-duck-record").rglob("sd_card.img.gz"))
    if fault == "no-restart":                                           # by hand, then
        assert "Switch the Duck off and on again at its power switch, the stop still pressed." in out


def test_the_duck_may_come_back_from_its_restart_under_the_other_address(desk):
    here = desk.pi.parent / "bin"
    write(desk.pi / "bin" / "sudo", PI["sudo"].replace('|| date +%N > "$PI/boot";', '|| { date +%N > "$PI/boot"; touch "$PI/moved"; };'))
    write(here / "ssh", SSH.replace("[[ $host != *@old* ]] || exit 255", "if [[ -e $PI/moved ]]; then [[ $host == *@old* ]] || exit 255; else [[ $host != *@old* ]] || exit 255; fi"))
    write(here / "scp", SCP.replace("test@pi:*)", "test@*:*)").replace("${1#test@pi:}", "${1#*:}"))
    code, out = desk("1", "\n\nn\n")
    assert code == 0 and (desk.pi / "moved").exists() and "Switch the Duck off and on again" not in out, out


def test_a_copy_of_the_card_that_is_damaged_as_soon_as_it_is_made_is_not_made_for_ever(desk):
    write(desk.pi.parent / "bin" / "gzip", '#!/bin/bash\n[[ $1 != -t ]] || exit 1\nexec /bin/gzip "$@"\n')
    code, out = desk("1", "\n\nn\n")
    assert code == 1 and out.count("== copying the Pi's card") == 1 and "the card is not copied, so nothing on it was changed" in out, out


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
    (desk.pi / "walking").unlink()
    code, out = desk("3", "\nn\n")
    assert code == 0 and "stop's lead back into the Duck" in out and "Before anything is plugged" in out, out
    assert (desk.home / "so_duck/policy.onnx").read_text() == "the cleared policy"
    assert "stage 3" in (desk.pi / "asked").read_text() and "--policy" in (desk.pi / "asked").read_text()
    assert (desk.pc / "so-duck-record/stages/stage3/reading.json").exists() and not (desk.home / ".bashrc.before-soduck").exists()


@pytest.mark.parametrize("a_mac", [False, True])
def test_the_cleared_policy_and_its_contract_are_found_on_this_pc_by_the_checksum(desk, tmp_path, a_mac):
    import hashlib
    if a_mac:                                                            # an older one has shasum only
        write(tmp_path / "bin/sha256sum", "#!/bin/sh\necho sha256sum: command not found >&2\nexit 127\n")
        if WINDOWS or not shutil.which("shasum"):                        # Git Bash has the first only
            write(tmp_path / "bin/shasum", f'#!/bin/bash\n[[ "$1 $2" == "-a 256" ]] && exec "{as_bash_has_it(shutil.which("sha256sum"))}"\n')
    sha = hashlib.sha256(b"the cleared policy").hexdigest()
    write(tmp_path / "walk_gate.json", json.dumps({"policy_sha256": sha}, indent=1))
    write(desk.pc / "a folder/other.onnx", "another policy")
    write(desk.pc / "Downloads/walk 3.onnx", "the cleared policy")
    write(desk.pc / "Downloads/other.contract.json", json.dumps({"policy_sha256": "0" * 64}))
    write(desk.pc / "Downloads/walk.contract (1).json", json.dumps({"policy_sha256": sha}))
    (desk.pi / "walking").unlink()                                       # stage 1 has seen to that
    code, out = desk("3", "\nn\n", SODUCK_GATE=as_bash_has_it(tmp_path / "walk_gate.json"))
    assert code == 0 and "the walking policy: " in out and "its contract: " in out, out
    assert (desk.home / "so_duck/policy.onnx").read_text() == "the cleared policy"
    assert json.loads((desk.home / "so_duck/policy.contract.json").read_text())["policy_sha256"] == sha
    assert "--policy" in (desk.pi / "asked").read_text()


def test_the_contract_is_the_one_the_policy_was_scored_with(desk, tmp_path):
    """An older contract of the same policy, found first or left in ~/.so-duck, is not taken: the program would refuse it."""
    import hashlib
    sha, right = hashlib.sha256(b"the cleared policy").hexdigest(), json.dumps({"policy_sha256": hashlib.sha256(b"the cleared policy").hexdigest(), "scored": 1})
    write(tmp_path / f"cleared/{sha}.json", json.dumps({"contract_sha256": hashlib.sha256(right.encode()).hexdigest()}, indent=1))
    write(tmp_path / "walk_gate.json", json.dumps({"policy_sha256": sha}))
    write(desk.pc / ".so-duck/policy.onnx", "the cleared policy")
    write(desk.pc / ".so-duck/policy.contract.json", json.dumps({"policy_sha256": "0" * 64}))
    write(desk.pc / "a/walk.contract.json", json.dumps({"policy_sha256": sha, "scored": 0}))
    (desk.pi / "walking").unlink()
    code, out = desk("3", "\nn\n", SODUCK_GATE=as_bash_has_it(tmp_path / "walk_gate.json"))
    assert code == 1 and "contract file is not on this PC" in out and not (desk.pi / "asked").exists(), out
    write(desk.pc / "z/walk.contract.json", right)
    code, out = desk("3", "\nn\n", SODUCK_GATE=as_bash_has_it(tmp_path / "walk_gate.json"))
    assert code == 0 and (desk.home / "so_duck/policy.contract.json").read_text() == right, out


def test_a_contract_that_does_not_match_is_set_aside_and_not_deleted(desk, tmp_path):
    """It was saved there by the owner's hand, and may be the only copy. A reader found it."""
    import hashlib
    sha = hashlib.sha256(b"the cleared policy").hexdigest()
    write(tmp_path / f"cleared/{sha}.json", json.dumps({"contract_sha256": "12" * 32}))
    write(tmp_path / "walk_gate.json", json.dumps({"policy_sha256": sha}))
    write(desk.pc / ".so-duck/policy.onnx", "the cleared policy")
    write(desk.pc / ".so-duck/policy.contract.json", "one line end is another")
    (desk.pi / "walking").unlink()
    for _ in range(2):
        code, out = desk("3", "\nn\n", SODUCK_GATE=as_bash_has_it(tmp_path / "walk_gate.json"))
        aside = list((desk.pc / ".so-duck").glob("policy.contract.not-taken-*.json"))
        assert code == 1 and "contract file is not on this PC" in out and [p.read_text() for p in aside] == ["one line end is another"], out
    assert "not the one that the policy was scored with" in out


def test_from_stage_3_on_the_cleared_policy_has_to_be_on_this_pc(desk, tmp_path):
    write(tmp_path / "walk_gate.json", json.dumps({"policy_sha256": "ab" * 32}))
    code, out = desk("3", "\nn\n", SODUCK_GATE=as_bash_has_it(tmp_path / "walk_gate.json"))
    assert code == 1 and "walking policy's file is not on this PC" in out and "OWNER_TASKS.md" in out and not (desk.pi / "asked").exists() and "Before anything" not in out, out


def test_the_file_in_this_repository_asks_for_the_policy_it_names(desk):
    gate = ROBOT / "soduck/data/walk_gate.json"
    sha = json.loads(gate.read_text())["policy_sha256"]
    assert json.loads((gate.parent / f"cleared/{sha}.json").read_text())["policy_sha256"] == sha
    write(desk.pc / "walk.onnx", "another policy")
    code, out = desk("3", "\nn\n", SODUCK_GATE=as_bash_has_it(gate))
    assert code == 1 and "walking policy's file is not on this PC" in out and sha[:12] in out and not (desk.pi / "asked").exists(), out


def test_a_policy_put_there_by_hand_is_left_alone(desk, tmp_path):
    import hashlib
    write(tmp_path / "walk_gate.json", json.dumps({"policy_sha256": hashlib.sha256(b"the cleared policy").hexdigest()}))
    write(desk.pc / "walk.onnx", "the cleared policy")
    write(desk.pc / ".so-duck/policy.onnx", "my own")
    (desk.pi / "walking").unlink()
    assert desk("3", "\nn\n", SODUCK_GATE=as_bash_has_it(tmp_path / "walk_gate.json"))[0] == 0
    assert (desk.home / "so_duck/policy.onnx").read_text() == "my own"


PC_PYTHON = """#!/bin/bash
[[ $* == *"soduck stage 2"* ]] || exit 0
[[ -d soduck ]] || { echo "not started where the program is"; exit 1; }
while (($#)); do [[ $1 != --record ]] || record=$2; [[ $1 != --fetched ]] || fetched=$2; shift; done
[[ -s $fetched/stages.json && -s $fetched/duck_config.json ]] || { echo "nothing fetched"; exit 1; }
[[ $FAULT != stopped ]] || { echo "STOP: stage 2, made up"; exit 1; }
[[ $FAULT != killed ]] || exit 137
mkdir -p "$record/stage2"; echo found > "$record/stage2/for_the_duck.json"; echo '{}' > "$record/stage2/bus_arm.json"; echo "PASS: stage 2"
"""


@pytest.mark.parametrize("joint", ["wrist_flex", "left_knee"])
def test_a_stage_2_with_a_servo_prepared_anew_ends_as_every_other(desk, joint):
    """Its pass ended with an error and without its last instruction, for no line of the list was a leg's. A reviewer found it."""
    write(desk.pc / ".so-duck/venv/bin/python", PC_PYTHON)
    write(desk.pc / "so-duck-record/stages/stages.json", "{}")
    write(desk.pc / "so-duck-record/stages/duck_config.json", "{}")
    write(desk.pc / "so-duck-record/prepared", f"{joint}\n")
    code, out = desk("2", "\n\n")
    assert code == 0 and "pull the supply's mains plug" in out, out
    assert (desk.pc / "so-duck-record/prepared").read_text() == f"{joint}:measured\n"


def test_stage_2_runs_on_this_pc_with_the_duck_off_and_stage_3_takes_it_over(desk):
    write(desk.pc / ".so-duck/venv/bin/python", PC_PYTHON)
    assert desk("1", "\n\n\n")[0] == 0
    (desk.pi / "down").touch()                                          # switched off
    code, out = desk("2", "\n", "stopped")
    assert code == 1 and "made up" in out and "did not get to its end" not in out and "begun before" not in out, out
    code, out = desk("2", "\n", "killed")
    assert code == 1 and "ended by itself (137)" in out and "Support the arm" in out and "This stage was begun before and did not end" in out, out
    code, out = desk("2", "\n")
    assert code == 0 and "PASS: stage 2" in out and "The Duck stays off" in out and "mains plug" in out and "begun before" in out, out
    assert "begun before" not in desk("2", "\n")[1]                        # it has passed
    (desk.pi / "down").unlink()
    code, out = desk("3", "\nn\n")
    assert code == 0 and (desk.pi / "handed").read_text() == "found\n", out


def test_going_on_where_a_stage_stopped_is_offered_for_that_stage_alone(desk):
    """A stop of stage 3 sends to stage 1 at times, with the arm still on: it is told to take it off, and not to leave all as it is."""
    (desk.pi / "walking").unlink()
    (desk.home / "so_duck").mkdir()
    write(desk.pc / ".so-duck/policy.onnx", "the cleared policy")
    code, out = desk("3", "\nn\n", "stopped")
    assert code == 1 and "begun before" not in out, out
    code, out = desk("3", "\nn\n", "stopped")
    assert code == 1 and out.index("begun before") < out.index("Before anything is plugged") and "switched on, its battery charged" in out, out
    code, out = desk("1", "\n\nn\n", "stopped")
    assert "begun before" not in out and "take it off first" in out, out
    assert "begun before" not in desk("3", "\nn\n")[1]


@pytest.mark.parametrize("typed, new", [("\ny", True), ("\nn", False)])
def test_a_program_that_a_session_mended_is_not_thrown_away_by_an_enter_too_many(desk, typed, new):
    (desk.pi / "walking").unlink()
    shutil.copytree(ROBOT / "soduck", desk.home / "so_duck/robot/soduck", ignore=shutil.ignore_patterns("__pycache__"))
    mark = "\n# the one it was brought up with\n"
    with open(desk.home / "so_duck/robot/soduck/stage.py", "a") as program:
        program.write(mark)
    write(desk.pc / ".so-duck/policy.onnx", "the cleared policy")
    code, out = desk("4", f"\n{typed}\nn\n", "other-program")
    assert code == 0 and out.count("Take the new ones?") == 2 and "(its stages passed: 3)" in out, out
    assert ("It goes on with those on the Duck." in out) != new
    assert (mark in (desk.home / "so_duck/robot/soduck/stage.py").read_text(encoding="utf-8")) != new


def test_results_left_on_the_duck_are_fetched_before_stage_2(desk):
    write(desk.pc / ".so-duck/venv/bin/python", PC_PYTHON)
    record = desk.pc / "so-duck-record/stages"
    write(record / "not_fetched", "1\n")
    for name in ("so_duck_record/stage1/reading.json", "so_duck_record/stages.json"):
        write(desk.home / name, "{}")
    code, out = desk("2", "\n\n")
    assert code == 0 and "still on the Duck" in out and (record / "duck_config.json").exists() and not (record / "not_fetched").exists(), out


def test_results_that_three_tries_do_not_fetch_come_before_the_next_stage_that_needs_them(brought_up, tmp_path):
    write(tmp_path / "bin/scp", SCP.replace("exec cp", '[[ "${args[*]}" != *"/so_duck_record/stage3 "* || ! -e $PI/no-link ]] || { echo x >> "$PI/tries"; exit 1; }\nexec cp'))
    (brought_up.pi / "no-link").touch()
    record = brought_up.pc / "so-duck-record/stages"
    code, out = brought_up("3", "\n" * 6)
    assert code == 0 and "The results are still on the Duck; they are fetched before they are needed." in out, out
    assert (record / "not_fetched").read_text() == "3\n" and (brought_up.pi / "tries").read_text().count("x") == 3 and not (record / "stage3/reading.json").exists()
    (brought_up.pi / "no-link").unlink()
    (brought_up.pi / "down").unlink(missing_ok=True)
    write(brought_up.pc / ".so-duck/venv/bin/python", PC_PYTHON)
    code, out = brought_up("2", "\n\n\n")
    assert "Stage 3's results are still on the Duck" in out and (record / "stage3/reading.json").exists() and not (record / "not_fetched").exists(), out


def test_a_half_made_python_folder_is_made_anew(desk, tmp_path):
    """What a broken-off `python -m venv` leaves: the folder, without a python that runs."""
    (desk.pc / ".so-duck/venv/bin").mkdir(parents=True)
    write(tmp_path / "bin" / "python3", f"""#!/bin/bash
if [[ $* == *"-m venv --clear"* ]]; then mkdir -p "${{@: -1}}/bin"; cp "$HERE/stub" "${{@: -1}}/bin/python"; exit 0; fi
exec '{Path(sys.executable).as_posix()}' "$@"
""")
    write(tmp_path / "stub", '#!/bin/bash\n[[ $* != *"soduck prepare"* ]] || echo "$*"\n')
    code, out = desk("prepare", HERE=str(tmp_path))
    assert code == 0 and "PASS" in out, out


@pytest.mark.parametrize("fault, words, do", [
    ("old", "no Python 3.10 or newer on this PC", "in a new terminal window"),
    ("no venv", "Python cannot make its folder", "names a package to install"),
    ("no internet", "pyserial and numpy could not be fetched", "Check this PC's internet connection")])
def test_a_pc_that_cannot_run_the_arms_half_is_told_why(desk, tmp_path, fault, words, do):
    for name in ("python3", "python", "py"):
        write(tmp_path / "bin" / name, """#!/bin/bash
case $* in
    *version_info*) [[ $FAULT != old ]];;
    *"-m venv --clear"*) [[ $FAULT != "no venv" ]] || { echo "apt install python3-venv" >&2; exit 1; }; mkdir -p "${@: -1}/bin"; cp "$0" "${@: -1}/bin/python";;
    *"import pip"*) ;;
    *) exit 1;;
esac
""")
    code, out = desk("prepare", fault=fault)
    assert code == 1 and f"STOP: {words}" in out and do in out and "PASS" not in out and "the servos are not all prepared" not in out, out


def settings(folder, text):
    """What duck_ssh.sh makes of a settings file: its exit code, the address, the key and all it printed."""
    path = Path(folder) / "sitting.env"
    path.write_bytes(text.encode("utf-8"))
    out = subprocess.run([BASH, "-c", f'set -euo pipefail; source "{ROBOT}/duck_ssh.sh"; printf "%s|" "$SODUCK_TARGET" "${{SODUCK_KEY:-}}" "${{opts[@]}}"'],
                         env=os.environ | {"SODUCK_SETTINGS": str(path)}, capture_output=True, text=True)
    return out.returncode, *(out.stdout.split("|") + ["", ""])[:2], out.stdout + out.stderr


@pytest.mark.parametrize("line, key", [
    ("SODUCK_KEY=C:\\keys\\.ssh\\duck_key", "C:/keys/.ssh/duck_key"), ("SODUCK_KEY=C:\\my keys\\.ssh\\k  ", "C:/my keys/.ssh/k"),
    ('SODUCK_KEY="C:\\my keys\\k"', "C:/my keys/k"), ("export SODUCK_KEY='C:/my keys/k'", "C:/my keys/k"),
    ("SODUCK_KEY=/srv/my\\ keys/k", "/srv/my keys/k"), ('SODUCK_KEY="$HOME/k"', as_bash_has_it(os.environ.get("HOME", "/")) + "/k"), ("# no key", "")])
def test_the_settings_as_windows_writes_them(tmp_path, line, key):
    """A line's carriage return would become part of the address, a backslash would vanish from the key's path."""
    code, target, found, out = settings(tmp_path, f'\ufeffSODUCK_TARGET="me@duck.example me@duck.test"\r\n{line}\r\n')
    assert (code, target, found) == (0, "me@duck.example me@duck.test", key), out
    assert (f"-i|{key}|-o|IdentitiesOnly=yes" in out) == bool(key)


@pytest.mark.parametrize("line", ["SODUCK_TARGET = me@duck.example", "me@duck.example", "SODUCK_KEY=/srv/my keys/k"])
def test_settings_that_are_none_stop_with_what_they_should_be(tmp_path, line):
    code, _, _, out = settings(tmp_path, line + "\nSODUCK_TARGET=me@duck.example\n")
    assert code == 2 and "STOP" in out and "holds two lines" in out


def test_a_silent_duck_and_a_missing_address(desk):
    (desk.pi / "down").touch()
    code, out = desk("3", "\n")
    assert code == 1 and "does not answer" in out


@pytest.mark.parametrize("name, stored", [("pi", "test@pi test@{}.local"), ("old", "test@pi")])          # the second name does not answer (SSH)
def test_a_pc_that_does_not_know_the_duck_asks_for_it_once(desk, name, stored):
    env = desk.pc / ".so-duck/sitting.env"
    key = desk.pc / "duck_key"
    key.write_text("a key")
    env.write_text(f'SODUCK_KEY="{as_bash_has_it(key)}"')                         # a key alone stays, and has no line end
    write(desk.pi / "bin/hostname", f"#!/bin/bash\necho {name}\n")
    for typed in ("my duck", "ssh me", "me@$(id)", "me@h;id", "me@pi:22", ""):
        code, out = desk("3", f"\n{typed}\n")
        assert code == 1 and "is not a user name and an address" in out and "SODUCK_TARGET" not in env.read_text(), out
    code, out = desk("1", "\n ssh test@pi \n\n")
    assert "if the arm is on the Duck, take it off first" in out, out                      # stage 1 tips the robot
    assert "Type its user name, an @ and its address" in out and "go on connecting, type yes" in out and "knows the Duck from now on" in out, out
    assert code == 0 and env.read_text().split("\n") == [f'SODUCK_KEY="{as_bash_has_it(key)}"', f'SODUCK_TARGET="{stored.format(name)}"', ""], out
    asked = (desk.pi / "ssh.log").read_text().splitlines()
    # the first time ssh may ask whether it is the Duck, and takes no password; ssh goes by the first of two like options
    assert asked[0].startswith("BatchMode=no PreferredAuthentications=publickey ") and asked[0].endswith("| hostname") and as_bash_has_it(key) in asked[0], asked
    assert all(a.startswith("BatchMode=yes ConnectTimeout=") and as_bash_has_it(key) in a for a in asked if not a.endswith(("| hostname", "| true")) and "|" in a), asked
    assert any(0 < a.find("ServerAliveCountMax=24") < a.find("ServerAliveCountMax=3 ") for a in asked), asked           # the copy of the card waits longer
    assert not (desk.home / ".ssh").exists() and not (desk.pc / ".ssh").exists()           # no login is changed, on either side
    code, out = desk("1", "\n\n")
    assert code == 0 and "does not know the Duck" not in out, out


@pytest.mark.parametrize("line", ['SODUCK_KEY="/k/none"', "SODUCK_KEY=%USERPROFILE%\\.ssh\\id", 'SODUCK_KEY="{} # mine"'])
def test_a_key_that_is_not_there_is_named(desk, line):
    """ssh would say "Permission denied", which sends a person to the Duck's logins (review of PR #115)."""
    key = desk.pc / "duck_key"
    key.write_text("a key")
    (desk.pc / ".so-duck/sitting.env").write_text(line.replace("{}", as_bash_has_it(key)) + "\nSODUCK_TARGET=test@pi\n")
    code, out = desk("1", "\n\n")
    assert code == 2 and "no key file can be read at" in out, out


def test_another_computer_is_not_taken_for_the_duck(desk):
    """A mistyped address of a machine that has the owner's key: it was kept as the Duck's, and `off` switched that machine off. A reader found it."""
    (desk.pc / ".so-duck/sitting.env").unlink()
    shutil.rmtree(desk.home / "Open_Duck_Mini_Runtime")
    write(desk.pi / "bin/hostname", "#!/bin/bash\necho fileserver\n")
    write(desk.pi / "bin/grep", '#!/bin/bash\n[[ $* != *device-tree* ]] || exit 1\nexec /bin/grep "$@"\n')          # should these tests run on a Raspberry Pi
    for what, greeting in (("off", ""), ("1", ""), ("off", "echo Welcome to fileserver; ")):
        write(desk.pi.parent / "bin/ssh", SSH.replace("exec bash -c", greeting + "exec bash -c"))
        code, out = desk(what, "test@pi\n\n" if what == "off" else "\ntest@pi\n\n")
        assert code == 1 and "fileserver, is not the Duck" in out and not (desk.pc / ".so-duck/sitting.env").exists(), out
        assert not (desk.pi / "down").exists() and not (desk.pi / "sudo.log").exists() and (desk.home / ".bashrc").read_text() == BASHRC


def test_a_link_lost_at_the_first_contact_keeps_no_address(desk):
    (desk.pc / ".so-duck/sitting.env").unlink()
    write(desk.pi.parent / "bin/ssh", SSH.replace("exec bash -c", '[[ $1 != sh ]] || exit 255\nexec bash -c'))
    code, out = desk("off", "test@pi\n\n")
    assert code == 1 and "the connection to test@pi was lost" in out and not (desk.pc / ".so-duck/sitting.env").exists() and not (desk.pi / "down").exists(), out


def test_nothing_of_the_pcs_own_surroundings_is_deleted(desk):
    """The command's variables have plain names, and one that the PC's shell exports was taken for the command's own. A reader found it."""
    write(desk.pc / "Documents/thesis.txt", "years")
    code, out = desk("off", "\n", sending=as_bash_has_it(desk.pc / "Documents"))
    assert code == 0 and (desk.pc / "Documents/thesis.txt").exists(), out


def test_a_pc_that_the_duck_does_not_let_in_says_what_to_do(desk):
    (desk.pc / ".so-duck/sitting.env").unlink()
    (desk.pi / "down").touch()
    code, out = desk("3", "\ntest@pi\n")
    assert code == 1 and "ssh-copy-id test@pi" in out and "offers to try a login: do not" in out and not (desk.pc / ".so-duck/sitting.env").exists()


def test_the_inspection_and_the_help(desk):
    (desk.home / "so_duck/robot").mkdir(parents=True)
    code, out = desk("inspection")
    assert code == 0 and "walked 0.0 h" in out, out
    code, out = desk("inspected 2.5")
    assert code == 0 and "inspected --interval 2.5" in out
    assert desk("inspected")[0] == 0 and desk("inspected 5;reboot")[0] == 1
    code, out = desk("changed mount 1")
    assert code == 0 and "changed mount --limit 1" in out
    assert desk("changed mount")[0] == 0 and desk("changed mount x")[0] == 1
    code, out = desk("changed 4")
    assert code == 1 and "which part is new" in out and "changed mount" in out
    assert desk("changed")[0] == 1
    code, out = desk("")
    assert code == 2 and "stage.sh 1" in out


def test_upstreams_runtime_that_cannot_be_fetched_is_a_stop_and_is_fetched_the_next_time(desk, tmp_path):
    code, out = desk("1", "\n\n\n", SODUCK_UPSTREAM=as_bash_has_it(tmp_path / "nowhere"))
    assert code == 1 and "STOP: upstream's runtime could not be fetched" in out and "internet connection" in out and not (desk.pi / "asked").exists(), out
    assert desk("1", "\n\n\n")[0] == 0 and (desk.pi / "asked").exists()


def test_the_servos_are_prepared_on_this_pc(desk, tmp_path):
    write(desk.pc / ".so-duck/venv/bin/python", '#!/bin/bash\n[[ $* != *"soduck prepare"* ]] || { echo "$*"; [[ -d soduck && $FAULT != servo ]]; }\n')      # started where the program is
    code, out = desk("prepare")
    assert WINDOWS or (desk.pc / "so-duck-record").stat().st_mode & 0o077 == 0       # there the user's folder is closed to others by itself
    assert code == 0 and "PASS" in out and "so-duck-record/servos" in out
    code, out = desk("prepare", fault="servo")
    assert code == 1 and "STOP" in out and "PASS" not in out


@pytest.mark.skipif(not Path("/proc/self/cwd").exists(), reason="reads /proc")
@pytest.mark.parametrize("obeys, what", [(True, ["soduck", "stage", "5"]), (False, ["soduck", "stage", "5"]), (True, ["soduck_walk.py", "--record", "x"])])
def test_what_still_runs_on_the_duck_is_ended_before_its_program_is_replaced(desk, obeys, what):
    folder = desk.home / "so_duck" / ("robot" if what[0] == "soduck" else "runtime/scripts")
    folder.mkdir(parents=True)
    (desk.pi / "walking").unlink()
    wait = "import signal, sys, time; " + f"signal.signal(signal.SIGINT, signal.{'default_int_handler' if obeys else 'SIG_IGN'}); " + "print('here', flush=True); time.sleep(60)"
    # set either way: a suite started with & hands an ignored SIGINT down to it
    old = subprocess.Popen([sys.executable, "-c", wait, *what], cwd=folder, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    try:
        assert "here" in old.stdout.readline()
        code, out = desk("4", "\nn\n")
        if obeys:
            assert old.wait(5) != 0 and "ending what still ran" in out and (desk.pi / "asked").exists(), out
        else:
            assert old.poll() is None and code == 1 and "still running on the Duck" in out and not (desk.pi / "asked").exists(), out
    finally:
        old.kill()


@pytest.mark.skipif(WINDOWS, reason="the hang-up of a terminal is Linux's")
def test_a_lost_terminal_ends_a_stage_as_ctrl_c_does(tmp_path):
    import signal
    import time
    (tmp_path / "record").mkdir()
    (tmp_path / "record" / "stages.json").write_text(json.dumps({"steps": {}, "passed": {"3": {"at": "x", "digest": stage.program_digest()}}}))
    code = ("import sys, time; from soduck import cli, stage; "
            "cli.stage_steps = lambda n: (stage.Step('wait', 'Waiting', lambda rig, sheet: (rig.say('here'), time.sleep(30))),); "
            f"sys.exit(cli.main(['stage', '4', '--record', {str(tmp_path / 'record')!r}, '--config', {str(tmp_path / 'c.json')!r}]))")
    run = subprocess.Popen([sys.executable, "-u", "-c", code], cwd=ROBOT, stdout=subprocess.PIPE, text=True)
    assert any("here" in line for line in run.stdout)                   # and not for ever, if it ends before that
    run.stdout.close()                                                  # nobody hears it any more
    run.send_signal(signal.SIGHUP)
    assert run.wait(10) == 1
    record = json.loads(next((tmp_path / "record/stage4").glob("stage4_*.json")).read_text())
    assert record["verdict"] == "STOP" and record["what"] == "ended by hand"


@pytest.mark.parametrize("typed, off", [("n", False), ("", False), ("N", False), ("ｎ", False), ("ん", False), ("の", False), ("いいえ", False), ("ン", False), ("?", False), ("y", True), ("ｙ", True), ("はい", True)])
def test_the_duck_is_left_on_if_n_was_typed_with_the_japanese_input_on_too(desk, typed, off):
    (desk.pi / "walking").unlink()
    (desk.home / "so_duck").mkdir()
    write(desk.pc / ".so-duck/policy.onnx", "the cleared policy")
    code, out = desk("4", f"\n{typed}\n")
    assert code == 0 and (desk.pi / "down").exists() == off and ("It stays on." in out) != off, out
    (desk.pi / "down").unlink(missing_ok=True)
    code, out = desk("4", f"\n\n?\n{typed}\n")                          # an Enter alone, and what it does not know, is asked again
    assert out.count("switch the Duck's computer off now. ") >= 3 and (desk.pi / "down").exists() == off, out


@pytest.mark.parametrize("number, fault, words", [("4", "full", "is full: 23 MB left"), ("1", "full", "is full: 23 MB left"),
                                                  ("4", "read-only", "has made it read-only"), ("1", "read-only", "has made it read-only")])
def test_a_card_that_takes_nothing_is_told_before_anything_is_sent(desk, number, fault, words):
    (desk.pi / "walking").unlink()
    write(desk.pc / ".so-duck/policy.onnx", "the cleared policy")
    code, out = desk(number, "\n\n", fault)
    assert code == 1 and "the Duck's memory card" in out and words in out and "start a session on this repository" in out
    assert fault != "full" or "ssh -t test@pi 'sudo journalctl --vacuum-size=20M" in out
    assert not list((desk.pc / "so-duck-record").glob("card-*"))             # an hour's copy of the card first would be an hour lost
    assert not (desk.home / "so_duck.new").exists() and not (desk.pi / "asked").exists()


def test_the_runtime_comes_from_where_the_documents_say():
    """Every other test here brings its own copy, so nothing else would see a slip in the address."""
    text = (ROBOT / "stage.sh").read_text(encoding="utf-8")
    assert "UPSTREAM=https://github.com/apirrone/Open_Duck_Mini_Runtime\n" in text and "git clone https://github.com/apirrone/Open_Duck_Mini_Runtime\n" in (ROBOT / "INSTALL.md").read_text(encoding="utf-8")


def test_a_stop_names_the_one_file_for_a_session(desk):
    (desk.pi / "walking").unlink()
    write(desk.pc / ".so-duck/policy.onnx", "the cleared policy")
    code, out = desk("4", "\n\n", "stopped")
    named = next(line for line in out.splitlines() if "this one file" in line).partition(": ")[2]
    assert code == 1 and named.replace("\\", "/").endswith("so-duck-record/stages/stage4/for_a_session.zip") and Path(named).read_text() == "pack\n"
    os.utime(desk.home / "so_duck_record/stage4/for_a_session.zip", (1.7e9, 1.7e9))
    code, out = desk("4", "\n\n", "lost")
    assert code == 1 and "this one file" in out and Path(named).stat().st_mtime == 1.7e9                     # still the last stop's, of its own time
    (desk.home / "so_duck_record/stage4/for_a_session.zip").unlink()
    code, out = desk("4", "\nn\n")
    assert code == 0 and "this one file" not in out


@pytest.mark.parametrize("fault", ["slow", "card"])
def test_the_copy_of_the_card_shows_that_it_goes_on(desk, fault):
    """An hour without a word would be taken for a command that hangs."""
    code, out = desk("1", "\n\n\n", fault)
    end = out.find("incomplete card backup") if fault == "card" else out.index("copied as an image")
    assert code == int(fault == "card") and end > 0 and bool(re.search(r"   [23] MB so far", out)) == (fault == "slow") and " MB so far" not in out[end:], out


@pytest.fixture
def brought_up(desk):
    """The Duck as stage 5 leaves it."""
    (desk.pi / "walking").unlink()
    (desk.home / "so_duck_record/stage1").mkdir(parents=True)
    for name in ("runtime/scripts/soduck_walk.py", "policy.onnx"):
        write(desk.home / "so_duck" / name, "as stage 5 passed with it")
    write(desk.home / "so_duck/robot/soduck/boot.py", (ROBOT / "soduck/boot.py").read_text(encoding="utf-8"))
    write(desk.home / "so_duck/robot/soduck/__init__.py", "")
    return desk


@pytest.mark.parametrize("times", [0, 1, 3])
def test_the_pi_does_not_go_off_unseen_while_the_servos_hold(brought_up, times):
    """A y to the evening's last question, after a STOP on the floor: nothing watched the robot any more, and it fell at the power switch."""
    write(brought_up.home / "so_duck/robot/soduck/cli.py", "")
    write(brought_up.pi / "holds", "x\n" * times)
    code, out = brought_up("off", "\n\n\n")
    assert code == 0 and out.count("The servos still hold") == min(times, 2) and (brought_up.pi / "down").exists(), out
    assert not times or out.index("The servos still hold") < out.index("Switch the power off now")


def test_the_ducks_computer_is_looked_at_before_it_is_taken_apart(desk):
    """The first contact comes while the head is still on; what stage 1 takes for granted was read only once the body was closed again."""
    code, out = desk("off", "\n")
    assert code == 0 and "differs from what the plan expects" in out and "- upstream's program is not in ~/Open_Duck_Mini_Runtime" in out, out
    assert out.index("show it these lines") < out.index("The legs stay stiff") < out.index("wait for the line that says to switch the power off") < out.index("Switch the power off now, one hand on the robot's body") and (desk.pi / "down").exists()
    assert "BEST_WALK_ONNX_2.onnx is not beside" not in out and "imu_calib_data.pkl is not" not in out         # these two it has
    (desk.pi / "down").unlink()
    write(desk.home / "so_duck/robot/soduck/__init__.py", "")
    code, out = desk("off", "\n")
    assert code == 0 and "the plan expects" not in out and (desk.pi / "down").exists(), out


@pytest.mark.parametrize("breaks", ["#!/bin/bash\nexit 127\n", "#!/bin/bash\nexit 124\n", "#!/bin/bash\necho Traceback >&2\nexit 1\n"])
def test_a_look_that_fails_is_said_and_the_duck_goes_off_all_the_same(desk, breaks):
    """Silence there read as: all is well."""
    write(desk.pi / "bin" / "timeout", breaks)
    code, out = desk("off", "\n")
    assert code == 0 and "could not be looked at" in out and "the plan expects" not in out and (desk.pi / "down").exists(), out


def test_a_walk_is_one_command_and_takes_the_program_that_passed(brought_up):
    code, out = brought_up("walk", "\n\n")
    assert code == 0 and "release the stop." in out and "STOP" not in out, out
    where, ran = (brought_up.pi / "walked").read_text().strip().split(" ", 1)
    assert where.endswith("so_duck/runtime/scripts") and "soduck_walk.py --onnx_model_path" in ran and "so_duck/policy.onnx --record" in ran
    assert (brought_up.home / "so_duck/policy.onnx").read_text() == "as stage 5 passed with it"         # a newer program would first have to be brought up
    assert "systemctl stop apt-daily.timer" in (brought_up.pi / "sudo.log").read_text()              # not as it walks
    kept = list((brought_up.pc / "so-duck-record/walks").glob("*.jsonl"))
    assert len(kept) == 1 and str(kept[0].name) in out and not (brought_up.home / "so_duck_record/walk.jsonl").exists()


def test_older_recordings_of_walks_are_packed(brought_up):
    walks = brought_up.pc / "so-duck-record/walks"
    write(walks / "20260101-000000.jsonl", "{}")
    code, out = brought_up("walk", "\n\n\n")
    assert code == 0 and (walks / "20260101-000000.jsonl.gz").exists() and len(list(walks.glob("*.jsonl"))) == 1, out


def test_a_recording_that_went_off_with_its_walk_is_fetched_before_the_next(brought_up):
    """B in Park switches the Pi off, before the PC can fetch anything."""
    write(brought_up.home / "so_duck_record/walk.jsonl", "of the walk before")
    code, out = brought_up("walk", "\n\n", "refused")
    kept = list((brought_up.pc / "so-duck-record/walks").glob("*.jsonl"))
    assert code == 1 and len(kept) == 1 and kept[0].read_text() == "of the walk before" and "the walk before" in out, out


@pytest.mark.parametrize("why", ["the link", "the disk"])
def test_a_recording_that_cannot_be_fetched_is_not_written_over_by_the_next_walk(brought_up, tmp_path, why):
    """The last two minutes before a fall were gone, and nothing was said. Set aside they stayed on the Duck for good. Two readers found it."""
    write(brought_up.home / "so_duck_record/walk.jsonl", "the fall")
    os.utime(brought_up.home / "so_duck_record/walk.jsonl", (1.6e9, 1.6e9))              # its name goes by the second it ended in
    walks = brought_up.pc / "so-duck-record/walks"
    if why == "the link":
        write(tmp_path / "bin/scp", SCP.replace("exec cp", '[[ "${args[*]}" != *"/walk-"* ]] || exit 1\nexec cp'))
    else:
        write(walks, "no folder can be made here")
    code, out = brought_up("walk", "\n\nn\n")
    aside = list((brought_up.home / "so_duck_record").glob("walk-*.jsonl"))
    assert code == 0 and len(aside) == 2 and out.count("is not on this PC yet") == 2 and "switch the Duck's computer off now" in out, out
    write(tmp_path / "bin/scp", SCP)
    if why == "the disk":
        walks.unlink()
    code, out = brought_up("walk", "\n\nn\n")
    kept = sorted(p.name.split(".")[0] for p in walks.iterdir())
    assert code == 0 and len(kept) >= 2 and "of an earlier walk: " in out and "of the walk before: " in out and "of it: " in out, out
    assert {p.stem[5:] for p in aside} <= set(kept) and not list((brought_up.home / "so_duck_record").glob("walk*.jsonl"))


@pytest.mark.parametrize("waits", [True, False])
def test_off_keeps_a_walk_of_the_sitting_that_nobody_has_fetched(desk, waits):
    write(desk.home / "so_duck_sitting/robot_saved_obs.pkl", "a walk")
    if waits:
        (desk.home / "so_duck_sitting/.walk-start").touch()
    code, out = desk("off", "\n")
    assert code == 0 and (desk.pi / "down").exists() and (desk.home / "so_duck_sitting/robot_saved_obs.pkl").exists() == waits == ("has not been fetched" in out), out


@pytest.mark.parametrize("fault, words, not_said", [
    ("not-passed", "STOP: not walking: stage 4 has not passed", "Release the stop"), ("refused", "not walking: stage 4 has not passed", "press the stop"), ("held-B", "If you held B in Park, that is it switching off", "STOP: "),
    ("broke", "STOP: the walking program ended by itself (1)", "not walking")])
def test_how_a_walk_ends_is_said(brought_up, fault, words, not_said):
    code, out = brought_up("walk", "\n\n", fault)
    assert code == 1 and words in out and not_said not in out, out
    assert (fault == "refused") == ("Press the stop." in out), out        # it had just been released, for a walk that did not come


def test_no_walk_without_the_stages_or_beside_the_sellers_program(desk, brought_up):
    (desk.pi / "walking").touch()
    code, out = desk("walk", "\n\n")
    assert code == 1 and "STOP: the seller's program runs on the Duck" in out and not (desk.pi / "walked").exists(), out
    (desk.pi / "walking").unlink()
    (desk.home / "so_duck/policy.onnx").unlink()
    code, out = desk("walk", "\n\n")
    assert code == 1 and "The stages come first" in out and not (desk.pi / "walked").exists(), out


@pytest.mark.parametrize("answer, off", [("y", True), ("", False), ("n", False)])
def test_after_a_stop_the_pi_can_be_switched_off_before_its_power(brought_up, answer, off):
    """Only a pass offered it, and the repair's first line was to switch the power off, on a running Pi."""
    write(brought_up.pc / ".so-duck/policy.onnx", "the cleared policy")
    code, out = brought_up("4", f"\n{answer}\n", "stopped")
    assert code == 1 and (brought_up.pi / "down").exists() == off and ("Switch the power off now" in out) == off, out


@pytest.mark.parametrize("stage_, words", [("1", "steps 4 to 11), then: bash robot/stage.sh 2"), ("3", "Next: bash robot/stage.sh 4"), ("5", "bash robot/stage.sh walk"), ("6", "The bring-up is done")])
def test_a_pass_names_what_comes_next(brought_up, stage_, words):
    write(brought_up.pc / ".so-duck/policy.onnx", "the cleared policy")
    write(brought_up.home / "so_duck_record/stage2/for_the_duck.json", "{}")
    code, out = brought_up(stage_, "\n\nn\n" if stage_ == "1" else "\nn\n")
    assert code == 0 and words in out, out


def test_a_spare_servo_has_a_command_of_its_own(desk):
    write(desk.pc / ".so-duck/venv/bin/python", '#!/bin/bash\n[[ $* != *"soduck prepare"* ]] || { echo "$*"; [[ $FAULT != servo ]]; }\n')
    code, out = desk("prepare left_knee")
    assert code == 0 and "soduck prepare left_knee --dir" in out and "PASS: the servo for left_knee is prepared" in out, out
    code, out = desk("prepare left_knee", fault="servo")
    assert code == 1 and "STOP: the servo for left_knee is not prepared" in out and "PASS" not in out


def test_the_pi_is_switched_off_by_a_command_and_offered_after_the_others(brought_up):
    code, out = brought_up("inspection", "\n")
    assert code == 0 and "stage.sh off" in out and not (brought_up.pi / "down").exists(), out
    code, out = brought_up("inspected", "y\n")
    assert code == 0 and (brought_up.pi / "down").exists() and "Switch the power off now" in out, out
    (brought_up.pi / "down").unlink()
    code, out = brought_up("off", "\n")
    assert code == 0 and out.index("hold it by its body") < out.index("Switch the power off now") and (brought_up.pi / "down").exists() and "Switch the power off now" in out, out


def test_the_look_before_a_walk_comes_with_the_stop_still_pressed(brought_up):
    code, out = brought_up("walk", "\n\n\n")
    assert code == 0 and out.index("walked 0.0 h") < out.index("Look at the neck mount now") < out.index("release the stop"), out


def test_the_parts_hours_outlive_the_ducks_card(brought_up):
    """A card written anew began the neck mount's two hours again, without a word (a reader's eight weeks, 2026-12-27)."""
    on_duck, on_pc = brought_up.home / "soduck_hours.json", brought_up.pc / "so-duck-record/hours.json"
    shutil.copytree(ROBOT / "soduck", brought_up.home / "so_duck/robot/soduck", dirs_exist_ok=True, ignore=shutil.ignore_patterns("__pycache__"))
    count = {"walked_s": 6840.0, "fall": False, "inspections": []}
    on_duck.write_text(json.dumps(count))
    code, out = brought_up("walk", "\n\n\n")
    assert code == 0 and json.loads(on_pc.read_text())["walked_s"] == 6840.0 and "taken from this" not in out and "another version" not in out, out
    on_duck.unlink()
    code, out = brought_up("walk", "\n\n\n")
    assert code == 0 and "had no count of the hours walked: taken from this PC's copy, 1.9 h" in out and json.loads(on_duck.read_text())["walked_s"] == 6840.0, out
    on_duck.write_text(json.dumps(count | {"walked_s": 360.0, "fall": True, "card": "b", "cards": {"b": 360.0}}))      # a new card that walked beside another PC, and fell
    code, out = brought_up("inspection", "\n")
    assert "did not know of 1.9 h walked: taken from this PC's copy, 2.0 h in all" in out, out
    got = json.loads(on_duck.read_text())
    assert got == json.loads(on_pc.read_text()) and got["walked_s"] == 7200.0 and got["fall"]
    on_duck.write_text("half a fi")
    code, out = brought_up("inspection", "\n")
    assert "could not be read: taken from this PC's copy" in out and on_duck.with_name("soduck_hours.json.unreadable").read_text() == "half a fi", out
    got = json.loads(on_duck.read_text())
    got["walked_s"], got["cards"][got["card"]] = 7560.0, 360.0
    on_duck.write_text(json.dumps(got))                        # the Duck has walked since: its own stays
    code, out = brought_up("inspection", "\n")
    assert "taken from this" not in out and json.loads(on_pc.read_text())["walked_s"] == 7560.0, out
    on_pc.write_text("half a fi")                                                       # never replaced unseen
    code, out = brought_up("inspection", "\n")
    assert "is not taken: the count of hours walked" in out and on_pc.with_name("hours.json.not-taken").read_text() == "half a fi", out
    assert json.loads(on_pc.read_text())["walked_s"] == 7560.0
    assert "could not be compared" not in out
    shutil.rmtree(brought_up.home / "so_duck/robot/soduck")                             # the card's program cannot answer: said, and the PC's copy stays
    on_duck.unlink()
    code, out = brought_up("inspection", "\n")
    assert "the Duck's count of the hours walked could not be compared with this PC's copy" in out and json.loads(on_pc.read_text())["walked_s"] == 7560.0, out


def test_a_walk_says_that_this_pc_has_another_version(brought_up):
    code, out = brought_up("walk", "\n\n\n")
    assert code == 0 and "another version of the program than the Duck" in out, out


@pytest.mark.skipif(WINDOWS, reason="the stand-in Duck there has no Python")
@pytest.mark.parametrize("answer, taken", [("y", True), ("", False)])
def test_a_newer_program_is_not_put_on_the_duck_before_the_stages_that_it_ends_are_told(brought_up, answer, taken):
    write(brought_up.pc / ".so-duck/policy.onnx", "the cleared policy")
    write(brought_up.home / "so_duck/robot/soduck/stage.py", "the version of stages 3 to 5")
    old = {"at": "2027-02-01 20:00:00", "digest": "0123456789abcdef-01234567"}
    (brought_up.home / "so_duck_record/stages.json").write_text(json.dumps({"steps": {}, "passed": {str(n): old for n in range(1, 6)}}))
    code, out = brought_up("6", f"\n{answer}\nn\n")
    assert "its stages passed: 3, 4, 5" in out, out
    there = (brought_up.home / "so_duck/robot/soduck/stage.py").read_text(encoding="utf-8")
    assert (there != "the version of stages 3 to 5") == taken and not (brought_up.home / "so_duck.new").exists()
    assert (brought_up.pi / "asked").exists()                                           # either way the stage goes on
    (brought_up.home / "so_duck_record/stages.json").write_text(json.dumps({"steps": {}, "passed": {str(n): old for n in range(1, 6)}}))
    if taken:
        code, out = brought_up("3", "\nn\n")
        assert "come again" not in out, out                                             # it is there already, and stage 3 not yet begun
    (brought_up.home / "so_duck_record/stages.json").write_text(json.dumps({"steps": {}, "passed": {"1": old, "2": old}}))
    code, out = brought_up("3", "\nn\n")
    assert "come again" not in out, out                                                 # nothing is ended: no question


@pytest.mark.skipif(WINDOWS, reason="the stand-in Duck there has no Python")
def test_an_older_pc_does_not_replace_a_newer_program_unseen(brought_up):
    """A second PC, last used weeks ago, put its program over the newer one, and a look due after a fall was forgotten with it."""
    write(brought_up.pc / ".so-duck/policy.onnx", "the cleared policy")
    there, made = brought_up.home / "so_duck/robot/soduck/stage.py", brought_up.home / "so_duck/made"
    write(there, "a newer version")
    write(made, "4102444800\n")
    for number in "13":
        code, out = brought_up(number, "\ny\nn\nn\nn\n")
        assert code == 1 and "STOP: this PC's program is older than the Duck's" in out and "git pull" in out and there.read_text() == "a newer version", out
    code, out = brought_up("3", "\nn\nn\nn\n")                                        # on purpose
    assert "older than the Duck's" not in out and there.read_text(encoding="utf-8") != "a newer version" and 1.7e9 < int(made.read_text()) < 4e9, out
    code, out = brought_up("3", "\nn\nn\n")
    assert "newer than this PC's" not in out, out                                       # its own
    write(made, "1700000000\n")
    write(there, "an older version")
    code, out = brought_up("3", "\nn\nn\n")
    assert "newer than this PC's" not in out and there.read_text(encoding="utf-8") != "an older version", out


def test_new_cells_on_a_duck_whose_program_does_not_know_them_are_a_stop(brought_up):
    """After a git pull `changed cells` ended in Python's own words, and the walk asked nothing."""
    write(brought_up.home / "so_duck/robot/soduck/cli.py", 'choices=("all", *PARTS), keys = [*keys, "cells", "body"]')
    code, out = brought_up("changed cells", "n\n")
    assert code == 1 and "STOP: the Duck's program is from before new cells could be written down" in out and "stage.sh 3 comes first" in out, out
    write(brought_up.home / "so_duck/robot/soduck/cli.py", 'if args.part == "cells":')
    code, out = brought_up("changed cells", "n\n")
    assert "from before new cells" not in out, out


def test_another_pc_fetches_stage_1_before_stage_2(desk):
    """It said that stage 1 had not passed, with the arm on: stage 1 is taken without it."""
    write(desk.home / "so_duck_record/stages.json", '{"steps": {}, "passed": {"1": "then"}}')
    write(desk.home / "so_duck_record/stage1/pc.json", "{}")
    write(desk.pc / ".so-duck/venv/bin/python", "#!/bin/bash\ntrue\n")
    code, out = desk("2", "\nn\n\n")
    assert "results are still on the Duck" in out and json.loads((desk.pc / "so-duck-record/stages/stages.json").read_text())["passed"] == {"1": "then"}, out


def test_stage_2_without_any_stage_1_says_so(desk):
    write(desk.pc / ".so-duck/venv/bin/python", "#!/bin/bash\ntrue\n")
    for _ in range(2):
        code, out = desk("2", "\nn\n\n")
        assert code == 1 and "STOP: stage 1 has not passed on this Duck" in out and "bash robot/stage.sh 1" in out, out


def test_a_key_with_a_passphrase_is_named_and_not_taken_for_an_unknown_one(desk):
    """ssh asks for it at the first contact and at nothing after it, and the Duck was said not to know the key."""
    (desk.pc / ".so-duck/sitting.env").unlink()
    write(desk.pi.parent / "bin/ssh", SSH.replace("[[ ! -e $PI/down ]] || exit 255", "[[ ! -e $PI/down ]] || exit 255\n[[ $options == BatchMode=no* ]] || { echo 'Permission denied (publickey).' >&2; exit 255; }"))
    code, out = desk("3", "\ntest@pi\n")
    assert code == 1 and "has a passphrase" in out and "ssh-add" in out and not (desk.pc / ".so-duck/sitting.env").exists(), out


def test_wsl_is_sent_to_git_bash(desk, monkeypatch):
    monkeypatch.setenv("WSL_DISTRO_NAME", "Ubuntu")
    code, out = desk("1", "")
    assert code == 1 and "Git Bash" in out, out


NEW = "Host key verification failed."
CHANGED = "@    WARNING: REMOTE HOST IDENTIFICATION HAS CHANGED!     @\nHost key verification failed."


@pytest.mark.parametrize("says, typed, code, words", [
    (NEW, "yes", 0, "has not met the Duck at test@pi yet"), (NEW, "no", 1, "is not the Duck that this PC knows"),
    (CHANGED, "", 1, "ssh-keygen -R pi "), ("test@pi: Permission denied (publickey,password).", "", 1, "ssh-copy-id test@pi ")])
def test_a_duck_that_answers_and_is_not_let_in_says_why(brought_up, says, typed, code, words):
    """Each of them said "does not answer. Is it switched on?", and no answer to that helped."""
    ssh = brought_up.pi.parent / "bin/ssh"
    write(ssh, SSH.replace("[[ ! -e $PI/down ]] || exit 255", f"""[[ ! -e $PI/down ]] || exit 255
if [[ $host == test@pi && ! -e $PI/met ]]; then
    if [[ $options == *BatchMode=no* && "{typed}" == yes ]]; then touch "$PI/met"; else printf '%s\\n' "{says}" >&2; exit 255; fi
fi"""))
    got, out = brought_up("inspection", "\n")
    assert got == code and words in out and out.count("has not met") == (says == NEW), out


@pytest.mark.parametrize("what", ["walk", "changed mount", "inspected"])
def test_stage_2_knows_what_happened_since_the_last_stage(brought_up, what):
    """It runs on this PC, the Duck switched off: a fall in a walk or a new part was unknown to it, and the arm went on and came off again."""
    here = brought_up.pc / "so-duck-record/stages"
    write(here / "stages.json", "{}")
    write(brought_up.home / "so_duck_record/stages.json", '{"asks": ["mount"]}')
    code, out = brought_up(what, "\n\n\n")
    assert code == 0 and json.loads((here / "stages.json").read_text()) == {"asks": ["mount"]} and not (here / "not_fetched").exists(), out
    (brought_up.home / "so_duck_record/stages.json").unlink()               # a card written anew: its older configuration does not replace this PC's
    write(here / "duck_config.json", "the newer one")
    code, out = brought_up(what, "\n\n\n")
    assert code == 0 and (here / "not_fetched").read_text().strip() == "1" and (here / "duck_config.json").read_text() == "the newer one", out
    (here / "not_fetched").write_text("3\n")
    code, out = brought_up(what, "\n\n\n")
    assert (here / "not_fetched").read_text().strip() == "3" and not list(here.glob("new.*")), out
    (here / "not_fetched").unlink()
    write(brought_up.home / "so_duck_record/stages.json", "{}")
    write(brought_up.pc.parent / "bin/mv", "#!/bin/bash\n[[ $* != *new.* ]] || exit 1\nexec /bin/mv \"$@\"\n")                # a disk that is full, say: the walk ends as it does, and the old copy is not trusted
    code, out = brought_up(what, "\n\n\n")
    assert code == 0 and (here / "not_fetched").exists() and "switch the Duck's computer off now" in out, out


def test_stage_2_asks_the_duck_after_a_walk_that_switched_it_off(brought_up):
    write(brought_up.pc / "so-duck-record/stages/stages.json", "{}")
    brought_up("walk", "\n\n\n", fault="held-B")
    assert (brought_up.pc / "so-duck-record/stages/not_fetched").read_text().strip() == "1"


@pytest.mark.skipif(WINDOWS, reason="the stand-in Duck has no Python there")
@pytest.mark.parametrize("what", ["walk", "4"])
def test_an_older_copy_of_the_card_does_not_walk(brought_up, what):
    """A copy of the card made after stage 5 has all the passes, and knows nothing of the fall or the new hip servo since: it walked, on the old zero."""
    here, own = brought_up.pc / "so-duck-record/stages", brought_up.home / "so_duck_record/stages.json"
    for kept, theirs, walks in (({"saved": 12}, {"saved": 12}, True), ({"saved": 12}, {"saved": 30}, True), ({}, {"saved": 3}, True), ({"saved": 12}, {"saved": 10, "passed": {}}, True), ({"saved": 12}, {"saved": 9, "passed": {}}, False), ({"saved": 12}, {}, False)):
        write(here / "stages.json", json.dumps(kept))
        write(own, json.dumps(theirs))
        (brought_up.pi / "down").unlink(missing_ok=True)
        code, out = brought_up(what, "\n\n\n\n")
        assert ("the Duck's card is an older copy" in out) != walks, (kept, theirs, out)
        if not walks:
            assert code == 1 and "bash robot/stage.sh 1" in out and json.loads(own.read_text()) == theirs and json.loads((here / "stages.json").read_text()) == kept      # it is left alone until stage 1, and so is this PC's


@pytest.mark.skipif(WINDOWS, reason="the stand-in Duck has no Python there")
@pytest.mark.parametrize("what", ["inspected", "changed mount"])
def test_an_older_card_answers_no_question_for_the_robot(brought_up, what):
    """It did, and its passes and zeros then took the place of this PC's: the next walk found nothing older any more."""
    here, own = brought_up.pc / "so-duck-record/stages", brought_up.home / "so_duck_record/stages.json"
    write(here / "stages.json", '{"saved": 80}')
    write(own, '{"saved": 40}')
    code, out = brought_up(what, "\n\n\n")
    assert code == 1 and "the Duck's card is an older copy" in out and json.loads((here / "stages.json").read_text()) == {"saved": 80}, out
    (here / "not_fetched").write_text("5")
    code, out = brought_up("2", "\n\n\n")
    assert code == 1 and "the Duck's card is an older copy" in out and json.loads((here / "stages.json").read_text()) == {"saved": 80}, out


def test_another_gamepad_before_the_first_stage_1_says_what_comes_first(desk):
    code, out = desk("gamepad", "\n\n")
    assert code == 1 and "STOP: the program is not on the Duck yet" in out and "bash robot/stage.sh 1" in out, out


@pytest.mark.parametrize("fault, ends", [("", 0), ("stopped", 1)])
def test_another_gamepad_is_learned_by_one_command(brought_up, fault, ends):
    write(brought_up.home / "so_duck/robot/soduck/stage_pi.py", "")
    code, out = brought_up("gamepad", "\n\n", fault)
    assert code == ends and "the robot on its stand, and the arm" in out and "learned" in out and "switch the Duck's computer off now" in out, out
    assert ("for_a_session.zip" in out) == bool(fault) and (brought_up.pc / "so-duck-record/gamepad/stage1/for_a_session.zip").exists() == bool(fault)


def on_the_duck(brought_up):
    """The program itself on the stand-in Duck, not only what a walk starts."""
    shutil.copytree(ROBOT / "soduck", brought_up.home / "so_duck/robot/soduck", dirs_exist_ok=True, ignore=shutil.ignore_patterns("__pycache__"))
    return stage.Progress(brought_up.home / "so_duck_record", stage.program_digest())


@pytest.mark.skipif(WINDOWS, reason="the stand-in Duck has no Python there")
@pytest.mark.parametrize("joint, asks", [("left_knee", ["horn"]), ("right_hip_yaw", ["arm", "body", "horn"]), ("wrist_flex", ["arm"]), ("shoulder_yaw", ["arm", "body"])])
def test_a_servo_prepared_anew_is_asked_about_before_the_next_walk(brought_up, joint, asks):
    """Nothing on the Duck knew of it: the walk went on with the old servo's zero."""
    progress = on_the_duck(brought_up)
    progress.data["passed"] = {str(n): {"digest": stage.program_digest(), "at": "2026-12-20 20:00:00"} for n in range(1, 6)}
    progress.save()
    write(brought_up.pc / "so-duck-record/prepared", f"{joint}\n{joint}\n")
    code, out = brought_up("walk", "\n\n")
    kept = json.loads((brought_up.home / "so_duck_record/stages.json").read_text())
    assert sorted(kept["asks"]) == asks and not (brought_up.pc / "so-duck-record/prepared").exists(), out


@pytest.mark.skipif(WINDOWS, reason="the stand-in Duck has no Python there")
def test_a_servo_that_the_duck_was_not_told_of_is_told_the_next_time(brought_up):
    write(brought_up.pc / "so-duck-record/prepared", "left_knee\n")            # the program on it is too old to know, or its card is full
    code, out = brought_up("walk", "\n\n")
    assert code == 1 and "could not be told which servos were prepared anew (left_knee" in out and not (brought_up.pi / "walked").exists(), out
    assert (brought_up.pc / "so-duck-record/prepared").read_text() == "left_knee\n"


@pytest.mark.skipif(WINDOWS, reason="the stand-in Duck has no Python there")
@pytest.mark.parametrize("passed, says", [('{"1": {"at": "x"}}', "the Duck's card is an older copy"), ("{}", None)])
def test_a_card_without_passes_does_not_wipe_what_this_pc_has_seen(brought_up, passed, says):
    kept = brought_up.pc / "so-duck-record/stages/stages.json"
    write(kept, '{"saved": 12, "steps": {}, "passed": %s}' % passed)
    code, out = brought_up("walk", "\n\n")
    assert (code == 1) == bool(says) and (not says or says in out), out


@pytest.mark.skipif(WINDOWS, reason="the stand-in Duck has no Python there")
def test_this_pcs_copy_that_cannot_be_read_gets_a_word_and_stops_nothing(brought_up):
    write(brought_up.pc / "so-duck-record/stages/stages.json", '{"saved": 1')
    write(brought_up.home / "so_duck_record/stages.json", '{"saved": 3}')
    code, out = brought_up("walk", "\n\n")
    assert code == 0 and "cannot be read" in out and json.loads((brought_up.pc / "so-duck-record/stages/stages.json").read_text()) == {"saved": 3}, out


@pytest.mark.parametrize("what", ["walk", "3", "inspected", "changed mount"])
def test_a_connection_that_drops_as_the_card_is_looked_at_is_not_a_card_that_is_fine(brought_up, what):
    """It read as: not an older copy."""
    write(brought_up.pc / "so-duck-record/stages/stages.json", '{"saved": 12}')
    write(brought_up.home / "so_duck_record/stages.json", '{"saved": 12}')
    ssh = brought_up.pi.parent / "bin" / "scp"
    write(ssh, SCP.replace("[[ ! -e $PI/down ]]", '[[ ${args[*]} != *stages_from_pc* ]]'))
    code, out = brought_up(what, "\n\n\n")
    assert code != 0 and "the connection to the Duck was lost" in out and not (brought_up.pi / "walked").exists(), out


@pytest.mark.parametrize("breaks", [255, 1])
def test_a_program_that_does_not_start_on_the_duck_does_not_take_the_place_of_the_old_one(brought_up, breaks):
    """No answer read as: no pass is lost."""
    write(brought_up.home / "so_duck/robot/soduck/stage.py", "the old one")
    write(brought_up.home / ".virtualenvs/open-duck-mini-runtime/bin/python", VENV.replace("    *undone_by_this*) ", f"    *undone_by_this*) exit {breaks};;\n    *undone_by_this*) "))
    code, out = brought_up("3", "\nn\n")
    assert code == 1 and ("the connection to the Duck was lost" if breaks == 255 else "the one that is on it stays") in out, out
    assert (brought_up.home / "so_duck/robot/soduck/stage.py").read_text() == "the old one"


@pytest.mark.parametrize("fault", ["superseded", "cut"])
def test_a_policy_copied_here_does_not_stand_in_the_way_of_the_next_one(desk, tmp_path, fault):
    """A copy that broke off half way, and the one from before the last git pull, were taken for the owner's own and went onto the Duck."""
    import hashlib
    shas = [hashlib.sha256(text.encode()).hexdigest() for text in ("the first policy", "the second policy")]
    for n, name in enumerate(("first", "second")):
        write(desk.pc / f"Downloads/{name}.onnx", f"the {name} policy")
        write(desk.pc / f"Downloads/{name}.contract.json", json.dumps({"policy_sha256": shas[n]}))
    (desk.pi / "walking").unlink()
    gate = {"SODUCK_GATE": as_bash_has_it(tmp_path / "walk_gate.json")}
    write(tmp_path / "walk_gate.json", json.dumps({"policy_sha256": shas[0]}))
    if fault == "cut":
        real = shutil.which("cp")
        write(tmp_path / "bin/cp", f'#!/bin/bash\n[[ $2 != */policy.onnx* ]] || {{ printf "the fir" > "$2"; exit 1; }}\nexec {real} "$@"\n')
        code, out = desk("3", "\nn\n", **gate)
        assert code == 1 and not (desk.pc / ".so-duck/policy.onnx").exists(), out
        (tmp_path / "bin/cp").unlink()
    code, out = desk("3", "\nn\n", **gate)
    assert code == 0 and (desk.home / "so_duck/policy.onnx").read_text() == "the first policy", out
    write(tmp_path / "walk_gate.json", json.dumps({"policy_sha256": shas[1]}))
    code, out = desk("3", "\nn\n", **gate)
    assert code == 0 and (desk.home / "so_duck/policy.onnx").read_text() == "the second policy", out
    # and one that the owner has put there meanwhile is not taken for the old copy
    write(tmp_path / "walk_gate.json", json.dumps({"policy_sha256": shas[0]}))
    write(desk.pc / ".so-duck/policy.onnx", "the owner's own")
    desk("3", "\nn\n", **gate)
    assert (desk.pc / ".so-duck/policy.onnx").read_text() == "the owner's own"


@pytest.mark.skipif(WINDOWS, reason="the stand-in Duck has no Python there")
def test_a_copy_that_breaks_off_leaves_this_pcs_passes_and_zeros_as_they_were(brought_up):
    """A full disk, or a connection lost between the two files: the newer passes stood beside the older zeros."""
    here = brought_up.pc / "so-duck-record/stages"
    write(here / "stages.json", '{"saved": 12}')
    write(here / "duck_config.json", '{"joints_offsets": {"left_knee": 0.12}}')
    write(brought_up.home / "so_duck_record/stages.json", '{"saved": 13}')
    (brought_up.home / "duck_config.json").unlink()
    code, out = brought_up("walk", "\n\n")
    assert json.loads((here / "stages.json").read_text()) == {"saved": 12} and "0.12" in (here / "duck_config.json").read_text(), out
    assert (here / "not_fetched").exists() and not list(here.glob("new.*")), out


@pytest.mark.parametrize("what", ["walk", "inspected", "changed mount", "gamepad"])
def test_a_command_that_ends_before_its_end_says_so(brought_up, what):
    """It ended without a word, as a finished one does."""
    write(brought_up.home / "so_duck/robot/soduck/stage_pi.py", "")
    write(brought_up.pi / "bin" / "bash", '#!/bin/bash\n[[ $* == -s ]] || exec /bin/bash "$@"\nscript=$(/bin/cat)\n[[ $script != *"stages() {"* ]] || exit 1\nexec /bin/bash -s <<<"$script"\n')
    code, out = brought_up(what, "\n\n\n")
    assert code != 0 and "STOP: the command did not get to its end" in out, out


@pytest.mark.skipif(WINDOWS, reason="the stand-in Duck has no Python there")
@pytest.mark.parametrize("what, half", [("1", ""), ("3", ""), ("4", ""), ("3", "contract")])
def test_after_a_repair_too_the_duck_keeps_its_own_policy_until_the_new_one_is_here(brought_up, tmp_path, what, half):
    """A repair takes the passes back that the question goes by: nothing was asked, stage 3 stopped at every try, and stage 1 threw the Duck's only policy away. A reviewer found it."""
    import hashlib
    shas = [hashlib.sha256(text).hexdigest() for text in (b"the first policy", b"the second policy")]
    write(tmp_path / "walk_gate.json", json.dumps({"policy_sha256": shas[1]}))
    write(brought_up.pc / ".so-duck/policy.onnx", "the first policy")
    write(brought_up.pc / ".so-duck/policy.found", shas[0] + "\n")
    if half:                                             # its contract is still to come
        write(brought_up.pc / "Downloads/new.onnx", "the second policy")
    shutil.copytree(ROBOT / "soduck", brought_up.home / "so_duck/robot/soduck", dirs_exist_ok=True, ignore=shutil.ignore_patterns("__pycache__"))
    code, out = brought_up(what, "\n\nn\nn\nn\n", SODUCK_GATE=as_bash_has_it(tmp_path / "walk_gate.json"))
    assert code == 0 and "It goes on with the program and the policy that are on the Duck." in out, out
    assert (brought_up.home / "so_duck/policy.onnx").read_text() == "as stage 5 passed with it" and not (brought_up.home / "so_duck.new").exists()


@pytest.mark.parametrize("on_pc", ["nothing", "the policy alone", "another policy"])
def test_stage_1_from_a_new_pc_leaves_the_duck_its_policy_and_its_contract(brought_up, tmp_path, on_pc):
    """The Duck's can be the only copy: the PC that had the other is gone. Stage 1 deleted it without a word. A reader found it."""
    import hashlib
    theirs = "another" if on_pc == "another policy" else "as stage 5 passed with it"
    write(tmp_path / "walk_gate.json", json.dumps({"policy_sha256": hashlib.sha256(theirs.encode()).hexdigest()}))
    write(brought_up.home / "so_duck/policy.contract.json", "its contract")
    write(brought_up.home / "so_duck/policy.cleared.json", "what cleared it then")
    if on_pc != "nothing":
        write(brought_up.pc / "w.onnx", theirs)
    code, out = brought_up("1", "\n" * 12, SODUCK_GATE=as_bash_has_it(tmp_path / "walk_gate.json"))
    assert (brought_up.home / "so_duck/robot/soduck/stage.py").exists() and not (brought_up.home / "so_duck.old").exists(), out
    assert (brought_up.home / "so_duck/policy.onnx").read_text() == theirs
    assert (brought_up.home / "so_duck/policy.contract.json").exists() == (on_pc != "another policy")              # not the old one's contract beside a new policy
    assert (brought_up.home / "so_duck/policy.cleared.json").exists() == (on_pc == "nothing")                       # beside a newer clearance policy.py would not choose, and stage 5 would stop for good


@pytest.mark.parametrize("settled", [True, False])
def test_a_walk_asks_what_is_open_and_goes_on_if_nothing_was_changed(brought_up, settled):
    write(brought_up.pi / "open", "")
    write(brought_up.home / ".virtualenvs/open-duck-mini-runtime/bin/python", VENV.replace("case $* in\n", """case $* in
    *not_brought_up*) if [[ -e $PI/open ]]; then echo "bash robot/stage.sh walk asks, and says which"; else """ + ("" if settled else 'echo "stage 3 has not passed";') + """ :; fi;;
    *"-m soduck asked"*) echo "a question"; rm "$PI/open"; echo '{"saved": 7}' > ~/so_duck_record/stages.json;;
""", 1))
    code, out = brought_up("walk", "\n\n")
    assert "a question" in out and (brought_up.pi / "walked").exists() == settled and (code == 0) == settled, out
    assert settled or "STOP: not walking: stage 3 has not passed" in out
    assert json.loads((brought_up.pc / "so-duck-record/stages/stages.json").read_text())["saved"] == 7       # stage 2 goes by this copy, with the Duck switched off


@pytest.mark.skipif(WINDOWS, reason="the stand-in Duck has no Python there")
@pytest.mark.parametrize("answer", ["n", "y"])
def test_a_newer_version_whose_policy_is_not_here_yet_leaves_the_duck_its_own(brought_up, tmp_path, answer):
    """The page says that n keeps what is on the Duck. The command stopped before it asked: a robot that only needed new cells stood still until the files came."""
    import hashlib
    shas = [hashlib.sha256(text).hexdigest() for text in (b"the first policy", b"the second policy")]
    write(tmp_path / "walk_gate.json", json.dumps({"policy_sha256": shas[1]}))
    write(brought_up.pc / ".so-duck/policy.onnx", "the first policy")
    write(brought_up.pc / ".so-duck/policy.found", shas[0] + "\n")
    write(brought_up.home / "so_duck/robot/soduck/stage.py", "")
    write(brought_up.home / ".virtualenvs/open-duck-mini-runtime/bin/python", VENV)
    for _ in range(2):                                   # and at the second try too
        code, out = brought_up("3", f"\n{answer}\nn\n", "other-program", SODUCK_GATE=as_bash_has_it(tmp_path / "walk_gate.json"))
        assert "the Duck can go on with its own" in out, out
        if answer == "n":
            assert code == 0 and "It goes on with those on the Duck" in out and "--policy" in (brought_up.pi / "asked").read_text(), out
        else:
            assert code == 1 and "STOP: the walking policy's file is not on this PC" in out and "answer n" in out, out
        assert (brought_up.home / "so_duck/policy.onnx").read_text() == "as stage 5 passed with it"


@pytest.mark.skipif(WINDOWS, reason="the stand-in Duck has no Python there")
def test_the_policy_saved_while_the_command_waits_is_found(brought_up, tmp_path):
    """It said what was missing, the file was put there, and after the Enter it stopped for want of it."""
    import hashlib
    shas = [hashlib.sha256(text).hexdigest() for text in (b"the first policy", b"the second policy")]
    write(tmp_path / "walk_gate.json", json.dumps({"policy_sha256": shas[1]}))
    write(brought_up.pc / ".so-duck/policy.onnx", "the first policy")
    write(brought_up.pc / ".so-duck/policy.found", shas[0] + "\n")
    write(brought_up.home / "so_duck/robot/soduck/stage.py", "")
    write(brought_up.home / ".virtualenvs/open-duck-mini-runtime/bin/python", VENV)
    contract = json.dumps({"policy_sha256": shas[1]})
    write(brought_up.pi / "bin" / "touch", f"""#!/bin/bash
printf 'the second policy' > '{as_bash_has_it(brought_up.pc)}/new.onnx'; printf '%s' '{contract}' > '{as_bash_has_it(brought_up.pc)}/new.contract.json'
exec /bin/touch "$@"
""")
    code, out = brought_up("3", "\ny\nn\n", "other-program", SODUCK_GATE=as_bash_has_it(tmp_path / "walk_gate.json"))
    assert "not on this PC" in out and "STOP" not in out and code == 0, out
    assert (brought_up.home / "so_duck/policy.onnx").read_text() == "the second policy"


@pytest.mark.skipif(WINDOWS, reason="the stand-in Duck has no Python there")
def test_stage_1_on_a_new_card_waits_for_no_policy(desk, tmp_path):
    """Stage 1 does without it. With a newer version pulled and a card written anew it stopped for want of the file."""
    import hashlib
    shas = [hashlib.sha256(text).hexdigest() for text in (b"the first policy", b"the second policy")]
    write(tmp_path / "walk_gate.json", json.dumps({"policy_sha256": shas[1]}))
    write(desk.pc / ".so-duck/policy.onnx", "the first policy")
    write(desk.pc / ".so-duck/policy.found", shas[0] + "\n")
    write(desk.home / ".virtualenvs/open-duck-mini-runtime/bin/python", VENV)
    code, out = desk("1", "\n" * 12, SODUCK_GATE=as_bash_has_it(tmp_path / "walk_gate.json"))
    assert "note: the walking policy's file is not on this PC" in out and "STOP: the walking policy" not in out, out
    assert (desk.pi / "asked").exists() and "--policy" not in (desk.pi / "asked").read_text(), out


def test_a_walk_takes_stage_2s_findings_to_the_duck(brought_up):
    write(brought_up.pc / "so-duck-record/arm/stage2/for_the_duck.json", '{"passed": null}')
    code, out = brought_up("walk", "\n\n\n")
    assert code == 0 and json.loads((brought_up.home / "so_duck_record/stage2/for_the_duck.json").read_text()) == {"passed": None}, out


@pytest.mark.skipif(WINDOWS, reason="the stand-in Duck has no Python there")
@pytest.mark.parametrize("theirs", [0.02, 0.05])
def test_the_zeros_come_back_onto_an_older_card_with_passes_too(desk, theirs):
    """0.05: a copy of the owner's own, made later than the first one, when some zeros were set."""
    write(desk.pc / "so-duck-record/stages/stages.json", '{"saved": 9}')
    write(desk.pc / "so-duck-record/stages/duck_config.json", json.dumps({"joints_offsets": {"left_knee": 0.12}}))
    card = json.dumps({"joints_offsets": {"left_knee": 0.02}})
    write(desk.home / "duck_config.json", card.replace("0.02", str(theirs)))
    write(desk.pc / "so-duck-record/stages/duck_config_of_the_card.json", card)
    write(desk.home / "so_duck_record/stages.json", '{"saved": 5}')
    code, out = desk("1", "\n\nn\n")
    assert code == 0 and "the zeros of left_knee, stored since, are put back" in out and "the passes on it are put aside" in out, out
    assert len(list((desk.home / "so_duck_record").glob("stages_of_an_older_card_*.json"))) == 1 and not (desk.home / "so_duck_sitting/older_card").exists()
    assert json.loads((desk.home / "duck_config.json").read_text())["joints_offsets"]["left_knee"] == 0.12


@pytest.mark.skipif(WINDOWS, reason="the stand-in Duck has no Python there")
def test_stage_1_on_a_new_card_keeps_its_steps_when_the_connection_was_lost(desk):
    """Its count began at 1 while the PC had seen 80: after a lost connection the new card looked like an old copy, and the steps were gone."""
    write(desk.pc / "so-duck-record/stages/stages.json", '{"saved": 80, "unmended": true, "look": true, "floor": 5}')
    code, out = desk("1", "\n\nn\n")
    own = desk.home / "so_duck_record/stages.json"
    assert code == 0 and json.loads(own.read_text())["saved"] >= 80 and "older copy" not in out, out
    kept = json.loads(own.read_text())
    assert kept["unmended"] and kept["look"] and kept["floor"] == 5                     # what an inspection found is in the robot, not on its card. So is a fall: the power cut in it can have damaged the card
    kept = stage.Progress(own.parent, stage.program_digest())
    kept.save()
    assert json.loads(own.read_text())["saved"] == 81
    write(own, '{"saved": 8')                                                           # damaged
    code, out = desk("1", "\n\nn\n")
    assert json.loads(own.read_text())["saved"] >= 80 and "older copy" not in out, out
    write(desk.pc / "so-duck-record/stages/stages.json", '{"saved": 80}')               # what the lost connection leaves here
    write(own, '{"saved": 83, "steps": {"1": {"done": ["a"]}}}')
    code, out = desk("1", "\n\nn\n")
    assert "older copy" not in out and json.loads(own.read_text())["steps"], out


@pytest.mark.skipif(WINDOWS, reason="the stand-in Duck has no Python there")
def test_the_zero_of_a_new_leg_servo_outlives_the_ducks_card(desk):
    write(desk.pc / "so-duck-record/stages/stages.json", "{}")
    write(desk.pc / "so-duck-record/stages/duck_config.json", json.dumps({"joints_offsets": {"left_knee": 0.12, "right_knee": 0.03}, "arm_signs": {}}))
    card = json.dumps({"joints_offsets": {"left_knee": 0.02, "right_knee": 0.03}, "start_paused": False})
    write(desk.home / "duck_config.json", card)
    write(desk.pc / "so-duck-record/stages/duck_config_of_the_card.json", card)
    code, out = desk("1", "\n\nn\n")
    assert code == 0 and "the zeros of left_knee, stored since, are put back" in out, out
    assert json.loads((desk.home / "duck_config.json").read_text()) == {"joints_offsets": {"left_knee": 0.12, "right_knee": 0.03}, "start_paused": False}
    write(desk.home / "duck_config.json", json.dumps({"joints_offsets": {"left_knee": 0.02}}))              # the same card, a stage taken on it: its own count
    code, out = desk("1", "\n\nn\n")
    assert code == 0 and "put back" not in out, out


@pytest.mark.parametrize("same", [True, False])
def test_a_card_that_nobody_has_a_copy_of_keeps_its_zeros_and_so_does_this_pc(desk, same):
    """Without the first stage 1's copy of the card nobody can say which zeros are the newer ones: neither is lost, and it is said."""
    here = desk.pc / "so-duck-record/stages"
    write(here / "stages.json", "{}")
    write(here / "duck_config.json", ours := json.dumps({"joints_offsets": {"left_knee": 0.12}}))
    write(desk.home / "duck_config.json", ours if same else json.dumps({"joints_offsets": {"left_knee": 0.02}}))
    code, out = desk("1", "\n\nn\n")
    aside = here / "duck_config_before_this_card.json"
    assert code == 0 and ("is not the one this PC last saw" in out) != same and aside.exists() != same and (same or aside.read_text() == ours), out
    assert json.loads((desk.home / "duck_config.json").read_text())["joints_offsets"] == {"left_knee": 0.12 if same else 0.02}


def test_a_link_lost_in_the_look_at_the_card_is_no_older_card(brought_up):
    write(brought_up.pc / "so-duck-record/stages/stages.json", '{"saved": 5}')
    write(brought_up.pi / "bin/python3", """#!/bin/bash
said=$(/bin/cat); [[ $said != *stages_from_pc.json* ]] || exit 255
exec """ + as_bash_has_it(sys.executable) + ' "$@" <<<"$said"\n')
    code, out = brought_up("walk", "\n\n")
    assert code == 1 and "the connection to the Duck was lost" in out and "older copy" not in out and not (brought_up.pi / "walked").exists(), out


@pytest.mark.skipif(WINDOWS, reason="the stand-in Duck has no Python there")
def test_a_zero_set_on_the_duck_since_is_not_overwritten(desk):
    """The record folder on the Duck was cleared, and no card was written: its own zeros are the newer ones."""
    here = desk.pc / "so-duck-record/stages"
    write(desk.home / "duck_config.json", json.dumps({"joints_offsets": {"left_knee": 0.02}}))
    code, out = desk("1", "\n\nn\n")
    assert code == 0 and json.loads((here / "duck_config_of_the_card.json").read_text())["joints_offsets"] == {"left_knee": 0.02}, out
    (desk.home / "so_duck_record/stages.json").unlink()
    write(desk.home / "duck_config.json", json.dumps({"joints_offsets": {"left_knee": 0.12}}))
    code, out = desk("1", "\n\nn\n")
    assert code == 0 and "They stay as they are" in out, out
    assert json.loads((desk.home / "duck_config.json").read_text())["joints_offsets"] == {"left_knee": 0.12}
