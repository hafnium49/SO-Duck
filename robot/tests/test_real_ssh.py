"""The stage command over the real ssh and scp, to an sshd of this test's own: one per call, behind a pipe. Nothing listens on the network, no
login of this computer is used or changed, and each command goes into the made-up Duck's home folder alone (test_stage_command.py's stand-in)."""
import getpass
import json
import os
import re
import select
import shutil
import signal
import subprocess
import sys
import time
import types
from pathlib import Path

import pytest

pty = pytest.importorskip("pty", reason="no pseudo-terminals here (Windows)")

from test_stage_command import BASH, ROBOT, VENV, desk, write  # noqa: E402, F401  (desk is a fixture)

SSHD, SFTP = "/usr/sbin/sshd", next((p for p in ("/usr/lib/openssh/sftp-server", "/usr/libexec/openssh/sftp-server") if os.path.exists(p)), "")
pytestmark = pytest.mark.skipif(not (BASH and shutil.which("ssh") and shutil.which("scp") and os.access(SSHD, os.X_OK) and SFTP and Path("/proc/self/stat").exists()),
                                reason="needs OpenSSH's own ssh, scp and sshd, and /proc")

# What stands before the real one: the Duck's made-up name and its way in. Its options come first, so they count.
FRONT = """#!/bin/bash
args=()
for a in "$@"; do args+=("${{a/#test@/{user}@}}"); done
printf '%s' "$FAULT" > "$PI/fault"
way="{sshd} -i -f {folder}/sshd_config"
[[ "$*" != *@old* && ! -e $PI/down ]] || way=/bin/false
exec {real} -F none -o ProxyCommand="$way" -o UserKnownHostsFile={folder}/known -o GlobalKnownHostsFile=/dev/null \\
    -o StrictHostKeyChecking=accept-new -o IdentitiesOnly=yes -o IdentityAgent=none -i {folder}/key "${{args[@]}}"
"""
FORCED = """#!/bin/bash
export PI={pi} HOME={pi}/home PATH={pi}/bin:{python}:$PATH FAULT=$(cat {pi}/fault) SODUCK_BOOT_WATCH=1 SODUCK_BOOT_WAIT=1
cd "$HOME"
case $SSH_ORIGINAL_COMMAND in *sftp*) exec {sftp} -d "$HOME";; esac
exec bash -c "$SSH_ORIGINAL_COMMAND"
"""


@pytest.fixture
def real(desk, tmp_path):  # noqa: F811
    folder = tmp_path / "ssh"
    folder.mkdir(mode=0o700)
    for name in ("host", "key"):
        subprocess.run(["ssh-keygen", "-q", "-t", "ed25519", "-N", "", "-C", "a test", "-f", folder / name], check=True)
    write(folder / "forced", FORCED.format(pi=desk.pi, sftp=SFTP, python=Path(sys.executable).parent))
    (folder / "sshd_config").write_text(f"""HostKey {folder}/host
AuthorizedKeysFile {folder}/key.pub
ForceCommand {folder}/forced
Subsystem sftp internal-sftp
StrictModes no
UsePAM no
PasswordAuthentication no
KbdInteractiveAuthentication no
PermitRootLogin prohibit-password
PidFile none
LogLevel QUIET
""")
    for name in ("ssh", "scp"):
        write(tmp_path / "bin" / name, FRONT.format(user=getpass.getuser(), sshd=SSHD, folder=folder, real=shutil.which(name)))
    tried = subprocess.run([tmp_path / "bin" / "ssh", "test@pi", "echo $HOME"], capture_output=True, text=True, env=os.environ | {"PI": str(desk.pi), "FAULT": ""}, timeout=30)
    if tried.stdout.strip() != str(desk.home):
        pytest.skip(f"no sshd of this user's own runs here: {tried.stderr.strip()[-200:]}")
    return desk


def test_stage_1_over_the_real_ssh(real):
    code, out = real("1", "\nmy phone's\nhot spot 1\nn\n")
    assert code == 0, out
    record = real.pc / "so-duck-record/stages"
    assert (record / "stage1/reading.json").exists() and (record / "stage1/so_duck_capture.json").exists()
    copies = list((real.pc / "so-duck-record").glob("card-*/sd_card.img.gz"))
    assert len(copies) == 1 and subprocess.run(["gzip", "-t", copies[0]]).returncode == 0        # a binary stream through ssh, unchanged
    added = (real.pi / "added").read_text().splitlines()
    assert "my phone's" in added and "hot spot 1" in added
    code, out = real("1", "\n\n")                              # and once more
    assert code == 0, out


# ------------------------------------------------------------------ typed at a terminal, as the owner does
WAITS = """import json, sys, time
from soduck import cli, stage
def wait(rig, sheet):
    rig.say("the step waits here")
    for n in range(300):
        time.sleep(0.2)
        print("still", n, flush=True)
cli.stage_steps = lambda n: (stage.Step("wait", "Waiting", wait),)
(__import__("pathlib").Path.home() / "so_duck_record/stages.json").write_text(json.dumps({"steps": {}, "passed": {"3": {"at": "x", "digest": stage.program_digest()}}}))
sys.exit(cli.main(sys.argv[2:]))
"""


class Terminal:
    """stage.sh in a terminal of its own, whose window can be closed."""

    def __init__(self, command, env):
        self.command, self.env = command, env
        self.pid, self.fd = pty.fork()
        if not self.pid:
            for number in (signal.SIGHUP, signal.SIGINT, signal.SIGQUIT):         # a suite run with nohup or & hands them down ignored
                signal.signal(number, signal.SIG_DFL)
            os.execvpe(command[0], command, env)
        self.text = ""

    def until(self, words, seconds=40.0):
        """Reads on until it says so. Returns the match."""
        end, seen = time.monotonic() + seconds, len(self.text)
        while not (found := re.search(words, self.text[seen:])):
            assert time.monotonic() < end, (words, self.text[-1500:])
            if select.select([self.fd], [], [], 0.1)[0]:
                try:
                    self.text += os.read(self.fd, 65536).decode(errors="replace").replace("\r\n", "\n")
                except OSError:                                          # the program has ended
                    assert re.search(words, self.text[seen:]), (words, self.text[-1500:])
        return found

    def type(self, text):
        os.write(self.fd, text.encode())

    def ended(self, seconds=20.0):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            done, status = os.waitpid(self.pid, os.WNOHANG)
            if done:
                self.pid = 0
                return os.waitstatus_to_exitcode(status)
            time.sleep(0.05)
        raise AssertionError(f"it runs on: {self.text[-800:]}")


@pytest.fixture
def window(real, monkeypatch):
    """Stage 4 at its terminal, in the middle of a step on the Duck."""
    (real.pi / "walking").unlink()
    write(real.pc / ".so-duck/policy.onnx", "the cleared policy")
    (real.home / "so_duck_record").mkdir()
    (real.home / "waits.py").write_text(WAITS)
    words = f"""case $* in *"-m soduck stage"*) shift 2; exec {sys.executable} -u -c "$(cat ~/waits.py)" "$@";;"""
    write(real.home / ".virtualenvs/open-duck-mini-runtime/bin/python", VENV.replace("case $* in", words, 1))
    asked = {}
    with monkeypatch.context() as patch:                                 # the desk's own environment, without its run
        patch.setattr(subprocess, "run", lambda *args, **more: asked.update(more) or types.SimpleNamespace(returncode=0, stdout=b"", stderr=b""))
        real("4")
    terminal = Terminal([BASH, str(ROBOT / "stage.sh"), "4"], asked["env"] | {"TERM": "xterm"})
    try:
        terminal.until("Then press Enter")
        terminal.type("\n")
        terminal.until("the step waits here")
        yield terminal, real
    finally:
        if terminal.pid:
            os.kill(terminal.pid, signal.SIGKILL)
            os.waitpid(terminal.pid, 0)


def test_ctrl_c_reaches_the_program_on_the_duck_and_its_results_come_back(window):
    terminal, desk = window  # noqa: F811
    terminal.type("\x13")                                                 # Ctrl-S would hold up what it prints, and so the loop that holds the robot up
    count = int(terminal.until(r"still (\d+)\b")[1])
    terminal.until(f"still {count + 12}\\b")
    terminal.type("\x03")
    terminal.until("STOP: .*ended by hand")
    terminal.until("switch the Duck.s computer off now.*Type y or n")
    terminal.type("\n")                                                  # an Enter alone is no answer
    terminal.until("switch the Duck.s computer off now.*Type y or n")
    terminal.type("n\n")
    assert terminal.ended() == 1
    assert list((desk.pc / "so-duck-record/stages/stage4").glob("stage4_*.json"))
    write(desk.home / "waits.py", "print('the next one')")                # and the same command again, to its end
    again = Terminal(terminal.command, terminal.env)
    again.until("Then press Enter")
    again.type("\n")
    again.until("switch the Duck.s computer off now")
    again.type("y\n")
    again.until("Switch the power off now")
    assert again.ended() == 0 and (desk.pi / "down").exists()


def record_on_the_duck(desk, seconds=15.0):  # noqa: F811
    """What the stage wrote as it ended there, with nobody listening any more."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        for path in (desk.home / "so_duck_record/stage4").glob("stage4_*.json"):
            found = json.loads(path.read_text())
            if found.get("verdict"):
                return found
        time.sleep(0.1)
    raise AssertionError("the stage on the Duck runs on")


def far_ends(pid):
    """The sshd processes that a process of this PC's side has started, as its link's other end. By the program's name: since OpenSSH 9.8 they call themselves sshd-session."""
    parents = {}
    for p in Path("/proc").iterdir():
        if p.name.isdigit():
            try:
                name, rest = (p / "stat").read_text().split("(", 1)[1].rsplit(")", 1)
                parents[int(p.name)] = int(rest.split()[1]), name
            except OSError:
                pass
    mine = {pid}
    for _ in range(9):
        mine |= {child for child, (parent, _) in parents.items() if parent in mine}
    return [child for child in mine if child in parents and parents[child][1].startswith("sshd")]


def test_a_link_that_goes_silent_is_noticed_and_the_next_command_ends_what_ran_on(window):
    """As when the Wi-Fi is gone: nothing is closed, and the Duck's side knows nothing of it. The program there runs on, holding the arm."""
    terminal, desk = window  # noqa: F811
    behind = far_ends(terminal.pid)
    assert behind
    for pid in behind:
        os.kill(pid, signal.SIGSTOP)
    try:
        terminal.until("(?s)STOP: the connection to the Duck was lost.*press the stop", 45.0)
        assert not list((desk.home / "so_duck_record/stage4").glob("stage4_*.json"))
        assert terminal.ended() == 1
        write(desk.home / "waits.py", "print('the next one')")
        code, out = desk("4", "\nn\n")
        assert "ending what still ran on the Duck" in out and "the next one" in out and code == 0, out
        assert record_on_the_duck(desk)["what"] == "ended by hand"
    finally:
        for pid in behind:
            os.kill(pid, signal.SIGCONT)


def test_a_window_that_is_closed_ends_the_program_on_the_duck(window):
    terminal, desk = window  # noqa: F811
    os.close(terminal.fd)
    assert record_on_the_duck(desk)["what"] == "ended by hand"
    assert terminal.ended() != 0
