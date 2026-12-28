"""Run here what the workflows in .github/workflows run on GitHub, so that nothing waits on hosted CI.

    python scripts/run_checks.py                  # the quick ones: everything but the CAD and mesh workflows, about 50 minutes
    python scripts/run_checks.py --all            # all of them; the hollow one alone takes about 30 minutes
    python scripts/run_checks.py robot checks     # these workflows
    python scripts/run_checks.py --list           # the commands, nothing run
    python scripts/run_checks.py --read           # only whether the workflows' Python versions can read every program, a few seconds
    python scripts/run_checks.py --pythons        # once on a computer: an environment for each, from a Python of its version that is installed here (--all, or names, as above)

The commands are read from the workflow files themselves, so there is no second list to keep. Package installs are left
out and named: what a check then lacks shows as its failure. The end says what passed, failed and was not run, for the
pull request, and for a workflow left out which of the changed files it may read. As root, the stand-in test of the sitting is run as the user `nobody`, since root can read every file.
"""
from pathlib import Path
import hashlib, os, re, shlex, shutil, subprocess, sys, tempfile, time

ROOT = Path(__file__).resolve().parents[1]
FLOWS = ROOT / ".github" / "workflows"
LONG = {"hollow", "coverage", "crosswise", "centered-stow", "stock"}     # need the CAD and mesh packages
INSTALL = re.compile(r"^python -m pip install\b[^\n;&|]*$")
AS_USER = "test_sitting.sh"
HERE = "%d.%d" % sys.version_info[:2]
KEPT = Path(os.path.expanduser("~")) / ".cache" / "so-duck-pythons"
READY = "so-duck-ready"
NO_FULL_PASS = "Some ran with another Python, or with other packages,"
READS = """import sys
for name in filter(None, sys.stdin.read().split(chr(0))):
    try:
        with open(name, 'rb') as stream:
            compile(stream.read(), name, 'exec', dont_inherit=True)
    except (SyntaxError, ValueError) as error:
        print(f"{name}:{getattr(error, 'lineno', 0)}: {error}")
"""
GENERATED = {"docs/STUDY_INVENTORY.json", "docs/SHA256SUMS.txt"}         # change with every commit; restore_assets.py, which reads the first, runs in `study-integrity`


def read(path):
    """The commands of one workflow, in order: [(command, its env)]. Only the shapes these files use; test_run_checks.py holds
    it to every `run:` line there is."""
    lines, steps, shared, n = path.read_text(encoding="utf-8").splitlines(), [], {}, 0
    while n < len(lines):
        line = lines[n]
        n += 1
        if m := re.match(r"^(\s*)(- )?run:\s*(.*)$", line):
            depth, text = len(m[1]) + len(m[2] or ""), m[3]
            if text in ("|", "|-", ">", ">-"):
                block = []
                while n < len(lines) and (not lines[n].strip() or len(lines[n]) - len(lines[n].lstrip()) > depth):
                    block.append(lines[n])
                    n += 1
                margin = min(len(b) - len(b.lstrip()) for b in block if b.strip())
                text = "\n".join(b[margin:] for b in block).strip()
            steps.append((text, {}))
        elif m := re.match(r"^(\s*)env:\s*$", line):
            depth, found = len(m[1]), {}
            while n < len(lines) and len(lines[n]) - len(lines[n].lstrip()) > depth:
                name, value = lines[n].strip().split(":", 1)
                found[name] = value.strip().strip("'\"").replace("${{ runner.temp }}", "$RUNNER_TEMP")
                n += 1
            (steps[-1][1] if steps else shared).update(found)            # before the first step it is the job's
    return [(text, {**shared, **own}) for text, own in steps]


def flows():
    return {p.stem: read(p) for p in sorted(FLOWS.glob("*.yml"))}


def version(name):
    """The Python that a workflow asks for, as "3.11", or None."""
    found = re.search(r"^\s*python-version:\s*['\"]?(\d+\.\d+)['\"]?\s*$", (FLOWS / f"{name}.yml").read_text(encoding="utf-8"), re.M)
    return found and found[1]


def answers(python, wanted):
    """Whether this command starts a Python of that version."""
    try:
        done = subprocess.run([*([python] if isinstance(python, str) else python), "-c", "import sys; print('%d.%d' % sys.version_info[:2])"],
                              stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=60)
    except (OSError, subprocess.SubprocessError):
        return False
    return done.returncode == 0 and done.stdout.strip() == wanted


def installs(name):
    return [text for text, _ in read(FLOWS / f"{name}.yml") if INSTALL.match(text)]


def kept(name):
    """Where --pythons puts the Python of this workflow: one for each version and list of packages, since `stock` pins another MuJoCo than `hollow`,
    and a package that a workflow forgot to install is not to come from another one. In the user's folder, so that every clone and the trial merges find it."""
    lists = [(ROOT / file).read_text(encoding="utf-8") for text in installs(name) for file in re.findall(r"-r\s+(\S+)", text)]
    return KEPT / f"{version(name)}-{hashlib.sha256(repr((installs(name), lists)).encode()).hexdigest()[:12]}"


def inside(folder):
    return str(folder / ("Scripts/python.exe" if os.name == "nt" else "bin/python"))


def python_for(name):
    """(the Python that runs a workflow's commands, what to say of it beside a result: "" if it is the workflow's own)."""
    wanted = version(name)
    if wanted and (kept(name) / READY).exists() and answers(inside(kept(name)), wanted):
        return inside(kept(name)), ""
    if wanted is None:
        return sys.executable, ""
    if wanted != HERE:
        return sys.executable, f" with Python {HERE}, not {wanted}"
    return sys.executable, " with this Python's own packages" if installs(name) else ""     # a package that the workflow forgets would be missed


def found(wanted, but=None):
    """A bare Python of that version as a command, or None."""
    for command in ([sys.executable], [f"python{wanted}"], ["py", f"-{wanted}"], *([inside(p)] for p in sorted(KEPT.glob(f"{wanted}-*")) if p != but)):
        if answers(command, wanted):
            return command
    return None


def reads_as(wanted):
    """What that Python cannot even read among this repository's programs: [] if all is well, None without one here. It needs nothing installed.
    Two lines that only 3.12 and later read once landed so, since the checks ran here with 3.13 alone (2026-12-28)."""
    python = found(wanted)
    if python is None:
        return None
    try:
        listed = subprocess.run(["git", "-c", "core.quotepath=false", "ls-files", "-z", "--cached", "--others", "--exclude-standard", "*.py"], cwd=ROOT, capture_output=True, text=True, encoding="utf-8").stdout
    except OSError:
        listed = ""
    files = [f for f in listed.split("\0") if f and (ROOT / f).is_file()] or [str(p.relative_to(ROOT)) for p in sorted(ROOT.rglob("*.py"))]
    if not files:
        return ["no program found to read"]
    done = subprocess.run([*python, "-c", READS], cwd=ROOT, input="\0".join(files), capture_output=True, text=True, encoding="utf-8", env={**os.environ, "PYTHONUTF8": "1"})
    return done.stdout.splitlines() if done.returncode == 0 else [f"Python {wanted} ended: {done.stderr.strip()[-300:]}"]


def make_pythons(names, say=print):
    """Make the workflows' Python versions that are not here, each with what its workflow installs, from that workflow's own lines."""
    missing = False
    for name in names:
        if elsewhere(name) or not version(name):
            continue
        folder, base = kept(name), found(version(name), but=kept(name))
        if (folder / READY).exists() and answers(inside(folder), version(name)):
            say(f"{name}: Python {version(name)} is there")
        elif base is None:
            missing = True
            say(f"{name}: no Python {version(name)} on this computer. Install it first, from python.org or the system's packages, then this again")
        else:
            subprocess.run([*base, "-m", "venv", "--clear", str(folder)], check=True)
            for text in installs(name):
                subprocess.run([inside(folder), *shlex.split(text)[1:]], cwd=ROOT, check=True)
            (folder / READY).touch()                    # the last thing: one that was interrupted is made again
            say(f"{name}: Python {version(name)} is in {folder}")
    return int(missing)


def elsewhere(name):
    """A workflow for Windows runs on Windows only."""
    return os.name != "nt" and re.search(r"^\s*runs-on:\s*windows", (FLOWS / f"{name}.yml").read_text(encoding="utf-8"), re.M) is not None


def changed():
    """The files that differ from where this branch left origin/main, those not committed included. None if that cannot be told."""
    def git(*args):
        return subprocess.run(["git", "-c", "core.quotepath=false", *args], cwd=ROOT, capture_output=True, text=True, encoding="utf-8")
    base, new = git("merge-base", "origin/main", "HEAD"), git("ls-files", "--others", "--exclude-standard")
    if base.returncode or new.returncode:
        return None
    return sorted({*git("diff", "--name-only", base.stdout.strip()).stdout.splitlines(), *new.stdout.splitlines()})


def reads(name, files):
    """Which of these files a workflow may read: those in the folders its commands run, and those that the code there names or
    imports. By name only, so it says too many rather than too few."""
    folders, code = set(), set()
    for text, _ in read(FLOWS / f"{name}.yml"):
        for word in re.findall(r"[\w.-]+(?:/[\w.-]+)+", text):
            path = ROOT / word
            if path.is_file() and path.parent == ROOT / "scripts":
                code.add(path)                          # one tool of many, not all of them
            elif path.exists():
                folders.add(path if path.is_dir() else path.parent)
    for folder in folders:
        code.update(folder.rglob("*.py"))
    source = "\n".join(p.read_text(encoding="utf-8", errors="replace") for p in sorted(code))
    found = []
    for file in sorted(set(files) - GENERATED):
        path = ROOT / file
        named = re.search(rf"[\"'/]{re.escape(path.name)}[\"']", source)
        imported = path.suffix == ".py" and re.search(rf"^\s*(?:import|from)\s[^\n#]*\b{re.escape(path.stem)}\b", source, re.M)
        if path in code or folders & set(path.parents) or named or imported or path == FLOWS / f"{name}.yml":
            found.append(file)
    return found


def command(text):
    """How to start it: through bash, with pipefail besides what GitHub sets, and for the sitting's test as an ordinary user."""
    start = [shutil.which("bash") or "bash", "-eo", "pipefail", "-c", text]
    if AS_USER in text and hasattr(os, "geteuid") and os.geteuid() == 0:
        if not shutil.which("setpriv"):
            return None
        return ["setpriv", "--reuid=65534", "--regid=65534", "--clear-groups", *start]
    return start


def readings(names, say=print):
    """Whether each Python version that these workflows name reads every program, as results of run()."""
    results = []
    for wanted in sorted({v for v in map(version, names) if v}):
        if wrong := reads_as(wanted):
            say("\n".join(wrong))
        results.append(("every workflow", f"each program of this repository is read by Python {wanted}",
                        f"not run: no python{wanted} here" if wrong is None else "FAILED" if wrong else "passed", 0))
    return results


def run(names, say=print):
    """Run the workflows named. Returns [(workflow, command, "passed" | "FAILED" | why it was not run, seconds)]."""
    known, results = flows(), []
    with tempfile.TemporaryDirectory(prefix="run_checks_", ignore_cleanup_errors=True) as temp:
        os.chmod(temp, 0o777)
        results += readings(names, say)
        for name in names:
            broken = False
            away = elsewhere(name)
            python, with_ = python_for(name)
            shims = {}                                  # `python` and `python3` are this one, whatever the PATH says. The ordinary user may not reach root's folder
            for who, program in (("us", python), ("other", os.path.realpath(python))):
                shims[who] = Path(temp) / name / who
                shims[who].mkdir(parents=True)
                for folder in (shims[who].parent, shims[who]):
                    folder.chmod(0o755)                 # whatever this user's umask: the ordinary user reads it too
                for called in ("python", "python3"):
                    (shims[who] / called).write_text(f'#!/bin/sh\nexec "{program}" "$@"\n', encoding="utf-8", newline="\n")
                    (shims[who] / called).chmod(0o755)
            for text, env in known[name]:
                short = text.splitlines()[0][:110]
                if away:
                    results.append((name, short, "not run: needs Windows", 0))
                    continue
                if INSTALL.match(text):
                    results.append((name, short, "not run: an install", 0))
                    continue
                if broken:                              # GitHub skips the rest of a job too
                    results.append((name, short, "not run: a step before it failed", 0))
                    continue
                start = command(text)
                if start is None:
                    results.append((name, short, "not run: needs an ordinary user", 0))
                    continue
                env = {k: v.replace("$RUNNER_TEMP", temp) for k, v in env.items()}
                say(f"== {name}: {short}")
                t0 = time.monotonic()
                done = subprocess.run(start, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace",
                                      env={**os.environ, **env, "RUNNER_TEMP": temp, "PATH": f"{shims['other' if start[0] == 'setpriv' else 'us']}{os.pathsep}{os.environ['PATH']}"})
                broken = done.returncode != 0
                if broken:
                    say(done.stdout[-4000:])
                results.append((name, short, ("FAILED" if broken else "passed") + with_, round(time.monotonic() - t0)))
    return results


def main(args):
    known = flows()
    names = [a for a in args if not a.startswith("-")]
    if set(args) - set(names) - {"--all", "--list", "--pythons", "--read"} or set(names) - set(known):
        raise SystemExit(f"{__doc__}\nWorkflows: {', '.join(known)}")
    if "--read" in args:
        results = readings(names or known)
        print("; ".join(f"{what}: {verdict}" for _, what, verdict, _ in results))
        return int(any(verdict == "FAILED" for _, _, verdict, _ in results))
    names = names or [n for n in known if "--all" in args or n not in LONG]
    if "--pythons" in args:
        return make_pythons(names)
    if "--list" in args:
        for name in names:
            print(f"{name}:", *(text.replace("\n", "\n    ") for text, _ in known[name]), sep="\n  ")
        return 0
    results = run(names, lambda text: print(text, flush=True))
    revision = subprocess.run(["git", "describe", "--always", "--dirty", "--abbrev=7", "--exclude=*"], cwd=ROOT, capture_output=True, text=True).stdout.strip()
    if "dirty" not in revision and subprocess.run(["git", "status", "--porcelain"], cwd=ROOT, capture_output=True, text=True).stdout.strip():
        revision += "-dirty"                            # a new file is not in git's own account of it
    print(f"\nAt {revision}, on this computer:\n\n| Workflow | Command | Result |\n| --- | --- | --- |")
    for name, short, verdict, seconds in results:
        print(f"| `{name}` | `{short.replace('|', chr(92) + '|')}` | {verdict}{f', {seconds} s' if seconds else ''} |")
    files, open_ = changed(), []
    for name in sorted(set(known) - set(names)):
        hit = reads(name, files or [])
        open_ += [name] * bool(hit)
        why = "what changed cannot be told" if files is None else f"it may read {', '.join(hit[:4])}{' ...' * (len(hit) > 4)}, changed here" if hit else "it names no file changed here"
        print(f"| `{name}` | all of it | not run: not asked for; {why} |")
    if open_:
        print(f"\nNot covered: {', '.join(open_)}. Run them too, or say in the pull request that they were not run and why. Not that nothing of theirs changed.")
    if left := sum(verdict.startswith("not run") and "install" not in verdict for _, _, verdict, _ in results):
        print(f"\n{left} command(s) of the workflows asked for did not run.")
    if any(" with " in verdict for _, _, verdict, _ in results):
        asked = " ".join(["--all"] * ("--all" in args) + [a for a in args if not a.startswith("-")])
        print(f"\n{NO_FULL_PASS} than the workflow installs, so this is no full pass. `python scripts/run_checks.py --pythons{' ' * bool(asked)}{asked}` makes those, once on a computer.")
    return 1 if any(verdict.startswith("FAILED") for _, _, verdict, _ in results) else 0


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    raise SystemExit(main(sys.argv[1:]))
