#!/usr/bin/env bash
# The two commands that run on the owner's PC alone, as Git Bash on Windows runs them: `prepare` and stage 2.
#
#   bash spikes/rehearsal/windows_pc.sh
#
# First with nothing made up: a home folder that no command has seen, this PC's own Python, its venv, the packages from
# the internet, and no servo board at the USB, which has to end in a STOP that says so. Then the same commands again with
# the simulated servos and the simulated person of in_the_room.py, to their PASS. The home folder has a space and letters
# beyond ASCII in its name, as a Windows user's can. It runs on Linux too. .github/workflows/windows.yml runs it on Windows.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../.." && pwd)
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
native() { if command -v cygpath > /dev/null; then cygpath -m "$1"; else printf '%s\n' "$1"; fi; }
fail() { printf '\nFAIL: %s\n' "$1" >&2; exit 1; }
real=$(command -v python || command -v python3)          # it has numpy and pytest, for the simulated bus

export HOME="$work/アヒル 1"
mkdir -p "$HOME"
out=$work/out.txt
echo "== prepare, as it is: no board at the USB"
if bash "$root/robot/stage.sh" prepare < /dev/null > "$out" 2>&1; then cat "$out"; fail "prepare passed without a servo board"; fi
cat "$out"
grep -q '^STOP: ' "$out" || fail "it did not end in a STOP"
grep -qi 'servo board' "$out" || fail "the STOP does not name the servo board"
if grep -q 'Traceback' "$out"; then fail "the program broke"; fi
ls "$HOME/.so-duck/venv" > /dev/null || fail "no Python of its own"

echo "== the same with simulated servos"
mv "$HOME/.so-duck/venv" "$HOME/.so-duck/venv.real"
mkdir -p "$HOME/.so-duck/venv/bin"
cat > "$HOME/.so-duck/venv/bin/python" <<P
#!/bin/bash
case \$* in *"-m soduck stage"* | *"-m soduck prepare"*) exec "$real" "$(native "$here/in_the_room.py")" "\$@";; *) exit 0;; esac
P
chmod +x "$HOME/.so-duck/venv/bin/python"
mkdir -p "$work/room"
REHEARSAL_ROOM=$(native "$work/room") REHEARSAL_TESTS=$(native "$root/robot/tests")
export REHEARSAL_ROOM REHEARSAL_TESTS REHEARSAL_LEGS_OFF='{}' OPENBLAS_NUM_THREADS=1
bash "$root/robot/stage.sh" prepare < /dev/null > "$out" 2>&1 || { tail -40 "$out"; fail "prepare"; }
grep '^PASS: ' "$out" || fail "prepare gave no PASS"
mkdir -p "$HOME/so-duck-record/stages"                   # what stage 1 brings from the Duck
echo '{"steps": {}, "passed": {"1": {"at": "made up", "digest": "made up"}}}' > "$HOME/so-duck-record/stages/stages.json"
echo '{}' > "$HOME/so-duck-record/stages/duck_config.json"
echo "== stage 2 ended with Ctrl-C while the arm moves"        # the terminal sends it to everything that the command started
set -m
(printf '\n'; sleep 60) | bash "$root/robot/stage.sh" 2 > "$out" 2>&1 &
group=$(jobs -p %%)
set +m
for _ in $(seq 60); do if grep -q 'Release the stop' "$out"; then break; fi; sleep 1; done
sleep 5
kill -INT -- "-$group"
for _ in $(seq 20); do if ! kill -0 -- "-$group" 2> /dev/null; then break; fi; sleep 1; done
if kill -0 -- "-$group" 2> /dev/null; then tail -20 "$out"; kill -KILL -- "-$group"; fail "Ctrl-C does not end stage 2"; fi
wait 2> /dev/null || true
tail -12 "$out"
if grep -q '^PASS: ' "$out"; then fail "it passed, though it was broken off"; fi
grep -q '^What to do: ' "$out" || fail "nothing says what to do after Ctrl-C"

echo "== and taken up again, to its end"
printf '\n' | bash "$root/robot/stage.sh" 2 > "$out" 2>&1 || { tail -60 "$out"; fail "stage 2"; }
grep '^PASS: ' "$out" || { tail -60 "$out"; fail "stage 2 gave no PASS"; }
printf '\nPASS: prepare and stage 2 on %s\n' "$(uname -s)"
