#!/usr/bin/env bash
# Runs the remote parts of sitting.sh's three steps on this Linux machine, against a stand-in
# home folder: a fake walking program that saves its observations on SIGINT as the seller's
# does, stand-ins for the capture, the probe and the timing, and a fake vcgencmd. Nothing
# touches a servo, a port or the network. About 25 s.
#   bash spikes/ready-to-build/test_sitting.sh
# What it checks: step 1 stops a walk started as the Duck starts it at boot and copies the two
# files; step 2 starts a walk that SIGINT can stop, and the Pi's log; step 3 stops it, so the
# observations are written, stops the log and reads the servos again; step 1 goes on without an IMU
# calibration file; the record, which holds a copy of the Duck's card, is open to its owner alone.
set -euo pipefail
# Started in the background (&, nohup), it is handed an ignored SIGINT, and bash cannot take that back: no walk would stop. An ssh login has none.
[[ -n ${SIGINT_WORKS:-} ]] || SIGINT_WORKS=1 exec python3 -c 'import os, signal, sys; signal.signal(signal.SIGINT, signal.SIG_DFL); os.execvp("bash", ["bash", *sys.argv[1:]])' "$0" "$@"
here=$(cd "$(dirname "$0")" && pwd)
t=$(mktemp -d)
stand_ins() { for p in $(pgrep -f v2_rl_walk_mujoco.py); do case $(readlink "/proc/$p/cwd" 2>/dev/null) in "$t"/*) kill "$p" 2>/dev/null;; esac; done; }   # a failed run's walk would fail the next one
trap 'stand_ins; pkill -f "$t/" 2>/dev/null || true; rm -rf "$t"' EXIT
if pgrep -f v2_rl_walk_mujoco.py > /dev/null; then echo "FAIL: a walking program, or another run of this test, is running on this computer: the steps would find it. End it first"; exit 1; fi
fake=$t/home
mkdir -p "$fake/Open_Duck_Mini_Runtime/scripts" "$fake/.virtualenvs/open-duck-mini-runtime/bin" "$t/bin" "$t/stubs"
echo '{}' > "$fake/duck_config.json"
echo calibration > "$fake/Open_Duck_Mini_Runtime/imu_calib_data.pkl"
ln -s "$(command -v python3)" "$fake/.virtualenvs/open-duck-mini-runtime/bin/python"
cat > "$fake/Open_Duck_Mini_Runtime/scripts/v2_rl_walk_mujoco.py" <<'PY'
import pickle, signal, sys, time
print("SIGINT handler:", signal.getsignal(signal.SIGINT), flush=True)
print("Policy control budget exceeded by", 0.001, flush=True)
try:
    while True:
        time.sleep(0.1)
except KeyboardInterrupt:
    pass
if "--save_obs" in sys.argv:
    pickle.dump([[0.0]], open("robot_saved_obs.pkl", "wb"))
print("TURNING OFF")
PY
# The real capture runs, on a stand-in for the servo library. pypot (pollen-robotics, f6d305e) turns steps
# into degrees about step 2048, so a stored offset of 0 reads -180.
mkdir -p "$t/lib/pypot/feetech"
cp "$here/duck_capture.py" "$t/lib/real_capture.py"
touch "$t/lib/pypot/__init__.py"
cat > "$t/lib/pypot/feetech/__init__.py" <<'PY'
import os
IDS = list(range(10, 15)) + list(range(20, 25)) + list(range(30, 34))
OFFSET = {20: 100, 21: 2048 + 100}


def degrees(steps):
    return round(steps * 360 / 4095 - 180, 2)


class FeetechSTS3215IO:
    def __init__(self, port, baudrate, use_sync_read):
        print("order: servos")

    def get_present_position(self, ids):
        if ids[0] not in IDS:
            raise TimeoutError
        return (0.0,)

    def get_offset(self, ids):
        return (degrees(OFFSET.get(ids[0], 0)),)

    def get_min_angle_limit(self, ids):
        return (degrees(0),)

    def get_max_angle_limit(self, ids):
        return (degrees(4095),)

    def get_present_temperature(self, ids):
        return (int(os.environ.get("DEGREES", 25)),)

    def close(self):
        pass
PY
cat > "$t/stubs/duck_capture.py" <<'PY'
import json, os, sys
sys.path.insert(0, os.path.join(os.environ["HOME"], "..", "lib"))
import real_capture as capture
# This machine is not the Duck: nothing of it is listed or read, and no port of it is opened.
capture.PORT = "/nonexistent/stand-in"
capture.busy = lambda: []
capture.system = lambda: {"board": "stand-in", "in_the_way": []}
capture.autostart = lambda: {"login_files": {}, "console_autologin": []}
capture.software = lambda: print("order: software") or {"runtime_copies": []}
capture.imu = lambda: {"skipped": "stand-in"}
capture.main()
fault = os.environ.get("FAULT")
if "--bus" in sys.argv:
    with open(capture.OUT) as f:
        record = json.load(f)
    servos = record["bus"]["servos"]
    # Other pypot versions name these readers differently.
    servos["10"] = {"homing_offset": 0, "angle_limit": [-90, 90], "present_temperature": servos["10"]["present_temperature"]}
    if fault == "no-offset":
        del servos["22"]["offset"]
    if fault == "failed-limit":
        servos["22"]["max_angle_limit"] = "error: TimeoutError"
    if fault == "missing-head":
        del servos["33"]
    if fault == "partial-pair":
        servos["10"]["angle_limit"] = [0]
    if fault == "bad-offset":
        servos["11"]["offset"] = False
    if fault == "temperature":
        servos["20"]["present_temperature"] = "error: failed read"
    if fault == "skipped":
        record["bus"] = {"skipped": "stand-in"}
    with open(capture.OUT, "w") as f:
        json.dump(record, f)
PY
# Exercise the real probe's two output formats with its simulated bus.
for kind in timing registers; do
    if [[ $kind == timing ]]; then args=(--seconds 0.1); else args=(--backend raw --registers --seconds 0); fi
    python3 "$here/../bus_timing/bus_probe.py" --fake --preset duck14 "${args[@]}" --out "$t/$kind.json" > "$t/$kind.out"
done
cat > "$t/stubs/bus_probe.py" <<'PY'
import json, os, sys
kind = "registers" if "--registers" in sys.argv else "timing"
with open(os.path.join(os.environ["HOME"], "..", kind + ".json")) as f:
    record = json.load(f)
if kind == "timing" and os.environ.get("FAULT") == "empty":
    record["loops"] = []
if kind == "registers":
    if os.environ.get("FAULT") == "lost":
        record["missing_at_end"] = [22]
    if os.environ.get("FAULT") == "missing":
        record["registers"]["22"] = "no answer"
    if os.environ.get("FAULT") == "swap":
        record["registers"]["22"]["id"] = 23
    if os.environ.get("FAULT") == "no-stored-offset":
        del record["registers"]["22"]["homing_offset_raw"]
    if os.environ.get("FAULT") == "no-stored-limit":
        record["registers"]["22"]["max_angle_limit_raw"] = None
    if os.environ.get("FAULT") == "stale":
        sys.exit(0)
with open(sys.argv[sys.argv.index("--out") + 1], "w") as f:
    json.dump(record, f)
PY
echo 'print("timing stand-in")' > "$t/stubs/bench_pi.py"
printf '#!/bin/sh\nif [ "$1" = measure_temp ]; then echo temp=40; else echo throttled=0x0; fi\n' > "$t/bin/vcgencmd"
chmod +x "$t/bin/vcgencmd"

# The remote script of a step: the n-th block that a dry run prints.
block() {
    SODUCK_DRY=1 SODUCK_TARGET=test@stand-in SODUCK_SETTINGS=/nonexistent SODUCK_RECORD="$t/record" \
        bash "$here/sitting.sh" "$1" | awk -v n="$2" '/^### remote$/{k++; on=(k==n); next} /^### end$/{on=0} on'
}
on_pi() { HOME=$fake PATH="$t/bin:$PATH" bash -s; }
fail() { echo "FAIL: $*"; exit 1; }
work=$fake/so_duck_sitting

# The Duck as it boots: the walk started from an interactive login, where SIGINT is not ignored.
(cd "$fake/Open_Duck_Mini_Runtime/scripts" && HOME=$fake bash -c 'set -m; python3 v2_rl_walk_mujoco.py --onnx_model_path x --duck_config_path y > /dev/null 2>&1 &')
sleep 1
pgrep -f v2_rl_walk_mujoco.py >/dev/null || fail "the stand-in boot walk did not start"

block 1 1 | on_pi
cp "$t"/stubs/*.py "$here/check_baseline.py" "$work/"
block 1 2 | on_pi > "$t/step1.out" 2>&1 || { cat "$t/step1.out"; fail "step 1 exited with an error"; }
pgrep -f v2_rl_walk_mujoco.py >/dev/null && fail "step 1 left the walk running"
for f in duck_config.json imu_calib_data.pkl capture_system.json capture_bus.json probe_rustypot.json probe_registers.json bench_pi.txt; do
    [[ -s $work/$f ]] || { cat "$t/step1.out"; fail "step 1 did not write $f"; }
done
grep -q 'ids_answering' "$work/capture_bus.json" || fail "the second capture was not run with --bus"
# The calibration as the servos store it. pypot's degrees alone would show every untouched servo at -180.
python3 - "$work" <<'PY' || fail "the stored calibration was not recorded"
import json, sys
stored = json.load(open(sys.argv[1] + "/probe_registers.json"))["registers"]
bus = json.load(open(sys.argv[1] + "/capture_bus.json"))["bus"]
assert bus["servos"]["22"]["offset"] == -180 and "probe_registers.json" in bus["units"], bus
for servo, raw, steps in (("20", 100, 100), ("21", 2148, -100), ("22", 0, 0), ("33", 0, 0)):
    row = stored[servo]
    assert (row["homing_offset_raw"], row["homing_offset_steps"]) == (raw, steps), (servo, row)
    assert (row["min_angle_limit_raw"], row["max_angle_limit_raw"]) == (0, 4095), (servo, row)
PY
# A Duck without an IMU calibration file: step 1 says so and goes on. Its copy back is the whole
# folder, which always holds the scripts, so scp has no pattern that can match nothing.
mv "$fake/Open_Duck_Mini_Runtime/imu_calib_data.pkl" "$t/imu_calib_data.pkl"
rm -f "$work"/*.json "$work"/*.txt "$work"/*.pkl
block 1 2 | on_pi > "$t/step1b.out" 2>&1 || { cat "$t/step1b.out"; fail "step 1 without an IMU calibration file exited with an error"; }
grep -q "no IMU calibration file" "$t/step1b.out" || { cat "$t/step1b.out"; fail "step 1 did not say the IMU calibration file is missing"; }
[[ -s $work/probe_registers.json && -s $work/bench_pi.txt ]] || { cat "$t/step1b.out"; fail "step 1 without an IMU calibration file stopped early"; }
mv "$t/imu_calib_data.pkl" "$fake/Open_Duck_Mini_Runtime/imu_calib_data.pkl"
copies=$(SODUCK_DRY=1 SODUCK_TARGET=test@stand-in SODUCK_SETTINGS=/nonexistent SODUCK_RECORD="$t/record" bash "$here/sitting.sh" 1 | grep '^### copy test@stand-in:')
[[ $copies == "### copy test@stand-in:so_duck_sitting/* $t/record/" ]] || fail "step 1 copies back by a pattern the Duck may not match: $copies"

# A previous successful sitting must not hide a failed read on the next attempt.
reject_read() {
    if block 1 2 | on_pi > "$t/failed.out" 2>&1; then fail "$1 was accepted"; fi
    grep -q 'STOP' "$t/failed.out" || fail "$1 had no stop message"
    if grep -q 'step 1 done' "$t/failed.out"; then fail "$1 reported success"; fi
}
for fault in no-offset failed-limit missing-head partial-pair bad-offset skipped empty lost missing swap no-stored-offset no-stored-limit stale; do
    FAULT=$fault reject_read "$fault baseline data"
done
# The probe writes what it found before it reports a missing servo.
printf '%s\n' 'import sys' 'open(sys.argv[sys.argv.index("--out") + 1], "w").write("missing 22")' 'sys.exit(3)' > "$work/bus_probe.py"
reject_read "a failed probe"
# What the PC copies back (every file that is not hidden) explains this failure, with nothing from an earlier run.
grep -qx 'missing 22' "$work"/timing.part.* || fail "a failed probe's findings would not be copied back"
[[ ! -e $work/probe_registers.json && ! -e $work/bench_pi.txt ]] || fail "a failed step 1 kept files of an earlier run"
# They stay on the Pi, out of the way: a copy that failed before may have left the only ones there.
[[ -n $(find "$work" -path '*/.earlier.*/probe_registers.json' -size +0) ]] || fail "step 1 deleted the files of an earlier run"
cp "$t/stubs/bus_probe.py" "$work/"
echo 'raise SystemExit(1)' > "$work/duck_capture.py"
reject_read "a failed capture"
[[ ! -e $work/capture_system.json && ! -e $work/capture_bus.json ]] || fail "a failed capture left an earlier one in its place"
cp "$t/stubs/duck_capture.py" "$work/"
echo 'raise SystemExit(1)' > "$work/bench_pi.py"
reject_read "a failed benchmark"
cp "$t/stubs/bench_pi.py" "$work/"

block 2 1 | on_pi > "$t/step2.out" 2>&1 || { cat "$t/step2.out"; fail "step 2 exited with an error"; }
grep -q "the walking program runs" "$t/step2.out" || { cat "$t/step2.out"; fail "step 2 did not report the walk running"; }
grep -q "default_int_handler" "$work/walk.log" || { cat "$work/walk.log"; fail "the walk step 2 started ignores SIGINT"; }
sleep 2
[[ $(wc -l < "$work/pi.log") -ge 2 ]] || fail "the Pi's log is not being written"
block 2 1 | on_pi > "$t/step2b.out" 2>&1 && fail "step 2 run twice did not refuse"

block 3 1 | on_pi > "$t/step3.out" 2>&1 || { cat "$t/step3.out"; fail "step 3 exited with an error"; }
pgrep -f v2_rl_walk_mujoco.py >/dev/null && fail "step 3 left the walk running"
pgrep -f so_duck_sitting/monitor.sh >/dev/null && fail "step 3 left the Pi's log running"
[[ -s $work/robot_saved_obs.pkl ]] || { cat "$t/step3.out"; fail "the walk's observations were not saved"; }
[[ -s $work/capture_after_walk.json ]] || fail "step 3 did not read the servos again"
# The servos cool while the software is listed, so they are read first.
[[ $(grep -m1 '^order: ' "$t/step3.out") == "order: servos" ]] || fail "step 3 read the servos after listing the software"
grep -q "loop overruns: 1" "$t/step3.out" || { cat "$t/step3.out"; fail "step 3 did not count the loop overruns"; }
# Repeating step 3 after a transfer error can reuse this walk, never an earlier one.
cp "$work/capture_after_walk.json" "$t/original.json"
block 3 1 | DEGREES=19 on_pi > "$t/retry.out" 2>&1 || fail "could not retry the same record"
cmp "$work/capture_after_walk.json" "$t/original.json" || fail "retry replaced the original temperatures"
reject_walk() {
    local code=0
    block 3 1 | on_pi > "$t/incomplete.out" 2>&1 || code=$?
    [[ $code == 42 ]] || fail "$1 returned $code instead of an incomplete record"
}
# Simulate a fresh request with the same observation data, then retry a failed read.
touch "$work/.temperature-pending"
FAULT=temperature reject_walk "a failed temperature read"
reject_walk "a failed temperature read on retry"
mv "$t/original.json" "$work/capture_after_walk.json"
mv "$work/robot_saved_obs.pkl" "$t/current.pkl"
reject_walk "a missing walk"
obs="$fake/Open_Duck_Mini_Runtime/scripts/robot_saved_obs.pkl"
echo old > "$obs"
touch -t 200001010000 "$obs"
reject_walk "an old observation file"
[[ -s $obs ]] || fail "moved an unrelated observation file"
# A walk that never leaves pause saves an empty list, and a write that is cut off saves half of one. Neither file is empty.
python3 -c 'import pickle, sys; pickle.dump([], open(sys.argv[1], "wb"))' "$work/robot_saved_obs.pkl"
reject_walk "an empty observation list"
grep -q "no observations" "$t/incomplete.out" || { cat "$t/incomplete.out"; fail "an empty observation list was not named"; }
head -c -1 "$t/current.pkl" > "$work/robot_saved_obs.pkl"
reject_walk "an observation file cut short"
mv "$t/current.pkl" "$work/robot_saved_obs.pkl"
mv "$work/pi.log" "$t/current.log"
reject_walk "a missing monitor log"
mv "$t/current.log" "$work/pi.log"
echo Traceback >> "$work/walk.log"
reject_walk "a walk ending in a traceback"
# Dry runs must never replace a real record or even change its permissions.
mkdir -m 755 "$t/dry"
for name in sd_card.img.gz step1.log step2.log step3.log; do echo original > "$t/dry/$name"; done
printf '\n\n' | SODUCK_DRY=1 SODUCK_TARGET=stand-in SODUCK_SETTINGS=/nonexistent SODUCK_RECORD="$t/dry" \
    bash "$here/sitting.sh" > "$t/dry.out" 2>&1 || fail "dry run failed"
for f in "$t/dry"/*; do grep -qx original "$f" || fail "dry run changed $f"; done
[[ $(stat -c %a "$t/dry") == 755 ]] || fail "dry run changed folder permissions"

# Run the image and shutdown scripts with stub commands on an isolated path. Its source emits a partial
# stream even on failure. Compression alone would report success in both cases.
cat > "$t/bin/ssh" <<'STUB'
#!/usr/bin/env bash
if [[ $1 == -n ]]; then [[ ! -e $OFF ]] || exit 255; exit 0; fi
message=$(cat)
case "$message" in
    'sudo -n true') [[ $CASE != fallback* ]] ;;
    *'step 1 done'*) echo stand-in; [[ $CASE != bad-read* ]] ;;
    *'--save_obs'*) [[ $CASE != lost ]] || exit 255 ;;
    *'dd if='*)
        sync() { :; }
        sudo() { echo stand-in; [[ $CASE != broken ]]; }
        export -f sync sudo
        PATH="$STUB_PATH" /bin/bash -s <<<"$message" ;;
    *'tar -czf'*)
        if [[ $CASE == fallback-cut ]]; then echo home | gzip | head -c 12; exit 255; fi
        HOME=$FAKE_HOME /bin/bash -s <<<"$message" ;;
    *'dpkg --get-selections'*)
        if [[ $CASE == fallback-broken ]]; then echo system; exit 255; fi
        HOME=$FAKE_HOME /bin/bash -s <<<"$message" ;;
    *'poweroff'*)
        # The connection is lost before the request arrives, as the Pi goes down, or on its own.
        if [[ $CASE == unsent ]]; then : > "$OFF"; exit 255; fi
        rm() { :; }
        poweroff_then_lost() { sudo() { :; }; export -f rm sudo; PATH="$STUB_PATH" /bin/bash -s <<<"$message"; }
        if [[ $CASE == disconnected ]]; then poweroff_then_lost; : > "$OFF"; exit 255; fi
        if [[ $CASE == dropped ]]; then poweroff_then_lost; exit 255; fi
        sudo() { echo shutdown; [[ $CASE == good || $CASE == incomplete || $CASE == ignored ]]; }
        systemctl() { echo fallback-shutdown; [[ $CASE == fallback ]]; }
        export -f rm sudo systemctl
        PATH="$STUB_PATH" /bin/bash -s <<<"$message" || exit
        [[ $CASE == ignored ]] || : > "$OFF" ;;
    *'--after-walk'*)
        if [[ $CASE == incomplete* ]]; then exit 42; fi
        if [[ $CASE == failed-stop ]]; then exit 1; fi
        echo stand-in ;;
    *) echo stand-in ;;
esac
STUB
cat > "$t/bin/scp" <<'STUB'
#!/usr/bin/env bash
if [[ ${*: -2:1} == stand-in:so_duck_sitting/* ]]; then
    [[ $CASE != *-no-copy ]] || exit 1
    echo returned > "${*: -1}/capture_bus.json"
fi
STUB
printf '#!/bin/sh\nexec /bin/sleep 0.02\n' > "$t/bin/sleep"
chmod +x "$t/bin/ssh" "$t/bin/scp" "$t/bin/sleep"
mkdir "$t/filter"
ln -s "$(command -v gzip)" "$t/filter/gzip"
with_pi() {  # a step against the stand-in Pi: case, record folder, step
    rm -f "$t/off"
    CASE=$1 OFF="$t/off" FAKE_HOME="$t/pi" STUB_PATH="$t/filter" PATH="$t/bin:$PATH" SODUCK_DRY= SODUCK_OFF_WAIT=2 \
        SODUCK_TARGET=stand-in SODUCK_SETTINGS=/nonexistent SODUCK_RECORD="$2" bash "$here/sitting.sh" "$3" > "$t/private.out" 2>&1
}
backup_test() { with_pi "$1" "$2" 3; }
# A read that fails in step 1 brings back what explains it, apart from a good record that is already there.
mkdir "$t/first"
echo earlier > "$t/first/capture_bus.json"
with_pi bad-read "$t/first" 1 && fail "a failed step 1 reported success"
grep -qx returned "$t/first"/step1-incomplete.*/capture_bus.json || { cat "$t/private.out"; fail "a failed step 1 left its files on the Duck"; }
grep -qx earlier "$t/first/capture_bus.json" || fail "a failed step 1 replaced an earlier capture"
grep -q 'STOP.*step1-incomplete' "$t/private.out" || { cat "$t/private.out"; fail "a failed step 1 did not say where its files are"; }
with_pi bad-read-no-copy "$t/second" 1 && fail "a failed step 1 without its files reported success"
grep -q 'STOP.*still on the Duck' "$t/private.out" || { cat "$t/private.out"; fail "a failed copy after step 1 was not named"; }
[[ -z $(find "$t/second" -name 'step1-incomplete*') ]] || fail "an empty folder stands for the files of a failed step 1"
# A connection lost in any step ends in a STOP, not only in the message of ssh or scp.
with_pi lost "$t/lost" 2 && fail "a connection lost in step 2 reported success"
tail -1 "$t/private.out" | grep -q '^STOP: the sitting did not complete' || { cat "$t/private.out"; fail "a connection lost in step 2 ended without a STOP"; }
with_pi good "$t/third" 1 || { cat "$t/private.out"; fail "step 1 failed"; }
grep -qx returned "$t/third/capture_bus.json" || fail "step 1 did not bring its files back"
# The record holds a copy of the Duck's card, with its passwords and keys: nobody else may read it,
# also where a new file is readable by all, and in a folder that was there before.
mkdir -m 755 "$t/open"
for r in "$t/new/record" "$t/open"; do
    (umask 022; backup_test good "$r") || { cat "$t/private.out"; fail "step 3 failed"; }
    [[ $(gzip -dc "$r/sd_card.img.gz") == stand-in ]] || fail "missing card image"
    grep -q '== done' "$t/private.out" || fail "missing completion notice"
    others=$(find "$r" -perm /077 -printf '%m %P ')
    [[ -z $others ]] || fail "others may read the record in $r: $others"
done
# Refused, accepted without effect, a request that never arrived, or a lost connection to a Pi that then still answers: it is
# on, or may be, so nobody is told to cut the power.
for fault in refused ignored unsent dropped incomplete-refused; do
    backup_test "$fault" "$t/$fault" && fail "$fault shutdown reported success"
    [[ -s $t/$fault/sd_card.img.gz ]] || fail "lost backup on $fault shutdown"
    grep -q "STOP: the Pi's shutdown is not confirmed" "$t/private.out" || { cat "$t/private.out"; fail "missing warning on $fault shutdown"; }
    if grep -Eiq 'switch the Duck off|== done' "$t/private.out"; then fail "premature switch-off on $fault shutdown"; fi
done
# The connection was lost because the Pi went down.
backup_test disconnected "$t/disconnected" || { cat "$t/private.out"; fail "a Pi that went down was reported as a failure"; }
grep -q '== done: switch the Duck off' "$t/private.out" || fail "missing switch-off after a lost connection"
# An incomplete record is a STOP, but the Pi is down and the servos are still powered: the battery comes off.
backup_test incomplete "$t/partial" && fail "incomplete walk reported success"
[[ -s $t/partial/sd_card.img.gz ]] || fail "lost card backup after incomplete walk"
grep -q shutdown "$t/private.out" || fail "missing shutdown after incomplete walk"
grep -q 'STOP: walk record incomplete' "$t/private.out" || fail "missing incomplete record warning"
grep -q 'switch the Duck off' "$t/private.out" || { cat "$t/private.out"; fail "missing switch-off after an incomplete walk"; }
if grep -q '== done' "$t/private.out"; then fail "incomplete walk reported as done"; fi
backup_test failed-stop "$t/stopped" && fail "missed a failed stop"
[[ ! -e $t/stopped/sd_card.img.gz ]] || fail "copied after a failed stop"
if grep -q shutdown "$t/private.out"; then fail "continued after a failed stop"; fi
echo previous > "$t/open/sd_card.img.gz"
backup_test broken "$t/open" && fail "partial image passed"
grep -qx previous "$t/open/sd_card.img.gz" || fail "failed read replaced a good image"
grep -q STOP "$t/private.out" || { cat "$t/private.out"; fail "missing read error"; }
if grep -Eq 'shutdown|copied as an image' "$t/private.out"; then fail "continued after a failed backup"; fi
# The home folder of the stand-in Pi has a file its user cannot read. The boot configuration is missing on this machine.
mkdir -p "$t/pi"
echo home > "$t/pi/kept"
echo secret > "$t/pi/unreadable"
chmod 000 "$t/pi/unreadable"
[[ ! -r $t/pi/unreadable ]] || fail "run this test as an ordinary user: root can read every file"
# Refuse publication of the directory, or the second rename in the old sequence.
echo old-home > "$t/open/home.tar.gz"
echo old-list > "$t/open/system.txt"
cat > "$t/bin/mv" <<'STUB'
#!/usr/bin/env bash
if [[ $CASE == fallback-rename && ( $2 == */system.txt || $2 == */fallback-* ) ]]; then exit 1; fi
exec /bin/mv "$1" "$2"
STUB
chmod +x "$t/bin/mv"
for failure in fallback-cut fallback-broken fallback-rename; do
    backup_test "$failure" "$t/open" && fail "partial backup passed"
    kept=$(find "$t/open" -path '*/incomplete-fallback-*/home.tar.gz')
    [[ -s $kept ]] || { cat "$t/private.out"; fail "$failure lost the part of the home folder that was copied"; }
    grep -q "$(dirname "$kept")" "$t/private.out" || fail "$failure did not say where the partial copy is"
    rm -r "$(dirname "$kept")"
    grep -qx old-home "$t/open/home.tar.gz" || fail "failed backup replaced the home archive"
    grep -qx old-list "$t/open/system.txt" || fail "failed backup replaced the package list"
    [[ -z $(find "$t/open" -name 'fallback-*') ]] || fail "partial pair published"
    if grep -q shutdown "$t/private.out"; then fail "continued after a failed backup"; fi
done
backup_test fallback "$t/open" || { cat "$t/private.out"; fail "fallback backup failed"; }
grep -qx fallback-shutdown "$t/private.out" || fail "missing alternative shutdown request"
backup_test fallback "$t/open" || fail "repeated backup failed"
pairs=("$t/open"/fallback-*)
[[ ${#pairs[*]} == 2 ]] || fail "expected two independent backups"
for pair in "$t/open"/fallback-*; do
    [[ $(tar -xzOf "$pair/home.tar.gz" ./kept) == home ]] || fail "missing home backup"
    [[ $(grep -c '^===$' "$pair/system.txt") == 2 ]] || fail "missing system list"
    # Each gap is named, and none of them costs the rest.
    grep -q unreadable "$pair/notes.txt" || fail "an unreadable file was not named"
    [[ -e /boot/firmware/config.txt || -e /boot/config.txt ]] || grep -q 'not available: boot configuration' "$pair/notes.txt" \
        || fail "a missing boot configuration was not named"
done
[[ -z $(find "$t/open" -name '.*.part.*') ]] || fail "left a partial backup"
# The whole sitting as one command: the three steps in order, with a pause before steps 2 and 3,
# and no step 2 without an Enter.
whole() { SODUCK_DRY=1 SODUCK_TARGET=test@stand-in SODUCK_SETTINGS=/nonexistent SODUCK_RECORD="$t/record" bash "$here/sitting.sh"; }
printf '\n\n' | whole > "$t/all.out" 2>&1 || { cat "$t/all.out"; fail "the whole sitting exited with an error"; }
[[ $(grep -c '^>>> ' "$t/all.out") -eq 2 ]] || fail "the whole sitting did not pause twice"
order=$(grep -n -e '== 1. stop the walking program' -e '== the walking program runs, recording' -e '== 1. stop the walk; it writes' "$t/all.out" | cut -d: -f1 | tr '\n' ' ')
awk -v o="$order" 'BEGIN { n = split(o, a, " "); ok = (n == 3); for (i = 2; i <= n; i++) if (a[i] + 0 <= a[i-1] + 0) ok = 0; exit !ok }' || fail "the whole sitting's steps are not in order: $order"
whole < /dev/null > "$t/none.out" 2>&1 && fail "the whole sitting went on without an Enter"
grep -q 'the walking program runs, recording' "$t/none.out" && fail "step 2 ran without an Enter"
echo "PASS: the sitting's three steps against a stand-in Duck, and as one command"
