#!/usr/bin/env bash
# Optional: a check of the Duck as it is before the conversion (BRINGUP.md), as one command:
#
#   bash spikes/ready-to-build/sitting.sh       # the whole sitting; it says when to press Enter
#
# with the Duck charged, on its box with its feet off the floor, and switched on. It waits up to
# two minutes for the Duck to answer, then runs the three steps, stopping before steps 2 and 3
# until Enter is pressed. A single step can be run again on its own:
#   bash spikes/ready-to-build/sitting.sh 1     # on the box: the reads
#   bash spikes/ready-to-build/sitting.sh 2     # standing on the floor: the walk starts, recording
#   bash spikes/ready-to-build/sitting.sh 3     # back on the box: the walk stops; copies; shut-down
#
# Run in Git Bash or any shell with ssh and scp, from any folder. The Duck's address and key are
# read from ~/.so-duck/sitting.env, outside the repository, which the builder writes:
#   SODUCK_TARGET="<user>@<address> <user>@<name>.local"    SODUCK_KEY=<path of the ssh key>
# The first target that answers is used, so the Duck's name on the network still finds it if its
# address has changed. In PowerShell `bash` is WSL's, which has neither the key nor this file: use Git Bash.
# Results go to ~/so-duck-record/<date> (SODUCK_RECORD changes it). They hold details of the
# Duck's system, and the copy of its card can hold passwords and keys, so the folder is made
# readable by its owner alone, and it stays out of the repository. In Git Bash on Windows that
# setting does nothing: there the folder has the permissions of the one it is in, and a home
# folder is closed to other users but administrators. SODUCK_DRY=1 prints what would run, and runs nothing.
#
# Every ssh command is non-interactive: an interactive login on the owner's Duck starts the
# walking program. The commands only read, except these: step 1 stops the walking program
# (Ctrl+C's signal, which leaves the torque on, so the legs hold their pose), step 2 starts it
# again with --save_obs, and step 3 stops it and shuts the Pi down. Nothing is written to a
# servo. The scripts copied to ~/so_duck_sitting on the Pi are removed in step 3.
#
# The paths below are those of the owner's Duck as read on 2026-11-17: the runtime in
# ~/Open_Duck_Mini_Runtime, its virtualenv in ~/.virtualenvs/open-duck-mini-runtime, the IMU's
# calibration file at the runtime's top. Not yet run on the Duck; the remote parts were run
# against a stand-in home folder (spikes/ready-to-build/test_sitting.sh).
set -euo pipefail

step=${1:-all}
if [[ ! $step =~ ^(1|2|3|all)$ ]]; then
    sed -n '2,11p' "$0"
    exit 2
fi
env_file=${SODUCK_SETTINGS:-$HOME/.so-duck/sitting.env}
# shellcheck disable=SC1090
[[ -f $env_file ]] && source "$env_file"
if [[ -z ${SODUCK_TARGET:-} ]]; then
    echo "No Duck address: $env_file should set SODUCK_TARGET. Ask the builder." >&2
    exit 2
fi
opts=(-o BatchMode=yes -o ConnectTimeout=10)
[[ -n ${SODUCK_KEY:-} ]] && opts+=(-i "$SODUCK_KEY" -o IdentitiesOnly=yes)
target=
deadline=$((SECONDS + ${SODUCK_WAIT:-120}))
while [[ -z $target ]]; do
    for t in $SODUCK_TARGET; do
        if [[ -n ${SODUCK_DRY:-} ]] || ssh -n "${opts[@]}" "$t" true 2>/dev/null; then target=$t; break; fi
    done
    [[ -n $target ]] && break
    if ((SECONDS >= deadline)); then
        echo "STOP: the Duck does not answer at any address in $env_file. Is it switched on and on this PC's network? Tell the builder." >&2
        exit 1
    fi
    echo "waiting for the Duck to start..."
    sleep 10
done
umask 077  # the copy of the card can hold passwords and keys: for this user alone
rec=${SODUCK_RECORD:-$HOME/so-duck-record/$(date +%Y%m%d)}
if [[ -z ${SODUCK_DRY:-} ]]; then
    mkdir -p "$rec"
    rec=$(cd "$rec" && pwd)
    chmod 700 "$rec" || echo "note: $rec may be readable by others on this PC"
fi
cd "$(dirname "$0")/../.."

remote() {  # one non-interactive ssh command, the script on its stdin
    if [[ -n ${SODUCK_DRY:-} ]]; then echo "### remote"; cat; echo "### end"; return; fi
    ssh "${opts[@]}" "$target" 'bash -s'
}
copy() {  # scp, either way
    if [[ -n ${SODUCK_DRY:-} ]]; then echo "### copy $*"; return; fi
    scp -q "${opts[@]}" "$@"
}
pause() {  # what to do, then Enter
    printf '\n>>> %s\n    Then press Enter.\n' "$1"
    read -r _
}
# Every failure ends here, also one that only ssh or scp has reported.
trap 'if (( $? != 0 )); then echo "STOP: the sitting did not complete. Tell the builder. Leave the Duck as it is unless told above to switch it off." >&2; fi' EXIT
echo "Results: $rec"

# What every remote script starts with. Single-quoted: it is expanded on the Pi.
COMMON='set -u
RUNTIME=~/Open_Duck_Mini_Runtime
PY=~/.virtualenvs/open-duck-mini-runtime/bin/python
WORK=~/so_duck_sitting
walking() { pgrep -f v2_rl_walk_mujoco.py >/dev/null; }
stop_walk() {
    walking || { echo "the walking program is not running"; return 0; }
    pkill -INT -f v2_rl_walk_mujoco.py
    for i in $(seq 1 30); do walking || { echo "the walking program stopped"; return 0; }; sleep 1; done
    echo "STOP: the walking program did not stop within 30 s; nothing else is done"; exit 1
}'

step_log() {
    if [[ -n ${SODUCK_DRY:-} ]]; then cat; else tee "$rec/$1.log"; fi
}

backup_card() (
    local image='set -eo pipefail; sync; sudo -n dd if=/dev/mmcblk0 bs=4M status=none | gzip -1'
    if [[ -n ${SODUCK_DRY:-} ]]; then remote <<<"$image"; exit 0; fi

    # Only publish a completed stream. Publish each fallback pair in a single rename.
    local stage
    stage=$(mktemp -d "$rec/.backup.part.XXXXXXXX")
    trap '
        if (( $? != 0 )); then echo "STOP: incomplete card backup. See the step 3 output." >&2; fi
        rm -f "$stage/sd_card.img.gz"
        if [[ -s $stage/home.tar.gz ]]; then  # part of a home folder is worth keeping, part of a card image is not
            kept="$rec/incomplete-fallback-${stage##*.}"
            mv "$stage" "$kept"
            echo "The part that was copied is in $kept" >&2
        else
            rm -f "$stage/home.tar.gz" "$stage/system.txt" "$stage/notes.txt"
            rmdir "$stage"
        fi
    ' EXIT
    if remote <<<"sudo -n true" 2>/dev/null; then
        remote <<<"$image" > "$stage/sd_card.img.gz"
        test -s "$stage/sd_card.img.gz"
        mv "$stage/sd_card.img.gz" "$rec/sd_card.img.gz"
        echo "copied as an image"
    else
        # A file this user cannot read, or one part of the lists, does not cost the rest. Each gap goes into notes.txt.
        local status=0
        remote <<<"tar -czf - --ignore-failed-read -C ~ --exclude=./.cache --exclude=./so_duck_sitting ." \
            > "$stage/home.tar.gz" 2> "$stage/notes.txt" || status=$?
        if ((status > 1)); then cat "$stage/notes.txt" >&2; exit "$status"; fi  # 1: a file changed while it was read
        remote > "$stage/system.txt" 2>> "$stage/notes.txt" <<'EOF'
missing() { echo "not available: $1" >&2; }
cat /boot/firmware/config.txt 2>/dev/null || cat /boot/config.txt 2>/dev/null || missing "boot configuration"
echo ===; dpkg --get-selections || missing "system packages"
echo ===; ~/.virtualenvs/open-duck-mini-runtime/bin/pip freeze || missing "the runtime's packages"
EOF
        test -s "$stage/home.tar.gz"
        test -s "$stage/system.txt"
        local pair="$rec/fallback-${stage##*.}"
        [[ ! -e $pair && ! -L $pair ]] || exit 1
        mv "$stage" "$pair"
        trap - EXIT
        echo "copied the home folder, boot configuration and package lists to $pair"
        if [[ -s $pair/notes.txt ]]; then echo "note: the copy reported gaps or warnings. See $pair/notes.txt"; fi
    fi
)

step1() {
    remote <<<"mkdir -p ~/so_duck_sitting"
    copy spikes/ready-to-build/duck_capture.py spikes/ready-to-build/check_baseline.py spikes/bus_timing/bus_probe.py spikes/ik_guard/bench_pi.py "$target:so_duck_sitting/"
    local status=0 failed
    remote <<EOF 2>&1 | step_log step1 || status=$?
$COMMON
set -e
trap 'echo "STOP: step 1 did not complete. See step1.log." >&2' ERR
cd "\$WORK"
# Whatever comes back from here belongs to this attempt.
earlier=\$(mktemp -d .earlier.XXXXXXXX)
mv capture_system.json capture_bus.json probe_rustypot.json probe_registers.json bench_pi.txt *.part.* "\$earlier/" 2>/dev/null || true
echo "== 1. stop the walking program"; stop_walk
echo "== 2. copies"; cp ~/duck_config.json .
cp "\$RUNTIME/imu_calib_data.pkl" . 2>/dev/null || echo "no IMU calibration file on the Duck: recorded; nothing to do"
echo "== 3. the capture, without and with the servos"
python3 duck_capture.py
mv ~/so_duck_capture.json capture_system.json
"\$PY" duck_capture.py --bus
mv ~/so_duck_capture.json capture_bus.json
echo "== 4. the bus probe, twice"
# Not hidden, so that what a failed probe wrote is copied back too.
timing=\$(mktemp timing.part.XXXXXXXX)
registers=\$(mktemp registers.part.XXXXXXXX)
"\$PY" bus_probe.py --preset duck14 --sweep --seconds 60 --onnx "\$RUNTIME/scripts/BEST_WALK_ONNX_2.onnx" --out "\$timing"
"\$PY" bus_probe.py --preset duck14 --backend raw --registers --sweep --seconds 0 --out "\$registers"
mv "\$timing" probe_rustypot.json
mv "\$registers" probe_registers.json
python3 check_baseline.py
echo "== 5. the guard's timing"
"\$PY" bench_pi.py > bench_pi.txt 2>&1
test -s bench_pi.txt
tail -5 bench_pi.txt
echo "== step 1 done"
EOF
    # Everything in the folder: a pattern that matches nothing would make scp, and so the sitting, stop.
    if ((status == 0)); then copy "$target:so_duck_sitting/*" "$rec/"; return; fi
    # What was recorded before the failure explains it. It never mixes with a complete record of the same day.
    failed=$(mktemp -d "$rec/step1-incomplete.XXXXXXXX")
    if copy "$target:so_duck_sitting/*" "$failed/"; then
        echo "STOP: what step 1 recorded is in $failed" >&2
    else
        rmdir "$failed" 2>/dev/null || true  # kept if a part of the files came through
        echo "STOP: what step 1 recorded is still on the Duck" >&2
    fi
    return "$status"
}

step2() {
    remote <<EOF 2>&1 | step_log step2
$COMMON
set -e
walking && { echo "STOP: the walking program is already running"; exit 1; }
mkdir -p "\$WORK"
cd "\$RUNTIME/scripts"
touch "\$WORK/.walk-start" "\$WORK/.temperature-pending"
cat > "\$WORK/monitor.sh" <<'MON'
while true; do echo "\$(date +%s) \$(vcgencmd measure_temp) \$(vcgencmd get_throttled) \$(cut -d' ' -f1-3 /proc/loadavg)"; sleep 1; done
MON
# Job control on: without it a background job ignores SIGINT, and step 3 could not stop the walk.
set -m
setsid nohup bash "\$WORK/monitor.sh" > "\$WORK/pi.log" 2>&1 < /dev/null &
# No terminal here, so the gamepad's library is given SDL's display-less driver.
SDL_VIDEODRIVER=dummy PYTHONUNBUFFERED=1 setsid nohup "\$PY" v2_rl_walk_mujoco.py --onnx_model_path "\$RUNTIME/scripts/BEST_WALK_ONNX_2.onnx" --duck_config_path ~/duck_config.json --save_obs 1 > "\$WORK/walk.log" 2>&1 < /dev/null &
sleep 8
if walking && ! grep -q Traceback "\$WORK/walk.log"; then
    echo "== the walking program runs, recording"
else
    echo "STOP: the walking program did not start cleanly. Tell the builder; leave the Duck as it is."; tail -20 "\$WORK/walk.log"; exit 1
fi
EOF
}

shut_down() {  # true once the Pi has stopped answering
    local status=0 silent=0 deadline reply
    reply=$(remote <<<"rm -rf ~/so_duck_sitting; echo 'shutdown requested'; sudo -n poweroff 2>/dev/null || systemctl poweroff 2>/dev/null") || status=$?
    echo "$reply"
    [[ -z ${SODUCK_DRY:-} ]] || return 0
    # The request's status cannot settle it. A Pi that goes down quickly drops the connection, which ssh reports as
    # 255, and an accepted request can still hang. Anything else is a refusal. Without the reply the request may
    # never have arrived, and a silent Pi may only be out of reach.
    ((status == 0 || status == 255)) || return 1
    [[ $reply == *'shutdown requested'* ]] || return 1
    echo "waiting for the Pi to go down..."
    deadline=$((SECONDS + ${SODUCK_OFF_WAIT:-180}))
    while ((SECONDS < deadline)); do
        sleep 5
        if ssh -n "${opts[@]}" "$target" true 2>/dev/null; then silent=0; else silent=$((silent + 1)); fi
        if ((silent == 3)); then return 0; fi  # one missed answer can be the network
    done
    return 1
}

step3() {
    local status=0
    remote <<EOF 2>&1 | step_log step3 || status=$?
$COMMON
echo "== 1. stop the walk; it writes the observations as it stops"; stop_walk
pkill -f so_duck_sitting/monitor.sh || true
cd "\$WORK" || exit 1
# Only accept observations from this walk. A retry can use the file already moved.
obs="\$RUNTIME/scripts/robot_saved_obs.pkl"
if [[ -f .walk-start && -f \$obs && \$obs -nt .walk-start ]]; then
    mv "\$obs" . || exit 42
fi
# Consume the request before reading. A transfer retry cannot recreate a missed sample.
if [[ -f .temperature-pending ]]; then
    rm .temperature-pending || exit 42
    echo "== 2. the servos' temperatures just after the walk"
    "\$PY" duck_capture.py --bus || exit 42
    mv ~/so_duck_capture.json capture_after_walk.json || exit 42
else
    echo "== 2. checking the original temperature record"
fi
echo "loop overruns: \$(grep -c 'budget exceeded' walk.log)"
python3 check_baseline.py --after-walk || exit 42
EOF
    # Only the incomplete-record status after stop_walk allows a partial backup.
    if ((status != 0 && status != 42)); then return "$status"; fi
    copy "$target:so_duck_sitting/*" "$rec/"
    echo "== 3. the SD card, to $rec (up to an hour; nothing to do meanwhile)"
    backup_card
    echo "== 4. shut the Pi down"
    if ((status == 42)); then
        echo "STOP: walk record incomplete. The backup finished. See step3.log." >&2
    fi
    if ! shut_down; then
        echo "STOP: the Pi's shutdown is not confirmed. The backup finished." >&2
        return 1
    fi
    if ((status == 42)); then
        # The walk ended with the torque on. Without the Pi, only the switch ends that.
        echo "The Pi no longer answers: switch the Duck off once its green light has stopped flashing"
        return 1
    fi
    echo "== done: switch the Duck off once its green light has stopped flashing"
}

case $step in
1) step1; echo "Next: set the Duck standing on the floor, then run step 2." ;;
2) step2; echo "Next: walk the Duck with the gamepad for about two minutes, lift it back onto its box, then run step 3." ;;
3) step3 ;;
all)
    step1
    pause "Set the Duck standing on the floor."
    step2
    pause "Walk the Duck with the gamepad for about two minutes, as usual, then lift it back onto its box."
    step3
    ;;
esac
