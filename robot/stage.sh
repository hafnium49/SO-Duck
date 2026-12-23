#!/usr/bin/env bash
# The SO-Duck's bring-up, one command for each stage, run on the owner's PC (BRINGUP.md, robot/INSTALL.md):
#
#   bash robot/stage.sh prepare      the arm's seven servos, off the robot, on their own board at this PC's USB
#   bash robot/stage.sh 1            stage 1; then 2, 3, 4, 5 and 6
#   bash robot/stage.sh inspection   what the robot's runs since the last inspection showed (MAINTENANCE.md)
#   bash robot/stage.sh inspected    the inspection is done; with a number, the hours of walking to the next one
#
# It says what to do by hand and waits for Enter, takes the readings, holds them against the checklist and ends in PASS or
# STOP. A STOP says in one line what to do; the same command then goes on from there. Results: ~/so-duck-record.
#
# The Duck's address and key are in ~/.so-duck/sitting.env (duck_ssh.sh). Every command on it is one ssh command. The walking
# policy is the seller's official one, unless ~/.so-duck/policy.onnx is there.
set -euo pipefail
what=${1:-}
case $what in
    prepare | inspection | inspected | [1-6]) ;;
    *) sed -n '2,14p' "$0"; exit 2 ;;
esac
here=$(cd "$(dirname "$0")" && pwd)
own=$HOME/.so-duck
UPSTREAM=https://github.com/apirrone/Open_Duck_Mini_Runtime
BASE=c1876c5                    # make_fork.py's

stop() { ended=yes; printf '\nSTOP: %s\nWhat to do: %s\n' "$1" "${2:-Run the same command again. If it repeats, start a session on this repository and give it $HOME/so-duck-record.}" >&2; exit 1; }

# ------------------------------------------------------------------ the arm's servos, on this PC
prepare() {
    local python="" p
    for p in python3 python py; do
        if "$p" -c 'import sys; sys.exit(sys.version_info < (3, 10))' 2>/dev/null; then python=$p; break; fi
    done
    [[ -n $python ]] || stop "no Python 3.10 or newer on this PC" "Install Python from python.org, then run it again."
    local venv=$own/venv
    [[ -d $venv ]] || "$python" -m venv "$venv" || stop "Python cannot make its folder $venv"
    local py=$venv/bin/python
    [[ -x $py ]] || py=$venv/Scripts/python.exe
    "$py" -c 'import serial, numpy' 2>/dev/null || "$py" -m pip install --quiet pyserial numpy ||
        stop "pyserial and numpy could not be fetched" "Check this PC's internet connection, then run it again."
    mkdir -p "$HOME/so-duck-record/servos"
    cd "$here"
    "$py" -u -m soduck prepare --dir "$HOME/so-duck-record/servos" || stop "the servos are not all prepared (see above)" "Do what the line above says, then run it again."
    printf '\nPASS: the seven servos are prepared. Next: CONVERSION.md.\n'
}
if [[ $what == prepare ]]; then prepare; exit 0; fi

# shellcheck source=duck_ssh.sh
source "$here/duck_ssh.sh"

# ------------------------------------------------------------------ the program, onto the Pi
send_program() {
    local make=$own/upstream part
    if [[ ! -d $make ]]; then
        rm -rf "$make.part"
        git clone --quiet "${SODUCK_UPSTREAM:-$UPSTREAM}" "$make.part" || stop "upstream's runtime could not be fetched" "Check this PC's internet connection, then run it again."
        mv "$make.part" "$make"
    fi
    part=$(mktemp -d)
    mkdir "$part/runtime"
    # autocrlf off: the program checks that the walking script is upstream's to the byte
    git -C "$make" -c core.autocrlf=false archive "$BASE" scripts mini_bdx_runtime | tar -xf - -C "$part/runtime"
    cp "$here/fork/soduck_walk.py" "$part/runtime/scripts/"
    tar -cf - -C "$here" --exclude=__pycache__ --exclude=.pytest_cache --exclude=tests . | (mkdir "$part/robot" && tar -xf - -C "$part/robot")
    [[ ! -f $own/policy.onnx ]] || cp "$own/policy.onnx" "$part/"
    tar -czf - -C "$part" . | ssh "${opts[@]}" "$target" 'rm -rf ~/so_duck.new && mkdir ~/so_duck.new && tar -xzf - -C ~/so_duck.new'
    rm -rf "$part"
    remote <<EOF
$COMMON
set -e
new=~/so_duck.new/runtime/scripts
# The IMU's calibration: one made in stage 1, else the seller's. The policy: the seller's official one.
for f in ~/so_duck/runtime/scripts/imu_calib_data.pkl "\$RUNTIME/scripts/imu_calib_data.pkl" "\$RUNTIME/imu_calib_data.pkl"; do
    if [[ -s \$f ]]; then cp "\$f" "\$new/"; break; fi
done
cp "\$RUNTIME/scripts/BEST_WALK_ONNX_2.onnx" "\$new/"
"\$PY" -c 'import serial' 2>/dev/null || [[ -d ~/so_duck_lib/serial ]] || "\$PY" -m pip install --quiet --target ~/so_duck_lib pyserial==3.5
rm -rf ~/so_duck.old
[[ ! -d ~/so_duck ]] || mv ~/so_duck ~/so_duck.old
mv ~/so_duck.new ~/so_duck
rm -rf ~/so_duck.old
mkdir -p ~/so_duck_record/stage1
EOF
}

on_pi() {  # the program, with this terminal as its own
    ssh -t "${opts[@]}" "$target" "cd ~/so_duck/robot && PYTHONPATH=~/so_duck/robot:~/so_duck_lib SDL_VIDEODRIVER=dummy ~/.virtualenvs/open-duck-mini-runtime/bin/python -u -m $*"
}

# ------------------------------------------------------------------ stage 1's half on the PC: the card, the boot, the network
card() {  # sets copied: the first complete copy of the card on this PC, made now if there is none
    local f
    copied=
    for f in "$HOME"/so-duck-record/*/sd_card.img.gz "$HOME"/so-duck-record/*/fallback-*/home.tar.gz; do
        [[ -s $f ]] || continue
        echo "== reading the copy of the card to its end: $f"
        if gzip -t "$f" 2>/dev/null; then copied="$(basename "$f"), $(($(wc -c < "$f") / 1000000)) MB"; return 0; fi
        echo "   it is damaged and not counted"
    done
    [[ -z ${1:-} ]] || return 1
    echo "== copying the Pi's card to this PC, up to an hour; nothing to do meanwhile"
    local stages=$rec
    record_folder "$HOME/so-duck-record/card-$(date +%Y%m%d-%H%M%S)"
    backup_card || { rec=$stages; return 1; }
    rec=$stages
    card made
}

boot_id() { remote <<<"cat /proc/sys/kernel/random/boot_id" 2>/dev/null || true; }

restart() {  # the Pi, and wait until it is another boot that answers
    local before now="" deadline by_hand="" t
    before=$(boot_id)
    [[ -n $before ]] || return 1
    echo "== restarting the Pi, about two minutes"
    remote <<<'(sleep 1; sudo -n reboot 2>/dev/null || systemctl reboot) > /dev/null 2>&1 &' || true
    deadline=$((SECONDS + ${SODUCK_BOOT_WAIT:-90}))
    while :; do
        sleep "${SODUCK_POLL:-5}"
        for t in $SODUCK_TARGET; do  # its address can be another one now
            target=$t
            now=$(boot_id)
            [[ -z $now ]] || break
        done
        [[ -z $now || $now == "$before" ]] || return 0
        if ((SECONDS >= deadline)); then
            [[ -z $by_hand ]] || return 1
            by_hand=yes
            # Without the right to restart it, or with another address afterwards.
            pause "Switch the Duck off and on again at its power switch, the stop still pressed."
            deadline=$((SECONDS + ${SODUCK_BOOT_WAIT:-90} * 2))
        fi
    done
}

network() {  # sets net. A second Wi-Fi network that the Pi joins by itself: without it, the Duck can only be reached at home
    local count name pass
    count=$(remote <<<'command -v nmcli >/dev/null || { echo none; exit 0; }; nmcli -t -f TYPE connection show | grep -c wireless || true')
    if [[ $count == none ]]; then net="not added: this system has no NetworkManager"; return; fi
    if ((count >= 2)); then net="$count networks known"; return; fi
    printf '\n>>> The Duck knows one Wi-Fi network. A second one, such as your phone'\''s hotspot, lets you reach it elsewhere.\n    Type its name, or only press Enter to go on without: '
    read -r name
    if [[ -z $name ]]; then net="one network known, no second one wanted"; return; fi
    printf '    Its password (not shown; Enter alone for an open network): '
    read -rs pass
    echo
    # On ssh's input, never on a command line of this PC, and in no file of this record.
    if printf '%s\n%s\n' "$name" "$pass" | ssh "${opts[@]}" "$target" 'IFS= read -r name; IFS= read -r pass; key=()
        [[ -z $pass ]] || key=(wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$pass")
        sudo -n nmcli connection delete so-duck-second >/dev/null 2>&1
        sudo -n nmcli connection add type wifi con-name so-duck-second ssid "$name" connection.autoconnect yes connection.autoconnect-priority -10 "${key[@]}" >/dev/null &&
        [[ $(nmcli -g connection.autoconnect connection show so-duck-second) == yes ]]'; then
        net="a second network is stored; the Duck joins it when the first is not there"
    else
        net="not added: the Pi refused it. Going on without; nothing in the bring-up needs it"
    fi
}

stage1_pc() {
    local copied="" net="" boot="" found
    reach
    remote <<EOF
$COMMON
stop_walk
EOF
    card || stop "the card is not copied, so nothing on it was changed" "See that this PC has room for it and is not going to sleep, then run it again."
    echo "   complete: $copied"
    remote <<<'mkdir -p ~/so_duck_sitting'
    copy "$here/../spikes/ready-to-build/duck_capture.py" "$target:so_duck_sitting/"
    remote <<<'cd ~/so_duck_sitting && python3 duck_capture.py > /dev/null && mv ~/so_duck_capture.json .' || stop "the Pi's system could not be listed"
    mkdir -p "$rec/stage1"
    copy "$target:so_duck_sitting/so_duck_capture.json" "$target:duck_config.json" "$rec/stage1/"
    echo "== putting the program beside the seller's"
    send_program
    found=$(remote <<<'cd ~/so_duck/robot && python3 -m soduck.boot off') || stop "$found" "Start a session on this repository and give it this line."
    echo "   $found"
    if [[ $found == *"switched off in"* ]] || ! remote <<<'[[ -f ~/so_duck_record/stage1/boot_checked ]]'; then
        restart || stop "the Pi did not come back after its restart" "Switch the Duck off and on again, wait two minutes and run it again."
        boot=$(remote <<<'cd ~/so_duck/robot && python3 -m soduck.boot check && touch ~/so_duck_record/stage1/boot_checked') ||
            stop "$boot" "Start a session on this repository and give it $rec/stage1/so_duck_capture.json: it lists what starts by itself."
    else
        boot="checked after an earlier restart"
    fi
    echo "   $boot"
    network
    echo "   $net"
    printf '{"copy": "ok", "copied": "%s", "boot": "ok", "boot_seen": "%s", "network": "%s"}\n' "$copied" "$boot" "$net" |
        ssh "${opts[@]}" "$target" 'cat > ~/so_duck_record/stage1/pc.json'
}

# ------------------------------------------------------------------ a stage
ON_STAND="set the robot on its stand, the front bar's hook tape pressed on, both soles in their outlines on the blocks"
OFF="Before anything is plugged: the stop pressed, the Duck's power switch off. Then"
case $what in  # what is done by hand before the power comes on; no plug is touched after it
    1) before="$OFF set the robot on its stand and put the voltmeter's two leads on the Pi's 5 V and ground. Switch the Duck on with its battery charged and the stop still pressed: no servo has power." ;;
    2) before="$OFF $ON_STAND. The arm's chain goes into the follower's board, that board's USB cable into the Pi, and its 7.5 V supply through the stop. The stop's own lead stays unplugged from the Duck, so that the legs have no power. Switch the Duck on: only the Pi starts." ;;
    3) before="$OFF $ON_STAND. The Duck's own servo board goes back on the Pi's USB, the arm's chain onto it, and the stop's lead back into the Duck. Put the voltmeter's two leads on the servo board's supply screws. Lay the arm on its pad, the jaw closed. Switch the Duck on, the stop still pressed." ;;
    [4-6]) before="The stop pressed, $ON_STAND. Lay the arm on its pad, the jaw closed. Switch the Duck on, the stop still pressed." ;;
esac
[[ $what == inspect* ]] || pause "$before"
if [[ $what == inspect* ]]; then
    asked="soduck hours"
    if [[ $what == inspected ]]; then
        [[ -z ${2:-} || $2 =~ ^[0-9]+(\.[0-9]+)?$ ]] || stop "\"$2\" is not a number of hours" "Type the hours alone, as in: bash robot/stage.sh inspected 10"
        asked="soduck inspected ${2:+--interval $2}"
    fi
    reach
    code=0
    on_pi "$asked" || code=$?
    ((code != 255)) || stop "the connection to the Duck was lost"
    exit "$code"
fi
record_folder "$HOME/so-duck-record/stages"
ended=
trap '[[ -n $ended ]] || printf "\nSTOP: the command did not get to its end (see above).\nWhat to do: Press the stop, then run the same command again.\n" >&2' EXIT
if [[ $what == 1 ]]; then
    stage1_pc
else
    reach
    echo "== bringing the program on the Duck up to date"
    send_program
fi
options="--record ~/so_duck_record"
[[ ! -f $own/policy.onnx ]] || options+=" --policy ~/so_duck/policy.onnx"
code=0
on_pi soduck stage "$what" "$options" || code=$?
if ((code == 255)); then
    printf '\nSTOP: the connection to the Duck was lost.\nWhat to do: Hold the arm, or the robot if it hangs or stands, then press the stop. Then run the same command again: it goes on from there.\n' >&2
fi
fetched=yes
copy -r "$target:so_duck_record/stage$what" "$target:so_duck_record/stages.json" "$rec/" 2>/dev/null || fetched=
if [[ -n $fetched ]]; then echo "Results: $rec/stage$what"; else echo "The results are still on the Duck; the next command on this PC fetches its own."; fi
ended=yes
((code == 0)) || exit 1
printf '\n>>> Switch the Duck off now? Enter for yes, n and Enter to leave it on: '
read -r answer || answer=n
if [[ $answer != n* ]]; then
    if shut_down; then echo "Switch the power off now."; else echo "The Pi did not confirm. Wait until its green light has stopped flashing, then switch the power off."; fi
fi
