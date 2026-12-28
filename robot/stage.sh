#!/usr/bin/env bash
# The SO-Duck's bring-up, one command for each stage, run on the owner's PC (BRINGUP.md, robot/INSTALL.md):
#
#   bash robot/stage.sh prepare      the arm's seven servos, off the robot, on their own board at this PC's USB
#                                    with a joint's name, one spare servo for that joint, of the arm or of a leg (MAINTENANCE.md)
#   bash robot/stage.sh 1            stage 1; then 2, 3, 4, 5 and 6. Stage 2 runs on this PC, the others on the Duck
#   bash robot/stage.sh walk         every walk after stage 5: the walking program on the Duck, with the gamepad (robot/OPERATOR.md)
#   bash robot/stage.sh off          switches the Duck's Pi off, so that its power can go off; before the conversion it first says whether its computer is as the plan expects
#   bash robot/stage.sh inspection   what the robot's runs since the last inspection showed (MAINTENANCE.md)
#   bash robot/stage.sh inspected    the inspection is done; with a number, the hours of walking to the next one
#   bash robot/stage.sh changed all      the printed parts that walking tires are new (or one: mount, forearm, shoulder); with a number after it, the hours that the mount, or that one, may walk
#   bash robot/stage.sh gamepad      learns the controls of another gamepad; no stage comes again for it
#
# It says what to do by hand and waits for Enter, takes the readings, holds them against the checklist and ends in PASS or
# STOP. A STOP says in one line what to do; the same command then goes on from there. Results: ~/so-duck-record.
#
# The Duck's address and key are in ~/.so-duck/sitting.env (duck_ssh.sh); a PC without that file asks for the
# address once. Every command on it is one ssh command. The walking
# policy is ~/.so-duck/policy.onnx, with its contract beside it. Without them, the one cleared in soduck/data/walk_gate.json is
# looked for in this PC's home folder by its checksum. Stage 1 does without it, on the seller's official one;
# stages 3 to 6 stop.
set -euo pipefail
what=${1:-}
case $what in
    prepare | walk | off | inspection | inspected | changed | gamepad | [1-6]) ;;
    *) sed -n '2,20p' "$0"; exit 2 ;;
esac
here=$(cd "$(dirname "$0")" && pwd)
if [[ -n ${WSL_DISTRO_NAME:-} ]]; then     # it has no USB for the arm's board, and another home folder than Git Bash, with its own key, results and policy
    printf 'STOP: this is WSL, and stage 2 and prepare need the PC'\''s USB, which it has not.\nWhat to do: open Git Bash instead, from the Start menu, and type this command there, and those of all stages.\n' >&2
    exit 1
fi
unset SODUCK_DRY                # sitting.sh's: here every command is a real one
own=$HOME/.so-duck
UPSTREAM=https://github.com/apirrone/Open_Duck_Mini_Runtime
BASE=c1876c5                    # make_fork.py's

refused() {  # exit status, what the Duck said, what to do: the Duck's own look at what starts by itself did not end well
    (($1 != 255)) || stop "the connection to the Duck was lost"
    stop "${2:-the look at what starts by itself on the Duck ended with an error ($1), told above}" "$3"
}

sum256() { sha256sum 2>/dev/null || shasum -a 256; }      # an older Mac has the second only
export COPYFILE_DISABLE=1       # and its tar else sends a second file beside each
stop() { ended=yes; printf '\nSTOP: %s\nWhat to do: %s\n' "$1" "${2:-Run the same command again. If it repeats, start a session on this repository and show it these lines.}" >&2; exit 1; }

# ------------------------------------------------------------------ what runs on this PC, with the arm's own board at its USB
pc_python() {  # sets py: a Python of this program's own, with pyserial and numpy
    local python="" p venv=$own/venv
    export PYTHONUTF8=1             # Windows' Python else writes in an older alphabet, and breaks on a folder named in another
    for p in python3 python py; do
        if "$p" -c 'import sys; sys.exit(sys.version_info < (3, 10))' 2>/dev/null; then python=$p; break; fi
    done
    [[ -n $python ]] || stop "no Python 3.10 or newer on this PC" "Install Python from python.org, then run it again in a new terminal window."
    find_py() { py=$venv/bin/python; [[ -x $py ]] || py=$venv/Scripts/python.exe; "$py" -c 'import pip' 2>/dev/null; }
    # one that a broken-off command left half made is made anew
    find_py || { "$python" -m venv --clear "$venv" && find_py; } || stop "Python cannot make its folder $venv" "If a line above names a package to install, as Ubuntu's Python does, install that. Else see that this PC has room. Then run it again."
    "$py" -c 'import serial, numpy' 2>/dev/null || "$py" -m pip install --quiet --disable-pip-version-check pyserial numpy ||
        stop "pyserial and numpy could not be fetched" "Check this PC's internet connection, then run it again."
}

prepare() {
    local not="the servos are not all"
    [[ -z ${1:-} ]] || not="the servo for $1 is not"
    pc_python
    (umask 077 && mkdir -p "$HOME/so-duck-record/servos")
    cd "$here"
    "$py" -u -m soduck prepare ${1:+"$1"} --dir "$HOME/so-duck-record/servos" || stop "$not prepared (see above)" "Do what the line above says, then run it again."
    if [[ -n ${1:-} ]]; then
        echo "$1" >> "$HOME/so-duck-record/prepared"                 # the next stage or walk asks whether it went in (servos_to_duck)
        printf '\nPASS: the servo for %s is prepared.\n' "$1"
        return
    fi
    printf '\nPASS: the seven servos are prepared. Next: CONVERSION.md.\n'
}
if [[ $what == prepare ]]; then prepare "${2:-}"; exit 0; fi

PASSPHRASE='eval "$(ssh-agent -s)" && ssh-add'
first_contact() {  # on a PC that does not know the Duck: asks for its address once and keeps it. It changes no login, on the PC or the Duck
    local at name new said
    printf '\n>>> This PC does not know the Duck yet. Type its user name, an @ and its address, as you use them for ssh: '
    IFS= read -r at || at=
    [[ $at =~ ^[[:space:]]*(ssh[[:space:]]+)?([A-Za-z0-9._-]+@[A-Za-z0-9._-]+)[[:space:]]*$ ]] ||
        stop "\"$at\" is not a user name and an address" "Run the same command again and type them with an @ between them, with the Japanese input off. The address is in your router's list of devices. On a phone's hotspot type the Duck's own name in its place, with .local behind it."
    at=${BASH_REMATCH[2]}
    # one command, not a login: a login starts the seller's walking program. ssh itself asks whether it is the Duck, the first time
    known=(-o BatchMode=no -o PreferredAuthentications=publickey "${opts[@]}")
    echo "   If ssh asks whether to go on connecting, type yes."
    name=$(ssh "${known[@]}" "$at" hostname < /dev/null) ||
        stop "this PC did not get into the Duck" "If the Duck was only just switched on, wait two minutes and run the same command again. If the line above says \"Permission denied\", the user name is another one, or this PC has no key for the Duck: type ssh-keygen -t ed25519 (only if this PC has no key yet; press Enter at each of its questions, for no passphrase), and then ssh-copy-id $at. That asks for the password of the Duck's own user, which came with the Duck, and shows nothing while you type. If it refuses it, look at the user name too. It then offers to try a login: do not, for on the Duck as you bought it each login starts its walking program once more. Then run the same command again. Otherwise see that the Duck and this PC are on the same network and that the address is right"
    said=$(LC_ALL=C ssh "${opts[@]}" "$at" true < /dev/null 2>&1) || true
    [[ $said != *"Permission denied"* ]] ||                        # the first command could ask for the key's passphrase, and no later one does
        stop "this PC's key for the Duck has a passphrase, and the stages cannot type it" "Type: $PASSPHRASE${SODUCK_KEY:+ \"${SODUCK_KEY/#\~/$HOME}\"}   It holds as long as this window is open. Then run the same command again here."
    said=$(ssh "${opts[@]}" "$at" sh -s 2>/dev/null <<<'if [ -d ~/Open_Duck_Mini_Runtime ] || grep -qa "Raspberry Pi" /proc/device-tree/model 2>/dev/null; then echo soduck-may-be; else echo soduck-is-not; fi') || true
    [[ $said != *soduck-is-not* ]] ||                              # "off" switches off whatever stands here
        stop "what answers at $at, $name, is not the Duck: it is no Raspberry Pi and has no Duck program. Nothing was done there" "Look the Duck's address up in your router's list of devices, then run the same command again."
    [[ $said == *soduck-may-be* ]] || stop "the connection to $at was lost" "Wait a minute, then run the same command again."
    new=$at
    if [[ $name =~ ^[A-Za-z0-9-]+$ ]]; then              # its name finds it when its address has changed, if this network knows names
        ssh "${known[@]}" "${at%%@*}@${name}.local" true < /dev/null 2> /dev/null && new+=" ${at%%@*}@${name}.local"
    fi
    SODUCK_TARGET=$new
    (umask 077 && mkdir -p "${env_file%/*}" && printf '\nSODUCK_TARGET="%s"\n' "$new" >> "$env_file")     # after a key that may stand there
    echo "   This PC knows the Duck from now on. Its address is in $env_file."
}

# shellcheck source=duck_ssh.sh
source "$here/duck_ssh.sh"

room() {  # on the Duck's memory card, before anything is put there
    local card again="If it says the same again, start a session on this repository and show it this line."
    card=$(remote <<<'df -Pk ~ | tail -n 1; if touch ~/.so_duck_room; then rm -f ~/.so_duck_room; echo writable; fi' 2>/dev/null) || return 0       # a link that is lost shows with the next command
    if [[ $card =~ ([0-9]+)[[:space:]]+[0-9]+% ]] && ((BASH_REMATCH[1] < 100000)); then
        stop "the Duck's memory card is full: $((BASH_REMATCH[1] / 1000)) MB left, and a stage needs 100" \
            "Run this one command, which throws away the system's old messages and the installers it has fetched, and then the stage's command again: ssh -t ${SODUCK_KEY:+-i \"$SODUCK_KEY\" }$target 'sudo journalctl --vacuum-size=20M; sudo apt-get clean'. $again"
    fi
    [[ $card == *writable* ]] ||
        stop "the Duck's memory card cannot be written: its system has made it read-only" "Switch the Duck off and on again, wait two minutes and run the stage's command again. $again"
}

# ------------------------------------------------------------------ the program, onto the Pi
policy_files() {  # the cleared policy and its contract, found on this PC by their checksums and kept in ~/.so-duck
    local want f aside= kind=none gate=${SODUCK_GATE:-$here/soduck/data/walk_gate.json} cleared
    [[ -s $gate ]] || return 0
    want=$(sed -n 's/.*"policy_sha256": *"\([0-9a-f]\{64\}\)".*/\1/p' "$gate" | head -n 1)
    [[ -n $want ]] || return 0
    # policy.found: whose copy it is. One put there by hand has none and is left alone; one from before the last git pull makes room
    # and stays aside until the new one is found: the Duck can go on with its own (send_program)
    if [[ -s $own/policy.found && $(cat "$own/policy.found") != "$want" ]]; then
        [[ ! -f $own/policy.onnx || $(sum256 < "$own/policy.onnx") != "$(cat "$own/policy.found") "* ]] || mv "$own/policy.onnx" "$own/policy.before"
        rm -f "$own/policy.found"
    fi
    if [[ ! -f $own/policy.onnx ]]; then
        echo "== looking for the walking policy on this PC; with many files that takes some minutes"
        while IFS= read -r -d '' f; do
            [[ $(sum256 < "$f") == "$want "* ]] || continue
            cp "$f" "$own/policy.onnx.part" && echo "$want" > "$own/policy.found" && mv "$own/policy.onnx.part" "$own/policy.onnx"
            echo "== the walking policy: $f"
            break
        done < <(find "$HOME" -name '*.onnx' -type f -size -50M -print0 2>/dev/null)
    fi
    if [[ -f $own/policy.onnx && $(sum256 < "$own/policy.onnx") == "$want "* ]]; then
        cleared=$(sed -n 's/.*"contract_sha256": *"\([0-9a-f]\{64\}\)".*/\1/p' "${gate%/*}/cleared/$want.json" 2>/dev/null | head -n 1) || true
        # the contract it was scored with, by its own checksum: another one of the same policy is not it
        its_contract() { if [[ -n $cleared ]]; then [[ $(sum256 < "$1") == "$cleared "* ]]; else grep -q "$want" "$1"; fi; }
        if [[ ! -f $own/policy.contract.json ]] || ! its_contract "$own/policy.contract.json"; then
            [[ ! -f $own/policy.contract.json ]] || mv "$own/policy.contract.json" "$own/policy.contract.not-taken-$(sum256 < "$own/policy.contract.json" | cut -c1-8).json"
            echo "== looking for its contract file"
            while IFS= read -r -d '' f; do
                its_contract "$f" || continue
                cp "$f" "$own/policy.contract.json.part" && mv "$own/policy.contract.json.part" "$own/policy.contract.json"
                echo "== its contract: $f"
                break
            done < <(find "$HOME" -name '*.contract*.json' -type f -size -1000k -print0 2>/dev/null)
        fi
        [[ -f $own/policy.contract.json ]] || kind=contract
    elif [[ ! -f $own/policy.onnx ]]; then
        kind=policy
    fi
    [[ $kind != none ]] || rm -f "$own/policy.before"
    [[ $kind != none && ( $what == [3-6] || $what == 1 && -s $own/policy.before ) ]] || return 0       # the others run no policy on the legs
    missing="the walking policy's $([[ $kind == policy ]] && echo "file is" || echo "contract file is") not on this PC"
    for f in "$own"/policy.contract.not-taken-*; do [[ $kind != contract || ! -e $f ]] || aside=$f; done
    [[ -z $aside ]] || missing+=" (what was there is not the one that the policy was scored with: $aside)"
    save_it="Save the policy file (SHA-256 ${want:0:12}...) and its contract file anywhere in your home folder ($HOME), but not in this repository's folder, then run it again (OWNER_TASKS.md, section 5)."
    [[ -s $own/policy.before ]] || stop "$missing" "$save_it"
    echo "   note: $missing. It is a newer one than the Duck was brought up with, and the Duck can go on with its own"
}
missing='' save_it=''

end_what_runs() {
    remote <<'EOF'
# A stage whose connection was lost can still be running there, on the same servos. It ends as by Ctrl-C.
stages() {
    local p
    for p in /proc/[0-9]*; do
        if [[ $(readlink "$p/cwd" 2>/dev/null) == "$(cd && pwd -P)"/so_duck* ]] && grep -qzxE 'soduck|soduck_walk\.py' "$p/cmdline" 2>/dev/null; then echo "${p#/proc/}"; fi
    done
}
end=$((SECONDS + 20))
for p in $(stages); do echo "   ending what still ran on the Duck, up to 20 s. If the robot stands or holds its arm up, hold it by its body with one hand, and press the stop with the other once it stands still: the arm drops"; kill -INT "$p" 2>/dev/null || true; done
while [[ -n $(stages) ]]; do
    ((SECONDS < end)) || { echo "STOP: an earlier stage or walk is still running on the Duck. Switch the Duck off and on again."; exit 1; }
    sleep 1
done
EOF
}

send_program() {
    local make=$own/upstream part f
    missing='' save_it=''                                # looked for again: the files can have been saved since the first look
    policy_files
    end_what_runs
    local made theirs
    made=$(git -C "$here" log -1 --format=%ct -- . 2>/dev/null) || made=''
    theirs=$(remote <<<'cat ~/so_duck/made 2>/dev/null' 2>/dev/null) || theirs=''
    if [[ $made =~ ^[0-9]+$ && $theirs =~ ^[0-9]+$ ]] && ((theirs > made)) && ! same_program; then       # a second PC, which nobody has brought up to date
        printf "\n>>> The program on the Duck is newer than this PC's. The older one does not know everything that the newer one has written down.\n"
        ! yes_or_no "Leave the newer one on the Duck, and bring this PC up to date first?" ||
            stop "this PC's program is older than the Duck's" "The stop stays pressed. git switch main, then git pull, both in the repository's folder; then run the same command again."
    fi
    if [[ ! -d $make ]]; then
        rm -rf "$make.part"
        git clone --quiet "${SODUCK_UPSTREAM:-$UPSTREAM}" "$make.part" || stop "upstream's runtime could not be fetched" "Check this PC's internet connection, then run it again."
        mv "$make.part" "$make"
    fi
    part=$(mktemp -d)
    sending=$part                                        # it holds the walking policy: a Ctrl-C takes it away too
    mkdir "$part/runtime"
    # autocrlf off: the program checks that the walking script is upstream's to the byte
    git -C "$make" -c core.autocrlf=false archive "$BASE" scripts mini_bdx_runtime | tar -xf - -C "$part/runtime"
    cp "$here/fork/soduck_walk.py" "$part/runtime/scripts/"
    tar -cf - -C "$here" --exclude=__pycache__ --exclude=.pytest_cache --exclude=tests . | (mkdir "$part/robot" && tar -xf - -C "$part/robot")
    [[ -z $made ]] || echo "$made" > "$part/made"
    for f in policy.onnx policy.contract.json policy.cleared.json; do [[ ! -f $own/$f ]] || cp "$own/$f" "$part/"; done
    tar -czf - -C "$part" . | ssh "${opts[@]}" "$target" 'rm -rf ~/so_duck.new && mkdir ~/so_duck.new && tar -xzf - -C ~/so_duck.new'
    rm -rf "$part"
    # A pass from stage 3 on is the program's that took it (stage.py, passed): the newer one is not put there before that is said.
    local lost code=0
    lost=$(remote <<<'cd ~/so_duck.new/robot || exit 1; [[ -f ~/so_duck/robot/soduck/stage.py ]] || exit 0; PYTHONPATH=~/so_duck.new/robot:~/so_duck_lib ~/.virtualenvs/open-duck-mini-runtime/bin/python -c "from soduck import stage; from pathlib import Path; print(stage.undone_by_this(stage.RECORD, Path.home() / \"so_duck/robot/soduck\"))" 2>/dev/null') || code=$?
    ((code != 255)) || stop "the connection to the Duck was lost"
    ((code == 0)) || stop "the program of this PC does not start on the Duck, so the one that is on it stays" "Start a session on this repository and show it these lines."
    if [[ -n $lost && $what == [3-6] ]]; then
        printf '\n>>> The program or the stored motions on this PC are not those that the Duck was brought up with (its stages %s).\n    With the new ones those stages come again. Take the new ones if a session mended something for you, or if you want what is new and have the evenings. After a repair n is the shorter way: with the new ones no step counts that passed before it.\n' "$lost"
        yes_or_no "Take the new ones? n goes on with those on the Duck." || { remote <<<'for f in policy.onnx policy.contract.json policy.cleared.json; do [[ -s ~/so_duck/$f || ! -s ~/so_duck.new/$f ]] || cp ~/so_duck.new/$f ~/so_duck/; done; rm -rf ~/so_duck.new'; echo "It goes on with those on the Duck."; return 0; }
    fi
    if [[ -n $missing && $what == 1 ]]; then             # a new card holds no policy to go on with, and stage 1 needs none
        code=0
        remote <<<'[[ -s ~/so_duck/policy.onnx ]] || exit 9' || code=$?
        ((code != 255)) || stop "the connection to the Duck was lost"
        ((code != 9)) || missing=''
    fi
    if [[ -n $missing ]]; then
        [[ $what == 1 || -z $lost ]] && remote <<<'[[ -s ~/so_duck/policy.onnx && -f ~/so_duck/robot/soduck/stage.py ]] && rm -rf ~/so_duck.new' ||
            stop "$missing" "$save_it Or answer n, if it asks whether to take the new ones."
        echo "It goes on with the program and the policy that are on the Duck."
        return 0
    fi
    remote <<EOF
$COMMON
set -e
new=~/so_duck.new/runtime/scripts
# The IMU's calibration: one made in stage 1 (in so_duck.old if the Duck went off while the two were swapped), else the seller's. The policy: the seller's official one.
for f in ~/so_duck/runtime/scripts/imu_calib_data.pkl ~/so_duck.old/runtime/scripts/imu_calib_data.pkl "\$RUNTIME/scripts/imu_calib_data.pkl" "\$RUNTIME/imu_calib_data.pkl"; do
    if [[ -s \$f ]]; then cp "\$f" "\$new/"; break; fi
done
cp "\$RUNTIME/scripts/BEST_WALK_ONNX_2.onnx" "\$new/"
# The Duck's own walking policy, if this PC sent none, or its contract, if this PC has only the policy: it can be the only copy.
# What cleared it comes with the program, so an older policy.cleared.json is not carried on beside a policy from this PC: policy.py would not choose.
for d in ~/so_duck ~/so_duck.old; do
    [[ -s \$d/policy.onnx ]] || continue
    its=
    if [[ ! -s ~/so_duck.new/policy.onnx ]]; then its="policy.onnx policy.contract.json policy.cleared.json"; elif cmp -s "\$d/policy.onnx" ~/so_duck.new/policy.onnx; then its=policy.contract.json; fi
    for f in \$its; do [[ -s ~/so_duck.new/\$f || ! -s \$d/\$f ]] || cp "\$d/\$f" ~/so_duck.new/; done
    break
done
"\$PY" -c 'import serial' 2>/dev/null || [[ -d ~/so_duck_lib/serial ]] || "\$PY" -m pip install --quiet --target ~/so_duck_lib pyserial==3.5 ||
    { echo "The Duck could not fetch pyserial, which it needs once: does the Wi-Fi it is on reach the internet?" >&2; exit 1; }
rm -rf ~/so_duck.old
[[ ! -d ~/so_duck ]] || mv ~/so_duck ~/so_duck.old
mv ~/so_duck.new ~/so_duck
sync                              # the only copy of a calibration made in stage 1 may be in the folder that goes now
rm -rf ~/so_duck.old
mkdir -p ~/so_duck_record/stage1
EOF
}

UNCOUNTED="note: the Duck's count of the hours walked could not be compared with this PC's copy. If it says less than you know, run the same command again"
hours_kept() {  # the count of the hours that the printed parts have walked: a copy of it here, and back onto a card that lost it
    local kept=$HOME/so-duck-record/hours.json code=0
    if [[ -s $kept ]]; then
        { remote <<<'mkdir -p ~/so_duck_record' && copy "$kept" "$target:so_duck_record/hours_from_pc.json"; } 2>/dev/null || { echo "$UNCOUNTED"; return 0; }
        remote <<<'cd ~/so_duck/robot && PYTHONPATH=~/so_duck/robot:~/so_duck_lib ~/.virtualenvs/open-duck-mini-runtime/bin/python -m soduck hours --kept ~/so_duck_record/hours_from_pc.json' 2>/dev/null || code=$?
        if ((code == 3)); then           # what is on the Duck does not replace it unseen
            [[ ! -e $kept.not-taken ]] || mv "$kept.not-taken" "$kept.not-taken-before-$(date +%Y%m%d-%H%M%S)"
            mv "$kept" "$kept.not-taken"
        elif ((code)); then
            echo "$UNCOUNTED"
            return 0
        fi
    fi
    remote <<<'[[ -s ~/soduck_hours.json ]]' 2>/dev/null || return 0
    (umask 077 && mkdir -p "${kept%/*}") && copy "$target:soduck_hours.json" "$kept.part" 2>/dev/null && mv "$kept.part" "$kept" || true
}

same_program() {  # whether the Duck runs the program that is on this PC
    local list='find soduck -type f \( -name "*.py" -o -name "*.json" \) | LC_ALL=C sort | tr "\n" "\0" | xargs -0 cat' theirs
    theirs=$(remote <<<"cd ~/so_duck/robot && $list | sha256sum" 2>/dev/null) || return 0
    [[ ${theirs%% *} == "$(cd "$here" && eval "$list" | sum256 | cut -d' ' -f1)" ]]
}

on_pi() {  # folder below ~/so_duck, the program: with this terminal as its own. Without -ixon a Ctrl-S would hold up what it prints, and so the loop that holds the robot up
    # Raspberry Pi OS makes up for missed upgrades and rebuilds soon after it is switched on, which is when the Duck walks: not until the next start
    ssh -t "${opts[@]}" "$target" "stty -ixon 2>/dev/null; sudo -n iw dev wlan0 set power_save off 2>/dev/null; sudo -n systemctl stop apt-daily.timer apt-daily-upgrade.timer man-db.timer 2>/dev/null; cd ~/so_duck/$1 && PYTHONPATH=~/so_duck/robot:~/so_duck_lib SDL_VIDEODRIVER=dummy ~/.virtualenvs/open-duck-mini-runtime/bin/python -u ${*:2}"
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
    echo "== copying the Pi's card to this PC, up to an hour; nothing to do but to stay in the room, for the battery feeds the Pi"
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
    local count name pass add ours
    count=$(remote <<<'command -v nmcli >/dev/null || { echo none; exit 0; }; nmcli -t -f TYPE connection show | grep -c wireless || true')
    if [[ $count == none ]]; then net="not added: this system has no NetworkManager"; return; fi
    ours=$(remote <<<'nmcli -t -f NAME connection show | grep -cx so-duck-second || true')
    if [[ $ours == 1 ]]; then
        printf '\n>>> The Duck knows a second Wi-Fi network from you: %s. Is that right, with its password? Then only press Enter. To type both anew, first its name: ' "$(remote <<<'nmcli -g 802-11-wireless.ssid connection show so-duck-second' || true)"
    elif ((count >= 2)); then
        # The seller's own is on a bought Duck beside the one at home, and counted as the second it hid the question.
        printf '\n>>> The Duck knows these Wi-Fi networks:\n'
        remote <<<'nmcli -t -f NAME,TYPE connection show | sed -n "s/:[^:]*wireless$//p" | sed "s/^/      /"' || true
        printf '    If one of them is there where you may take the robot, such as your phone'\''s hotspot, only press Enter. If none is, type the name of one that is: '
    else
        printf '\n>>> The Duck knows one Wi-Fi network. A second one, such as your phone'\''s hotspot, lets you reach it elsewhere.\n    Type its name, or only press Enter to go on without: '
    fi
    IFS= read -r name
    [[ $ours != 1 || ! $name =~ ^([yY]|[yY]es)$ ]] || name=''      # the answer that every other question takes
    if [[ -z $name && $ours == 1 ]]; then net="$count networks known, a second one of yours among them"; return; fi
    if [[ -z $name ]]; then net="$count network$( ((count == 1)) || echo s) known, no other one wanted"; return; fi
    printf '    Its password (not shown; Enter alone for an open network): '
    IFS= read -rs pass
    echo
    # On the input of ssh and of the one shell that sudo starts: never on a command line of this PC, in no file of this record,
    # and not in the Pi's log, where sudo writes what it was called with. nmcli has it as an argument for the moment it runs.
    add='IFS= read -r name; IFS= read -r pass; key=()
        [[ -z $pass ]] || key=(wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$pass")
        nmcli connection delete so-duck-new >/dev/null 2>&1
        nmcli connection add type wifi con-name so-duck-new ssid "$name" connection.autoconnect yes connection.autoconnect-priority -10 "${key[@]}" >/dev/null 2>&1 &&
        [[ $(nmcli -g connection.autoconnect connection show so-duck-new) == yes ]] || exit 1
        nmcli connection delete so-duck-second >/dev/null 2>&1
        nmcli connection modify so-duck-new connection.id so-duck-second'         # the old one goes once the new one is taken
    if printf '%s\n%s\n' "$name" "$pass" | ssh "${opts[@]}" "$target" "sudo -n bash -c $(printf %q "$add")"; then
        net="a second network is stored; the Duck joins it when the first is not there"
    else
        net="not added: the Pi refused it (a password has 8 characters or more). What it knew before, it still knows; nothing in the bring-up needs more"
    fi
}

older_card() {  # whether the Duck's card is an older copy than what this PC last saw: its passes are of another robot then
    local kept=$HOME/so-duck-record/stages/stages.json
    [[ -s $kept ]] || return 1
    local code=0
    remote <<<'mkdir -p ~/so_duck_sitting' && copy "$kept" "$target:so_duck_sitting/stages_from_pc.json" 2>/dev/null || stop "the connection to the Duck was lost"
    remote <<'EOF' || code=$?
python3 - <<'PY'
import json, os, sys
own, kept = os.path.expanduser("~/so_duck_record/stages.json"), os.path.expanduser("~/so_duck_sitting/stages_from_pc.json")
try:
    seen = json.load(open(kept))
    seen, passed = seen.get("saved", 0) + 0, bool(seen.get("passed"))
except (OSError, ValueError, AttributeError, TypeError):
    sys.exit(8)
try:
    has = json.load(open(own)).get("saved", 0) + 0
except (OSError, ValueError, AttributeError, TypeError):
    sys.exit(9 if passed else 0)
sys.exit(7 if has + 2 < seen else 0)                         # one or two may be a power cut while the card still wrote
PY
EOF
    case $code in
        0) return 1 ;;
        7) return 0 ;;
        8) echo "   note: this PC's own copy of what the Duck has passed cannot be read: $kept. It is made anew after this command"; return 1 ;;
        9) [[ $what != 1 ]] ;;                               # a card without passes, and this PC has seen some: stage 1 begins there, nothing else
        *) stop "the connection to the Duck was lost" ;;
    esac
}

count_on() {  # stage 1 on a card without passes: its count goes on from this PC's, or after a lost connection it would look like an older card itself
    local kept=$HOME/so-duck-record/stages/stages.json
    [[ -s $kept ]] || return 0
    remote <<<'mkdir -p ~/so_duck_sitting ~/so_duck_record' && copy "$kept" "$target:so_duck_sitting/stages_from_pc.json" 2>/dev/null || return 0
    remote <<'EOF' || true
python3 - <<'PY'
import json, os
own, kept = os.path.expanduser("~/so_duck_record/stages.json"), os.path.expanduser("~/so_duck_sitting/stages_from_pc.json")
try:
    json.load(open(own))["steps"]
except (OSError, ValueError, KeyError, TypeError):              # none, or damaged
    was = json.load(open(kept))
    json.dump({"steps": {}, "passed": {}, "saved": was.get("saved", 0), **{k: True for k in ("unmended", "look") if was.get(k)}, **{"floor": was["floor"] for _ in [1] if was.get("floor") is not None}}, open(own, "w"))
PY
EOF
}

leg_zeros_back() {  # a card written anew has the zeros from before stage 1: those of a leg servo replaced since are in this PC's copy
    remote <<<'[[ ! -e ~/so_duck_record/stages.json && -s ~/duck_config.json ]]' || return 0
    if [[ ! -s $rec/duck_config_of_the_card.json ]]; then           # the first stage 1: what the copy of the card has
        copy "$target:duck_config.json" "$rec/duck_config_of_the_card.json"
        if [[ -s $rec/duck_config.json && -s $rec/stages.json ]] && ! cmp -s "$rec/duck_config.json" "$rec/duck_config_of_the_card.json"; then
            cp "$rec/duck_config.json" "$rec/duck_config_before_this_card.json"
            echo "   note: the Duck's own configuration is not the one this PC last saw, which is kept as $rec/duck_config_before_this_card.json. If a leg servo was replaced and its zero went with the old card, stage 3 asks for it again."
        fi
        return 0
    fi
    [[ -s $rec/duck_config.json && -s $rec/stages.json ]] || return 0
    copy "$rec/duck_config.json" "$target:so_duck_sitting/duck_config_from_pc.json"
    copy "$rec/duck_config_of_the_card.json" "$target:so_duck_sitting/duck_config_of_the_card.json"
    remote <<'EOF' || echo "note: this PC's copy of the leg servos' zeros could not be looked at"
python3 - <<'PY'
import json, os, shutil
own, kept = os.path.expanduser("~/duck_config.json"), os.path.expanduser("~/so_duck_sitting/duck_config_from_pc.json")
data, old, card = (json.load(open(p)) for p in (own, kept, os.path.expanduser("~/so_duck_sitting/duck_config_of_the_card.json")))
zeros, old, card = data.setdefault("joints_offsets", {}), old.get("joints_offsets") or {}, card.get("joints_offsets") or {}
new = {k: v for k, v in old.items() if abs(v - zeros.get(k, 0.0)) > 1e-6}
older = os.path.expanduser("~/so_duck_record/older_card")
if new and zeros != card and not os.path.exists(older):           # neither the copy of the card nor this PC's: a hand has set them since
    print("   note: the leg servos' zeros on the Duck are not those that this PC last saw (" + ", ".join(sorted(new)) + "). They stay as they are; stage 3 looks at them")
elif new:
    zeros.update(new)
    shutil.copy2(own, own + ".of_the_older_card")
    json.dump(data, open(own + ".part", "w"), indent=2)
    os.replace(own + ".part", own)
    print("   this card is an older one: the zeros of " + ", ".join(sorted(new)) + ", stored since, are put back from this PC's copy")
if os.path.exists(older):
    os.remove(older)
PY
EOF
}

stage1_pc() {
    local copied="" net="" boot="" found
    reach
    room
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
    if older_card; then
        remote <<<'cd ~/so_duck_record && mv stages.json "stages_of_an_older_card_$(date +%s).json" && touch older_card' || stop "the Duck does not answer"
        echo "   this card is an older copy than what this PC last saw of the Duck: the passes on it are put aside, and the stages begin anew"
    fi
    leg_zeros_back
    count_on
    copy "$target:so_duck_sitting/so_duck_capture.json" "$target:duck_config.json" "$rec/stage1/"
    echo "== putting the program beside the seller's"
    send_program
    servos_to_duck
    found=$(remote <<<'cd ~/so_duck/robot && python3 -m soduck.boot off') || refused $? "$found" "Start a session on this repository and give it this line."
    echo "   $found"
    if [[ $found == *"switched off in"* ]] || ! remote <<<'[[ -f ~/so_duck_record/stage1/boot_checked ]]'; then
        restart || stop "the Pi did not come back after its restart" "Switch the Duck off and on again, wait two minutes and run it again."
        boot=$(remote <<<'cd ~/so_duck/robot && python3 -m soduck.boot check && touch ~/so_duck_record/stage1/boot_checked') ||
            refused $? "$boot" "Start a session on this repository and give it $rec/stage1/so_duck_capture.json: it lists what starts by itself."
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
both_from_duck() {  # its passes and its configuration into this folder: both or neither, for a card written anew has no passes and an older configuration
    local new ok=1
    new=$(mktemp -d "$1/new.XXXXXX") || return 1
    if copy -p "$target:so_duck_record/stages.json" "$target:duck_config.json" "$new/" 2>/dev/null && [[ -s $new/stages.json && -s $new/duck_config.json ]] &&
        mv "$new/stages.json" "$new/duck_config.json" "$1/"; then ok=0; fi
    rm -f "$new/stages.json" "$new/duck_config.json"
    rmdir "$new" 2>/dev/null || true
    return "$ok"
}

fetch() {  # the stage's results, and what stage 2 needs on this PC
    local try
    rm -f "$rec/stage$1"/{for_a_session.zip,until_the_stop.jsonl.gz,said.txt,pi.json,at_stop.json}      # an earlier stop's, unless the Duck still has them
    for try in 1 2 3; do
        if copy -p -r "$target:so_duck_record/stage$1" "$rec/" 2>/dev/null && both_from_duck "$rec"; then
            rm -f "$rec/not_fetched"
            return 0
        fi
        sleep 5
    done
    echo "$1" > "$rec/not_fetched"
    return 1
}

asks_kept() {  # what the Duck knows after a walk, an inspection or a new part, for stage 2, which runs without it: passes taken back, and what is to be asked
    local to=$HOME/so-duck-record/stages
    mkdir -p "$to" || return 0
    if [[ ${1:-} != lost ]] && both_from_duck "$to"; then return 0; fi
    [[ -e $to/not_fetched ]] || echo 1 > "$to/not_fetched" || true
}

for_a_session() {  # the folder of the stage's results on this PC: names the one file that a session needs, if the stop left one
    local file=$1/for_a_session.zip
    [[ -s $file ]] || return 0
    [[ -z $(command -v cygpath) ]] || file=$(cygpath -w "$file")
    echo "If a session is to look into it, give it this one file: $file"
}

first_look() {  # before the program of this repository is on the Duck: whether its computer is what stage 1 takes for granted, while its head is still on
    local said code=0
    said=$(ssh "${opts[@]}" "$target" '[[ ! -e ~/so_duck/robot ]] || exit 5; timeout -k 5 40 python3 -' < "$here/first_look.py" 2> /dev/null) || code=$?
    case $code in
        0) printf "The Duck's computer, as the plan expects it:\n%s\n" "$said" ;;
        3) printf "The Duck's computer differs from what the plan expects:\n%s\n   It goes off all the same. Before anything is printed or ordered, and before the Duck is taken apart, start a session on this repository and show it these lines.\n" "$said" ;;
        5) ;;                                            # it was looked at before, and has this program since
        *) echo "The Duck's computer could not be looked at ($code). It goes off all the same. Before anything is printed or ordered, and before the Duck is taken apart, switch it on and run this once more; if it says so again, start a session on this repository." ;;
    esac
}
let_go() {  # a y at the end of an evening, with the robot still standing on stiff legs: the Pi went off, and it fell at the power switch
    local n code
    for n in 1 2; do
        code=0
        remote <<<'[[ -f ~/so_duck/robot/soduck/cli.py ]] || exit 0; cd ~/so_duck/robot && PYTHONPATH=~/so_duck/robot:~/so_duck_lib ~/.virtualenvs/open-duck-mini-runtime/bin/python -m soduck holds --port /dev/ttyACM0' >/dev/null 2>&1 || code=$?
        ((code == 4)) || return 0
        pause "The servos still hold. Without power they let go, and the robot falls from where it stands. Set it on its stand, or hold it by its body with one hand, and press the stop with the other: the arm drops."
    done
}

switch_off() {
    let_go
    if shut_down; then echo "Switch the power off now, one hand on the robot's body."; else echo "The Pi did not confirm. Wait until its green light has stopped flashing, then switch the power off, one hand on the robot's body. If it goes on for two minutes, the Pi has refused: switch the power off all the same, as the Duck always was, and tell a session these lines."; fi
}

arm_on_pc() {  # stage 2: the Duck is off, and the arm's own board is at this PC's USB
    pc_python
    [[ -s $rec/stages.json || -e $rec/not_fetched ]] || echo 1 > "$rec/not_fetched"       # another PC, or a new one: stage 1's pass is on the Duck
    if [[ -e $rec/not_fetched ]]; then
        pause "Stage $(cat "$rec/not_fetched")'s results are still on the Duck. Switch it on, the stop pressed."
        reach
        if ! remote <<<'[[ -s ~/so_duck_record/stages.json ]]' && remote <<<true; then
            stop "stage 1 has not passed on this Duck" "Before the arm goes on: bash robot/stage.sh 1. If the arm is on, take it off first (MAINTENANCE.md, Inside the body)."
        fi
        ! older_card || stop "$OLD_CARD" "$SINCE"
        fetch "$(cat "$rec/not_fetched")" || stop "the results could not be fetched from the Duck"
        switch_off
    fi
    pause "$before"
    local mine=$HOME/so-duck-record/arm code=0 list=$HOME/so-duck-record/prepared
    mkdir -p "$mine"
    echo 2 > "$begun"
    cd "$here"
    if [[ -s $list ]] && ! cmp -s "$list" "$mine/prepared_asked"; then         # once each
        "$py" -c 'import sys; from soduck import handover; handover.servos_new(open(sys.argv[2]).read().split(), sys.argv[1], on_pc=True)' "$mine" "$list"
        cp "$list" "$mine/prepared_asked"
    fi
    "$py" -u -m soduck stage 2 --record "$mine" --config "$mine/duck_config.json" --fetched "$rec" || code=$?
    ended=yes
    ((code <= 1)) || printf '\nSTOP: the program ended by itself (%s).\nWhat to do: Support the arm with one hand and press the stop. Then run the same command again: it goes on from there.\n' "$code" >&2
    echo "Results: $mine/stage2"
    for_a_session "$mine/stage2"
    ((code == 0)) || exit 1
    rm -f "$begun"
    if [[ -s $list ]]; then                              # what was prepared so far is in, and stage 2 has measured the arm with it
        sed 's/:measured$//; s/$/:measured/' "$list" > "$list.new"
        mv "$list.new" "$list"
        cp "$list" "$mine/prepared_asked"
    fi
    printf '\n>>> Press the stop, and pull the supply'\''s mains plug. The Duck takes over what was found when stage 3 starts.\n'
    exit 0
}

sellers_program() {
    # Two programs on one servo bus. Stage 1 looked after a restart; what starts later, or was switched on since, shows here.
    echo "== seeing that the seller's program does not start, up to a minute"
    found=$(remote <<<'cd ~/so_duck/robot && python3 -m soduck.boot look || { rm -f ~/so_duck_record/stage1/boot_checked; exit 1; }') || {
        [[ $found == *"seller's program runs"* ]] || stop "the Duck could not be asked whether the seller's program runs"
        stop "$found" "First take the arm off, for stage 1 tips the robot (MAINTENANCE.md, Inside the body; the shell stays on). Then: bash robot/stage.sh 1. It restarts the Duck and finds what starts by itself. The stages after it follow."
    }
}

yes_or_no() {  # what is asked. 0: yes. An Enter alone is asked again: after a pass it meant yes once, and after a stop no
    local answer
    while printf '\n>>> %s Type y or n, then press Enter: ' "$1"; read -r answer; do
        case $answer in
            [yY]* | ｙ* | Ｙ* | はい* | いぇs* | いえs*) return 0 ;;            # the Japanese ones: with that input on
            [nN]* | ｎ* | Ｎ* | いいえ* | ん*) return 1 ;;
        esac
    done
    return 1
}

offer_off() {  # after a command that leaves the Duck on. One that is switching itself off already is not asked about
    remote <<<'[[ $(systemctl is-system-running 2>/dev/null) != stopping ]]' 2>/dev/null || return 0
    if yes_or_no "Do not touch the power switch yet. Type y only if all three are so: the robot is on its stand, in your hands or lying down, the stop is pressed, and this command shall switch the Duck's computer off now."; then switch_off; else echo "It stays on. Before its power goes off: bash robot/stage.sh off"; fi
}

walk_record() {  # the last walk's recording, from the Duck; one that went off with its walk, or could not be fetched, is fetched before the next
    local name names last at old kept=$HOME/so-duck-record/walks
    # under a name of its own first: the next walk writes over walk.jsonl
    names=$(remote <<<'cd ~/so_duck_record || exit 0
        [[ ! -s walk.jsonl ]] || mv walk.jsonl "walk-$(date -r walk.jsonl +%Y%m%d-%H%M%S).jsonl"
        for f in walk-*.jsonl; do [[ ! -s $f ]] || echo "$f"; done' 2>/dev/null) || return 0
    [[ -n $names ]] || return 0
    last=$(tail -n 1 <<<"$names")
    while IFS= read -r name; do
        [[ $name =~ ^walk-([0-9]+-[0-9]+)\.jsonl$ ]] || continue
        at=${BASH_REMATCH[1]}
        if ! { mkdir -p "$kept" && copy "$target:so_duck_record/$name" "$kept/$at.jsonl"; } 2>/dev/null < /dev/null; then
            rm -f "$kept/$at.jsonl" 2>/dev/null || true
            echo "note: the recording of $1 is not on this PC yet. It stays on the Duck, and the next walk's command fetches it. Is this PC's disk full?"
            return 0
        fi
        remote <<<"rm -f ~/so_duck_record/$name" || true
        [[ $name != "$last" ]] || echo "The last two minutes of $1: $kept/$at.jsonl"
        [[ $name == "$last" ]] || echo "The last two minutes of an earlier walk: $kept/$at.jsonl"
    done <<<"$names"
    for old in "$kept"/*.jsonl; do [[ $old == "$kept/$at.jsonl" ]] || gzip -f "$old" 2>/dev/null || true; done         # 8 MB each, and 0.3 MB so
}

servos_to_duck() {  # the servos that `prepare JOINT` has prepared here since: a new one has another zero, and nothing on the Duck knows of it
    local list=$HOME/so-duck-record/prepared names
    [[ -s $list ]] || return 0
    names=$(sort -u "$list" | tr '\n' ' ')              # those that stage 2 has measured since say so: only what the Duck measures is asked
    remote <<<"cd ~/so_duck/robot && PYTHONPATH=~/so_duck/robot:~/so_duck_lib ~/.virtualenvs/open-duck-mini-runtime/bin/python -c \"from soduck import handover; handover.servos_new('$names'.split())\"" ||
        stop "the Duck could not be told which servos were prepared anew ($names)"
    rm -f "$list"
}

arm_to_duck() {  # what stage 2 found on this PC, or that it was begun again and has not passed: the Duck takes it over before a later stage or a walk
    local mine=$HOME/so-duck-record/arm/stage2
    [[ -s $mine/for_the_duck.json ]] || { servos_to_duck; return 0; }
    remote <<<'mkdir -p ~/so_duck_record/stage2'
    copy "$mine/for_the_duck.json" "$target:so_duck_record/stage2/"
    [[ ! -s $mine/bus_arm.json ]] || copy "$mine/bus_arm.json" "$target:so_duck_record/stage2/"
    [[ ! -s $mine/loads.json ]] || copy "$mine/loads.json" "$target:so_duck_record/stage2/"
    servos_to_duck
}

walk() {  # the program that stage 5 passed with, as it is on the Duck: a newer one would have to be brought up first
    local code=0 why
    remote <<<'[[ -f ~/so_duck/runtime/scripts/soduck_walk.py && -f ~/so_duck/policy.onnx ]]' ||
        stop "the walking program is not on the Duck, or the Duck does not answer" "The stages come first, from bash robot/stage.sh 1 on (BRINGUP.md). If they have passed, see that the Duck is on, and run it again."
    end_what_runs
    arm_to_duck
    why=$(remote <<<'cd ~/so_duck/robot && PYTHONPATH=~/so_duck/robot:~/so_duck_lib ~/.virtualenvs/open-duck-mini-runtime/bin/python -c "from soduck import handover; print(handover.not_brought_up() or str())"') || why=""
    if [[ $why == *"stage.sh walk asks"* ]]; then        # a stop, a repair or a new servo left a question open. With y to all of it the passes stand
        code=0
        on_pi robot -m soduck asked || code=$?
        asks_kept                                        # an answer can take passes back, and stage 2 goes by this PC's copy
        ((code == 0)) || stop "what was changed is still to be answered" "The stop stays pressed. Run the same command again, type y or n to each question, then press Enter."
        why=$(remote <<<'cd ~/so_duck/robot && PYTHONPATH=~/so_duck/robot:~/so_duck_lib ~/.virtualenvs/open-duck-mini-runtime/bin/python -c "from soduck import handover; print(handover.not_brought_up() or str())"') || why=""
    fi
    [[ -z $why ]] || stop "not walking: $why" "The stop stays pressed. Do what it says, then run it again."          # before anything more is done by hand; the program itself looks too
    walk_record "the walk before"
    hours_kept
    same_program || echo "note: this PC has another version of the program than the Duck, which walks with the one that it was brought up with. Any stage from 3 on offers to change it, and says which stages then come again."
    sellers_program
    on_pi robot -m soduck hours || true
    ended=yes                                            # Ctrl-C from here on is a person's end of it
    pause "Look at the neck mount now, as the lines above say. If the robot fell since its last walk, look at the forearm link's two inner corners too. The stop stays pressed, and one hand round the robot's body. If a crack shows, something moves, it knocks, or the lines above ask for an inspection or new parts, end here with Ctrl-C: no walk, and no pickup either. So too if it was carried to another place since its last walk: the inspection first (MAINTENANCE.md, Taking it elsewhere). The Duck stays on then: bash robot/stage.sh off, before you open anything.
    Glasses on, no child or pet in the room, only people who have been told what to do (MAINTENANCE.md, Taking it elsewhere), the full bucket by the door. Smoke or hissing from the tail: everybody out, the door shut, 119.
    Then release the stop. The servos have power then, and stay limp until you hold A."          # the program looks for them once, as it starts
    printf '\nNext, hold A. If nothing happens, switch the gamepad on or change its batteries. The order of a walk, what the buttons do and what each message means: robot/OPERATOR.md. Ctrl-C here ends it, and the robot stays held.\n\n'
    on_pi runtime/scripts soduck_walk.py --onnx_model_path '~/so_duck/policy.onnx' --record '~/so_duck_record/walk.jsonl' || code=$?
    ended=yes
    if ((code == 255)); then
        asks_kept lost
        printf '\nThe Duck does not answer any more. If you held B in Park, that is it switching off: wait until its green light has stopped flashing, then switch the power off. The recording is fetched before the next walk.\nIf not: hold the robot by its body with one hand and press the stop with the other: the arm drops. Then run the same command again.\n' >&2
        exit 1
    elif ((code > 2)) || ((code == 1)); then
        printf '\nSTOP: the walking program ended by itself (%s).\nWhat to do: Hold the robot by its body with one hand and press the stop with the other: the arm drops. Then run the same command again. If it repeats, start a session on this repository and show it these lines.\n' "$code" >&2
    fi
    walk_record it
    hours_kept
    asks_kept
    ((code != 2)) || printf '\nPress the stop.\n'
    offer_off
    ((code == 0)) || exit 1
}

ON_STAND="clamp the stand to the table at both back corners and set the robot on it, both soles in their outlines on the blocks, and last press the belly onto the plate's tape"
MAT="Open the play mat: the robot will stand on its middle, and the stand goes wholly beside it."
[[ $what != walk ]] || MAT="The robot walks on a hard, level, bare floor, two metres clear, with no mat: on the mat it falls far more often. For a pickup alone it is the mat, the board and the template instead (robot/OPERATOR.md, A walk)."
ON_FLOOR="Set the stand on the floor, without its clamps, its middle 1.3 m from where the robot will stand, so that the stop with its 2 m lead lies between the two within reach of both. Set the robot on the stand, both soles in their outlines on the blocks, and last press the belly onto the plate's tape"
HELD="see that the stand's cord holds it down round the foot of the arm's mount, pulled tight again (spikes/stand/REPORT.md)"
GOES_ON="This stage was begun before and did not end. If nothing was unplugged or moved since, it goes on where it was:"
OFF="Before anything is plugged: the stop pressed, the Duck's power switch off, the 7.5 V supply's mains plug pulled. Then"
case $what in  # what is done by hand before the power comes on; no plug is touched after it
    1) before="The full bucket by the door, and stay in the room: the cells were just out of the robot. This stage tips the robot on its nose and its side, so it is run without the arm: if the arm is on the Duck, take it off first (MAINTENANCE.md, Inside the body, step 1). Plug the stop's lead into the Duck, the stop pressed, and set the robot on its stand, clamped to the table at both back corners, without the blocks under its feet, and press the belly onto the plate's tape. Switch the Duck on with its battery charged, the stop still pressed: no servo has power." ;;
    2) before="$OFF $ON_STAND, the arm on its mount (hollow/BUILD.md, steps 4 to 11), and $HELD. Put the arm's own board on a box about 15 cm high beside the stand. Unplug the stop's lead from the Duck and plug it into the adapter between the 7.5 V supply and that board; put its cap on the Duck's half. The arm's lead is the cable that comes out of the Duck's roof. If its plug is in the shoulder yaw servo, pull that plug straight down out of the servo and tape it onto the roof. The other cable, which goes up into the arm, stays in. Then connect the board to the socket that is free now, from below, with one of the 40 cm servo cables, and by USB to this PC. Have at hand: the angle gauge, a ruler, and the 100 g weight on some 70 cm of thread. See once more that both clamps and the cord are tight: a hand that pulls sideways at the gripper with less than 1 kg tips a loose stand. Then the mains plug in again. The Duck stays off for this whole stage." ;;
    3) before="$OFF $ON_STAND, and $HELD. At the shoulder yaw servo, pull the plug of the arm's own board straight down and out, and put the arm's lead there, which comes out of the Duck's roof. Plug the stop's lead back into the Duck. Lay the arm on its pad, the jaw closed. Switch the Duck on with its battery charged full, for this stage runs on it for more than an hour, the stop still pressed." ;;
    gamepad) before="The stop pressed, the robot on its stand, and the arm, if it is on, on its pad. Switch the Duck on, if it is off." ;;
    [4-6] | walk) before="The stop pressed, the stand's hold-down cord taken off. $MAT $ON_FLOOR. Lay the arm on its pad, the jaw closed. Switch the Duck on, if it is off, with its battery charged, the stop still pressed." ;;
esac
[[ $what != walk ]] || before="$before
    Fold the tether's cord round the foot of the arm's mount and lead it over the roof's right rear, the stop's lead along it. The gamepad on, fresh batteries for it at hand, the PC within reach on its mains lead: neither is to fall asleep."
OLD_CARD="the Duck's card is an older copy: this PC has seen more of the Duck than the card knows"
SINCE="The stop stays pressed. What was replaced, set or passed since is not on that card, so the stages come again from the first: take the arm off (MAINTENANCE.md, Inside the body), then bash robot/stage.sh 1. It puts back what this PC has kept."
# The last command here was this same stage, and it did not pass: then nothing has to be plugged again.
begun=$HOME/so-duck-record/begun
if [[ $what == [1-3] && $(cat "$begun" 2>/dev/null) == "$what" ]]; then
    case $what in
        1) still="the stop pressed, the Duck on its stand without the blocks, the arm off it, and switched on, its battery charged" ;;
        2) still="the stop pressed, both clamps and the cord tight, the supply's mains plug in, the Duck switched off" ;;
        3) still="the stop pressed, both soles in their outlines, the cord tight, the arm on its pad with the jaw closed, and the Duck switched on, its battery charged" ;;
    esac
    before="$GOES_ON see that it still stands so: $still. Then press Enter.
    If something was unplugged or moved: $before"
fi
[[ $what != [1-6] && $what != walk && $what != inspected && $what != changed && $what != prepare && $what != gamepad ]] || rm -f "$begun"
[[ $what != [2-6] ]] || before="Glasses on, no child, pet or visitor in the room, the full bucket by the door. The PC on its mains lead, its lid open and its sleep switched off: if it falls asleep, the servos go on holding and nobody watches them. $before
    If you have to leave the room in the middle: Ctrl-C, then what it says. The same command goes on from there, also another day."
[[ $what != [3-6] ]] || policy_files          # what is missing is said before anything is done by hand
[[ $what == inspect* || $what == changed || $what == off || $what == 2 ]] || pause "$before"
ended= sending=
trap '[[ -z $sending ]] || rm -rf "$sending"; [[ -n $ended ]] || printf "\nSTOP: the command did not get to its end (see above).\nWhat to do: Press the stop, then run the same command again.\n" >&2' EXIT
if [[ $what == inspect* || $what == changed ]]; then
    asked="soduck hours"
    if [[ $what != inspection ]]; then
        part=
        if [[ $what == changed ]]; then           # the part's name comes before the hours
            [[ ${2:-} =~ ^[a-z]+$ ]] || stop "it does not say which part is new" "Type its name, as in: bash robot/stage.sh changed mount"
            part=$2
            shift
        fi
        [[ -z ${2:-} || $2 =~ ^[0-9]+(\.[0-9]+)?$ ]] || stop "\"$2\" is not a number of hours" "Type the hours alone, as in: bash robot/stage.sh $what ${part:+$part }1"
        asked="soduck inspected ${2:+--interval $2}"
        [[ $what == inspected ]] || asked="soduck changed $part ${2:+--limit $2}"
    fi
    reach
    [[ $what == inspection ]] || end_what_runs          # a walk that still runs would write down again what it knew at its start
    if [[ $what != inspection ]]; then
        room
        ! older_card || stop "$OLD_CARD" "$SINCE"         # it would answer for another robot, and this PC would take over what it knows
        [[ ${part:-} != cells ]] || remote <<<'grep -q "args.part == .cells." ~/so_duck/robot/soduck/cli.py' ||
            stop "the Duck's program is from before new cells could be written down" "No walk with the new cells yet. bash robot/stage.sh 3 comes first, which measures them, with the new program or with the Duck's own, and then the stages after it to 5."
    fi
    hours_kept
    code=0
    on_pi robot -m "$asked" || code=$?
    [[ $what == inspection ]] || asks_kept
    ((code != 255)) || stop "the connection to the Duck was lost"
    hours_kept
    offer_off
    ended=yes
    exit "$code"
fi
if [[ $what == off ]]; then
    reach                                                # it may ask for the address: nothing is typed with the robot in the other hand
    first_look
    pause "The Pi goes off now. The legs stay stiff: the servos let go only at the stop, or at the power switch if there is no stop yet. With a stop: if the robot hangs, stands or holds its arm up, hold it by its body with one hand, and press the stop with the other: the arm drops. Without one, wait for the line that says to switch the power off, and take it by its body then."
    switch_off
    ended=yes
    exit 0
fi
if [[ $what == gamepad ]]; then
    reach
    room
    ! older_card || stop "$OLD_CARD" "$SINCE"
    remote <<<'[[ -f ~/so_duck/robot/soduck/stage_pi.py ]]' || stop "the program is not on the Duck yet" "bash robot/stage.sh 1 puts it there. It asks for the gamepad about half an hour later: end it there with Ctrl-C if the gamepad does not join, and run this again."
    end_what_runs
    kept=$HOME/so-duck-record/gamepad
    remote <<<'rm -f ~/so_duck_record/gamepad/stage1/for_a_session.zip'         # of an earlier try
    rm -f "$kept/stage1/for_a_session.zip"
    code=0
    on_pi robot -m soduck gamepad || code=$?
    ((code != 255)) || stop "the connection to the Duck was lost"
    if ((code)) && mkdir -p "$kept" && copy -p -r "$target:so_duck_record/gamepad/stage1" "$kept/" 2>/dev/null; then for_a_session "$kept/stage1"; fi
    offer_off
    ended=yes
    exit "$code"
fi
if [[ $what == walk ]]; then
    reach
    room
    ! older_card || stop "$OLD_CARD" "$SINCE"
    walk
    exit 0
fi
record_folder "$HOME/so-duck-record/stages"
[[ $what != [13] ]] || echo "$what" > "$begun"
if [[ $what == 2 ]]; then
    arm_on_pc
elif [[ $what == 1 ]]; then
    stage1_pc
else
    reach
    room
    ! older_card || stop "$OLD_CARD" "$SINCE"
    echo "== bringing the program on the Duck up to date"
    send_program
    hours_kept
    sellers_program
    arm_to_duck
fi
options="--record ~/so_duck_record"
[[ ! -f $own/policy.onnx && -z $missing ]] || options+=" --policy ~/so_duck/policy.onnx"
code=0
on_pi robot -m soduck stage "$what" "$options" || code=$?
if ((code == 255)); then
    printf '\nSTOP: the connection to the Duck was lost.\nWhat to do: Let go of the gamepad'\''s sticks. If the robot stands on the floor, or on its stand without the cord, or hangs in your hand, hold it by its body, not by its arm. If it is on its stand with the cord on, put an open hand under the arm. Then press the stop. Then run the same command again: it goes on from there.\n' >&2
elif ((code > 1)); then
    printf '\nSTOP: the program on the Duck ended by itself (%s).\nWhat to do: Let go of the gamepad'\''s sticks. If the robot stands on the floor, or on its stand without the cord, or hangs in your hand, hold it by its body, not by its arm. If it is on its stand with the cord on, put an open hand under the arm. Then press the stop. Then run the same command again: it goes on from there.\n' "$code" >&2
fi
((code == 255)) || [[ $what == 1 ]] || hours_kept
if fetch "$what"; then echo "Results: $rec/stage$what"; for_a_session "$rec/stage$what"; else echo "The results are still on the Duck; they are fetched before they are needed."; fi
ended=yes
if ((code == 0)); then
    rm -f "$begun"
    case $what in
        1) echo "Now copy the folder so-duck-record out of your home folder onto a USB disk, and see that the copy is good (MAINTENANCE.md, Another PC). Not into a cloud: the Wi-Fi's password is in it."
           echo "Next: the arm onto its mount, the Duck switched off (hollow/BUILD.md, steps 4 to 11), then: bash robot/stage.sh 2" ;;
        5) echo "Next: bash robot/stage.sh 6. And from now on it walks, whenever you like, with: bash robot/stage.sh walk (robot/OPERATOR.md, A walk)" ;;
        6) echo "The bring-up is done. From now on: bash robot/stage.sh walk (robot/OPERATOR.md, A walk)" ;;
        *) echo "Next: bash robot/stage.sh $((what + 1))" ;;
    esac
else
    ((code != 255)) || exit 1
fi
if yes_or_no "Do not touch the power switch yet. Type y only if all three are so: the robot is on its stand, in your hands or lying down, the stop is pressed, and this command shall switch the Duck's computer off now. It says when the power switch may follow. Left on, it empties the battery in a few hours."; then switch_off; else echo "It stays on. Before its power goes off: bash robot/stage.sh off"; fi
exit $((code > 0))
