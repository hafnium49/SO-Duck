# Sourced by robot/stage.sh and spikes/ready-to-build/sitting.sh: how the owner's PC reaches the Duck's Pi.
#
# The Duck's address and key are read from ~/.so-duck/sitting.env, outside the repository:
#   SODUCK_TARGET="<user>@<address> <user>@<name>.local"
#   SODUCK_KEY="<path of the ssh key>"
# The first target that answers is used, so the Duck's name on the network still finds it if its address has changed.
# Every command is one ssh command: an interactive login on the owner's Duck starts the seller's walking program.
# SODUCK_DRY=1, for sitting.sh alone, prints what would run, and runs nothing.

env_file=${SODUCK_SETTINGS:-$HOME/.so-duck/sitting.env}
settings_stop() { echo "STOP: $env_file $1. It holds two lines, SODUCK_TARGET=\"user@address\" and SODUCK_KEY=\"the key's path\"." >&2; exit 2; }
if [[ -f $env_file ]]; then
    [[ -r $env_file ]] || settings_stop "cannot be read by this user"
    # As Windows' Notepad writes it too: with a mark at its start, a carriage return at each line's end, and a path as Windows gives it.
    settings=$(sed -E -e $'1s/^\xef\xbb\xbf//' -e $'s/\r$//' -e "/^[[:space:]]*(export )?SODUCK_KEY=[\"']?[A-Za-z]:[\\\\/]/{s#\\\\#/#g;s#[\"']|[[:space:]]+\$##g;s#=(.*)#=\"\1\"#;}" "$env_file")
    trap 'settings_stop "has a line that is not a setting"' ERR
    eval "$settings"
    trap - ERR
fi
if [[ -z ${SODUCK_TARGET:-} ]] && ! declare -F first_contact > /dev/null; then   # stage.sh has one, and asks once the Duck is on
    echo "No Duck address: $env_file should set SODUCK_TARGET. Ask the builder." >&2
    exit 2
fi
# a link that goes away shows within 20 s, also while nothing is typed or printed
opts=(-o BatchMode=yes -o ConnectTimeout=10 -o ServerAliveInterval=5 -o ServerAliveCountMax=3)
[[ -n ${SODUCK_KEY:-} ]] && opts+=(-i "$SODUCK_KEY" -o IdentitiesOnly=yes)

reach() {  # sets target: the first address that answers, within two minutes
    if [[ -n ${SODUCK_KEY:-} && -z ${SODUCK_DRY:-} && ! -r ${SODUCK_KEY/#\~/$HOME} ]]; then   # else ssh says "Permission denied", which sounds like the Duck's doing
        echo "STOP: no key file can be read at $SODUCK_KEY. $env_file should give its path in full after SODUCK_KEY=, in quotes and with nothing behind them." >&2
        ended=yes; exit 2
    fi
    [[ -n ${SODUCK_TARGET:-} ]] || first_contact
    target=
    local said other="" shut="" met="" deadline=$((SECONDS + ${SODUCK_WAIT:-120}))
    while [[ -z $target ]]; do
        for t in $SODUCK_TARGET; do
            if [[ -n ${SODUCK_DRY:-} ]] || said=$(LC_ALL=C ssh -n "${opts[@]}" "$t" true 2>&1 > /dev/null); then target=$t; break; fi
            case $said in
                *"IDENTIFICATION HAS CHANGED"*) other=$t ;;
                *"Host key verification failed"*)   # an address that this PC has not met. ssh asks about it, once, and only where a person can answer
                    if [[ " $met " != *" $t "* ]]; then
                        met+=" $t"
                        echo "This PC has not met the Duck at $t yet. If you changed the address, or wrote the Duck's card anew, type yes; else no."
                        if ssh -o BatchMode=no -o PreferredAuthentications=publickey "${opts[@]}" "$t" true < /dev/null; then target=$t; break; fi
                        other=$t
                    fi ;;
                *"Permission denied"*) shut=$t ;;
            esac
        done
        [[ -n $target ]] && break
        if ((SECONDS >= deadline)); then
            if [[ -n $other ]]; then
                echo "STOP: what answers at $other is not the Duck that this PC knows. If you wrote the Duck's card anew, type: ssh-keygen -R ${other#*@}   and run this again. If not, another device has that address now: look the Duck's up in your router's list, and change it in $env_file." >&2
                ended=yes; exit 1
            fi
            if [[ -n $shut ]]; then
                echo "STOP: the Duck at $shut answers, and does not know this PC's key. Type: ssh-copy-id ${SODUCK_KEY:+-i \"${SODUCK_KEY/#\~/$HOME}\" }$shut   and run this again. Do not log in as it then offers: on the Duck as you bought it that starts the walking program once more. If you have done that and the key has a passphrase, type first, in this window: eval \"\$(ssh-agent -s)\" && ssh-add ${SODUCK_KEY:+\"${SODUCK_KEY/#\~/$HOME}\"}" >&2
                ended=yes; exit 1
            fi
            echo "STOP: the Duck does not answer at any address in $env_file. Is it switched on and on this PC's network? If its address has changed, change it in that file. If your Wi-Fi is another one or has a new password: MAINTENANCE.md, Another Wi-Fi at home. If it was left switched on for a day or more, do not charge it before its cells are measured: MAINTENANCE.md, Charging." >&2
            ended=yes; exit 1
        fi
        echo "waiting for the Duck to start..."
        sleep 10
    done
}

record_folder() {  # sets rec, made and readable by this user alone
    umask 077  # the copy of the card can hold passwords and keys
    rec=$1
    if [[ -z ${SODUCK_DRY:-} ]]; then
        mkdir -p "$rec"
        rec=$(cd "$rec" && pwd)
        chmod 700 "$rec" || echo "note: $rec may be readable by others on this PC"
    fi
}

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

backup_card() (  # each step says what a failure does: the shell ignores set -e in a function whose result is asked for
    local image='set -eo pipefail; sync; sudo -n dd if=/dev/mmcblk0 bs=4M status=none | gzip -1'
    if [[ -n ${SODUCK_DRY:-} ]]; then remote <<<"$image"; exit 0; fi

    # Only publish a completed stream. Publish each fallback pair in a single rename.
    local stage told=
    stage=$(mktemp -d "$rec/.backup.part.XXXXXXXX") || exit 1
    trap '
        if (( $? != 0 )); then echo "STOP: incomplete card backup. See the step 3 output." >&2; fi
        [[ -z $told ]] || kill "$told" 2>/dev/null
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
    opts=("${opts[@]:0:4}" -o ServerAliveCountMax=24 "${opts[@]:4}")            # a gap of two minutes in the Wi-Fi does not throw an hour's copy away
    if remote <<<"sudo -n true" 2>/dev/null; then
        while sleep 60 < /dev/null > /dev/null 2>&1 && kill -0 $$ 2> /dev/null; do echo "   $(($(wc -c < "$stage/sd_card.img.gz") / 1000000)) MB so far"; done &          # a sign of life: it takes up to an hour
        told=$!
        remote <<<"$image" > "$stage/sd_card.img.gz" || exit 1
        kill "$told" 2>/dev/null
        told=
        test -s "$stage/sd_card.img.gz" || exit 1
        mv "$stage/sd_card.img.gz" "$rec/sd_card.img.gz" || exit 1
        echo "copied as an image"
    else
        # A file this user cannot read, or one part of the lists, does not cost the rest. Each gap goes into notes.txt.
        local status=0
        remote <<<"tar -czf - --ignore-failed-read -C ~ --exclude=./.cache --exclude=./so_duck_sitting ." \
            > "$stage/home.tar.gz" 2> "$stage/notes.txt" || status=$?
        if ((status > 1)); then cat "$stage/notes.txt" >&2; exit "$status"; fi  # 1: a file changed while it was read
        remote > "$stage/system.txt" 2>> "$stage/notes.txt" <<'EOF' || exit 1
missing() { echo "not available: $1" >&2; }
cat /boot/firmware/config.txt 2>/dev/null || cat /boot/config.txt 2>/dev/null || missing "boot configuration"
echo ===; dpkg --get-selections || missing "system packages"
echo ===; ~/.virtualenvs/open-duck-mini-runtime/bin/pip freeze || missing "the runtime's packages"
EOF
        test -s "$stage/home.tar.gz" || exit 1
        test -s "$stage/system.txt" || exit 1
        local pair="$rec/fallback-${stage##*.}"
        [[ ! -e $pair && ! -L $pair ]] || exit 1
        mv "$stage" "$pair" || exit 1
        trap - EXIT
        echo "copied the home folder, boot configuration and package lists to $pair"
        if [[ -s $pair/notes.txt ]]; then echo "note: the copy reported gaps or warnings. See $pair/notes.txt"; fi
    fi
)

shut_down() {  # true once the Pi has stopped answering. With "fetched" a sitting's walk goes too: its files are on this PC
    local status=0 silent=0 deadline reply clear='rm -rf ~/so_duck_sitting'
    [[ ${1:-} == fetched ]] || clear="if [[ -e ~/so_duck_sitting/.walk-start ]]; then echo 'note: the walk of the sitting has not been fetched and stays on the Duck. Step 3 of the sitting fetches it'; else $clear; fi"
    reply=$(remote <<<"$clear; echo 'shutdown requested'; sudo -n poweroff 2>/dev/null || systemctl poweroff 2>/dev/null") || status=$?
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
