#!/usr/bin/env bash
# Startet den Mapping-Launch, prueft Treiber, scan_filter, RF2O, slam_toolbox und TF,
# wertet das Log aus und gibt eine Ergebnistabelle aus. Ein Befehl, ein Terminal.
#
#   tools/check_mapping.sh [Optionen] [-- weitere Launch-Argumente]
#     --port DEV       serieller Port des LiDAR            (Standard: /dev/ttyUSB0)
#     --profile NAME   handheld | slow_indoor | drone      (Standard: handheld)
#     --config DATEI   eigene slam_toolbox-Config (statt --profile)
#     --no-filter      ohne Scan-Filter (scan_filter:=false)
#     --seconds N      max. Wartezeit auf den Start in s   (Standard: 30)
#     --no-rviz        RViz nicht starten
#     --keep           Launch nach dem Check weiterlaufen lassen (zum Kartieren in RViz)
#     --bag PFAD       Test ohne LiDAR: /scan aus einem Bag statt vom Treiber
#   Beispiel: tools/check_mapping.sh --keep
#
# Exit-Code: 0 alles OK, 2 nur Warnungen, 1 Fehler, 3 Vorab-Check gescheitert, 130 Abbruch.
# Log: logs/check_<Datum>_<Zeit>.log
set -euo pipefail

repo="$(cd "$(dirname "$0")/.." && pwd)"
port=/dev/ttyUSB0; profile=handheld; config=""; filter=true; seconds=30
rviz=true; keep=false; bag=""; extra=()

usage() { sed -n '2,17p' "$0" | sed 's/^# \{0,1\}//'; exit "${1:-0}"; }
while [[ $# -gt 0 ]]; do
    case "$1" in
        --port) port="$2"; shift 2 ;;
        --profile) profile="$2"; shift 2 ;;
        --config) config="$2"; shift 2 ;;
        --no-filter) filter=false; shift ;;
        --seconds) seconds="$2"; shift 2 ;;
        --no-rviz) rviz=false; shift ;;
        --keep) keep=true; shift ;;
        --bag) bag="$2"; shift 2 ;;
        -h|--help) usage 0 ;;
        --) shift; extra=("$@"); break ;;
        *) echo "Unbekannte Option: $1" >&2; usage 3 ;;
    esac
done
[[ "$seconds" =~ ^[0-9]+$ ]] || { echo "--seconds braucht eine ganze Zahl" >&2; exit 3; }

# --- Ausgabe ------------------------------------------------------------------------------------
color=false
if [[ -t 1 && -z "${NO_COLOR:-}" ]] && [[ "$(tput colors 2>/dev/null || echo 0)" -ge 8 ]]; then
    color=true
fi
if $color; then R=$'\e[31m'; G=$'\e[32m'; Y=$'\e[33m'; B=$'\e[1m'; N=$'\e[0m'
else R=""; G=""; Y=""; B=""; N=""; fi
step() { echo "${B}[check]${N} $*"; }
ok()   { echo "  ${G}OK${N}      $*"; }
fail() { # fail "Problem" "Loesung"
    echo "  ${R}FEHLER${N}  $1" >&2
    echo "          Loesung: $2" >&2
    exit 3
}

# --- 1. Vorab-Checks ----------------------------------------------------------------------------
step "Vorab-Checks"

overlay="$repo/ros2_ws/install"
[[ -f "$overlay/setup.bash" ]] || fail "Overlay ros2_ws ist nicht gebaut" \
    "cd $repo/ros2_ws && source /opt/ros/jazzy/setup.bash && source ~/drone_ws/install/setup.bash && colcon build --symlink-install --allow-overriding drone_mapper"
if [[ "$(ros2 pkg prefix drone_mapper 2>/dev/null)" != "$overlay/drone_mapper" ]]; then
    for f in /opt/ros/jazzy/setup.bash "$HOME/drone_ws/install/setup.bash" "$overlay/setup.bash"; do
        [[ -f "$f" ]] || fail "$f fehlt" "ROS 2 Jazzy bzw. ~/drone_ws (ydlidar_ros2_driver, rf2o) bauen"
        set +u; source "$f"; set -u
    done
    ok "ROS-Umgebung gesourced (Jazzy, ~/drone_ws, ros2_ws)"
else
    ok "ROS-Umgebung bereits gesourced"
fi
for pkg in drone_mapper ydlidar_ros2_driver rf2o_laser_odometry slam_toolbox; do
    ros2 pkg prefix "$pkg" >/dev/null 2>&1 || fail "Paket $pkg nicht gefunden" \
        "Workspace bauen bzw. sudo apt install ros-jazzy-slam-toolbox"
done
[[ "$(ros2 pkg prefix drone_mapper)" == "$overlay/drone_mapper" ]] || fail \
    "drone_mapper kommt nicht aus dem Repo-Overlay" "neue Shell oeffnen und das Skript erneut starten"

case "$profile" in handheld|slow_indoor|drone) ;;
    *) fail "unbekanntes Profil: $profile" "--profile handheld | slow_indoor | drone" ;; esac
if [[ -n "$config" ]]; then
    [[ -f "$config" ]] || fail "slam_toolbox-Config nicht gefunden: $config" "Pfad pruefen, z. B. ros2_ws/src/drone_mapper/config/slam_handheld.yaml"
    config="$(realpath "$config")"
fi
if [[ -n "$bag" ]]; then
    [[ -e "$bag" ]] || fail "Bag nicht gefunden: $bag" "Pfad pruefen (z. B. bags/sim)"
    bag="$(realpath "$bag")"
    ok "Quelle: Bag $bag (Port- und dialout-Check entfallen)"
else
    [[ -e "$port" ]] || fail "$port nicht vorhanden" \
        "LiDAR anstecken; Port suchen mit ls /dev/ttyUSB* und dmesg | tail, dann --port /dev/ttyUSBx"
    if ! id -nG "$USER" | tr ' ' '\n' | grep -qx dialout; then
        fail "Benutzer $USER ist nicht in der Gruppe dialout" \
            "sudo usermod -aG dialout $USER, danach ab- und wieder anmelden"
    fi
    if ! id -nG | tr ' ' '\n' | grep -qx dialout; then
        fail "Gruppe dialout ist in dieser Sitzung noch nicht aktiv" "ab- und wieder anmelden (oder neu starten)"
    fi
    [[ -r "$port" && -w "$port" ]] || fail "kein Lese-/Schreibzugriff auf $port" "ls -l $port: Gruppe muss dialout sein"
    ok "$port vorhanden, Gruppe dialout aktiv"
fi

pattern='ydlidar_ros2_driver_node|rf2o_laser_odometry_node|async_slam_toolbox_node|drone_mapper/scan_filter|mapping\.launch\.py|static_tf_base_to_laser'
# Nur Programm und erste Argumente vergleichen, nicht ganze Befehlszeilen (sonst trifft z. B. eine
# Shell, in deren Befehl die Namen vorkommen).
find_mapping_procs() {
    ps -eo pid=,args= | awk -v pat="$pattern" -v self="$$" '
        $1 != self && $2 !~ /(^|\/)(ba|z)?sh$|grep$|awk$/ {
            head = $2 " " $3 " " $4 " " $5 " " $6
            if (head ~ pat) print }'
}
if old="$(find_mapping_procs)" && [[ -n "$old" ]]; then
    echo "$old" | sed 's/^/          /' | cut -c1-150 >&2
    fail "alte Prozesse vom Mapping-Launch laufen noch" \
        "beenden mit: pkill -INT -f '$pattern' (oder im anderen Terminal Ctrl+C)"
fi
domain="${ROS_DOMAIN_ID:-0}"
others="$(ros2 node list --no-daemon --spin-time 2 2>/dev/null | grep -v '^/_' || true)"
if [[ -n "$others" ]]; then
    echo "$others" | sed 's/^/          /' >&2
    fail "andere ROS-Nodes in ROS_DOMAIN_ID=$domain (stoeren TF und Topics)" \
        "diese Programme beenden oder sie bzw. dieses Skript mit anderer ROS_DOMAIN_ID starten"
fi
ok "keine alten Prozesse, keine fremden Nodes in Domain $domain"
if [[ -z "$bag" ]] && command -v fuser >/dev/null && users="$(fuser "$port" 2>/dev/null)" \
        && [[ -n "${users// /}" ]]; then
    fail "$port wird schon von einem anderen Programm benutzt (PID${users})" \
        "Programm beenden (ps -p${users}), z. B. ein offenes Terminalprogramm oder einen zweiten Treiber"
fi

# --- 2. Launch starten --------------------------------------------------------------------------
mkdir -p "$repo/logs"
log="$repo/logs/check_$(date +%Y%m%d_%H%M%S).log"
args=(profile:="$profile" rviz:="$rviz" scan_filter:="$filter")
[[ -n "$config" ]] && args+=(slam_params_file:="$config")
if [[ -n "$bag" ]]; then args+=(use_lidar:=false use_sim_time:=true)
else args+=(port:="$port"); fi
args+=("${extra[@]}")

lpid=""; bpid=""; done_ok=false
stop_group() { # stop_group PGID NAME: INT, dann TERM, dann KILL; wartet bis alle weg sind
    local pg="$1" i
    # Direkt nach dem Start hat das Kind setsid evtl. noch nicht ausgefuehrt: kurz auf die Gruppe warten
    for i in $(seq 1 20); do
        kill -0 -- "-$pg" 2>/dev/null && break
        kill -0 "$pg" 2>/dev/null || return 0
        sleep 0.1
    done
    kill -0 -- "-$pg" 2>/dev/null || { kill -INT "$pg" 2>/dev/null; sleep 1; kill -KILL "$pg" 2>/dev/null; return 0; }
    kill -INT -- "-$pg" 2>/dev/null || true
    for i in $(seq 1 50); do kill -0 -- "-$pg" 2>/dev/null || return 0; sleep 0.2; done
    kill -TERM -- "-$pg" 2>/dev/null || true
    for i in $(seq 1 15); do kill -0 -- "-$pg" 2>/dev/null || return 0; sleep 0.2; done
    echo "  $2 reagiert nicht, KILL" >&2 2>/dev/null
    kill -KILL -- "-$pg" 2>/dev/null || true
    sleep 0.5
}
cleanup() {
    local rc=$?
    # Aufraeumen darf nie abbrechen: kein set -e, weiteres Ctrl+C und kaputte Pipes ignorieren.
    # Erst beenden, dann ausgeben (die Ausgabe kann ins Leere gehen, z. B. bei "| tee").
    set +e
    trap '' INT TERM HUP PIPE
    trap - EXIT
    if $keep && $done_ok; then exit "$rc"; fi
    if [[ -n "$bpid$lpid" ]]; then
        [[ -n "$bpid" ]] && stop_group "$bpid" "ros2 bag play"
        [[ -n "$lpid" ]] && stop_group "$lpid" "Launch"
        {
            step "gestartete Prozesse beendet"
            if left="$(find_mapping_procs)" && [[ -n "$left" ]]; then
                echo "  ${R}noch aktiv:${N}"; echo "$left" | cut -c1-150
            fi
        } 2>/dev/null
    fi
    exit "$rc"
}
trap cleanup EXIT
trap '{ echo; echo "Abbruch (Ctrl+C), raeume auf ..."; } 2>/dev/null; exit 130' INT TERM HUP
# Ausgabe-Pipe geschlossen (z. B. "| head"): ohne Trap wuerde bash sofort sterben, ohne aufzuraeumen
trap 'exit 141' PIPE

step "starte: ros2 launch drone_mapper mapping.launch.py ${args[*]}"
echo "        Log: $log"
# Eigene Prozessgruppe: so laesst sich alles mit einem Signal beenden, auch Kinder des Launch.
setsid ros2 launch drone_mapper mapping.launch.py "${args[@]}" >"$log" 2>&1 < /dev/null &
lpid=$!

# --- 3. Warten bis alles laeuft -----------------------------------------------------------------
step "warte bis zu ${seconds} s auf Treiber, RF2O und slam_toolbox ..."
t0=$SECONDS; early=""
while (( SECONDS - t0 < seconds )); do
    kill -0 "$lpid" 2>/dev/null || { early="Launch hat sich beendet"; break; }
    if grep -qE "ydlidar_ros2_driver_node.*(process has died|terminate called)" "$log"; then
        early="Treiber abgestuerzt"; break
    fi
    if grep -qiE "cannot bind|Device disappeared|Permission denied" "$log"; then
        early="Treiber kann den Port nicht oeffnen"; break
    fi
    if [[ -n "$bag" && -z "$bpid" ]] && grep -q "Activating" "$log"; then
        sleep 1
        setsid ros2 bag play "$bag" --clock 100 --topics /scan --disable-keyboard-controls \
            >>"$log.bag" 2>&1 < /dev/null &
        bpid=$!
    fi
    grep -q "Activating" "$log" && grep -q "Got first Laser Scan" "$log" && break
    sleep 0.5
done
if [[ -n "$early" ]]; then
    echo "  ${R}$early${N} nach $((SECONDS - t0)) s"
    wait_probe=2
elif grep -q "Activating" "$log" && grep -q "Got first Laser Scan" "$log"; then
    echo "  gestartet nach $((SECONDS - t0)) s, messe ..."
    sleep 2                      # erstes Kartenupdate (map_update_interval 2 s)
    wait_probe=5
else
    echo "  ${Y}nach ${seconds} s noch nicht vollstaendig gestartet${N}, pruefe trotzdem"
    wait_probe=3
fi

# --- 4./5. Pruefen, Log auswerten, Ergebnis -----------------------------------------------------
probe_args=(--log "$log" --wait "$wait_probe" --window 6)
$filter || probe_args+=(--filter off)
[[ -n "$bag" ]] && probe_args+=(--bag)
$color && probe_args+=(--color)
set +e
python3 "$repo/tools/check_mapping_probe.py" "${probe_args[@]}"
rc=$?
set -e
done_ok=true

if $keep; then
    echo
    echo "${B}Launch laeuft weiter${N} (PID $lpid, Prozessgruppe $lpid${bpid:+, Bag-Player $bpid})."
    echo "  Beenden: kill -INT -- -$lpid${bpid:+ ; kill -INT -- -$bpid}"
    echo "  Log:     $log"
fi
exit "$rc"
