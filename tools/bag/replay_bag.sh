#!/usr/bin/env bash
# Spielt einen aufgenommenen Bag ab und berechnet die Karte neu: RF2O und slam_toolbox
# laufen mit Simulationszeit auf den aufgezeichneten Scans. Am Ende wird die Karte gespeichert.
# So lassen sich Parameter vergleichen, ohne neu aufzunehmen.
#
#   tools/bag/replay_bag.sh <bag> [Optionen]
#     -p PROFIL      handheld | slow_indoor | drone        (Standard: handheld)
#     -c DATEI       eigene slam_toolbox-Config (statt -p)
#     -o NAME        Ausgabe ohne Endung   (Standard: maps/replay/<bag>_<profil>)
#     -n             ohne Scan-Filter (scan_filter:=false), zum Vergleich
#     -v             RViz anzeigen
#     -r RATE        Abspielrate (Standard 1.0). Hoeher nur testen: RF2O laeuft mit
#                    fester Wanduhr-Rate und verpasst bei schnellerem Abspielen Scans.
#     -- ARGS        weitere Launch-Argumente, z. B. -- laser_yaw:=3.1416
#
# Beispiel: Profile vergleichen
#   for p in handheld slow_indoor drone; do tools/bag/replay_bag.sh bags/raum1 -p $p; done
#   python3 tools/map/map_stats.py maps/replay/raum1_*.yaml
set -euo pipefail

usage() { sed -n '2,18p' "$0"; exit 1; }
[[ $# -ge 1 ]] || usage
bag="$1"; shift
[[ -e "$bag" ]] || { echo "Bag nicht gefunden: $bag" >&2; exit 1; }

profile=handheld; cfg=""; out=""; filter=true; rviz=false; rate=1.0; extra=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        -p) profile="$2"; shift 2 ;;
        -c) cfg="$(realpath "$2")"; shift 2 ;;
        -o) out="$2"; shift 2 ;;
        -n) filter=false; shift ;;
        -v) rviz=true; shift ;;
        -r) rate="$2"; shift 2 ;;
        --) shift; extra=("$@"); break ;;
        *) usage ;;
    esac
done

tag="$profile"; [[ -n "$cfg" ]] && tag="$(basename "${cfg%.*}")"
$filter || tag="${tag}_nofilter"
out="${out:-maps/replay/$(basename "${bag%/}")_${tag}}"
here="$(cd "$(dirname "$0")" && pwd)"
log="${out}_launch.log"
mkdir -p "$(dirname "$out")"

command -v ros2 >/dev/null || { echo "ros2 nicht gefunden: ROS-Umgebung sourcen" >&2; exit 1; }

# Eigene Domain-ID, damit ein laufendes Live-System nicht gestoert wird (ueberschreibbar).
export ROS_DOMAIN_ID="${REPLAY_DOMAIN_ID:-42}"

launch_args=(use_lidar:=false use_sim_time:=true rviz:=$rviz profile:=$profile)
$filter || launch_args+=(scan_filter:=false)
[[ -n "$cfg" ]] && launch_args+=(slam_params_file:="$cfg")
launch_args+=("${extra[@]}")

echo "[replay] $bag | ${launch_args[*]} | Domain $ROS_DOMAIN_ID | Log: $log"
setsid ros2 launch drone_mapper mapping.launch.py "${launch_args[@]}" >"$log" 2>&1 &
lpid=$!
cleanup() { kill -TERM -- "-$lpid" 2>/dev/null || true; sleep 3; kill -KILL -- "-$lpid" 2>/dev/null || true; }
trap cleanup EXIT

# Warten bis slam_toolbox aktiv ist (Launch startet es nach 3 s)
for _ in $(seq 1 30); do
    grep -q "Activating" "$log" 2>/dev/null && break
    sleep 1
done
grep -q "Activating" "$log" || { echo "[replay] slam_toolbox startet nicht, siehe $log" >&2; exit 1; }
sleep 1

echo "[replay] spiele ab (Rate $rate) ..."
# Nur /scan: TF (odom, map) wird neu berechnet. Aufgezeichnete /tf wuerden kollidieren.
ros2 bag play "$bag" --clock 100 --rate "$rate" --topics /scan --disable-keyboard-controls

# Letztes Kartenupdate abwarten (map_update_interval) und speichern
sleep 6
USE_SIM_TIME=true "$here/../map/save_map.sh" "$out"

grep -E "ERROR|Failed|failed" "$log" | grep -v "Waiting for laser" | head -5 || true
echo "[replay] fertig: $out.yaml"
