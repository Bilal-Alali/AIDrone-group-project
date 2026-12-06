#!/usr/bin/env bash
# Nimmt die Rohdaten einer Kartierfahrt auf, damit die Karte spaeter mit anderen Parametern
# neu berechnet werden kann (tools/bag/replay_bag.sh).
#
#   tools/bag/record_bag.sh [NAME] [-m "Notiz"] [-a]
#     NAME   Ordner unter bags/ (Standard: bags/run_<Datum>_<Zeit>)
#     -m     Notiz (Raum, Halterung, Besonderheiten) -> NAME_info.txt
#     -a     zusaetzlich /scan_filtered, /odom_rf2o und /map aufnehmen (Analyse, groesser)
#   Beenden mit Ctrl+C (Bag wird sauber abgeschlossen).
#
# Aufgenommen: /scan (roh, vor dem Filter), /tf, /tf_static.
# Beim Replay wird nur /scan abgespielt, TF wird neu berechnet. /tf dient als Referenz.
set -euo pipefail

name=""; note=""; all=false
while [[ $# -gt 0 ]]; do
    case "$1" in
        -m) note="$2"; shift 2 ;;
        -a) all=true; shift ;;
        -h|--help) sed -n '2,13p' "$0"; exit 0 ;;
        *) name="$1"; shift ;;
    esac
done
name="${name:-bags/run_$(date +%Y%m%d_%H%M%S)}"
[[ "$name" == */* ]] || name="bags/$name"
[[ -e "$name" ]] && { echo "existiert schon: $name" >&2; exit 1; }
mkdir -p "$(dirname "$name")"

command -v ros2 >/dev/null || { echo "ros2 nicht gefunden: ROS-Umgebung sourcen" >&2; exit 1; }

# Vor der Aufnahme pruefen, ob ueberhaupt Scans kommen (Best Effort wie der Treiber)
echo "[record] pruefe /scan ..."
if ! timeout 8 ros2 topic echo --once --qos-reliability best_effort /scan >/dev/null 2>&1; then
    echo "[record] FEHLER: keine Daten auf /scan. Laeuft mapping.launch.py? LiDAR angeschlossen?" >&2
    exit 1
fi

topics=(/scan /tf /tf_static)
$all && topics+=(/scan_filtered /odom_rf2o /map)

repo="$(cd "$(dirname "$0")/../.." && pwd)"
{
    echo "datum: $(date -Iseconds)"
    echo "topics: ${topics[*]}"
    echo "git: $(git -C "$repo" rev-parse --short HEAD 2>/dev/null || echo unbekannt)"
    echo "notiz: $note"
} > "${name}_info.txt"

echo "[record] nehme auf -> $name  (${topics[*]})  Ende mit Ctrl+C"
# mcap: Standard in Jazzy, robust bei Abbruch. /tf_static wird latched nachgeliefert.
# Ctrl+C soll nur den Recorder beenden, das Skript zeigt danach noch die Zusammenfassung.
trap 'true' INT
ros2 bag record -s mcap -o "$name" --topics "${topics[@]}" || true
trap - INT
ros2 bag info "$name" | sed -n '1,12p' || true
