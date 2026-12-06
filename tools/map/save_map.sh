#!/usr/bin/env bash
# Speichert die aktuelle slam_toolbox-Karte reproduzierbar:
#   <name>.pgm + <name>.yaml        (map_saver_cli, trinary, fuer Nav2/Auswertung)
#   <name>.posegraph + <name>.data  (slam_toolbox, zum Weiterkartieren/Lokalisieren)
#   <name>_slam_params.yaml         (tatsaechlich verwendete slam_toolbox-Parameter)
#
# Aufruf (laufendes mapping.launch.py, ROS-Umgebung gesourct):
#   tools/map/save_map.sh                      -> maps/map_<Datum>_<Zeit>
#   tools/map/save_map.sh maps/halle_0901      -> maps/halle_0901.*
#   USE_SIM_TIME=true tools/map/save_map.sh x  (beim Rosbag-Replay)
set -euo pipefail

name="${1:-maps/map_$(date +%Y%m%d_%H%M%S)}"
sim="${USE_SIM_TIME:-false}"
mkdir -p "$(dirname "$name")"
abs="$(cd "$(dirname "$name")" && pwd)/$(basename "$name")"

command -v ros2 >/dev/null || { echo "ros2 nicht gefunden: ROS-Umgebung sourcen" >&2; exit 1; }

echo "[save_map] Karte -> $abs.pgm/.yaml"
# --occ/--free: Standardwerte von Nav2, explizit, damit jede Karte gleich gespeichert wird.
ros2 run nav2_map_server map_saver_cli -f "$abs" --fmt pgm --mode trinary \
    --occ 0.65 --free 0.25 \
    --ros-args -p map_subscribe_transient_local:=true -p save_map_timeout:=10.0 \
    -p use_sim_time:="$sim"

echo "[save_map] Pose-Graph -> $abs.posegraph/.data"
if ! timeout 20 ros2 service call /slam_toolbox/serialize_map \
        slam_toolbox/srv/SerializePoseGraph "{filename: '$abs'}" >/dev/null; then
    echo "[save_map] WARNUNG: serialize_map fehlgeschlagen (laeuft slam_toolbox?)" >&2
fi

echo "[save_map] Parameter -> ${abs}_slam_params.yaml"
if ! timeout 20 ros2 param dump /slam_toolbox > "${abs}_slam_params.yaml"; then
    echo "[save_map] WARNUNG: param dump fehlgeschlagen" >&2
    rm -f "${abs}_slam_params.yaml"
fi

ls -l "$abs".* "${abs}"_slam_params.yaml 2>/dev/null || true
