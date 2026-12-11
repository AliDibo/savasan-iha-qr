#!/usr/bin/env bash
# Okuma eşiği tablosunu tek komutla yeniden üretir.
#
#     bash sim/tools/measure_alt.sh [/path/to/PX4-Autopilot]
#
# ÖLÇÜM dünyasını (qr_measure.sdf: pede yönelmiş altı sabit kamera, uçak yok)
# ayağa kaldırır, topic'lerini ROS 2'ye köprüler, measure_alt.py'yi çalıştırır
# ve her şeyi yeniden kapatır.
#
# PX4 yok, MAVSDK yok, uçuş yok: kameralar hareket etmez, yani ölçüm yalnızca
# render'ın ve algılama kodunun bir özelliğidir. Mesele de bu --
# bir dalış uçuş başına tek irtifa verir ve saçılır; bu ise her irtifayı
# aynı anda verir ve tekrarlanabilir.
set -u

PX4_DIR="${1:-$HOME/PX4-Autopilot}"
SIM_DIR="$(cd "$(dirname "$0")/../.." && pwd)"
WORLD=qr_measure
WORLD_FILE="$SIM_DIR/sim/worlds/$WORLD.sdf"

[ -f "$WORLD_FILE" ] || {
  echo "measurement world missing: $WORLD_FILE"
  echo "generate it with:"
  echo "  python3 sim/tools/build_world.py --measure \\"
  echo "      $PX4_DIR/Tools/simulation/gz/worlds/default.sdf \\"
  echo "      sim/worlds/$WORLD.sdf"
  exit 1
}

# Kamera topic'leri dünyadan okunur, yani bu betik de irtifa listesinin
# ikinci bir kopyasını taşımaz.
TOPICS=$(python3 - "$WORLD_FILE" <<'PY'
import sys, xml.etree.ElementTree as ET
w = ET.parse(sys.argv[1]).getroot().find("world")
out = []
for m in w.findall("model"):
    for s in m.iter("sensor"):
        if s.get("type") == "camera":
            t = s.find("topic")
            if t is not None and t.text.startswith("cam"):
                out.append(t.text)
print(" ".join(out))
PY
)
[ -n "$TOPICS" ] || { echo "no cam* cameras in $WORLD_FILE"; exit 1; }
echo "cameras: $TOPICS"

cleanup() {
  for pat in "g[z] sim" "parameter_bridg[e]"; do
    for p in $(pgrep -f "$pat"); do kill -9 "$p" 2>/dev/null; done
  done
}
trap cleanup EXIT
cleanup
sleep 3

export GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH:-}"
source "$PX4_DIR/build/px4_sitl_default/rootfs/gz_env.sh"

echo "=== 1) gz server (headless) ==="
nohup gz sim -r -s -v1 "$PX4_GZ_WORLDS/$WORLD.sdf" > /tmp/gz_measure.log 2>&1 &
for i in $(seq 1 60); do
  gz service -l 2>/dev/null | grep -q "/world/$WORLD/create" && break
  sleep 0.5
done
echo "  ready"

echo "=== 2) camera bridges ==="
# ⚠️ ROS kurulumunun etrafında `set +u`: setup.bash AMENT_TRACE_SETUP_FILES'ı
#    varsayılan olmadan okur; bu `set -u` altında bir hatadır ve bu betiği
#    sessizce iptal ederdi.
set +u
ROS_SETUP=$(ls /opt/ros/{jazzy,humble}/setup.bash 2>/dev/null | head -1)
[ -n "$ROS_SETUP" ] || { echo "ROS 2 (jazzy/humble) kurulu değil"; exit 1; }
source "$ROS_SETUP"
set -u
# Dize değil dizi: her topic tanımı tek bir argümandır ve gz köprü
# sözdizimindeki '[' kelime bölme ya da glob'a uğramadan ros2'ye ulaşmalıdır.
ARGS=()
for t in $TOPICS; do
  ARGS+=("/$t@sensor_msgs/msg/Image[gz.msgs.Image")
done
nohup ros2 run ros_gz_bridge parameter_bridge "${ARGS[@]}" > /tmp/bridge_measure.log 2>&1 &
sleep 8
echo "  bridged: $TOPICS"

echo "=== 3) measure ==="
cd "$SIM_DIR" || exit 1
python3 sim/tools/measure_alt.py
RC=$?
echo
echo "annotated frames: /tmp/alt/"
exit $RC
