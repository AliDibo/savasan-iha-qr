#!/usr/bin/env bash
# Simülasyonu baştan sona OTOMATİK başlatır; Ctrl+C ya da pencereyi kapatmak
# her şeyi düzgünce kapatır (sim_stop.sh).
#
#     k start [--gui] [--dive-timeout SN] [--dive-pitch DERECE] [--px4-param AD=DEGER ...]
#             [--no-cpu-limit] [--ros-camera] [--lite] [--fps N]
#
#   * Sabit "sleep" yok: her aşama gerçek hazır sinyalini bekler (zaman aşımlı).
#     EKF için sabit 60 sn yerine PX4'ün "Ready for takeoff!" mesajı beklenir.
#   * PX4 "-d" ile (pxh kabuğu yok). Kabuklu hâli girdi bulamayınca "pxh>"
#     istemini sonsuz döngüde log'a basıyor: 8 dakikada 3.5 GB ölçüldü.
#   * gz_env.sh iki olası yerde aranır (PX4 sürümüne göre değişiyor).
#   * Python, ~/.local'daki numpy 2 / mavsdk 4'ten yalıtılmış bir venv'den
#     (yoksa kurulur).
#   * Kamera ROS'a uğramadan gz'den doğrudan algıya gider (gz_camera.py).
#     ros_gz_bridge + DDS 1080p karelerin yarısından fazlasını düşürüyordu:
#     gz 17.9 kare/sn üretirken algıya 7.7 ulaşıyordu (ölçüldü). Eski yol:
#     --ros-camera
#   * Varsayılan hafif mod: gz 3B penceresi yok (--gui ile açılır).
#   * --lite: zayıf makine için ÇİZİM yükünü azaltır - gölgeler ve hareketli
#     bulutlu gökyüzü kapatılır. Kurulu dünyaya dokunulmaz, kopyası /tmp'de
#     değiştirilir. Bedeli: plakaların QR'a düşen gölgesi de kaybolur, yani
#     okuma biraz kolaylaşır - okuma irtifası kıyaslarken bunu unutmayın.
#     Burun yere dönünce kamera FPS'inin ~20'den ~8'e düştüğü bu makine için.
#   * Süreçler 8 vCPU'nun 6'sına sınırlı; masaüstüne pay kalsın.
#   * Bellek yetmezse başlamaz.
set -u

# ---- Süre sınırları ----
# Bunlar BEKLEME değil, ÜST SINIR: her aşama hazır olduğu anda geçilir.
# 2026-11-24'te (16 GB, 8 vCPU)
# ölçülen gerçek süreler sağda; sınırlar ~4-5 katı, en az 20 sn. Tam açılış
# 21 sn sürdü (sabit beklemelerle ~95 sn). Ortam değişkeniyle
# ezilebilir:  T_PX4=60 bash sim/tools/sim_start.sh
T_GZ=${T_GZ:-30}            # gz server servisleri          ölçülen:  2 sn
T_GUI=${T_GUI:-8}           # gz GUI payı (yalnızca --gui)  sabit
T_PX4=${T_PX4:-45}          # PX4 açılış betiği bitti       ölçülen: 10 sn
T_BRIDGE=${T_BRIDGE:-20}    # ros_gz_bridge                 ölçülen:  1 sn
T_MISSION=${T_MISSION:-45}  # main.py "Entered IDLE state"  ölçülen:  7 sn
T_CAM=${T_CAM:-20}          # ros_camera "Streaming frames" ölçülen:  1 sn
T_EKF=${T_EKF:-90}          # PX4 "Ready for takeoff!"      ölçülen:  0 sn (görev bağlanınca)
MIN_FREE_MB=${MIN_FREE_MB:-3000}   # sim ~1.5-2 GB kullanıyor

PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
VENV="${VENV:-$HOME/venvs/qrdive}"
WORLD=qr_target
HERE="$(cd "$(dirname "$0")" && pwd)"
PROJ="$(cd "$HERE/../.." && pwd)"

GUI=0; DIVE_TIMEOUT=""; DIVE_PITCH=""; PX4_PARAMS=(); CPU_LIMIT=1; ROS_CAMERA=0; LITE=0; FPS=""
while [ $# -gt 0 ]; do
  case "$1" in
    --gui) GUI=1 ;;
    --ros-camera) ROS_CAMERA=1 ;;
    --lite) LITE=1 ;;
    --fps) FPS="${2:?--fps bir sayı ister, ör. 60}"; shift
           [[ "$FPS" =~ ^[1-9][0-9]*$ ]] || { echo "HATA: --fps pozitif tam sayı olmalı: $FPS"; exit 2; } ;;
    --dive-timeout) DIVE_TIMEOUT="${2:?--dive-timeout bir sayı ister}"; shift ;;
    --px4-param) PX4_PARAMS+=("${2:?--px4-param AD=DEGER ister, ör. FW_ARSP_SCALE_EN=0}"); shift ;;
    --dive-pitch) DIVE_PITCH="${2:?--dive-pitch bir sayı ister (derece, ör. 65)}"; shift ;;
    --no-cpu-limit) CPU_LIMIT=0 ;;
    -h|--help) sed -n '2,/^set -u/{/^#/p}' "$0"; exit 0 ;;
    *) echo "Bilinmeyen seçenek: $1"; exit 2 ;;
  esac
  shift
done

# Bu pencerenin çıktısı ayrıca dosyaya: sonradan bakmak / hata ayıklamak için.
exec > >(tee /tmp/sim_start.out) 2>&1

RUN=""
if [ "$CPU_LIMIT" = 1 ] && [ "$(nproc)" -gt 3 ]; then RUN="taskset -c 0-$(( $(nproc) - 3 ))"; fi

ts()   { date +%H:%M:%S; }
step() { echo; echo "[$(ts)] === $* ==="; }
die()  { echo "[$(ts)] HATA: $*"; [ -n "${2:-}" ] && tail -15 "$2"; cleanup; exit 1; }

# wait_for <süre> <açıklama> <komut...>  -> komut başarılı olana kadar 0.5 sn aralıkla dener
wait_for() {
  local limit=$1 what=$2; shift 2
  local t0=$SECONDS
  while ! "$@" >/dev/null 2>&1; do
    if [ $(( SECONDS - t0 )) -ge "$limit" ]; then return 1; fi
    sleep 0.5
  done
  echo "  hazır: $what ($(( SECONDS - t0 )) sn)"
}

STARTED=0
TAIL=""
cleanup() {
  [ -n "$TAIL" ] && pkill -P "$TAIL" 2>/dev/null
  [ "$STARTED" = 1 ] || return 0
  STARTED=0
  echo; echo "[$(ts)] Kapatılıyor..."
  bash "$HERE/sim_stop.sh"
}
trap 'cleanup; exit 130' INT TERM HUP

# ------------------------------------------------------------------ 0
step "0) ön kontroller"
if pgrep -f "bin/p[x]4|g[z] sim|mai[n]\.py|ros_camer[a]|gz_camer[a]|parameter_bridg[e]" >/dev/null; then
  echo "  Eski bir simülasyon açık; önce o kapatılıyor."
  bash "$HERE/sim_stop.sh"
fi
avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
echo "  Kullanılabilir bellek: ${avail} MB"
[ "$avail" -ge "$MIN_FREE_MB" ] || { echo "HATA: bellek yetersiz (<${MIN_FREE_MB} MB)"; exit 1; }

GZ_ENV=""
for f in "$PX4_DIR/build/px4_sitl_default/gz_env.sh" "$PX4_DIR/build/px4_sitl_default/rootfs/gz_env.sh"; do
  [ -f "$f" ] && { GZ_ENV=$f; break; }
done
[ -n "$GZ_ENV" ] || { echo "HATA: PX4 kurulu değil ($PX4_DIR). Önce: $PROJ/kur.sh"; exit 1; }
[ -x "$PX4_DIR/build/px4_sitl_default/bin/px4" ] || { echo "HATA: px4 ikili dosyası yok"; exit 1; }

if [ ! -x "$VENV/bin/python" ]; then
  echo "  venv yok, kuruluyor: $VENV (bir kerelik, ~1 dk)"
  PYTHONNOUSERSITE=1 python3 -m venv --system-site-packages "$VENV" || exit 1
  PYTHONNOUSERSITE=1 "$VENV/bin/pip" install -q -r "$PROJ/requirements.txt" || exit 1
fi
# Bu venv proje kopyaları arasında ORTAK (~/venvs/qrdive). pyzbar'lı eski bir
# kopyadan kalmış bir venv'de zxing-cpp yoktur: eksikse bir kerelik kurulur.
if ! PYTHONNOUSERSITE=1 "$VENV/bin/python" -c "import zxingcpp" 2>/dev/null; then
  echo "  venv'de zxing-cpp yok, kuruluyor (bir kerelik)"
  PYTHONNOUSERSITE=1 "$VENV/bin/pip" install -q zxing-cpp || exit 1
fi

export GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH:-}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
# shellcheck disable=SC1090
source "$GZ_ENV"
if [ -n "$FPS" ]; then
  # Kurulu modele dokunulmaz: kopyası /tmp'de değiştirilir ve yolun başına konur.
  rm -rf /tmp/qrdive_fps; mkdir -p /tmp/qrdive_fps
  cp -r "$PX4_GZ_MODELS/nose_cam" /tmp/qrdive_fps/ || exit 1
  sed -i "s#<update_rate>[0-9.]*</update_rate>#<update_rate>$FPS</update_rate>#" /tmp/qrdive_fps/nose_cam/model.sdf
  grep -q "<update_rate>$FPS<" /tmp/qrdive_fps/nose_cam/model.sdf || { echo "HATA: kamera FPS'i ayarlanamadı"; exit 1; }
  export GZ_SIM_RESOURCE_PATH="/tmp/qrdive_fps:$GZ_SIM_RESOURCE_PATH"
  echo "  Kamera: $FPS FPS (yalnızca bu çalıştırma)"
fi
export PYTHONNOUSERSITE=1
export GZ_IP="${GZ_IP:-127.0.0.1}"
export COLUMNS=160   # log satırları 80 sütunda bölünmesin
# Dalış tik satırları (guidance=QR/TRACK/GPS/frozen) bu dosyaya da yazılır.
export QRDIVE_TICK_LOG=/tmp/dive_ticks.log
: > "$QRDIVE_TICK_LOG"
# QR okuma raporu (her dalış sonu bir JSON satırı). Sim pedinin metni bilinir,
# bu yüzden rapor DOĞRU/YANLIŞ yazabilir. Gerçek uçuşta bu değişken verilmez.
export QRDIVE_EXPECTED_QR="${QRDIVE_EXPECTED_QR:-dive_pad}"
export QRDIVE_QR_REPORT=/tmp/qr_reads.jsonl
STARTED=1
T_ALL=$SECONDS

# ------------------------------------------------------------------ 1
step "1) gz server"
WORLD_FILE="$PX4_GZ_WORLDS/$WORLD.sdf"
if [ "$LITE" = 1 ]; then
  # Dosya adı ve <world name> aynı kalmalı: PX4 ve gz servisleri ona bağlı.
  mkdir -p /tmp/qrdive_lite
  WORLD_FILE=/tmp/qrdive_lite/$WORLD.sdf
  sed -e 's#<shadows>true</shadows>#<shadows>false</shadows>#'       -e 's#<cast_shadows>true</cast_shadows>#<cast_shadows>false</cast_shadows>#g'       -e '/<sky>/,/<\/sky>/d'       "$PX4_GZ_WORLDS/$WORLD.sdf" > "$WORLD_FILE" || die "lite dünya yazılamadı"
  echo "  --lite: gölgeler ve gökyüzü kapalı ($WORLD_FILE)"
fi
nohup $RUN gz sim -r -s "$WORLD_FILE" < /dev/null > /tmp/gz_sim.log 2>&1 &
gz_ready() { gz service -l | grep -q "/world/$WORLD/create"; }
wait_for "$T_GZ" "gz server" gz_ready || die "gz server ${T_GZ} sn'de açılmadı" /tmp/gz_sim.log

# ------------------------------------------------------------------ 2
if [ "$GUI" = 1 ]; then
  step "2) gz GUI (3B pencere)"
  nohup $RUN gz sim -g < /dev/null > /tmp/gz_gui.log 2>&1 &
  sleep "$T_GUI"
else
  step "2) gz GUI atlandı (hafif mod; açmak için --gui)"
fi

# ------------------------------------------------------------------ 3
step "3) PX4"
export PX4_GZ_STANDALONE=1 PX4_SIM_MODEL=gz_rc_cessna_cam PX4_SYS_AUTOSTART=4009 PX4_GZ_WORLD="$WORLD"
( cd "$PX4_DIR/build/px4_sitl_default/src/modules/simulation/gz_bridge" && \
  exec nohup $RUN "$PX4_DIR/build/px4_sitl_default/bin/px4" -d < /dev/null > /tmp/px4_sitl.log 2>&1 ) &
px4_up() { pgrep -f "bin/p[x]4" && grep -qa "Startup script returned successfully" /tmp/px4_sitl.log; }
wait_for "$T_PX4" "PX4 açıldı" px4_up || die "PX4 ${T_PX4} sn'de açılmadı" /tmp/px4_sitl.log
# --px4-param AD=DEGER: PX4 parametresini YALNIZCA bu çalıştırma için değiştirir
# (airframe dosyasına dokunulmaz). Örnek, 2026-12-04 teşhisi: dalışta hız
# 33 m/s'ye çıkınca FW_ARSP_SCALE_EN=1 elevator komutunu (15/33)^2 ~ 0.2 ile
# kısıyor, burun -47'den -40'a kalkıyor -> --px4-param FW_ARSP_SCALE_EN=0
for kv in "${PX4_PARAMS[@]}"; do
  "$PX4_DIR/build/px4_sitl_default/bin/px4-param" set "${kv%%=*}" "${kv#*=}" 2>&1     | grep -a "curr:" | sed 's/^/  PX4 param: /' || echo "  UYARI: PX4 param ayarlanamadı: $kv"
done

# ------------------------------------------------------------------ 4
if [ "$ROS_CAMERA" = 1 ]; then
  step "4) kamera köprüsü (ROS yolu, --ros-camera)"
  ROS_SETUP=$(ls /opt/ros/{jazzy,humble}/setup.bash 2>/dev/null | head -1)
  [ -n "$ROS_SETUP" ] || die "ROS 2 kurulu değil (--ros-camera olmadan gerekmez)"
  set +u; source "$ROS_SETUP"; set -u
  nohup $RUN ros2 run ros_gz_bridge parameter_bridge \
        "/camera@sensor_msgs/msg/Image[gz.msgs.Image" < /dev/null > /tmp/bridge.log 2>&1 &
  bridge_up() { grep -qa "Creating GZ->ROS Bridge" /tmp/bridge.log; }
  wait_for "$T_BRIDGE" "ros_gz_bridge" bridge_up || die "köprü ${T_BRIDGE} sn'de açılmadı" /tmp/bridge.log
else
  step "4) ROS köprüsü atlandı (kamera gz'den doğrudan okunacak)"
fi
export PATH="$VENV/bin:$PATH"   # python3 -> proje venv'i (main.py, ros_camera.py)

# ------------------------------------------------------------------ 5
# Görev, EKF'den ÖNCE başlar: PX4'ün "Ready for takeoff!" demesi için bir yer
# istasyonu bağlantısı da gerekiyor ("Preflight Fail: No connection to the
# GCS") ve o bağlantıyı main.py'nin mavsdk'si kuruyor. Ters sırada PX4 sonsuza
# kadar bekliyor (ölçüldü: 150 sn'de gelmedi). main.py zaten kendisi GPS/home
# bekliyor, IDLE'da da komut gelene kadar hiçbir şey yapmıyor.
step "5) görev (main.py)"
cd "$PROJ" || die "proje klasörü yok: $PROJ"
OVR=""
if [ -n "$DIVE_TIMEOUT" ]; then
  echo "  DIVE_MAX_DURATION_S bu çalıştırma için ${DIVE_TIMEOUT} sn (config.py değişmez)"
  OVR="$OVR config.DIVE_MAX_DURATION_S = float('$DIVE_TIMEOUT');"
fi
if [ -n "$DIVE_PITCH" ]; then
  # Hep negatif (burun aşağı) gönderilir: 60 ya da -60 aynı anlama gelir.
  echo "  DIVE_PITCH_DEG bu çalıştırma için -${DIVE_PITCH#-} derece (config.py değişmez)"
  OVR="$OVR config.DIVE_PITCH_DEG = -abs(float('$DIVE_PITCH'));"
fi
if [ -n "$OVR" ]; then
  nohup $RUN python3 -c "import config;$OVR import runpy; runpy.run_path('main.py', run_name='__main__')"         < /dev/null > /tmp/mission.log 2>&1 &
else
  nohup $RUN python3 main.py < /dev/null > /tmp/mission.log 2>&1 &
fi
idle_ok() { grep -qa "Entered IDLE state" /tmp/mission.log; }
wait_for "$T_MISSION" "görev IDLE" idle_ok || die "görev ${T_MISSION} sn'de IDLE'a gelmedi" /tmp/mission.log

# ------------------------------------------------------------------ 6
step "6) kamera akışı + algı penceresi"
if [ "$ROS_CAMERA" = 1 ]; then
  nohup $RUN python3 ros_camera.py < /dev/null > /tmp/roscam.log 2>&1 &
else
  # Sistem Python'u (-s: ~/.local hariç), venv DEĞİL: gz'nin Python mesajları
  # protobuf <= 3.20 istiyor, venv'de mavsdk'nin yeni protobuf'u var.
  nohup $RUN /usr/bin/python3 -s "$HERE/gz_camera.py" < /dev/null > /tmp/roscam.log 2>&1 &
fi
cam_ok() { grep -qa "Streaming frames" /tmp/roscam.log; }
wait_for "$T_CAM" "kamera akışı" cam_ok || die "kamera ${T_CAM} sn'de akmadı" /tmp/roscam.log

# ------------------------------------------------------------------ 7
step "7) EKF yakınsaması (PX4 'Ready for takeoff!' bekleniyor)"
ekf_ok() { grep -qa "Ready for takeoff" /tmp/px4_sitl.log; }
if ! wait_for "$T_EKF" "EKF / ön uçuş kontrolleri" ekf_ok; then
  # Ölümcül değil: her şey açık, yalnızca kalkış henüz reddedilebilir.
  echo "  UYARI: ${T_EKF} sn'de 'Ready for takeoff' gelmedi. Son PX4 uyarıları:"
  grep -a "Preflight Fail" /tmp/px4_sitl.log | sort -u | tail -5
  echo "  Simülasyon açık kalıyor; takeoff reddedilirse biraz bekleyip tekrar deneyin."
fi

echo
echo "======================================================================"
echo "  HAZIR  (toplam $(( SECONDS - T_ALL )) sn)"
echo "  Komut (2. terminal):  k t  = kalk    k a  = dalış    k exit  = kapat    k help"
echo "  Loglar: /tmp/mission.log /tmp/qr_reads.jsonl /tmp/dive_ticks.log /tmp/px4_sitl.log /tmp/gz_sim.log /tmp/roscam.log"
echo "  Kapatmak: burada Ctrl+C  ya da  2. terminalde k exit"
echo "======================================================================"
echo
# Görev logunu burada canlı göster.
bash "$HERE/log.sh" &
TAIL=$!
# Görev süreci bitene kadar bekle (ya da Ctrl+C).
while pgrep -f "mai[n]\.py" >/dev/null; do sleep 2; done
echo "[$(ts)] Görev süreci sonlandı."
cleanup
