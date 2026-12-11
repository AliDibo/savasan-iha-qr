#!/usr/bin/env bash
# Tek seferlik kurulum. Simülasyon için gereken her şeyi kurar:
#
#     ./kur.sh
#
# Nereye kurulur (kendiliğinden seçilir):
#   kutu   Her Linux'ta: Ubuntu 24.04'lük "qrsim" distrobox kutusu. Ana sisteme
#          yalnızca distrobox/podman kurulur.
#   yerel  WSL2'de (Ubuntu 24.04): doğrudan sisteme.
# Elle seçmek için: ./kur.sh --kutu  ya da  ./kur.sh --yerel
#
# İlk kurulum ~5 GB indirir. Yarıda kalırsa aynı komutla kaldığı yerden sürer.
set -euo pipefail

PROJ="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
BOX=qrsim
IMAGE=docker.io/library/ubuntu:24.04
PX4_TAG=v1.18.0          # bütün uçuşların denendiği sürüm
AYAR="$PROJ/.sim_ayar"   # k ve sim_start.sh bunu okur

die()  { echo; echo "HATA: $*" >&2; exit 1; }
step() { echo; echo "=== $* ==="; }
trap 'echo; echo "Kurulum yarıda kaldı (satır $LINENO). Sorunu giderip ./kur.sh ile yeniden dene." >&2' ERR

# ---------------------------------------------------------------- 2. aşama
# Ubuntu 24.04'ün İÇİNDE (kutu ya da WSL) çalışan kısım.
kur_icerde() {
  local os; os="$(. /etc/os-release; echo "${ID:-}-${VERSION_ID:-}")"
  [ "$os" = ubuntu-24.04 ] || die "Ubuntu 24.04 gerekiyor, bu sistem: $os"

  step "1/4 sistem paketleri (Gazebo Harmonic dahil)"
  export DEBIAN_FRONTEND=noninteractive
  sudo apt-get update -q
  sudo -E apt-get install -y -q --no-install-recommends ca-certificates curl gnupg
  curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
    | sudo tee /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg >/dev/null
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable noble main" \
    | sudo tee /etc/apt/sources.list.d/gazebo-stable.list >/dev/null
  sudo apt-get update -q
  # gz + kamera köprüsü (gz_camera.py sistem Python'uyla çalışır)
  sudo -E apt-get install -y -q gz-harmonic python3-gz-transport13 python3-gz-msgs10 \
    python3-opencv python3-numpy procps
  # PX4 derleme bağımlılıkları (PX4 v1.18.0 Tools/setup/ubuntu.sh listesinden)
  sudo -E apt-get install -y -q --no-install-recommends \
    astyle bc build-essential ccache cmake cppzmq-dev file git libeigen3-dev \
    libgstreamer-plugins-base1.0-dev libopencv-dev libssl-dev libunwind-dev \
    libxml2-dev libxml2-utils make ninja-build pkg-config protobuf-compiler \
    python3 python3-dev python3-pip python3-venv rsync unzip zip

  step "2/4 PX4 $PX4_TAG"
  # ~/PX4-Autopilot başka bir sürümse ona dokunma, yanına ayrı bir tane koy.
  local px4="$HOME/PX4-Autopilot"
  if [ -e "$px4" ] && [ "$(git -C "$px4" describe --tags --exact-match 2>/dev/null || true)" != "$PX4_TAG" ]; then
    px4="$HOME/PX4-Autopilot-$PX4_TAG"
    echo "  ~/PX4-Autopilot başka bir sürüm; ona dokunulmuyor, $px4 kullanılacak."
  fi
  if [ ! -d "$px4/.git" ]; then
    git clone --depth 1 --branch "$PX4_TAG" https://github.com/PX4/PX4-Autopilot.git "$px4"
  fi
  # Yarıda kalmış bir indirmeyi de tamamlar.
  git -C "$px4" submodule update --init --recursive --depth 1 --jobs 4
  # Sığ klonda etiket yok; PX4'ün sürüm betiği etiketsiz çöküyor (IndexError).
  git -C "$px4/platforms/nuttx/NuttX/nuttx" fetch -q --depth 1 origin 'refs/tags/nuttx-*:refs/tags/nuttx-*'

  step "3/4 PX4 derleniyor (10-30 dk)"
  # PX4'ün Python paketleri sisteme değil kendi sanal ortamına.
  local pv="$HOME/venvs/qrdive-px4"
  [ -x "$pv/bin/pip" ] || python3 -m venv --clear "$pv"
  "$pv/bin/pip" install -q -r "$px4/Tools/setup/requirements.txt"
  bash "$PROJ/sim/install.sh" "$px4"
  # Bellek yetmezse derleyici çöker: iş başına ~2 GB.
  local mem jobs; mem=$(awk '/MemAvailable/ {print int($2/2000000)}' /proc/meminfo)
  jobs=$(nproc); [ "$mem" -lt "$jobs" ] && jobs=$mem; [ "$jobs" -lt 1 ] && jobs=1
  ( # shellcheck disable=SC1091
    . "$pv/bin/activate"; cd "$px4"; make px4_sitl -j"$jobs" )
  [ -f "$px4/build/px4_sitl_default/etc/init.d-posix/airframes/4009_gz_rc_cessna_cam" ] \
    || die "PX4 derlendi ama uçak modeli (4009) içinde yok"

  step "4/4 görev Python ortamı"
  local v="$HOME/venvs/qrdive"
  [ -x "$v/bin/pip" ] || PYTHONNOUSERSITE=1 python3 -m venv --clear --system-site-packages "$v"
  PYTHONNOUSERSITE=1 "$v/bin/pip" install -q -r "$PROJ/requirements.txt"

  # Kurulumun gerçekten çalıştığını gör.
  gz sim --versions >/dev/null
  /usr/bin/python3 -s -c "import cv2, numpy, gz.transport13; from gz.msgs10.image_pb2 import Image"
  PYTHONNOUSERSITE=1 "$v/bin/python" -c "import cv2, numpy, mavsdk, zxingcpp, qrcode, websockets, rich, yaml"

  { echo "# kur.sh yazdı"; echo "MOD=$MOD"; printf 'PX4_DIR=%q\n' "$px4"; } > "$AYAR"
}

# ---------------------------------------------------------------- 1. aşama
distrobox_kur() {
  if ! command -v podman >/dev/null && ! command -v docker >/dev/null || ! command -v distrobox >/dev/null; then
    step "distrobox + podman kuruluyor"
    if   command -v apt-get >/dev/null; then
      sudo apt-get update -q; sudo apt-get install -y podman curl
      sudo apt-get install -y distrobox || true   # eski Ubuntu'larda paketi yok
    elif command -v dnf    >/dev/null; then sudo dnf install -y podman distrobox
    elif command -v pacman >/dev/null; then sudo pacman -S --needed --noconfirm podman distrobox
    elif command -v zypper >/dev/null; then sudo zypper install -y podman distrobox
    else die "Paket yöneticisi tanınmadı; podman ve distrobox'ı elle kurup yeniden dene."; fi
  fi
  if ! command -v distrobox >/dev/null; then
    curl -fsSL https://raw.githubusercontent.com/89luca89/distrobox/main/install | sh -s -- --prefix "$HOME/.local"
    export PATH="$HOME/.local/bin:$PATH"
  fi
}

komut_kur() {
  # `k` her yerden çalışsın.
  chmod +x "$PROJ/sim/k"
  mkdir -p "$HOME/.local/bin"
  if [ -e "$HOME/.local/bin/k" ] && [ ! -L "$HOME/.local/bin/k" ]; then
    echo "UYARI: ~/.local/bin/k zaten var, dokunulmadı. Şöyle çalıştır: $PROJ/sim/k"; return
  fi
  ln -sfn "$PROJ/sim/k" "$HOME/.local/bin/k"
  local rc
  for rc in "$HOME/.bashrc" "$HOME/.zshrc"; do
    [ -f "$rc" ] || continue
    grep -q 'qrsim: k komutu' "$rc" || \
      printf '\n# qrsim: k komutu\nexport PATH="$HOME/.local/bin:$PATH"\n' >> "$rc"
    if grep -qE "^[[:space:]]*alias k=" "$rc"; then
      echo "UYARI: $rc içinde eski bir 'alias k=' satırı var; yeni k yerine o çalışır. O satırı sil."
    fi
  done
}

[ "$(uname -s)" = Linux ] || die "Linux gerekiyor. Windows'ta WSL2 + Ubuntu 24.04 kullan (README)."
[ "$(id -u)" -ne 0 ] || die "sudo ile çalıştırma; gerektiğinde kendisi şifre sorar."

MOD=""; ICERDE=0
while [ $# -gt 0 ]; do
  case "$1" in
    --kutu)  MOD=kutu ;;
    --yerel) MOD=yerel ;;
    --icerde) ICERDE=1 ;;   # iç kullanım
    -h|--help) sed -n '2,/^set -/{/^#/s/^# \{0,1\}//p}' "$0"; exit 0 ;;
    *) die "Bilinmeyen seçenek: $1" ;;
  esac
  shift
done
if [ -z "$MOD" ]; then
  if grep -qi microsoft /proc/version || [ "${CONTAINER_ID:-}" = "$BOX" ]; then MOD=yerel; else MOD=kutu; fi
fi
# Kutunun içinden çağrılırsa sonuç yine "kutu" kurulumudur.
if [ "${CONTAINER_ID:-}" = "$BOX" ]; then MOD=kutu; ICERDE=1; fi

if [ "$ICERDE" = 1 ]; then kur_icerde; exit 0; fi

if [ "$MOD" = yerel ]; then
  kur_icerde
else
  distrobox_kur
  if ! distrobox list --no-color | awk -F'|' '{gsub(/ /,"",$2); print $2}' | grep -qx "$BOX"; then
    step "qrsim kutusu oluşturuluyor"
    NV=(); command -v nvidia-smi >/dev/null && NV=(--nvidia)
    distrobox create --yes --name "$BOX" --image "$IMAGE" "${NV[@]}"
  fi
  distrobox enter "$BOX" -- bash "$PROJ/kur.sh" --kutu --icerde
fi
komut_kur

cat <<'H'

======================================================================
  KURULUM BİTTİ.  YENİ bir terminal aç, sonra:

    Terminal 1:   k start        (HAZIR yazısını bekle)
    Terminal 2:   k t            kalkış
                  k a            dalış + QR okuma
                  k exit         kapat
======================================================================
H
