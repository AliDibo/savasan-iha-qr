#!/usr/bin/env bash
# Simülasyon varlıklarını bir PX4-Autopilot ağacına kurar.
#
#     ./install.sh /path/to/PX4-Autopilot
#
# Neler kurulur:
#   models/nose_cam       - burun kamerası (GERÇEK DONANIM parametreleri)
#   models/rc_cessna_cam  - rc_cessna + nose_cam (x500_mono_cam örnek alınarak)
#   models/qr_pad         - QR pedi, şartname s.17 (2x2 m + 45 derecelik plakalar)
#   worlds/qr_target.sdf  - varsayılan dünya + qr_pad @ (500, 0)
#   airframes/4009_...    - PX4 gövde tanımı (dünyayı ve modeli seçer)
set -e
PX4="${1:-$HOME/PX4-Autopilot}"
[ -d "$PX4/Tools/simulation/gz" ] || { echo "PX4 tree not found: $PX4"; exit 1; }
HERE="$(cd "$(dirname "$0")" && pwd)"

cp -r "$HERE/models/"*  "$PX4/Tools/simulation/gz/models/"
cp    "$HERE/worlds/"*  "$PX4/Tools/simulation/gz/worlds/"
cp    "$HERE/airframes/"* "$PX4/ROMFS/px4fmu_common/init.d-posix/airframes/"
chmod +x "$PX4/ROMFS/px4fmu_common/init.d-posix/airframes/4009_gz_rc_cessna_cam"

CM="$PX4/ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt"
grep -q '4009_gz_rc_cessna_cam' "$CM" || \
  sed -i 's/\t4003_gz_rc_cessna/\t4003_gz_rc_cessna\n\t4009_gz_rc_cessna_cam/' "$CM"

echo "installed. To build:  cd $PX4 && make px4_sitl"
