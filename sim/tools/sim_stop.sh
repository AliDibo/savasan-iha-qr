#!/usr/bin/env bash
# Simülasyonun bütün süreçlerini düzgünce kapatır.
#
#     bash sim/tools/sim_stop.sh
#
# Önce SIGTERM (süreçler loglarını kapatıp çıkabilsin), T_GRACE sn sonra hâlâ
# yaşayanlara SIGKILL. Yalnızca simülasyonun kendi süreçleri hedeflenir.
set -u
T_GRACE=${T_GRACE:-10}   # bu makinede hepsi SIGTERM'le <1 sn'de kapandı

# Köşeli parantez hilesi: desen pgrep/pkill'in kendi komut satırıyla eşleşmesin.
PAT="bin/p[x]4|g[z] sim|mai[n]\.py|ros_camer[a]|gz_camer[a]|parameter_bridg[e]|mavsdk_serve[r]|ros2 run ros_gz_bridg[e]"

# Logları KAPATMADAN ÖNCE değil SONRA arşivle (süreçler dosyaları kapatsın).
# /tmp yeniden başlatınca silinir; analiz için kalıcı bir
# kopya proje klasöründe tutulur: sim_logs/<tarih_saat>/
archive_logs() {
  local here proj dst
  here="$(cd "$(dirname "$0")" && pwd)"; proj="$(cd "$here/../.." && pwd)"
  [ -s /tmp/mission.log ] || return 0
  dst="$proj/sim_logs/$(date +%Y%m%d_%H%M%S)"
  mkdir -p "$dst" && cp -f /tmp/mission.log /tmp/dive_ticks.log /tmp/sim_start.out       /tmp/roscam.log "$dst"/ 2>/dev/null
  tail -c 5000000 /tmp/px4_sitl.log > "$dst/px4_sitl_tail.log" 2>/dev/null
  echo "Loglar arşivlendi: sim_logs/$(basename "$dst")"
  : > /tmp/mission.log    # aynı oturum ikinci kez arşivlenmesin
}

if ! pgrep -f "$PAT" >/dev/null; then
  echo "Çalışan simülasyon süreci yok."
  archive_logs
  exit 0
fi

echo "Süreçler kapatılıyor (SIGTERM)..."
pkill -TERM -f "$PAT"
t0=$SECONDS
while pgrep -f "$PAT" >/dev/null && [ $(( SECONDS - t0 )) -lt "$T_GRACE" ]; do sleep 0.5; done

if pgrep -f "$PAT" >/dev/null; then
  echo "$T_GRACE sn'de kapanmayanlar zorla kapatılıyor:"
  pgrep -af "$PAT" | cut -c1-100
  pkill -KILL -f "$PAT"
  sleep 1
fi

if pgrep -f "$PAT" >/dev/null; then
  echo "UYARI: hâlâ açık süreç var:"; pgrep -af "$PAT" | cut -c1-100; exit 1
fi
echo "Tüm simülasyon süreçleri kapandı ($(( SECONDS - t0 )) sn)."
archive_logs
