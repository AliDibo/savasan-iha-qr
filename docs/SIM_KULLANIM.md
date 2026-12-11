# Simülasyon kullanımı

İki terminal yeter. `k`, kutuya (`distrobox enter qrsim`) girmeden de çalışır.

| Terminal 1: log | Terminal 2: komut |
|---|---|
| `k start` (3B pencere: `k start --gui`) | `k t` kalk, `k a` dalış, `k exit` kapat |

Terminal 1'de `HAZIR` yazısını bekle. Terminal 2'de yalnızca `k` yazarsan
komut satırı açılır; harfi yazıp Enter'a basarsın.

| Komut | Ne yapar |
|---|---|
| `k t` | takeoff (yalnızca IDLE'da): 120 m'ye çıkar, HOLD |
| `k a` | align: hizalan, dal, QR oku, pas geç, HOLD |
| `k h` / `k x` / `k i` / `k p` | hold / abort / idle / pursuit |
| `k log` | logu başka terminalde izler |
| `k exit` | her şeyi kapatır |
| `k help` | komut listesi |

`k start` seçenekleri: `--gui`, `--fps N` (kamera, varsayılan 30), `--lite`, `--dive-timeout SN`,
`--dive-pitch DERECE`, `--px4-param AD=DEGER`, `--no-cpu-limit`, `--ros-camera`.

## Loglar

Ekran gürültüden süzülmüştür; ham log `/tmp/mission.log`. Dalış ayrıntısı
`/tmp/dive_ticks.log`, QR raporları `/tmp/qr_reads.jsonl`. Kapanışta loglar
`sim_logs/<tarih_saat>/` altına kopyalanır.

## Yeni makinede kurulum

Depo klasöründe bir kez `./kur.sh`. `k` komutunu da o kurar (`~/.local/bin/k`).
Klasörü taşırsan `./kur.sh`'ı yeniden çalıştır.

| Sorun | Çözüm |
|---|---|
| `k: command not found` | Yeni terminal aç |
| `Kurulum yapılmamış` / `PX4 kurulu değil` | `./kur.sh` |
| `bellek yetersiz` | Açık programları kapat |
| Kurulum yarıda kaldı | `./kur.sh` kaldığı yerden sürer |

`measure_alt.sh`, `flight_video.py`, `save_frames.py` ve `--ros-camera` ayrıca
ROS 2 ister; `kur.sh` onu kurmaz, normal kullanımda gerekmez.
