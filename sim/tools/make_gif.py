#!/usr/bin/env python3
"""Bir uçuş kaydından dalış anını animasyonlu GIF olarak kes.

    python3 sim/tools/make_gif.py [flight.mp4] [frame_report.txt] [out.gif]

QR'ın gerçekten okunduğu kareleri bulur, çevresinden bir pencere alır ve
küçük, döngüsel bir GIF yazar -- tüm sonucu bir bakışta gösteren tek çıktı:
hedef kareye girer, merkeze kayar, okunur.

Yalnızca OpenCV ve Pillow kullanır. Pillow tek ek bağımlılıktır ve projenin
geri kalanı için isteğe bağlıdır.
"""
import csv
import os
import sys

import cv2

VIDEO = sys.argv[1] if len(sys.argv) > 1 else "/tmp/flight.mp4"
REPORT = sys.argv[2] if len(sys.argv) > 2 else "/tmp/frame_report.txt"
OUTPUT = sys.argv[3] if len(sys.argv) > 3 else "/tmp/dive.gif"

LEAD_S = 2.4          # ilk okumadan önce tutulacak yaklaşma saniyesi
TRAIL_S = 0.5         # son okumadan sonra tutulacak saniye
WIDTH = 500           # çıktı genişliği; yükseklik en-boy oranına uyar.
                      # Gerçek bir kayıtta ölçüldü: 500 -> 2.1 MB,
                      # 560 -> 2.5 MB, 640 -> 3.0 MB. Ek pikseller çok az
                      # şey kazandırır (QR ~35'ten ~39 px'e çıkar) ve dosya
                      # hızla büyür, bu yüzden 500'de kalıyor.
TARGET_FPS = 10       # GIF kare hızı -- dosyayı küçük tutacak kadar düşük
COLORS = 64           # palet boyutu; bindirme düz renk olduğu için bu
                      # fazlasıyla yeterli ve dosyayı kabaca yarıya indirir

# ⚠️ SONUÇTA BEKLE. Okuma penceresi kısa -- QR gerçek zamanda yarım saniyeden
#    çok daha kısa sürede okunabilirden kaybolmuşa geçer, bu da TARGET_FPS'te
#    üç dört kare eder. Düz oynatılırsa bu animasyonun göstermek için var
#    olduğu an bir göz kırpması olur ve döngü izleyici fark etmeden yeniden
#    başlar. Bu yüzden son okunan karede beklenir.
#    Hiçbir şey sahte değil: gerçek son kare, daha uzun gösteriliyor.
#
#    TRAIL_S de aynı nedenle kısa. Son okumadan sonraki kareler pull-up'tır,
#    yani gökyüzü; 1.2 s'de döngünün üçte birini kaplıyorlardı.
HOLD_LAST_S = 1.2


def main():
    try:
        from PIL import Image
    except ImportError:
        print("Pillow is required:  pip3 install pillow")
        return 1

    rows = list(csv.DictReader(open(REPORT)))
    decoded = [r for r in rows if r["decode"] == "1"]
    if not decoded:
        print("no decodes in the frame report: %s" % REPORT)
        return 1

    # ⚠️ BİR KAYMA HATASI VE ÖNEMLİ. flight_video.py raporu 1'den numaralar
    #    (satırı yazmadan önce sayacını artırır), OpenCV ise kareleri 0'dan
    #    sayar. Ham kullanılırsa aşağıdaki her konumlanma bir kare geç düşer
    #    -- bekleme karesi bu yüzden son okumadan SONRAKİ kareye düşmüştü;
    #    hedef çoktan hedef alanın altından kayıp çıkıyordu ve hiç bindirme
    #    çizilmemişti.
    first_frame = int(decoded[0]["frame"]) - 1
    last_frame = int(decoded[-1]["frame"]) - 1
    print("decoded frames: report %s-%s -> video %d-%d  (%d frames)"
          % (decoded[0]["frame"], decoded[-1]["frame"],
             first_frame, last_frame, len(decoded)))

    # ⚠️ BEKLENECEK KARE SADECE SON OKUMA DEĞİLDİR. Okumak şartın yalnızca
    #    yarısıdır: QR'ın tamamı hedef alanın İÇİNDE olmalıdır ve kenardan
    #    taşan bir kod vuruş değildir. Son okuma genellikle, hedef alanın altından
    #    kayıp çıkarken uçağın son bakışıdır -- üzerindeki bindirme OUTSIDE
    #    TARGET AREA yazar. Onda donmak bir başarısızlığın reklamını
    #    yapmak olurdu.
    #    Doğru olan son GEÇERLİ karedir ve aynı zamanda en büyüğüdür:
    #    QR aşağı inildikçe büyür.
    valid = [r for r in decoded if r["in_av"] == "1"]
    hold_frame = int((valid or decoded)[-1]["frame"]) - 1
    print("  valid (inside target area): %d   last one at report frame %d"
          % (len(valid), hold_frame + 1))

    cap = cv2.VideoCapture(VIDEO)
    if not cap.isOpened():
        print("could not open the video: %s" % VIDEO)
        return 1
    fps = cap.get(cv2.CAP_PROP_FPS) or 20.0

    start = max(0, first_frame - int(LEAD_S * fps))
    end = last_frame + int(TRAIL_S * fps)
    step = max(1, int(round(fps / TARGET_FPS)))

    frames = []
    hold_index = None          # donulacak karenin çıktı indeksi
    hold_src = None            # ... ve bunun gerçekte hangi video karesi olduğu
    cap.set(cv2.CAP_PROP_POS_FRAMES, start)
    idx = start
    while idx <= end:
        ok, f = cap.read()
        if not ok:
            break
        if (idx - start) % step == 0:
            h, w = f.shape[:2]
            size = (WIDTH, int(h * WIDTH / w))
            f = cv2.resize(f, size, interpolation=cv2.INTER_AREA)
            frames.append(Image.fromarray(cv2.cvtColor(f, cv2.COLOR_BGR2RGB)))
            if idx <= hold_frame:
                hold_index = len(frames) - 1
                hold_src = idx
        idx += 1
    cap.release()

    if not frames:
        print("no frames could be extracted")
        return 1

    # Palet nicemlemesi dosyayı küçük tutar; bindirme düz renk olduğu için
    # bu palet fazlasıyla yeterli ve QR modülleri keskin kalır.
    small = [k.quantize(colors=COLORS, method=Image.MEDIANCUT) for k in frames]

    # Kare başına süreler, böylece bekleme N kopya kare yerine tek uzun kareye
    # mal olur -- kopyalar yeni piksel olmadan dosyayı şişirirdi.
    frame_ms = int(1000 / TARGET_FPS)
    durations = [frame_ms] * len(small)
    if hold_index is not None:
        durations[hold_index] = int(HOLD_LAST_S * 1000)
        # Örnekleme ızgarası yalnızca her `step`'inci kareye düşer, bu yüzden
        # gerçekte beklenen kare yukarıda seçilenden biraz önce olabilir.
        print("  held: report frame %d for %.1f s" % (hold_src + 1, HOLD_LAST_S))

    small[0].save(OUTPUT, save_all=True, append_images=small[1:],
                  duration=durations, loop=0, optimize=True)
    print("%d frames, %.1f s loop -> %s  (%.2f MB)"
          % (len(small), sum(durations) / 1000.0, OUTPUT,
             os.path.getsize(OUTPUT) / 1e6))
    if hold_index is None:
        print("  ⚠️ the frame to hold on did not land on the sampling grid")
    return 0


if __name__ == "__main__":
    sys.exit(main())
