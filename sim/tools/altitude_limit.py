#!/usr/bin/env python3
"""Bir uçuş kaydından, verilen bir irtifanın altında kaç saniye geçirildiğini bildirir.

    python3 sim/tools/altitude_limit.py [flight.csv]

NEDEN VAR
---------
Şartname (s.29) asgari ve azami uçuş irtifalarının takımlara ancak yarışma
alanı belirlendikten sonra duyurulacağını söyler. Yani asgari irtifa HENÜZ
BİLİNMİYOR.

Şartname (s.21, kamikaze) kamikaze uçuşu sırasında uçuş irtifa sınırının
altına inmenin izin verilen alanın dışına çıkmak sayıldığını söyler.

Ceza yapısı:
    s.29  1-3 kez, her biri 10 s'den KISA      -> ceza yok
          4. kez (yine 10 s'nin altında)       -> -200
    s.33  10 s'den UZUN tek bir taşma          -> -200 VE diskalifiye

Yani önemli olan "sınırın altına indik mi" değil, "altında NE KADAR
kaldık". Bu araç o süreyi bir dizi eşik için çıkarır; böylece sınır
nihayet duyurulduğunda tekrar uçmadan uygunluk kontrol edilebilir.

⚠️ Kamikaze yarışma başına yalnızca bir kez puan alabilir (s.19), bu yüzden
   normal bir uçuşta sorti başına TEK kısa bir taşma olur - 4 kez kuralında
   bolca pay var.
"""
import csv
import sys

CSV = sys.argv[1] if len(sys.argv) > 1 else "/tmp/flight.csv"
DISQUALIFY_S = 10.0          # şartname s.33
THRESHOLDS = (60, 50, 40, 35, 30, 25, 20, 15)


def intervals(rows, threshold):
    """`threshold` altında geçirilen KESİNTİSİZ sürelerin uzunlukları."""
    out, start, was_below = [], None, False
    for r in rows:
        below = float(r["rel_alt_m"]) < threshold
        t = float(r["t"])
        if below and not was_below:
            start = t
        elif not below and was_below:
            out.append(t - start)
        was_below = below
    if was_below and start is not None:
        out.append(float(rows[-1]["t"]) - start)
    return out


def main():
    try:
        everything = sorted(csv.DictReader(open(CSV)), key=lambda r: float(r["t"]))
    except OSError as e:
        print("could not read the log: %s" % e)
        return 1
    if not everything:
        print("not enough data")
        return 1

    # ⚠️ KALKIŞ TIRMANIŞINI HARİÇ TUT.
    #    İlk sürüm tüm kaydı taradı ve 60 m eşiğinde "118 saniye ihlal"
    #    bildirdi -- çünkü uçak yukarı çıkarken 60 m'den GEÇMEK ZORUNDA. Bu bir
    #    irtifa ihlali değil, normal bir tırmanış. Şartname sınırı seyir evresi
    #    için tanımlar.
    #    Bu yüzden analiz, uçağın görev irtifasına İLK ulaştığı andan
    #    başlar.
    MISSION_ALTITUDE = 100.0
    start_i = None
    for i, r in enumerate(everything):
        if float(r["rel_alt_m"]) >= MISSION_ALTITUDE:
            start_i = i
            break
    if start_i is None:
        print("the aircraft never reached %d m - there is no mission phase"
              % MISSION_ALTITUDE)
        return 1
    rows = everything[start_i:]
    print("  (analysis starts when %.1f m is first reached: t=%.1f s;"
          " the take-off climb is excluded)" % (MISSION_ALTITUDE, float(rows[0]["t"])))

    print("=" * 68)
    print("  ALTITUDE LIMIT COMPLIANCE  (%s)" % CSV)
    print("=" * 68)
    print("  lowest altitude: %.2f m" % min(float(r["rel_alt_m"]) for r in rows))
    print()
    print("  %-8s %-8s %-10s %s" % ("thresh", "count", "longest", "verdict"))
    print("  " + "-" * 52)

    for threshold in THRESHOLDS:
        a = intervals(rows, threshold)
        if not a:
            print("  %-8s %-8s %-10s %s" % ("%d m" % threshold, "0", "-",
                                            "never went below"))
            continue
        longest = max(a)
        if longest >= DISQUALIFY_S:
            verdict = "DISQUALIFICATION RISK (>= %.0f s)" % DISQUALIFY_S
        elif len(a) >= 4:
            verdict = "-200 (the 4th-time rule)"
        else:
            verdict = "safe"
        print("  %-8s %-8d %-10s %s" % (
            "%d m" % threshold, len(a), "%.2f s" % longest, verdict))

    print()
    print("  Rule: %.0f s in one go -> -200 AND disqualification;"
          "  a 4th short excursion -> -200" % DISQUALIFY_S)
    print("  Once the minimum flight altitude is announced, read off that row.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
