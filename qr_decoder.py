# qr_decoder.py - zxing-cpp tabanlı QR okuyucu (pyzbar'ın yerine).
#
# NEDEN ZXING-CPP
# ---------------
# pyzbar 1080p hedef alan kırpıntısında kare başına ~78 ms sürüyordu (bu
# makinede ölçüldü, Jetson Xavier'in CPU'sunda birkaç katı). Algılama kareleri
# sırayla işlediği için yetişemediği kareler soket tamponunda birikiyor, dalış
# kontrolcüsüne giden QR konumu GECİKMELİ geliyordu - bu da "geç okuyor,
# merkezleyemiyoruz" sorununun kendisi.
#
# zxing-cpp aynı kırpıntıda ~6 ms. AMA küçük QR'larda (modül başına ~3 px)
# pyzbar'dan daha az toleranslı: ham hâliyle ~100 px'ten okumaya başlıyor,
# pyzbar ~60-70 px'ten. Kırpıntıyı 2x CUBIC büyütüp vermek bu farkı kapatıyor
# (~60-70 px, ~12 ms). Bu yüzden iki geçiş yapılır:
#
#   1) ham çözünürlük, hızlı ayarlar   -> QR büyükken (alçakta) yeterli, ~4 ms
#   2) bulunamazsa 2x büyütülmüş        -> QR küçükken (ilk okuma), ~12 ms
#
# Ölçüm betiği ve sonuçları: README.md "zxing geçişi" bölümü.
#
# Köşe sırası: zxing köşeleri QR'ın KENDİ yönünde verir (sol üst, sağ üst,
# sağ alt, sol alt) - pyzbar'ın aksine kanoniktir. Yine de perception.py
# tutarlılık için onları aynı sıralamadan geçirir.

from __future__ import annotations

import cv2
import numpy as np
import zxingcpp

import config


def _read(gray: np.ndarray):
    return zxingcpp.read_barcodes(
        gray,
        formats=zxingcpp.BarcodeFormat.QRCode,
        # Kamera burunda sabit ve QR yerde: 90/270 derece arama ve ters renk
        # (açık üstüne koyu değil) gereksiz; kapatmak süreyi ~%40 kısaltır.
        try_rotate=False,
        try_invert=False,
        try_downscale=False,
    )


def _points(barcode, inv_scale: float):
    p = barcode.position
    return [(pt.x * inv_scale, pt.y * inv_scale)
            for pt in (p.top_left, p.top_right, p.bottom_right, p.bottom_left)]


def decode_qr(gray: np.ndarray):
    """Gri görüntüde QR ara.

    Döndürür: [(metin, [(x, y) x 4]), ...]  -- köşeler GİRİŞ görüntüsünün
    koordinatlarında (büyütme geri alınmış). Bulunamazsa boş liste.
    """
    out = []
    for b in _read(gray):
        if b.valid and b.text:
            out.append((b.text, _points(b, 1.0)))
    if out:
        return out

    up = float(getattr(config, "QR_DECODE_UPSCALE", 2.0))
    if up <= 1.0:
        return out
    big = cv2.resize(gray, None, fx=up, fy=up, interpolation=cv2.INTER_CUBIC)
    for b in _read(big):
        if b.valid and b.text:
            out.append((b.text, _points(b, 1.0 / up)))
    return out


class Detection:
    """Araçlar için (sim/tools): eski pyzbar sonucuyla aynı alanlar."""
    __slots__ = ("data", "polygon", "rect", "type")

    def __init__(self, text: str, pts):
        self.data = text.encode("utf-8")
        self.polygon = [(float(x), float(y)) for x, y in pts]
        xs = [p[0] for p in self.polygon]; ys = [p[1] for p in self.polygon]
        x, y = int(round(min(xs))), int(round(min(ys)))
        self.rect = (x, y, int(round(max(xs))) - x, int(round(max(ys))) - y)
        self.type = "QRCODE"


def decode(image: np.ndarray):
    """pyzbar.decode yerine geçer: renkli ya da gri görüntü kabul eder."""
    gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    return [Detection(t, pts) for t, pts in decode_qr(gray)]
