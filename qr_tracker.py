# qr_tracker.py - okumalar ARASINDA QR'ın görüntüdeki konumunu takip eder.
#
# NE İÇİN: dekoder bazı karelerde QR'ı okuyamaz (bulanıklık, eğiklik). O
# karelerde dalış kontrolcüsü QR'ın nerede olduğunu bilemez ve GPS'e düşer.
# Bu modül, son GERÇEK okumadaki QR bölgesini optical flow (Lucas-Kanade) ile
# sonraki karelerde bulur. Metni OKUMAZ, yalnızca konumu verir.
#
# ⚠️ EKSTRA BİR SİSTEMDİR ve YALNIZCA DÜMENİ BESLER:
#    - "okundu" / "hedef alan içinde" / kamikaze paketi kararları YALNIZCA
#      gerçek okumalardan gelir. Takip sonucu mesajda decoded=False taşır ve
#      dive_state onu puan için asla saymaz.
#    - Kapatmak: config.QR_TRACK_ENABLED = False.
#    - İrtifa kapısı (config.QR_TRACK_MIN_ALT_M) dive_state'tedir, çünkü
#      irtifayı algılama süreci bilmez.
#
# YANLIŞ TAKİBE KARŞI KORUMALAR (biri bile tutmazsa takip DÜŞER, None döner):
#    1. Yaş: son gerçek okumadan bu yana QR_TRACK_MAX_AGE_S'den fazla geçtiyse.
#    2. Nokta sayısı: takip edilen öznitelik < QR_TRACK_MIN_POINTS.
#    3. Tutarlılık: RANSAC iç nokta oranı < QR_TRACK_MIN_INLIER_RATIO
#       (noktalar tek bir cisim gibi hareket etmiyorsa - ör. plakaya kaydıysa).
#    4. Ölçek: kareden kareye alan değişimi QR_TRACK_MAX_SCALE_STEP dışında.
#    5. Sıçrama: merkez bir karede kare genişliğinin QR_TRACK_MAX_JUMP'ından
#       fazla kaydıysa.
#    6. Şekil: sonuç dörtgeni dışbükey değilse.
#
# MALİYET: yalnızca QR'ın etrafındaki küçük bir kırpıntıda çalışır, okuma
# yapılan karelerde hiç çalışmaz. Xavier'de birkaç ms.

from __future__ import annotations

import time

import cv2
import numpy as np

import config


def _cfg(name, default):
    return getattr(config, name, default)


def _area(quad: np.ndarray) -> float:
    return float(abs(cv2.contourArea(quad.astype(np.float32))))


class QRTracker:
    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self._gray = None          # önceki kare (gri, tam boy)
        self._quad = None          # önceki QR dörtgeni, (4,2) float32
        self._pts = None           # takip edilen öznitelikler, (N,1,2) float32
        self._t_decode = 0.0       # son GERÇEK okumanın zamanı
        self.last_fail = ""        # teşhis: son düşme sebebi

    @property
    def active(self) -> bool:
        return self._quad is not None

    def window(self, shape):
        """Son bilinen QR'ın etrafındaki arama penceresi (x0, y0, x1, y1)."""
        return self._window(self._quad, shape)

    # ------------------------------------------------------------------
    def on_decode(self, gray: np.ndarray, corners, now: float | None = None) -> None:
        """Gerçek bir okumada çağrılır: takibi bu dörtgenle (yeniden) başlatır."""
        quad = np.asarray(corners, dtype=np.float32).reshape(4, 2)
        pts = self._features(gray, quad)
        if pts is None:
            self.reset()
            return
        self._gray = gray
        self._quad = quad
        self._pts = pts
        self._t_decode = time.monotonic() if now is None else now

    def track(self, gray: np.ndarray, now: float | None = None):
        """Okuma OLMAYAN karede çağrılır. Döndürür: [[x,y] x 4] ya da None."""
        if self._quad is None:
            return None
        now = time.monotonic() if now is None else now

        if now - self._t_decode > _cfg("QR_TRACK_MAX_AGE_S", 0.3):
            return self._fail("age")

        # Yalnızca QR'ın etrafındaki pencerede çalış (tam 1080p karede ~40 ms,
        # pencerede birkaç ms). Pencere iki karede AYNI dikdörtgendir; QR
        # pencereden taşacak kadar hızlı kayarsa noktalar kaybolur ve takip
        # düşer - zaten sıçrama sınırı da bunu yasaklar.
        x0, y0, x1, y1 = self._window(self._quad, gray.shape)
        off = np.array([x0, y0], np.float32)
        nxt, st, _ = cv2.calcOpticalFlowPyrLK(
            self._gray[y0:y1, x0:x1], gray[y0:y1, x0:x1],
            (self._pts.reshape(-1, 2) - off).reshape(-1, 1, 2), None,
            winSize=(21, 21), maxLevel=3,
            criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.03))
        if nxt is None:
            return self._fail("lk")
        ok = st.reshape(-1) == 1
        p0 = self._pts.reshape(-1, 2)[ok]
        p1 = nxt.reshape(-1, 2)[ok] + off
        inside = ((p1[:, 0] >= x0) & (p1[:, 0] < x1) &
                  (p1[:, 1] >= y0) & (p1[:, 1] < y1))
        p0, p1 = p0[inside], p1[inside]
        if len(p1) < _cfg("QR_TRACK_MIN_POINTS", 8):
            return self._fail("points")

        M, inl = cv2.estimateAffine2D(p0, p1, method=cv2.RANSAC,
                                      ransacReprojThreshold=2.0)
        if M is None or inl is None:
            return self._fail("affine")
        inl = inl.reshape(-1) == 1
        if inl.mean() < _cfg("QR_TRACK_MIN_INLIER_RATIO", 0.6):
            return self._fail("inliers")

        quad = cv2.transform(self._quad.reshape(-1, 1, 2), M).reshape(4, 2)

        a0, a1 = _area(self._quad), _area(quad)
        step = _cfg("QR_TRACK_MAX_SCALE_STEP", 1.3)
        if a0 <= 0 or not (1.0 / step <= a1 / a0 <= step):
            return self._fail("scale")

        jump = np.linalg.norm(quad.mean(0) - self._quad.mean(0))
        if jump > _cfg("QR_TRACK_MAX_JUMP", 0.15) * gray.shape[1]:
            return self._fail("jump")

        if not cv2.isContourConvex(quad.astype(np.float32).reshape(-1, 1, 2)):
            return self._fail("shape")

        # Zincirle: sonraki kare bu kareye göre takip edilir. Yaş ise son
        # GERÇEK okumadan sayılmaya devam eder (_t_decode değişmez).
        self._gray = gray
        self._quad = quad
        self._pts = p1[inl].reshape(-1, 1, 2).astype(np.float32)
        return [[int(round(x)), int(round(y))] for x, y in quad]

    # ------------------------------------------------------------------
    def _fail(self, why: str):
        self.last_fail = why
        self.reset()
        self.last_fail = why
        return None

    @staticmethod
    def _window(quad: np.ndarray, shape):
        """QR'ı ve bir sonraki karedeki olası hareketini kapsayan dikdörtgen."""
        side = max(16.0, float(np.sqrt(_area(quad))))
        m = side + 48.0
        h, w = shape[:2]
        x0 = int(max(0, quad[:, 0].min() - m)); x1 = int(min(w, quad[:, 0].max() + m))
        y0 = int(max(0, quad[:, 1].min() - m)); y1 = int(min(h, quad[:, 1].max() + m))
        return x0, y0, x1, y1

    @classmethod
    def _features(cls, gray: np.ndarray, quad: np.ndarray):
        """QR'ın içindeki köşe benzeri noktalar + dört köşenin kendisi."""
        x0, y0, x1, y1 = cls._window(quad, gray.shape)
        sub = gray[y0:y1, x0:x1]
        mask = np.zeros(sub.shape[:2], np.uint8)
        cv2.fillConvexPoly(mask, (quad - [x0, y0]).astype(np.int32), 255)
        side = max(4.0, np.sqrt(_area(quad)))
        feats = cv2.goodFeaturesToTrack(
            sub, maxCorners=60, qualityLevel=0.05,
            minDistance=max(2.0, side / 12.0), mask=mask)
        pts = quad.reshape(-1, 1, 2)
        if feats is not None:
            pts = np.vstack([pts, feats.astype(np.float32) + np.float32([x0, y0])])
        if len(pts) < _cfg("QR_TRACK_MIN_POINTS", 8):
            return None
        return pts.astype(np.float32)
