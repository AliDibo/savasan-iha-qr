# states/pursuit_state.py — Offboard duruş kontrolüyle hareketli bir hedefe yaklaş.
#
# Her tikte:
#   1. Hedef konumunu mission.target'tan oku
#   2. Kendi konumumuzdan hedefe kerterizi hesapla
#   3. Kerteriz hatasını bir roll set-point'ine çevir (yaw için yatarak dönüş)
#   4. İrtifa hatasını TARGET_ALT_M'yi koruyan bir pitch set-point'ine çevir
#   5. Sabit gazla ileri it (config.PURSUIT_THROTTLE)
#
# Çıkış koşulu yoktur — durum harici bir komut bekler
# (hold, abort vb.).

from __future__ import annotations

import math
import time
import logging
from typing import TYPE_CHECKING

from rich.live import Live

from states.base_state import BaseState
from vehicle import VehicleCommandError

if TYPE_CHECKING:
    from processes.mission_controller import MissionController

import config

logger = logging.getLogger("PURSUIT")

# Sabit irtifa hedefi (metre). Ayar gerekiyorsa config.py'ye taşıyın.
TARGET_ALT_M = 100.0


def _bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Bir GPS noktasından diğerine kerteriz, derece cinsinden (0-360)."""
    lat1_r = math.radians(lat1)
    lat2_r = math.radians(lat2)
    d_lon  = math.radians(lon2 - lon1)

    x = math.sin(d_lon) * math.cos(lat2_r)
    y = (math.cos(lat1_r) * math.sin(lat2_r)
         - math.sin(lat1_r) * math.cos(lat2_r) * math.cos(d_lon))

    bearing = math.degrees(math.atan2(x, y))
    return (bearing + 360.0) % 360.0


def _angle_diff(a: float, b: float) -> float:
    """a'dan b'ye en kısa işaretli açı, (-180, +180] aralığında."""
    diff = (b - a + 180.0) % 360.0 - 180.0
    return diff


def _haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """İki nokta arasındaki büyük çember yüzey mesafesi, metre cinsinden."""
    R = 6_371_000.0
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    d_phi = math.radians(lat2 - lat1)
    d_lam = math.radians(lon2 - lon1)
    a = math.sin(d_phi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(d_lam / 2) ** 2
    return R * 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))


def _alt_hold_pitch(own) -> tuple[float, float]:
    """Kendi irtifamızı TARGET_ALT_M'de tutan pitch set-point'i.

    NOT: `own.rel_alt_m` alan adı kullanılan Telemetry sınıfına bağlıdır
    (relative_altitude_m, alt_m vb. olabilir) — o sınıf değişirse bunu
    ayarlayın.
    """
    current_alt = own.rel_alt_m
    alt_error = TARGET_ALT_M - current_alt  # pozitif: alçaktayız ve tırmanmalıyız

    pitch_cmd = _clamp(
        config.PURSUIT_BASE_PITCH_DEG + alt_error * config.PURSUIT_PITCH_GAIN,
        config.PURSUIT_MIN_PITCH_DEG,
        config.PURSUIT_MAX_PITCH_DEG,
    )
    return pitch_cmd, alt_error


class PursuitState(BaseState):
    """
    Sabit kanatlı bir uçağı hedefe yönlendiren offboard duruş durumu.

    Kontrol stratejisi:
      - Yaw: kerteriz hatası -> orantılı roll set-point'i (yatarak dönüş)
      - İrtifa: TARGET_ALT_M'yi koruyan orantılı pitch set-point'i
      - Hız: sabit gaz (config.PURSUIT_THROTTLE) — önleme daha hızlı olmalıysa
        config.py'deki bu sabiti artırın.

    mission.target biçimi (target_stream.py ile uyumlu):
        {"type": "target", "lat": float, "lon": float, "alt": float, ...}
    """

    name = "PURSUIT"

    def __init__(self) -> None:
        self._entry_time: float = 0.0
        self._live = Live("", refresh_per_second=10, transient=True)

    async def on_enter(self, mission: MissionController) -> None:
        self._live.start()
        self._entry_time = time.monotonic()

        mission.perception_command_queue.put_nowait({"cmd": "set_mode", "mode": "yolo"})
        mission.perception_command_queue.put_nowait({"cmd": "start"})

        if mission.target is None:
            logger.warning("PURSUIT entered but mission.target is None — will wait for target")

        logger.info("PURSUIT started, target altitude=%.1fm", TARGET_ALT_M)

    async def on_exit(self, mission: MissionController) -> None:
        self._live.stop()
        elapsed = time.monotonic() - self._entry_time
        logger.info("Exiting PURSUIT after %.1fs", elapsed)

    async def update(self, mission: MissionController) -> None:
        tel = mission.target            # hedefin telemetrisi
        own = mission.telemetry.get()   # kendi telemetrimiz
        elapsed = time.monotonic() - self._entry_time

        # Henüz hedef yok: irtifayı koru, düz uç, birinin gelmesini bekle.
        if tel is None:
            # await self._send_level(mission, own)  # level-flight helper
            self._live.update("[PURSUIT] Waiting for a target, flying level...")
            return

        # Hedefe kerteriz ve mesafe
        bearing = _bearing_deg(own.latitude_deg, own.longitude_deg, tel["lat"], tel["lon"])
        distance_m = _haversine_m(own.latitude_deg, own.longitude_deg, tel["lat"], tel["lon"])

        # Mevcut yönümüze göre kerteriz hatası -> roll set-point'i
        yaw_error = _angle_diff(own.heading_deg, bearing)

        # 1. ROLL — hedefe doğru dön (yatarak dönüş).
        #    Hata config.PURSUIT_ROLL_GAIN ile ölçeklenir.
        roll_cmd = _clamp(
            yaw_error * config.PURSUIT_ROLL_GAIN,
            config.PURSUIT_MIN_ROLL_DEG,
            config.PURSUIT_MAX_ROLL_DEG
        )

        # 2. PITCH — irtifayı koru.
        pitch_cmd, alt_error = _alt_hold_pitch(own)

        # Canlı görünüm için durum satırı
        status_msg = (
            f"[PURSUIT] target: {distance_m:.1f}m | "
            f"AltErr: {alt_error:.1f}m -> Pitch: {pitch_cmd:.1f}° | "
            f"YawErr: {yaw_error:.1f}° -> Roll: {roll_cmd:.1f}°"
        )
        self._live.update(status_msg)

        # 3. Offboard komutunu gönder.
        try:
            # Sabit kanatta dönüş roll'dan gelir, bu yüzden yaw hızı
            # sıfırda bırakılır.
            await mission.vehicle.set_attitude(
                roll_deg=roll_cmd,
                pitch_deg=pitch_cmd,
                yaw_rate_deg_s=0.0,  # yatarak dönüş, bu yüzden yaw hızı yok
                thrust=config.PURSUIT_THROTTLE
            )

        except VehicleCommandError as e:
            logger.error("Offboard command failed: %s", e)
        except Exception as e:
            logger.error("Unexpected error in PURSUIT: %s", e)

def _clamp(val: float, min_val: float, max_val: float) -> float:
    """Bir değeri min ile max arasına sıkıştırır."""
    return max(min_val, min(val, max_val))
