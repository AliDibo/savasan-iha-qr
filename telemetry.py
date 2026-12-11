# telemetry.py — Telemetri veri modeli ve MAVSDK akışlarıyla beslenen async depo.

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import logging
import copy
import math
import time

logger = logging.getLogger("TELEMETRY")

@dataclass
class TelemetryData:
    """
    Dronun belirli bir andaki durumunun dondurulmuş anlık görüntüsü.

    Tüm alanlar güvenli/geçersiz değerlerle başlar; böylece emniyet
    denetleyicisi hiç güncellenmemiş bir TelemetryData'yı reddeder.
    """

    # Konum
    latitude_deg: float = 0.0
    longitude_deg: float = 0.0
    abs_alt_m: float = 0.0
    rel_alt_m: float = 0.0

    # NED hızı
    vel_north_m_s: float = 0.0
    vel_east_m_s: float = 0.0
    vel_down_m_s: float = 0.0

    # Duruş / yön
    heading_deg: float = 0.0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0

    # Durum
    is_armed: bool = False
    flight_mode: str = "UNKNOWN"

    # Son güncellemenin zaman damgası (monotonik saat)
    last_update_time: float = 0.0

    # DÜZELTME: özellikle son KONUM güncellemesinin zaman damgası.
    # `last_update_time` her akışla (duruş, yön, arm, ...) yenilenir, bu
    # yüzden konum akışı ölüyken bile taze görünmeye devam eder - ve konum
    # akışı, dalışın pull-up tabanının baktığı tek şey olan rel_alt_m'yi
    # taşıyan akıştır.
    position_update_time: float = 0.0

    @property
    def age_s(self) -> float:
        """Son telemetri güncellemesinden bu yana geçen saniye."""
        if self.last_update_time == 0.0:
            return float("inf")
        return time.monotonic() - self.last_update_time

    @property
    def position_age_s(self) -> float:
        """Son KONUM (enlem/boylam/irtifa) güncellemesinden bu yana geçen saniye."""
        if self.position_update_time == 0.0:
            return float("inf")
        return time.monotonic() - self.position_update_time

    @property
    def groundspeed_m_s(self) -> float:
        """NED hızından hesaplanan yatay hız (dikey hariç)."""
        return math.hypot(self.vel_north_m_s, self.vel_east_m_s)

class TelemetryStore:
    """
    Async MAVSDK abonelik görevlerinin güncellediği (kısmen) thread-safe kap.

    Çağıranlar get() ile sığ bir kopya alır; böylece FSM işlerken tikin
    ortasında hiçbir alan değişmez.
    """

    def __init__(self) -> None:
        self._data = TelemetryData()

    # Güncelleme yardımcıları
    # Her ``update_*`` metodu, bir MAVSDK async üretecini dolaşan ayrı
    # bir asyncio görevinden çağrılır.

    def update_position(self, latitude_deg: float, longitude_deg: float, abs_alt_m: float, rel_alt_m: float) -> None:
        self._data.latitude_deg = latitude_deg
        self._data.longitude_deg = longitude_deg
        self._data.abs_alt_m = abs_alt_m
        self._data.rel_alt_m = rel_alt_m
        now = time.monotonic()
        self._data.last_update_time = now
        self._data.position_update_time = now

    def update_velocity(self, vel_north: float, vel_east: float, vel_down: float) -> None:
        self._data.vel_north_m_s = vel_north
        self._data.vel_east_m_s = vel_east
        self._data.vel_down_m_s = vel_down
        self._data.last_update_time = time.monotonic()

    def update_heading(self, heading_deg: float) -> None:
        self._data.heading_deg = heading_deg
        self._data.last_update_time = time.monotonic()

    def update_armed(self, is_armed: bool) -> None:
        self._data.is_armed = is_armed
        self._data.last_update_time = time.monotonic()

    def update_flight_mode(self, mode: str) -> None:
        self._data.flight_mode = mode
        self._data.last_update_time = time.monotonic()

    def update_attitude(self, roll_deg: float, pitch_deg: float, heading_deg: float) -> None:
        self._data.roll_deg = roll_deg
        self._data.pitch_deg = pitch_deg
        self._data.heading_deg = heading_deg
        self._data.last_update_time = time.monotonic()

    # Okuma erişimi
    def get(self) -> TelemetryData:
        """
        Geçerli telemetri anlık görüntüsünün sığ bir kopyasını döndürür.
        Async güncelleyici görevlerin tikin ortasında değişiklik yapmasını önler.
        """
        return copy.copy(self._data)
