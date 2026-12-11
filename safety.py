# safety.py — Telemetriyi yapılandırılmış sınırlara göre değerlendiren emniyet denetleyicisi.
# Her kontrolde tipli bir SafetyResult döndürür — asla sessizce geçmez.

from __future__ import annotations

from dataclasses import dataclass
import logging

from telemetry import TelemetryData

import config

logger = logging.getLogger("SAFETY")

@dataclass
class SafetyResult:
    """Tek bir emniyet değerlendirmesinin sonucu."""

    ok: bool
    reason: str = "OK"

class SafetyChecker:
    """
    Telemetriyi yapılandırılmış emniyet sınırlarına göre değerlendirir.
    Açıklayıcı bir neden metniyle ilk başarısız kontrolü döndürür.
    """

    def check(self, telemetry: TelemetryData) -> SafetyResult:
        """
        Geçerli telemetri anlık görüntüsü üzerinde tüm emniyet kontrollerini çalıştırır.

        Tüm kontroller geçerse SafetyResult(ok=True) döndürür, aksi halde
        ilk başarısız kontrolü döndürür.
        """
        # 1. Telemetri bayatlığı
        if telemetry.age_s > config.MAX_TELEMETRY_AGE_S:
            return SafetyResult(
                ok=False,
                reason=(
                    f"Telemetry stale: age {telemetry.age_s:.2f}s "
                    f"> max {config.MAX_TELEMETRY_AGE_S:.2f}s"
                ),
            )

        # 2. En düşük göreli irtifa
        if telemetry.rel_alt_m < config.MIN_REL_ALT_M:
            return SafetyResult(
                ok=False,
                reason=(
                    f"Altitude too low: {telemetry.rel_alt_m:.1f}m "
                    f"< min {config.MIN_REL_ALT_M:.1f}m"
                ),
            )

        # 3. En yüksek yer hızı
        if telemetry.groundspeed_m_s > config.MAX_GROUNDSPEED_M_S:
            return SafetyResult(
                ok=False,
                reason=(
                    f"Overspeed: {telemetry.groundspeed_m_s:.1f}m/s "
                    f"> max {config.MAX_GROUNDSPEED_M_S:.1f}m/s"
                ),
            )

        return SafetyResult(ok=True)