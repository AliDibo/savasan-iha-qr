# states/takeoff_state.py — Aracı kur (arm) ve kalkış komutu ver.

from __future__ import annotations

from typing import TYPE_CHECKING
import logging
import time

from states.base_state import BaseState

# ⚠️ BU IMPORT EKSİKTİ VE KALKIŞI İMKÂNSIZ KILIYORDU.
#    __init__ config.TAKEOFF_ALTITUDE_M'yi kullanıyor (aşağıda); import
#    olmadan TakeoffState() oluşturmak NameError fırlatıyordu. CommandRouter
#    oluşturmayı try/except içine aldığı için bu hiç çökmedi - tek bir uyarı
#    satırına dönüştü:
#        "Command rejected: Failed to instantiate TakeoffState:
#         name 'config' is not defined"
#    yani uçak sessizce hiç kalkmadı. Gerileme, _target_alt_m bir sabit
#    değerden config'e taşındığında import birlikte eklenmeyince geldi.
#    tests/test_state_construction.py artık her durumu örnekleyerek bunu
#    kilitliyor.
import config

if TYPE_CHECKING:
    from processes.mission_controller import MissionController

logger = logging.getLogger("TAKEOFF")

# Vazgeçmeden önce arm kontrolleri arasında ne kadar beklenecek
_ARM_TIMEOUT_S = 10.0
_LOG_INTERVAL_S = 2.0

class TakeoffState(BaseState):
    """
    Aracı arm et, arm olana kadar bekle, sonra kalkış komutu ver.
    Havalanınca HoldState'e geç.
    """

    name = "TAKEOFF"

    def __init__(self) -> None:
        super().__init__()
        # ⚠️ Bu eskiden kodda sabit bir değerdi (100). Config'e taşındı çünkü
        #    dalış zincirine BAĞLI: şartname (s.18) dalışın 100 m veya
        #    üzerinde başlamasını şart koşar (DIVE_MIN_ENTRY_ALTITUDE_M) ve
        #    yaklaşma da o irtifada uçulur (APPROACH_SAFE_ALTITUDE_M). Üçü
        #    birlikte değişmek
        #    zorunda.
        self._target_alt_m = config.TAKEOFF_ALTITUDE_M
        self._arm_requested: bool = False
        self._takeoff_requested: bool = False
        self._arm_request_time: float = 0.0
        self._last_log_time: float = 0.0

    async def on_enter(self, mission: MissionController) -> None:
        logger.info("Entering TAKEOFF — target altitude: %.1f m", self._target_alt_m)
        self._arm_requested = False
        self._takeoff_requested = False
        self._arm_request_time = 0.0
        self._last_log_time = 0.0

    async def on_exit(self, mission: MissionController) -> None:
        logger.info("Exiting TAKEOFF")

    async def update(self, mission: MissionController) -> None:
        tel = mission.telemetry.get()
        now = time.monotonic()

        # Adım 1 — Henüz arm edilmediyse arm et
        if not self._arm_requested:
            logger.info("Sending arm command …")
            await mission.vehicle.arm()
            self._arm_requested = True
            self._arm_request_time = now
            return

        # Adım 2 — Otopilot arm'ı onaylayana kadar bekle
        if not tel.is_armed:
            if now - self._arm_request_time >= _ARM_TIMEOUT_S:
                logger.error("Vehicle did not arm within %.1fs — aborting", _ARM_TIMEOUT_S)
                await mission.vehicle.rtl()
                return

            if now - self._last_log_time >= _LOG_INTERVAL_S:
                logger.info("Waiting for arm confirmation … (%.1fs elapsed)", now - self._arm_request_time)
                self._last_log_time = now
            return

        # Adım 3 — Arm onaylandı; kalkış komutunu bir kez ver
        if not self._takeoff_requested:
            logger.info("Armed — commanding takeoff to %.1f m", self._target_alt_m)
            await mission.vehicle.takeoff(self._target_alt_m)
            self._takeoff_requested = True
            return

        # Adım 4 — Hedef irtifaya yaklaşık olarak ulaşılana kadar bekle
        if tel.rel_alt_m >= self._target_alt_m * 0.95:
            from states.hold_state import HoldState

            logger.info("Target altitude reached (%.1f m) — transitioning to HOLD", tel.rel_alt_m)
            await mission._change_state(HoldState())