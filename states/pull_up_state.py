# states/pull_up_state.py — Dalıştan sonra güvenli irtifaya geri tırman.

from __future__ import annotations

from typing import TYPE_CHECKING
from rich.live import Live
import logging
import time

from states.base_state import BaseState
from vehicle import VehicleCommandError

if TYPE_CHECKING:
    from processes.mission_controller import MissionController

import config

logger = logging.getLogger("PULL_UP")

class PullUpState(BaseState):
    """
    Burnu kaldır ve güvenli irtifaya geri tırman.

    DiveState gibi, duruş komutları **her bir tikte** gönderilmelidir
    — komutlar durursa MAVSDK offboard geri döner.

    Çıkış koşulu: ``rel_alt_m >= PULL_UP_SAFE_ALTITUDE_M``
    → HOLD komutu ver ve WaitForLoiterState'e geç.
    """

    name = "PULL_UP"

    def __init__(self) -> None:
        self._live = Live("", refresh_per_second=10, transient=True)
        self._entry_time: float = 0.0

    async def on_enter(self, mission: MissionController) -> None:
        self._live.start()
        self._entry_time = time.monotonic()
        tel = mission.telemetry.get()
        logger.info(
            "PULL_UP initiated at %.1fm — climbing to %.1fm",
            tel.rel_alt_m, config.PULL_UP_SAFE_ALTITUDE_M,
        )

    async def on_exit(self, mission: MissionController) -> None:
        mission.perception_command_queue.put_nowait({"cmd": "stop"})
        self._live.stop()
        logger.info("Exiting PULL_UP")

    async def update(self, mission: MissionController) -> None:
        tel = mission.telemetry.get()

        # DÜZELTME: süre sınırı. Dalış artık irtifa bayatladığı İÇİN de devir
        # yapabiliyor; bu durumun tek çıkışı `rel_alt_m >= safe` idi, yani donmuş
        # bir irtifada sonsuza kadar 25 derece burun-yukarı kalırdı. Sınırdan
        # sonra uçak otopilota geri verilir (ABORT -> RTL); bu da bizim irtifa
        # kopyamıza bağlı değildir.
        # (_entry_time, on_enter çalışana kadar 0.0'dır - ondan önce sınır yok.)
        if (self._entry_time
                and time.monotonic() - self._entry_time
                > config.PULL_UP_MAX_DURATION_S):
            logger.error(
                "PULL_UP exceeded %.1fs without reaching %.1fm (alt=%.1fm) "
                "— aborting to RTL",
                config.PULL_UP_MAX_DURATION_S,
                config.PULL_UP_SAFE_ALTITUDE_M, tel.rel_alt_m,
            )
            from states.abort_state import AbortState

            await mission._change_state(AbortState())
            return

        # Güvenli irtifaya ulaşıldı mı kontrol et
        if tel.rel_alt_m >= config.PULL_UP_SAFE_ALTITUDE_M:
            logger.info(
                "Safe altitude reached (%.1fm >= %.1fm) — mission complete",
                tel.rel_alt_m, config.PULL_UP_SAFE_ALTITUDE_M,
            )

            try:
                await mission.vehicle.hold()
            except VehicleCommandError as e:
                logger.error("HOLD command failed after pull-up: %s — aborting", e)
                from states.abort_state import AbortState

                await mission._change_state(AbortState())
                return

            from states.hold_state import HoldState

            await mission._change_state(HoldState())
            return

        # Duruş komutunu her tikte gönder — atlama
        try:
            await mission.vehicle.set_attitude(
                roll_deg=0.0,
                pitch_deg=config.PULL_UP_PITCH_DEG,
                yaw_rate_deg_s=0.0,
                thrust=config.PULL_UP_THROTTLE,
            )
        except VehicleCommandError as e:
            logger.error("Attitude command failed in PULL_UP: %s — aborting", e)
            from states.abort_state import AbortState

            await mission._change_state(AbortState())
            return

        pull_up_text = (
            f"[PULL_UP] alt={tel.rel_alt_m:.1f}m "
            f"target={config.PULL_UP_SAFE_ALTITUDE_M:.0f}m"
        )

        self._live.update(pull_up_text)
        logger.info(pull_up_text, extra={"tick": True})