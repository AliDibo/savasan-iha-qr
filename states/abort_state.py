# states/abort_state.py — Acil durum yedek durumu. RTL komutu verir ve FSM'i durdurur.

from __future__ import annotations

import logging
from typing import TYPE_CHECKING

from states.base_state import BaseState

if TYPE_CHECKING:
    from processes.mission_controller import MissionController

logger = logging.getLogger("ABORT")

class AbortState(BaseState):
    """
    Acil durum yedeği — RTL komutu ver ve görev döngüsünü durdur.

    RTL başarısız olursa araç kontrolsüz kalabilir. Bu, gözden kaçmasın diye
    CRITICAL seviyesinde loglanır.
    """

    name = "ABORT"

    async def on_enter(self, mission: MissionController) -> None:
        logger.critical("ABORT STATE — commanding RTL")
        try:
            await mission.vehicle.rtl()
        except Exception as e:
            logger.critical("RTL command failed: %s — vehicle may be uncontrolled", e)
        # DÜZELTME: bu eskiden `mission.running`'i ayarlıyordu, ama tik döngüsü
        # `mission._running`'i okuyor - yani ABORT döngüyü aslında hiç durdurmuyordu.
        mission._running = False

    async def on_exit(self, mission: MissionController) -> None:
        logger.info("Exiting ABORT state")

    async def update(self, mission: MissionController) -> None:
        # running False olduğu için görev döngüsü sonlanacak.
        pass
