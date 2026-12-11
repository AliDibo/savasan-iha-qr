# states/idle_state.py — Manuel/yer testleri için zararsız, işlem yapmayan durum.

from __future__ import annotations

from typing import TYPE_CHECKING
import logging

from states.base_state import BaseState

if TYPE_CHECKING:
    from processes.mission_controller import MissionController

logger = logging.getLogger("IDLE")

class IdleState(BaseState):
    """
    İşlem yapmayan durum. Araç mevcut uçuş modunda kalır.

    Manuel/yer testleri için ya da başka otonom işlem gerekmediğinde son
    durum olarak kullanılır.
    """

    name = "IDLE"

    async def on_enter(self, mission: MissionController) -> None:
        logger.info("Entered IDLE state")

    async def on_exit(self, mission: MissionController) -> None:
        logger.info("Exiting IDLE state")

    async def update(self, mission: MissionController) -> None:
        pass  # Bilerek boş bırakıldı
