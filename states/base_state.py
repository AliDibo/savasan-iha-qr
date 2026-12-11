# states/base_state.py — Tüm FSM durumları için soyut temel sınıf.

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from processes.mission_controller import MissionController

class BaseState(ABC):
    """
    Her görev durumu için soyut temel.

    Alt sınıflar ``update``'i ezmek (override) zorundadır. ``on_enter`` ve
    ``on_exit`` isteğe bağlı yaşam döngüsü kancalarıdır; varsayılanları hiçbir
    şey yapmaz.
    """

    name: str = "BASE"

    async def on_enter(self, mission: MissionController) -> None:
        """FSM bu duruma geçtiğinde bir kez çağrılır."""

    async def on_exit(self, mission: MissionController) -> None:
        """FSM bu durumdan çıktığında bir kez çağrılır."""

    @abstractmethod
    async def update(self, mission: MissionController) -> None:
        """Bu durum aktifken her FSM tikinde çağrılır."""
        ...
