# command_router.py — Gelen JSON komut doğrulayıcısı ve durum fabrikası.
#
# MissionController içinde kullanım
#   router = CommandRouter()
#   result = router.resolve(raw_json, current_state_name)
#   if result.ok:
#       await self._change_state(result.new_state)
#   else:
#       logger.warning("Command rejected: %s", result.reason)

from __future__ import annotations

from dataclasses import dataclass

from typing import Type
import logging
import json

from states.base_state import BaseState

# Komutla tetiklenebilen her durumu import et.
# Görev büyüdükçe yeni durumları buraya ekleyin.
from states.takeoff_state  import TakeoffState
from states.pursuit_state  import PursuitState
from states.align_state    import AlignState
from states.abort_state    import AbortState
from states.idle_state     import IdleState
from states.hold_state     import HoldState

logger = logging.getLogger("MISSION")

# WILDCARD, HERHANGİ bir durumdan geçişe izin vermek için kullanılabilir
_WILDCARD = "*"

# Bu tablo hata ayıklama içindir, üretimde kullanmayın
TRANSITION_TABLE: dict[str, dict] = {
    "takeoff": {
        "allowed_from": {"IDLE"},
        "target":        TakeoffState,
    },
    "hold": {
        "allowed_from": _WILDCARD,      # herhangi bir aktif durumdan kabul edilir
        "target":        HoldState,
    },
    "align": {
        "allowed_from": _WILDCARD,      # herhangi bir aktif durumdan kabul edilir
        "target":        AlignState,
    },
    "idle": {
        "allowed_from": _WILDCARD,      # herhangi bir aktif durumdan kabul edilir
        "target":        IdleState,
    },
    "abort": {
        "allowed_from": _WILDCARD,      # herhangi bir aktif durumdan kabul edilir
        "target":        AbortState,
    },
    "pursuit": {
        "allowed_from": _WILDCARD,
        "target": PursuitState,
    },
}

@dataclass
class RouteResult:
    ok:        bool
    reason:    str | None = None
    new_state: BaseState | None = None

class CommandRouter:
    def resolve(self, raw: str, current_state_name: str) -> RouteResult:
        # 1. JSON'u ayrıştır
        try:
            data = json.loads(raw)
        except json.JSONDecodeError as exc:
            return RouteResult(ok=False, reason=f"Invalid JSON: {exc}")

        if not isinstance(data, dict):
            return RouteResult(ok=False, reason="Command must be a JSON object")

        # 2. Komut adını çıkar
        command = data.get("command")
        if not command:
            return RouteResult(ok=False, reason="Missing 'command' field")

        command = str(command).lower().strip()

        # 3. Geçiş tablosuna bak
        entry = TRANSITION_TABLE.get(command)
        if entry is None:
            return RouteResult(ok=False, reason=f"Unknown command: '{command}'")

        # 4. allowed_from'u kontrol et
        allowed_from = entry["allowed_from"]
        if allowed_from != _WILDCARD:
            if current_state_name not in allowed_from:
                return RouteResult(
                    ok=False,
                    reason=(
                        f"Command '{command}' is not allowed from state '{current_state_name}'. Allowed from: {sorted(allowed_from)}"
                    ),
                )

        # 5. Hedef durumu örnekle
        target_cls: Type[BaseState] = entry["target"]
        try:
            new_state = target_cls()
        except Exception as exc:
            return RouteResult(
                ok=False,
                reason=f"Failed to instantiate {target_cls.__name__}: {exc}",
            )

        logger.info(
            "Command '%s' accepted from state '%s' → %s",
            command, current_state_name, target_cls.__name__,
        )
        return RouteResult(ok=True, new_state=new_state)