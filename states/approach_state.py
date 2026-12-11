# states/approach_state.py — Düz bir giriş yaklaşması için hayalet waypoint üzerinden hedefe uç.

from __future__ import annotations

from typing import TYPE_CHECKING
from rich.live import Live
import logging

from utils.geo_utils import bearing_deg, distance_m, point_from_bearing

from states.base_state import BaseState
from vehicle import VehicleCommandError

if TYPE_CHECKING:
    from processes.mission_controller import MissionController

import config

logger = logging.getLogger("APPROACH")

class ApproachState(BaseState):
    """
    Kararlı, düz bir giriş yaklaşma yolu oluşturmak için hedefin arkasına
    yerleştirilen hayalet bir waypoint kullanarak hedefe doğru uçar.

    Girişte hayalet waypoint'i hesaplar ve goto_location komutunu verir.
    Her tikte hedefe olan mesafeyi izler. Kurma (arming) mesafesine girince
    irtifayı doğrular ve DiveState'e geçer.
    """

    name = "APPROACH"

    def __init__(self) -> None:
        super().__init__()
        self._command_sent: bool = False
        self._live = Live("", refresh_per_second=10, transient=True)

    async def on_enter(self, mission: MissionController) -> None:
        self._live.start()
        logger.info("Entered APPROACH — computing ghost waypoint")

        mission.perception_command_queue.put_nowait({"cmd": "set_mode", "mode": "qr"})
        mission.perception_command_queue.put_nowait({"cmd": "start"})

        tel = mission.telemetry.get()

        # Dronedan hedefe kerteriz
        target_bearing = bearing_deg(
            tel.latitude_deg, tel.longitude_deg,
            config.TARGET_LATITUDE_DEG, config.TARGET_LONGITUDE_DEG,
        )

        # Hayalet nokta: uçağın zaten yaklaşmakta olduğu kerteriz boyunca,
        # hedefin APPROACH_GHOST_DISTANCE_M ÖTESİNDE. Hedefin kendisine değil
        # ötesine nişan almak, uçuşu hedefin üstünde düzleşmek yerine dalış
        # tetiğinden dümdüz geçirir.
        #
        # ⚠️ Ters kerteriz DEĞİL - bu yorum eskiden "hedeften drone'a geri doğru"
        #    diyordu, bu da aşağıdaki satırın yaptığının tam tersi. Tersine
        #    çevirmek waypoint'i uçak ile hedefin ARASINA düşürür; uçak erken
        #    düzleşir ve kurma mesafesine hiç ulaşmaz - ve hiçbir hata oluşmaz.
        #    tests/test_approach_state.py içinde
        #    kilitlendi.
        ghost_lat, ghost_lon = point_from_bearing(
            config.TARGET_LATITUDE_DEG,
            config.TARGET_LONGITUDE_DEG,
            target_bearing,
            config.APPROACH_GHOST_DISTANCE_M,
        )

        logger.info(
            "Ghost waypoint: (%.6f, %.6f) — %.0fm behind target on bearing %.1f°",
            ghost_lat, ghost_lon, config.APPROACH_GHOST_DISTANCE_M, target_bearing,
        )

        try:
            # Burada GÖRELİ bir irtifa komut ediyoruz. MAVSDK'nın `goto_location()`'ı
            # MUTLAK (AMSL, deniz seviyesine göre) bir irtifa bekler;
            # APPROACH_SAFE_ALTITUDE_M'yi doğrudan vermek, deniz seviyesinde olmayan
            # her sahada yanlış irtifaya uçmak demektir ve aşağıdaki rel_alt
            # kontrolü de her seferinde ABORT üretir. PX4 SITL varsayılanı 488 m'deki
            # Zürih'tir -> bu yerin 388 m altı olurdu. Dönüşüm için
            # vehicle.goto_location_rel'e bakın.
            await mission.vehicle.goto_location_rel(
                ghost_lat, ghost_lon, config.APPROACH_SAFE_ALTITUDE_M,
            )
            self._command_sent = True
        except VehicleCommandError as e:
            logger.error("Failed to command approach waypoint: %s — aborting", e)
            from states.abort_state import AbortState
            raise  # change_state yakalasın ve AbortState'e geri dönsün

    async def on_exit(self, mission: MissionController) -> None:
        self._live.stop()
        logger.info("Exiting APPROACH")

    async def update(self, mission: MissionController) -> None:
        if not self._command_sent:
            return

        tel = mission.telemetry.get()

        dist = distance_m(
            tel.latitude_deg, tel.longitude_deg,
            config.TARGET_LATITUDE_DEG, config.TARGET_LONGITUDE_DEG,
        )

        # Tetik o anki irtifaya göre (bkz. config.approach_arm_distance_m).
        arm = config.approach_arm_distance_m(tel.rel_alt_m)
        approach_text = (
            f"[APPROACH] dist={dist:7.1f}m "
            f"alt={tel.rel_alt_m:6.1f}m "
            f"limit={arm:.0f}m"
        )

        self._live.update(approach_text)
        logger.info(approach_text, extra={"tick": True})

        # Dalış kurma mesafesi içinde miyiz kontrol et
        if dist <= arm:
            # Dalışa girmeden önce irtifayı doğrula
            if tel.rel_alt_m < config.DIVE_MIN_ENTRY_ALTITUDE_M:
                logger.error(
                    "Refusing dive: altitude too low (%.1f m < %.1f m)",
                    tel.rel_alt_m, config.DIVE_MIN_ENTRY_ALTITUDE_M,
                )
                from states.abort_state import AbortState

                await mission._change_state(AbortState())
                return

            from states.dive_state import DiveState

            logger.info(
                "Within arming distance (%.1fm <= %.1fm @ alt=%.1fm) — "
                "transitioning to DIVE",
                dist, arm, tel.rel_alt_m,
            )
            await mission._change_state(DiveState())