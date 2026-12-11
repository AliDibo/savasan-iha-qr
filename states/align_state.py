from __future__ import annotations

from typing import TYPE_CHECKING
from rich.live import Live
import logging

from utils.geo_utils import (angle_error_deg, bearing_deg, distance_m,
                             ground_speed_m_s, ground_track_deg, point_from_bearing)

from states.base_state import BaseState

if TYPE_CHECKING:
    from processes.mission_controller import MissionController

import config

logger = logging.getLogger("LOITER_ALIGN")

class AlignState(BaseState):
    """
    Loiter (bekleme turu) sırasında, uçağın yer izinin hedefe eşik değer
    içinde hizalı olduğu ardışık tikleri sayar.

    ``LOITER_EXIT_REQUIRED_COUNT`` kadar ardışık hizalı tik görüldüğünde
    ApproachState'e geçer.
    """

    name = "LOITER_ALIGN"

    def __init__(self) -> None:
        super().__init__()
        self._ready_count: int = 0
        # True iken hizalama SAYILMAZ: uçak önce dalışa uygun bir başlangıç
        # noktasına (uzak + yüksek) gidiyor. Bkz. config ALIGN_REPOSITION_*.
        self._repositioning: bool = False
        self._live = Live("", refresh_per_second=10, transient=True)

    async def on_enter(self, mission: MissionController) -> None:
        self._ready_count = 0
        self._live.start()
        logger.info("Entered LOITER_ALIGN — aligning toward target")

        tel = mission.telemetry.get()
        if not tel.latitude_deg and not tel.longitude_deg:
            return                        # konum yok: eski davranış
        dist = distance_m(tel.latitude_deg, tel.longitude_deg,
                          config.TARGET_LATITUDE_DEG, config.TARGET_LONGITUDE_DEG)
        min_alt = config.APPROACH_SAFE_ALTITUDE_M - config.ALIGN_ALT_TOLERANCE_M
        if dist >= config.ALIGN_MIN_START_DISTANCE_M and tel.rel_alt_m >= min_alt:
            return                        # dalışa zaten uygun yerde

        # Hedeften uçağa doğru kerteriz: uçağın BULUNDUĞU tarafta kal, hedefin
        # üstünden geri geçme.
        away = bearing_deg(config.TARGET_LATITUDE_DEG, config.TARGET_LONGITUDE_DEG,
                           tel.latitude_deg, tel.longitude_deg)
        lat, lon = point_from_bearing(config.TARGET_LATITUDE_DEG,
                                      config.TARGET_LONGITUDE_DEG, away,
                                      config.ALIGN_REPOSITION_DISTANCE_M)
        logger.info(
            "Too close/low for a dive (dist=%.0fm alt=%.1fm) — repositioning "
            "%.0fm from target on bearing %.0f° at %.0fm before aligning",
            dist, tel.rel_alt_m, config.ALIGN_REPOSITION_DISTANCE_M, away,
            config.APPROACH_SAFE_ALTITUDE_M)
        await mission.vehicle.goto_location_rel(lat, lon, config.APPROACH_SAFE_ALTITUDE_M)
        self._repositioning = True

    async def on_exit(self, mission: MissionController) -> None:
        self._live.stop()
        logger.info("Exiting LOITER_ALIGN (ready_count=%d)", self._ready_count)

    async def update(self, mission: MissionController) -> None:
        tel = mission.telemetry.get()

        if self._repositioning:
            dist = distance_m(tel.latitude_deg, tel.longitude_deg,
                              config.TARGET_LATITUDE_DEG, config.TARGET_LONGITUDE_DEG)
            min_alt = config.APPROACH_SAFE_ALTITUDE_M - config.ALIGN_ALT_TOLERANCE_M
            text = ("[cyan][ALIGN][/cyan] repositioning  dist=%.0f/%.0fm  "
                    "alt=%.1f/%.0fm" % (dist, config.ALIGN_MIN_START_DISTANCE_M,
                                       tel.rel_alt_m, min_alt))
            self._live.update(text)
            logger.info(text, extra={"tick": True})
            if dist >= config.ALIGN_MIN_START_DISTANCE_M and tel.rel_alt_m >= min_alt:
                self._repositioning = False
                logger.info("Reposition done (dist=%.0fm alt=%.1fm) — aligning",
                            dist, tel.rel_alt_m)
            return

        target_bearing = bearing_deg(
            tel.latitude_deg, tel.longitude_deg,
            config.TARGET_LATITUDE_DEG, config.TARGET_LONGITUDE_DEG,
        )

        track = ground_track_deg(tel.vel_north_m_s, tel.vel_east_m_s)
        speed = ground_speed_m_s(tel.vel_north_m_s, tel.vel_east_m_s)
        error = angle_error_deg(target_bearing, track)

        if speed < config.MIN_GROUND_SPEED_M_S:
            self._ready_count = 0
            logger.warning(
                "Ground speed too low: %.1f m/s < %.1f m/s — resetting count",
                speed, config.MIN_GROUND_SPEED_M_S,
            )
            return

        if abs(error) <= config.LOITER_EXIT_ANGLE_THRESHOLD_DEG:
            self._ready_count += 1
        else:
            self._ready_count = 0

        align_text = (
            f"[cyan][ALIGN][/cyan] track={track:6.1f}°  target={target_bearing:6.1f}°  "
            f"error={error:+6.1f}°  v_ground={speed:5.1f}m/s  "
            f"count=[bold]{self._ready_count}/{config.LOITER_EXIT_REQUIRED_COUNT}[/bold]"
        )

        self._live.update(align_text)
        logger.info(align_text, extra={"tick": True})

        if self._ready_count >= config.LOITER_EXIT_REQUIRED_COUNT:
            from states.approach_state import ApproachState
            logger.info(
                "Alignment achieved (%d consecutive ticks) — transitioning to APPROACH",
                self._ready_count,
            )
            await mission._change_state(ApproachState())