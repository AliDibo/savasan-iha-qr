from __future__ import annotations

import asyncio
import logging

from mavsdk import System

logger = logging.getLogger("TARGET")

MAVSDK_PORT = "udp://:14542"


async def target_stream(out_queue: asyncio.Queue, hz: float = 20.0) -> None:
    """
    Her tikte out_queue'ya bir dict koyar:

        {
            "type": "target",
            "lat":  float,   # derece
            "lon":  float,   # derece
            "alt":  float,   # metre (AMSL)
            "vx":   float,   # m/s (kuzey)
            "vy":   float,   # m/s (doğu)
            "vz":   float,   # m/s (aşağı)
            "roll":  float,  # derece
            "pitch": float,  # derece
            "yaw":   float,  # derece
        }

    Kopan bağlantıda ya da eksik veride loglar ve yeniden dener.
    Dışarıdan iptal asyncio.CancelledError olarak gelir.
    """
    dt = 1.0 / hz

    while True:
        drone = System(port=50052, sysid=2)
        try:
            logger.info("Connecting to target drone on %s ...", MAVSDK_PORT)
            await drone.connect(system_address=MAVSDK_PORT)

            # Bağlantının onaylanmasını bekle.
            async for state in drone.core.connection_state():
                if state.is_connected:
                    logger.info("Target drone connected.")
                    break

            await _stream_loop(drone, out_queue, dt)

        except asyncio.CancelledError:
            logger.info("target_stream cancelled.")
            raise

        except Exception as e:
            logger.warning("target_stream error: %s — retrying in 3s", e)
            await asyncio.sleep(3.0)


async def _stream_loop(
    drone: System,
    out_queue: asyncio.Queue,
    dt: float,
) -> None:
    """Bağlı drondan telemetriyi sabit bir hızda yoklar."""

    # Her akış kendi async üretecidir; küçük bir tutucu her birinden
    # en son değeri saklar.
    pos   = _Holder()
    vel   = _Holder()
    euler = _Holder()

    # Akış görevlerini arka planda başlat.
    tasks = [
        asyncio.create_task(_pos_stream(drone, pos),   name="t_pos"),
        asyncio.create_task(_vel_stream(drone, vel),   name="t_vel"),
        asyncio.create_task(_att_stream(drone, euler), name="t_att"),
    ]

    try:
        while True:
            await asyncio.sleep(dt)

            # Her akış bir şey üretene kadar bu tiki atla.
            if not (pos.value and vel.value and euler.value):
                continue

            payload = {
                "type": "target",
                "lat":   pos.value.latitude_deg,
                "lon":   pos.value.longitude_deg,
                "alt":   pos.value.absolute_altitude_m,
                "vx":    vel.value.north_m_s,
                "vy":    vel.value.east_m_s,
                "vz":    vel.value.down_m_s,
                "roll":  euler.value.roll_deg,
                "pitch": euler.value.pitch_deg,
                "yaw":   euler.value.yaw_deg,
            }

            # Kuyruk doluysa en eski kaydı at ve yenisini koy - bayat hedef
            # konumları değersizdir.
            if out_queue.full():
                try:
                    out_queue.get_nowait()
                except asyncio.QueueEmpty:
                    pass

            await out_queue.put(payload)

    finally:
        for t in tasks:
            t.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)


# -- Telemetri akışı yardımcıları --------------------------------------------

class _Holder:
    """En son telemetri değerini tutan minimal kap."""
    __slots__ = ("value",)
    def __init__(self) -> None:
        self.value = None


async def _pos_stream(drone: System, holder: _Holder) -> None:
    async for pos in drone.telemetry.position():
        holder.value = pos


async def _vel_stream(drone: System, holder: _Holder) -> None:
    async for vel in drone.telemetry.velocity_ned():
        holder.value = vel


async def _att_stream(drone: System, holder: _Holder) -> None:
    async for att in drone.telemetry.attitude_euler():
        holder.value = att