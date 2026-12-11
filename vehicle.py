# vehicle.py — MAVSDK sarmalayıcısı. Tüm dron komutları bu modül üzerinden verilir.
# Durumlar mavsdk'yı ASLA doğrudan import etmemeli; yalnızca Vehicle metotlarıyla etkileşirler.

from __future__ import annotations

from typing import List
import asyncio
import logging

from mavsdk.offboard import Attitude
from mavsdk import System

from telemetry import TelemetryStore

import config

logger = logging.getLogger("VEHICLE")

class VehicleCommandError(Exception):
    """
    Bir MAVSDK komutu başarısız olduğunda fırlatılır.
    """

class Vehicle:
    """MAVSDK'yı saran üst seviye dron arayüzü."""

    def __init__(self, telemetry_store: TelemetryStore) -> None:
        self._telemetry_store = telemetry_store
        self._system = System(port=50051, sysid=1)
        self._offboard_active = False

    # Bağlantı
    async def connect(self) -> None:
        """Otopilota bağlanır ve bağlantının kurulmasını bekler."""
        logger.info("Connecting to %s …", config.SYSTEM_ADDRESS)
        await self._system.connect(system_address=config.SYSTEM_ADDRESS)
        
        async for state in self._system.core.connection_state():
            if state.is_connected:
                logger.info("Connected to autopilot")
                break

    async def wait_until_ready(self) -> None:
        """GPS ve home konumu sağlık kontrolleri geçene kadar bekler."""
        logger.info("Waiting for GPS fix and home position …")
        async for health in self._system.telemetry.health():
            if health.is_global_position_ok and health.is_home_position_ok:
                logger.info("Vehicle ready (GPS OK, home position set)")
                break

    # Telemetri görevleri
    def telemetry_tasks(self) -> List[asyncio.Task]:
        """
        TelemetryStore'u besleyen arka plan görevlerini başlatır.
        Çağıran kapanışta iptal edebilsin diye görev listesini döndürür.
        """
        return [
            asyncio.create_task(self._stream_position(), name="tel_position"),
            asyncio.create_task(self._stream_velocity(), name="tel_velocity"),
            asyncio.create_task(self._stream_heading(), name="tel_heading"),
            asyncio.create_task(self._stream_armed(), name="tel_armed"),
            asyncio.create_task(self._stream_flight_mode(), name="tel_flight_mode"),
            asyncio.create_task(self._stream_attitude(), name="tel_attitude"),
        ]

    async def _stream_position(self) -> None:
        logger.debug("Starting position stream")
        try:
            async for pos in self._system.telemetry.position():
                self._telemetry_store.update_position(
                    latitude_deg=pos.latitude_deg,
                    longitude_deg=pos.longitude_deg,
                    abs_alt_m=pos.absolute_altitude_m,
                    rel_alt_m=pos.relative_altitude_m,
                )
        except Exception as e:
            logger.error("Position stream failed: %s — restarting", e)
            await asyncio.sleep(1.0)
            asyncio.create_task(self._stream_position(), name="tel_position_restart")

    async def _stream_velocity(self) -> None:
        logger.debug("Starting velocity stream")
        try:
            async for vel in self._system.telemetry.velocity_ned():
                self._telemetry_store.update_velocity(
                    vel_north=vel.north_m_s,
                    vel_east=vel.east_m_s,
                    vel_down=vel.down_m_s,
                )
        except Exception as e:
            logger.error("Velocity stream failed: %s — restarting", e)
            await asyncio.sleep(1.0)
            asyncio.create_task(self._stream_velocity(), name="tel_velocity_restart")

    async def _stream_heading(self) -> None:
        logger.debug("Starting heading stream")
        try:
            async for heading in self._system.telemetry.heading():
                self._telemetry_store.update_heading(heading.heading_deg)
        except Exception as e:
            logger.error("Heading stream failed: %s — restarting", e)
            await asyncio.sleep(1.0)
            asyncio.create_task(self._stream_heading(), name="tel_heading_restart")

    async def _stream_armed(self) -> None:
        logger.debug("Starting armed stream")
        try:
            async for armed in self._system.telemetry.armed():
                self._telemetry_store.update_armed(armed)
        except Exception as e:
            logger.error("Armed stream failed: %s — restarting", e)
            await asyncio.sleep(1.0)
            asyncio.create_task(self._stream_armed(), name="tel_armed_restart")

    async def _stream_flight_mode(self) -> None:
        logger.debug("Starting flight mode stream")
        try:
            async for mode in self._system.telemetry.flight_mode():
                self._telemetry_store.update_flight_mode(str(mode))
        except Exception as e:
            logger.error("Flight mode stream failed: %s — restarting", e)
            await asyncio.sleep(1.0)
            asyncio.create_task(
                self._stream_flight_mode(), name="tel_flight_mode_restart"
            )

    async def _stream_attitude(self) -> None:
        logger.debug("Starting attitude stream")
    
        try:
            async for euler in self._system.telemetry.attitude_euler():
                self._telemetry_store.update_attitude(
                    roll_deg=euler.roll_deg,
                    pitch_deg=euler.pitch_deg,
                    heading_deg=euler.yaw_deg,
                )
    
        except Exception as e:
            logger.error("Attitude stream failed: %s — restarting", e)
            await asyncio.sleep(1.0)
            asyncio.create_task(
                self._stream_attitude(),
                name="tel_attitude_restart",
            )

    # Komutlar
    async def goto_location(self, lat: float, lon: float, abs_alt_m: float, yaw_deg: float = 0.0) -> None:
        """Otopilota bir coğrafi konuma uçma komutu verir."""
        logger.info(
            "goto_location(%.6f, %.6f, alt=%.1fm, yaw=%.1f°)",
            lat, lon, abs_alt_m, yaw_deg,
        )
        try:
            await self._system.action.goto_location(lat, lon, abs_alt_m, yaw_deg)
            self._offboard_active = False   # offboard'dan çıkıldı, bkz. set_attitude
            logger.info("goto_location command accepted")
        except Exception as e:
            logger.error("goto_location failed: %s", e)
            raise VehicleCommandError(f"goto_location failed: {e}") from e

    def field_elevation_m(self) -> float:
        """
        Kalkış sahasının deniz seviyesinden yüksekliği, metre cinsinden.

        MAVSDK'nın `position`'ı hem mutlak (AMSL) hem göreli irtifayı bildirir;
        ikisi arasındaki fark home noktasının AMSL yüksekliğidir.
        """
        tel = self._telemetry_store.get()
        return tel.abs_alt_m - tel.rel_alt_m

    async def goto_location_rel(self, lat: float, lon: float, rel_alt_m: float,
                                yaw_deg: float = 0.0) -> None:
        """
        goto_location, ama GÖRELİ bir irtifa alarak.

        ⚠️ NEDEN VAR: MAVSDK'nın `action.goto_location()`'ı **MUTLAK (AMSL)**
           bir irtifa bekler. Bu projedeki diğer tüm irtifalar GÖRELİdir:
           TAKEOFF_ALTITUDE_M (MAVSDK'nın takeoff'u zaten göreli alır),
           DIVE_MIN_ENTRY_ALTITUDE_M, DIVE_PULL_UP_ALTITUDE_M ve tüm emniyet
           kontrolleri `tel.rel_alt_m` ile çalışır. Şartname de göreli konuşur
           (s.18: "piste göre en az 100 m").

           İkisini karıştırmak SESSİZCE ve ölümcül şekilde başarısız olur:
           yaklaşma 100 m AMSL komut ederken dalış izni rel_alt >= eşik'i test
           eder. Deniz seviyesinde OLMAYAN her sahada rel_alt kalıcı olarak daha
           düşük kalır ve dalış ASLA tetiklenmez.

           ⚠️ SİMÜLASYONDA HEMEN ISIRIR: PX4 SITL varsayılan dünyası
           **488 m AMSL**'deki Zürih'tir. Dönüşüm olmadan "100 m AMSL"ye uçmak,
           yerin 388 m ALTINDA bir noktaya komut vermek demektir.

           Kural: MAVSDK sınırında dönüştür, config'i göreli tut.
        """
        tel = self._telemetry_store.get()
        if tel.last_update_time == 0.0:
            raise VehicleCommandError(
                "goto_location_rel: no telemetry yet, so the field elevation "
                "is unknown - a relative altitude cannot be converted to absolute"
            )

        elevation = self.field_elevation_m()
        abs_alt_m = elevation + rel_alt_m
        logger.info(
            "goto_location_rel: rel=%.1fm + field=%.1fm AMSL -> absolute=%.1fm",
            rel_alt_m, elevation, abs_alt_m,
        )
        await self.goto_location(lat, lon, abs_alt_m, yaw_deg)

    # DÜZELTME: `_offboard_active` eskiden bir kez ayarlanıp hiç temizlenmiyordu.
    #    Otopilotu offboard'dan ÇIKARAN her işlem (goto, hold, RTL, takeoff)
    #    bayrağı True bırakıyordu, böylece sonraki set_attitude()
    #    offboard.start()'ı atlıyordu: set-point'ler onları yok sayan bir moda
    #    gönderiliyordu. Pratikte İLK dalış çalışıyor, aynı uçuştaki İKİNCİ
    #    dalış (PULL_UP -> HOLD -> ALIGN -> APPROACH -> DIVE) ise sessizce
    #    düz ve yatay uçuyordu. Artık bu işlemlerin her biri bayrağı temizliyor,
    #    böylece sonraki duruş komutu offboard'u yeniden başlatıyor.
    #    Kapsanmayan: bu sürecin DIŞINDAN yapılan mod değişikliği (RC
    #    anahtarı, yer istasyonu) - bunun için uçuş modu telemetrisi gerekir.
    async def set_attitude(self, roll_deg: float, pitch_deg: float, yaw_rate_deg_s: float, thrust: float) -> None:
        try:
            attitude = Attitude(roll_deg, pitch_deg, yaw_rate_deg_s, thrust)
            await self._system.offboard.set_attitude(attitude)

            if not self._offboard_active:
                await self._ensure_offboard_started()

        except Exception as e:
            logger.error("set_attitude failed: %s", e)
            raise VehicleCommandError(f"set_attitude failed: {e}") from e

    async def _ensure_offboard_started(self) -> None:
        """Offboard modunu başlatır; yalnızca 'zaten aktif' hatalarını tolere eder."""
        try:
            await self._system.offboard.start()
            self._offboard_active = True
            logger.info("Offboard mode started successfully.")
        except Exception as e:
            err_str = str(e).lower()
            if "already" in err_str or "command 176" in err_str:
                # Dron zaten offboard'da — sorun yok
                self._offboard_active = True
                logger.debug("Offboard already active, suppressing: %s", e)
            else:
                # Gerçek hata — bayrağı AYARLAMA, sonraki tikte yeniden denenecek
                logger.warning("Offboard start failed (will retry): %s", e)
                raise VehicleCommandError(f"Offboard start failed: {e}") from e

    async def arm(self) -> None:
        """Aracı arm eder."""
        logger.info("Sending arm command")
        try:
            await self._system.action.arm()
            logger.info("Arm command accepted")
        except Exception as e:
            logger.error("Arm command failed: %s", e)
            raise VehicleCommandError(f"Arm failed: {e}") from e

    async def takeoff(self, alt_m: float) -> None:
        """Verilen göreli irtifaya kalkış komutu verir."""
        logger.info("Commanding takeoff to %.1f m", alt_m)
        try:
            await self._system.action.set_takeoff_altitude(alt_m)
            await self._system.action.takeoff()
            self._offboard_active = False   # offboard'dan çıkıldı, bkz. set_attitude
            logger.info("Takeoff command accepted")
        except Exception as e:
            logger.error("Takeoff command failed: %s", e)
            raise VehicleCommandError(f"Takeoff failed: {e}") from e

    async def rtl(self) -> None:
        """Kalkış noktasına dönüş (RTL) komutu verir."""
        logger.info("Commanding RTL")
        try:
            await self._system.action.return_to_launch()
            self._offboard_active = False   # offboard'dan çıkıldı, bkz. set_attitude
            logger.info("RTL command accepted")
        except Exception as e:
            logger.error("RTL command failed: %s", e)
            raise VehicleCommandError(f"RTL failed: {e}") from e

    async def hold(self) -> None:
        """HOLD/LOITER modu komutu verir."""
        logger.info("Commanding HOLD")
        try:
            await self._system.action.hold()
            self._offboard_active = False   # offboard'dan çıkıldı, bkz. set_attitude
            logger.info("HOLD command accepted")
        except Exception as e:
            logger.error("HOLD command failed: %s", e)
            raise VehicleCommandError(f"HOLD failed: {e}") from e
