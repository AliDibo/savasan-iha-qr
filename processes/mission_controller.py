# mission_controller.py — FSM döngüsü, durum geçişleri ve emniyet yoklaması.

from __future__ import annotations

import multiprocessing as mp
import asyncio
import logging
import json
import time
from collections import deque

from logger import setup_logger

from safety import SafetyChecker

from states.abort_state import AbortState
from states.idle_state import IdleState
from states.base_state import BaseState

from utils.command_router import CommandRouter
from telemetry import TelemetryStore
from vehicle import Vehicle

import config

logger = logging.getLogger("MISSION")

class MissionController(mp.Process):
    """
    Görev akışını yöneten sonlu durum makinesini (FSM) çalıştıran bağımsız süreç.

    config.LOOP_HZ hızında çalışır. Her tikte:
      1. Telemetriyi topla
      2. Emniyet kontrollerini çalıştır (başarısızlıkta abort)
      3. Geçerli durumun .update()'ini çağır
    """

    def __init__(self, vehicle: Vehicle, telemetry: TelemetryStore, comm_command_queue: mp.Queue, comm_status_queue: mp.Queue, perception_command_queue: mp.Queue, perception_result_queue: mp.Queue) -> None:
        super().__init__(name="mission", daemon=True)
        self.perception_command_queue = perception_command_queue
        self.perception_result_queue = perception_result_queue
        self.comm_command_queue = comm_command_queue
        self.comm_status_queue = comm_status_queue
        self.telemetry = telemetry
        self.vehicle = vehicle

        self.target: dict | None = None  # simülasyon videosu için

        # --- Algılama sonuçları (perception_result_queue'dan doldurulur) ---
        # ⚠️ Bu kuyruk HİÇ OKUNMUYORDU. Yapıcıda saklanıyordu ve iş orada
        #    bitiyordu. İki sonucu vardı:
        #      1. QR verisi göreve hiç ulaşmıyordu -> dalış kamerayı göremiyordu,
        #         yani "QR'a dal" düpedüz mümkün değildi.
        #      2. mp.Queue SINIRSIZ BÜYÜR. Algılama ~30 FPS üretiyordu ve kimse
        #         tüketmiyordu; 15 dakikalık bir çalışmada RAM'de
        #         birikiyordu.
        #    Artık her tikte _drain_perception() ile tamamen boşaltılıyor.
        self.qr_result: dict | None = None    # son QR: data/box/in_av/t
        # GERÇEK okumaların (decoded=True) hepsi, sırayla. qr_result yalnızca EN
        # SON mesajı tutar ve takip mesajları onun üzerine yazar; bir tikte
        # gelen okumalar kaybolmasın diye çoklu okuma teyidi buradan sayılır.
        # Sınırlı: dalış birkaç saniye, 30 FPS -> 256 fazlasıyla yeter.
        self.qr_reads: deque = deque(maxlen=256)
        self.detections: dict | None = None   # son YOLO tespit paketi
        # QR hedef alan içinde okunduğu anda DiveState tarafından doldurulur.
        # Şartname (s.18), onaylı bir vuruşun dört koşulundan biri olarak
        # "kamikaze paketinin sunucuya gönderilmesini" sayar. Henüz bir sunucu
        # istemcisi yok; paket oluşturulup burada tutuluyor, böylece o köprü
        # kurulduğu gün hazır olacak.
        self.qr_dive_report: dict | None = None

        self._qr_seen: set = set()            # yalnızca yeni bir QR'ı bir kez loglamak için kullanılır

    # Sürecin giriş noktası
    def run(self) -> None:
        setup_logger(level=logging.INFO, log_to_file=False)
        try:
            asyncio.run(self._loop())
        except KeyboardInterrupt:
            pass

    # Async çekirdek
    async def _loop(self) -> None:
        self._router: CommandRouter  = CommandRouter()
        self._safety: SafetyChecker = SafetyChecker()
        self._state: BaseState = IdleState()
        self._running: bool = True

        tel_tasks: list[asyncio.Task] = []
        fsm_task: asyncio.Task | None = None

        try:
            # 1. Otopilota bağlan
            await self.vehicle.connect()
            await self.vehicle.wait_until_ready()

            # 2. Telemetri akışlarını başlat
            tel_tasks = self.vehicle.telemetry_tasks()
            logger.info("Telemetry streams started (%d tasks)", len(tel_tasks))

            # İlk telemetrinin dolması için kısa bekleme
            await asyncio.sleep(2.0)

            # 3. FSM'i çalıştır
            if config.AUTO_START:
                logger.info("AUTO_START enabled — launching mission controller")
                fsm_task = asyncio.create_task(self._run_fsm(), name="fsm")
                await fsm_task
            else:
                logger.info("AUTO_START disabled — waiting for manual trigger...")
                while True:
                    await asyncio.sleep(1.0)

        except KeyboardInterrupt:
            logger.info("Keyboard interrupt received — shutting down...")

        except Exception as e:
            logger.critical("Unhandled exception in mission: %s", e, exc_info=True)

        finally:
            logger.info("Cleaning up async tasks...")

            # FSM görevini iptal et
            if fsm_task is not None and not fsm_task.done():
                fsm_task.cancel()
                try:
                    await fsm_task
                except asyncio.CancelledError:
                    pass

            # Tüm telemetri görevlerini iptal et
            for task in tel_tasks:
                if not task.done():
                    task.cancel()

            # İptal sonuçlarını topla
            if tel_tasks:
                results = await asyncio.gather(*tel_tasks, return_exceptions=True)
                for task, result in zip(tel_tasks, results):
                    if isinstance(result, Exception) and not isinstance(result, asyncio.CancelledError):
                        logger.warning(
                            "Telemetry task %s raised on shutdown: %s",
                            task.get_name(), result,
                        )

            logger.info("Shutdown complete")

    async def _run_fsm(self) -> None:
        """İç FSM tik döngüsü — temiz şekilde iptal edilebilsin diye ayrıldı."""
        logger.info("Mission controller starting (%.0f Hz)", config.LOOP_HZ)
        await self._state.on_enter(self)

        dt = 1.0 / config.LOOP_HZ

        while self._running:
            await self._drain_commands()

            # Algılama kuyruğunu her tikte TAMAMEN boşalt. Bu satır olmazsa
            # kuyruk sınırsız büyür ve algılama sonuçları göreve hiç
            # ulaşmaz.
            self._drain_perception()

            tel = self.telemetry.get()

            # ⚠️ EMNİYET DENETLEYİCİSİ DEVRE DIŞI VE BU `if False:` TAŞIYICI
            #    BİR SATIR. Silerek "temizlemeye" kalkmayın.
            #
            #    safety.py üç şeyi kontrol eder: telemetri bayatlığı (>1 s),
            #    en düşük göreli irtifa (5 m) ve en yüksek yer hızı
            #    (80 m/s). İrtifa kontrolünün yerde olmak diye bir kavramı
            #    yok. Gerçek denetleyiciyle, taze telemetriyle
            #    ölçüldü:
            #        0.0 m  -> ABORT "Altitude too low: 0.0m < min 5.0m"
            #        2.0 m  -> ABORT
            #        5.1 m  -> pass
            #    Aşağıda yalnızca IDLE ve ABORT muaf; bu yüzden bunu yazıldığı
            #    gibi açmak görevi HER kalkışta abort eder.
            #
            #    Gerçekten açmak, irtifa kontrolüne "yerde" ve "kalkıp
            #    tırmanıyor" ne demek öğretmek anlamına gelir. Bu bir tasarım
            #    değişikliğidir, tek satırlık bir yorum kaldırma değil.
            #
            #    Temel sürümden miras kaldı. README'de "Known gaps" başlığı altında
            #    yazılı, böylece gizlenmek yerine açıkça belirtilmiş oluyor.
            # safety_result = self._safety.check(tel)

            #if not safety_result.ok:
            if False:
                if self._state.name not in ("IDLE", "ABORT"):
                    logger.warning(
                        "Safety check failed in %s: %s",
                        self._state.name, safety_result.reason,
                    )
                    await self._change_state(AbortState())
            else:
                # DÜZELTME: update() eskiden korumasız çağrılıyordu. Bir durumun
                # kendisinin yakalamadığı her istisna (ör. hold() ya da arm()'dan
                # VehicleCommandError) _run_fsm'i ve onunla birlikte tüm görev
                # sürecini bitiriyordu - havadaki uçağı komut gönderen kimse
                # olmadan bırakarak. Artık hata sınırlanıyor ve bir ABORT'a (RTL)
                # çevriliyor. CancelledError bir BaseException'dır ve yine
                # yayılır, yani kapanış etkilenmez.
                try:
                    await self._state.update(self)
                except Exception as e:
                    logger.critical(
                        "%s.update raised: %s", self._state.name, e,
                        exc_info=True,
                    )
                    if self._state.name == "ABORT":
                        # Zaten abort ediliyor - bunun üzerinde döngüye girme.
                        self._running = False
                    else:
                        await self._change_state(AbortState())

            await asyncio.sleep(dt)

        logger.info("Mission controller stopped")

    async def _drain_commands(self) -> None:
        """
        Comm kuyruğundaki bekleyen tüm JSON komutlarını tek tikte işler.

        Bloklamadan okur; kuyruk boşalınca durur. Kabul edilen komutlar
        _change_state() üzerinden bir FSM geçişini tetikler. Reddedilen komutlar
        loglanır ve durumu değiştirmez.

        Kuyruk bir geçişten sonra bile her zaman tamamen boşaltılır; böylece
        başka bir komutun arkasında sıraya girmiş bir emniyet abort'u da geçer.
        """
        while True:
            try:
                raw: str = self.comm_command_queue.get_nowait()
            except Exception:
                # Kuyruk boş - multiprocessing.Queue.Empty
                break

            try:
                parsed = json.loads(raw)
                msg_type = parsed.get("type")
            except json.JSONDecodeError:
                logger.warning("Invalid JSON in command queue: %s", raw)
                continue

            if msg_type == "target":
                self.target = parsed
                # logger.info("Target updated: %s", self.target)
                continue

            result = self._router.resolve(raw, self._state.name)

            if result.ok:
                await self._change_state(result.new_state)
            else:
                logger.warning("Command rejected: %s", result.reason)

    def _drain_perception(self) -> None:
        """
        perception_result_queue'yu tek tikte tamamen boşaltır.

        Kuyruk PerceptionProcess'ten gelir ve iki iş görür:
          1. Algılama sonuçlarını göreve iletmek (QR konumu, YOLO
             tespitleri)
          2. Kimse boşaltmadığı sürece SINIRSIZ BÜYÜMEK

        (2) gerçek bir sorundu: algılama ~30 FPS üretiyordu ve hiçbir şey
        onu okumuyordu.

        Yalnızca EN SON değer tutulur - eski algılama verisi kontrol için
        değersizdir ve bayat veriden komut üretmek tehlikelidir
        (bkz. dive_state._fresh_qr).
        """
        while True:
            try:
                msg = self.perception_result_queue.get_nowait()
            except Exception:
                break  # queue.Empty - geriye bir şey kalmadı

            if not isinstance(msg, dict):
                continue

            msg_type = msg.get("type")
            if msg_type == "qr":
                # Varış zamanını damgala, böylece tüketici bayatlığa kendisi
                # karar verebilir (algılama bir 't' göndermiyor).
                msg = dict(msg)
                # Karenin ALINDIĞI an varsa onu kullan: kuyrukta bekleme de
                # bayatlığa dahil olmalı. time.monotonic() süreçler arasında
                # aynı saattir.
                msg.setdefault("t", msg.get("frame_t") or time.monotonic())
                self.qr_result = msg
                if msg.get("decoded", True):
                    self.qr_reads.append(msg)
                data = msg.get("data")
                if data and data not in self._qr_seen:
                    self._qr_seen.add(data)
                    logger.info("QR read: %s (inside target area: %s)",
                                data, msg.get("in_av"))
            elif msg_type == "yolo":
                self.detections = msg

    # YAPILACAK
    def _push_status(self, payload: dict) -> None:
        """comm_status_queue'ya bloklamadan bir durum mesajı gönderir."""
        try:
            self.comm_status_queue.put_nowait(payload)
        except Exception:
            pass  # Kuyruk dolu - sessizce at

    async def _change_state(self, new_state: BaseState) -> None:
        """
        Geçerli durumdan new_state'e geçiş yapar.

        on_exit() / on_enter() kancalarını güvenli şekilde işler. on_enter()
        bir istisna fırlatırsa AbortState'e geri döner.
        """
        logger.info("State transition: %s -> %s", self._state.name, new_state.name)

        # Geçerli durumdan çık
        try:
            await self._state.on_exit(self)
        except Exception as e:
            logger.warning("%s.on_exit raised: %s", self._state.name, e)

        self._state = new_state

        # Yeni duruma gir — başarısızlıkta AbortState'e geri dön
        try:
            await self._state.on_enter(self)
        except Exception as e:
            logger.error(
                "%s.on_enter raised: %s — falling back to AbortState",
                new_state.name, e,
            )
            self._state = AbortState()
            await self._state.on_enter(self)
