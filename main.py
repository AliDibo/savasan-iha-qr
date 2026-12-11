from __future__ import annotations

import multiprocessing as mp
import logging
import sys

from processes.ground_communication import CommunicationProcess
from processes.mission_controller import MissionController
from processes.perception import PerceptionProcess

from telemetry import TelemetryStore
from vehicle import Vehicle

from logger import setup_logger

import config

logger = logging.getLogger("MAIN")

def main() -> None:
    setup_logger(level=logging.INFO, log_to_file=False)
    logger.info("Starting QR Dive Mission System")

    # Süreçler arası paylaşılan kuyruklar
    comm_command_queue: mp.Queue = mp.Queue()   # GUI komutları → görev
    comm_status_queue: mp.Queue = mp.Queue()    # Görev durumu → GUI

    perception_command_queue: mp.Queue = mp.Queue() # Görev → QR tarayıcı
    perception_result_queue: mp.Queue = mp.Queue()  # QR tarayıcı → görev

    telemetry_store = TelemetryStore()
    vehicle = Vehicle(telemetry_store)

    # Süreç 1: İletişim (WebSocket)
    comm = CommunicationProcess(comm_command_queue, comm_status_queue)
    comm.start()
    logger.info("CommunicationProcess started (pid=%d)", comm.pid)

    # Süreç 2: QR Tarayıcı
    perception = PerceptionProcess(perception_command_queue, perception_result_queue, yolo_model_path="best.pt")
    perception.start()
    logger.info("QRScannerProcess started (pid=%d)", perception.pid)

    # Süreç 3: Görev
    mission = MissionController(vehicle, telemetry_store, comm_command_queue, comm_status_queue, perception_command_queue, perception_result_queue)
    mission.start()
    logger.info("MissionController started (pid=%d)", mission.pid)

    try:
        mission.join()
    except KeyboardInterrupt:
        logger.info("Keyboard interrupt — stopping all processes")
    finally:
        # DÜZELTME: bu eskiden `perception.put_nowait(...)` idi. Bir Process'in
        # put_nowait'i yoktur, bu yüzden finally bloğu hiçbir şeyi sonlandıramadan
        # AttributeError ile ölüyordu. Kapatma komutu komut kuyruğuna aittir.
        try:
            perception_command_queue.put_nowait({"cmd": "kill"})
        except Exception as e:
            logger.warning("Could not queue perception kill: %s", e)
        for proc in (mission, perception, comm):
            if proc.is_alive():
                proc.terminate()
                proc.join(timeout=3)
        logger.info("All processes stopped")
        sys.exit(0)

if __name__ == "__main__":
    main()