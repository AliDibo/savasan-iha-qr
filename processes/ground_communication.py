from __future__ import annotations

import multiprocessing as mp
import logging
import asyncio
import json

from websockets.server import WebSocketServerProtocol
import websockets

from logger import setup_logger

import config

logger = logging.getLogger("COMM")

class CommunicationProcess(mp.Process):
    """
    Bir WebSocket sunucusu barındıran bağımsız süreç.

    GUI'ye JSON mesajı göndermek için status_queue'ya bir dict koyun.
    GUI'den gelen komutları command_queue üzerinden alın.
    """

    def __init__(self, command_queue: mp.Queue, status_queue: mp.Queue, host: str = config.WS_HOST, port: int = config.WS_PORT) -> None:
        super().__init__(name="comm", daemon=True)
        self.command_queue = command_queue
        self.status_queue = status_queue
        self.host = host
        self.port = port

    # Sürecin giriş noktası
    def run(self) -> None:
        setup_logger(level=logging.INFO, log_to_file=False)
        try:
            asyncio.run(self._serve())
        except KeyboardInterrupt:
            pass        

    # Async çekirdek
    async def _serve(self) -> None:
        self._clients: set[WebSocketServerProtocol] = set()

        async with websockets.serve(self._handle_client, self.host, self.port):
            logger.info("WebSocket server listening on ws://%s:%d", self.host, self.port)
            await asyncio.gather(
                self._broadcast_loop(),
            )

    async def _handle_client(self, ws: WebSocketServerProtocol) -> None:
        """Tek bir GUI istemci bağlantısını yönetir."""
        self._clients.add(ws)
        logger.info("GUI connected (%d client(s))", len(self._clients))
        try:
            async for raw in ws:
                try:
                    # msg = json.loads(raw)
                    # logger.info("Received from GUI: %s", raw)
                    self.command_queue.put_nowait(raw)
                except json.JSONDecodeError:
                    logger.warning("Non-JSON message from GUI: %r", raw)
        except websockets.ConnectionClosed:
            pass
        finally:
            self._clients.discard(ws)
            logger.info("GUI disconnected (%d client(s) remaining)", len(self._clients))

    async def _broadcast_loop(self) -> None:
        """status_queue'yu yoklar ve yeni mesajları bağlı tüm istemcilere yayınlar."""
        loop = asyncio.get_running_loop()
        while True:
            # Bloklamayan yoklama — kuyruk boşken her 50 ms'de kontrolü bırakır
            try:
                msg = await loop.run_in_executor(None, self._poll_status)
            except Exception as e:
                logger.warning("status_queue read error: %s", e)
                await asyncio.sleep(0.05)
                continue

            if msg is None:
                await asyncio.sleep(0.05)
                continue

            if self._clients:
                payload = json.dumps(msg)
                await asyncio.gather(
                    *[self._send_safe(c, payload) for c in list(self._clients)],
                    return_exceptions=True,
                )

    def _poll_status(self) -> dict | None:
        """Bloklayan çağrı (thread executor'da çalışır) — kuyruk boşsa None döndürür."""
        try:
            return self.status_queue.get(timeout=0.05)
        except Exception:
            return None

    @staticmethod
    async def _send_safe(ws: WebSocketServerProtocol, payload: str) -> None:
        try:
            await ws.send(payload)
        except websockets.ConnectionClosed:
            pass
