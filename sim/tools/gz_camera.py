#!/usr/bin/env python3
"""Gazebo kamerasını ROS'a uğramadan algı sürecine gönderir (yalnızca simülasyon).

    /usr/bin/python3 -s sim/tools/gz_camera.py

ros_camera.py'nin yerine geçer; kablo biçimi birebir aynı:
    TCP 127.0.0.1:5005, her kare [4 bayt big-endian boyut] + [JPEG, kalite 80]
yani processes/perception.py tarafında hiçbir şey değişmez.

NEDEN (2026-11-24, bu makinede ölçüldü, tam simülasyon CPU modunda):
    gz /camera (kaynak)                         17.9 kare/sn
    ROS /camera (parameter_bridge + DDS sonrası)  7.7 kare/sn
    bu betik, gz'den doğrudan                    20.5 kare/sn
1920x1080 bir kare 6.2 MB; ros_gz_bridge'in kopyası + ROS 2 Humble'ın
varsayılan DDS'i (Fast DDS) bu boyutta karelerin yarısından fazlasını
düşürüyordu. Algı penceresindeki ~8-9 FPS buradan geliyordu.

Sistem Python'uyla (-s: ~/.local hariç) çalıştırılır, venv'le DEĞİL: gz'nin
Python mesajları eski protoc ile üretilmiş ve protobuf <= 3.20 istiyor; venv'de
mavsdk'nin çektiği yeni protobuf var ("Descriptors cannot be created directly").

Tasarım: gz geri çağrısı yalnızca en son kareyi bir yuvaya koyar; ayrı bir iş
parçacığı onu JPEG'e çevirip gönderir. Algı yetişemezse kuyruk birikmez,
eski kareler atılır (ros_camera.py'deki derinlik-1 aboneliğin karşılığı).
"""
import socket
import struct
import sys
import threading
import time

import cv2
import numpy as np
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node

TOPIC_NAME = "/camera"
TCP_HOST = "127.0.0.1"
TCP_PORT = 5005
RECONNECT_INTERVAL = 2.0
JPEG_QUALITY = 80

# gz.msgs.PixelFormatType
RGB_INT8, BGR_INT8 = 3, 8


def log(msg):
    print("[gz_camera] " + msg, flush=True)


class LatestFrame:
    """Tek yuvalı kare kutusu: yazan eskisinin üstüne yazar, okuyan bekler."""

    def __init__(self):
        self._cv = threading.Condition()
        self._msg = None
        self.dropped = 0

    def put(self, msg):
        with self._cv:
            if self._msg is not None:
                self.dropped += 1
            self._msg = msg
            self._cv.notify()

    def take(self, timeout):
        with self._cv:
            if self._msg is None:
                self._cv.wait(timeout)
            msg, self._msg = self._msg, None
            return msg


def to_bgr(msg):
    row = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    img = row[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
    if msg.pixel_format_type == RGB_INT8:
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    if msg.pixel_format_type == BGR_INT8:
        return img
    raise ValueError("desteklenmeyen piksel biçimi: %d" % msg.pixel_format_type)


def connect():
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.settimeout(1.0)
    s.connect((TCP_HOST, TCP_PORT))
    s.settimeout(None)
    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    return s


def main():
    box = LatestFrame()
    node = Node()
    if not node.subscribe(Image, TOPIC_NAME, box.put):
        log("HATA: %s konusuna abone olunamadı" % TOPIC_NAME)
        return 1
    log("gz %s dinleniyor (ROS yok)" % TOPIC_NAME)

    sock, last_try, sent, t_stat = None, 0.0, 0, time.time()
    warned_fmt = False
    while True:
        if sock is None:
            now = time.time()
            if now - last_try < RECONNECT_INTERVAL:
                time.sleep(0.1)
                continue
            last_try = now
            try:
                log("Connecting to TCP server -> %s:%d" % (TCP_HOST, TCP_PORT))
                sock = connect()
                log("Connected to TCP server. Streaming frames.")
            except OSError:
                log("TCP server not up. Retrying in %.0f s..." % RECONNECT_INTERVAL)
                sock = None
                continue

        msg = box.take(timeout=1.0)
        if msg is None:
            continue
        try:
            frame = to_bgr(msg)
        except ValueError as e:
            if not warned_fmt:
                log("HATA: %s" % e)
                warned_fmt = True
            continue
        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        if not ok:
            continue
        data = buf.tobytes()
        try:
            sock.sendall(struct.pack(">L", len(data)) + data)
            sent += 1
        except OSError as e:
            log("TCP bağlantısı koptu: %s. Yeniden bağlanılacak..." % e)
            sock.close()
            sock = None

        if time.time() - t_stat >= 30:
            dt = time.time() - t_stat
            log("son %.0f sn: %.1f kare/sn gönderildi, %d kare atlandı (algı yetişemedi)"
                % (dt, sent / dt, box.dropped))
            sent, box.dropped, t_stat = 0, 0, time.time()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        pass
