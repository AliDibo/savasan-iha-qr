#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import socket
import struct
import time
import sys
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

# Ayarlar burada bilerek satır içi yazıldı, böylece bu köprünün config.py'ye
# bağımlılığı olmaz ve tek başına çalıştırılabilir.
TOPIC_NAME = '/camera'
TCP_HOST = '127.0.0.1'
TCP_PORT = 5005
RECONNECT_INTERVAL = 2.0  # sunucu ayakta değilken ne sıklıkla yeniden denenecek

class StandaloneROSTCPSender(Node):
    def __init__(self):
        super().__init__('ros_to_tcp_bridge_standalone')
        self.bridge = CvBridge()

        self.client_socket = None
        self.is_connected = False
        self.last_connect_try = 0.0

        # Hemen abone ol; TCP tarafı ayağa kalkana kadar kareler atılır.
        self.subscription = self.create_subscription(
            Image,
            TOPIC_NAME,
            self._image_callback,
            1
        )

        self.get_logger().info("ROS 2 TCP sender started. Waiting for camera data...")

        # Bir ROS zamanlayıcısı (her 0.1 s) bağlantıyı kontrol eder ve gerekirse
        # yeniden bağlanır; böylece yeniden bağlanma ROS executor'ını asla bloklamaz.
        self.create_timer(0.1, self._check_connection)

    def _check_connection(self):
        """ROS'u bloklamadan arka planda TCP sunucusuna bağlanmayı dener."""
        if self.is_connected:
            return

        now = time.time()
        if now - self.last_connect_try < RECONNECT_INTERVAL:
            return

        self.last_connect_try = now
        try:
            if self.client_socket:
                self.client_socket.close()

            self.client_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.client_socket.settimeout(1.0)  # bağlanırken takılma

            self.get_logger().info(f"Connecting to TCP server -> {TCP_HOST}:{TCP_PORT}")
            self.client_socket.connect((TCP_HOST, TCP_PORT))

            self.client_socket.settimeout(None)  # bundan sonra bloklayan gönderimler
            self.is_connected = True
            self.get_logger().info("Connected to TCP server. Streaming frames.")
        except socket.error:
            self.get_logger().warn(f"TCP server not up. Retrying in {RECONNECT_INTERVAL} s...")
            self.is_connected = False

    def _image_callback(self, msg: Image):
        # TCP sunucusu hazır değilse kareyi kodlamak yerine at.
        if not self.is_connected or self.client_socket is None:
            return

        try:
            # ROS görüntüsü -> OpenCV matrisi
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

            # Burada ROI yok: tüm kare JPEG olarak kodlanıp gönderilir. Kırpma,
            # hedef alanın tanımlandığı yer olan algılama tarafında
            # yapılır.
            encoded, buffer = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if not encoded:
                return

            data = buffer.tobytes()
            size = len(data)

            # Kablo biçimi: [ 4 baytlık big-endian boyut ] + [ JPEG verisi ]
            self.client_socket.sendall(struct.pack(">L", size) + data)

        except (socket.error, BrokenPipeError) as se:
            self.get_logger().error(f"TCP connection dropped while sending: {se}. Will reconnect...")
            self.is_connected = False
        except Exception as e:
            self.get_logger().error(f"Frame processing error: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = StandaloneROSTCPSender()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down on user request...")
    finally:
        if node.client_socket:
            node.client_socket.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
