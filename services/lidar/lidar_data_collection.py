import logging
import time
from dataclasses import asdict
from typing import NoReturn

import serial

from communication.mqtt_client import Client
from configuration import get_config_value
from communication.message import Message
from services.lidar.lidar_point import LidarPoint

logger = logging.getLogger(__name__)

PACKET_SIZE: int = 47  # 2-byte header + 45 bytes from the tutorial

def crc8(data: bytes) -> int:
    # Polynomial and initialization match the tutorial's CRC table.
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x4D) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def decode_packet(packet: bytes, timestamp: float | None = None) -> list[LidarPoint]:
    point_timestamp = time.time() if timestamp is None else timestamp
    start_angle = int.from_bytes(packet[4:6], "little")
    end_angle = int.from_bytes(packet[42:44], "little")
    step = ((end_angle - start_angle) % 36000) // 11

    points = []
    for i in range(12):
        offset = 6 + 3 * i
        distance_mm = int.from_bytes(packet[offset:offset + 2], "little")
        intensity = packet[offset + 2]
        angle_degrees = ((start_angle + step * i) % 36000) / 100
        points.append(
            LidarPoint(angle_degrees, distance_mm, intensity, point_timestamp)
        )

    return points


class LidarDataService:
    """Read LiDAR packets, assemble full scans, and publish them over MQTT."""

    def __init__(
        self,
        port: str = get_config_value("lidar_port"),
        baud: int = 230400,
        publish_interval: float = get_config_value("lidar_publish_interval_s"),
        topic: str = get_config_value("lidar_topic"),
    ) -> None:
        self.port = port
        self.baud = baud
        self.publish_interval = publish_interval
        self.topic = topic
        self._buffer = bytearray()
        self._points: list[LidarPoint] = []
        self._previous_angle: float | None = None
        self._started = False
        self._last_publish_time = 0.0
        self._crc_failure_count = 0
        self._publish_count = 0
        self.mqtt_client: Client | None = None

    def start(self) -> NoReturn:
        self.mqtt_client = Client(
            qos=0,
            retain=False,
            process_id="lidar_data_collection",
        )

        try:
            lidar = serial.Serial(self.port, self.baud, timeout=0.1)
        except serial.SerialException:
            logger.exception(
                "Unable to open LiDAR serial port %s at %d baud",
                self.port,
                self.baud,
            )
            raise

        with lidar:
            logger.info("Reading from %s; press Ctrl+C to stop.", self.port)
            while True:
                self.process_bytes(lidar.read(256))

    def process_bytes(self, data: bytes) -> None:
        """Buffer serial bytes, decode valid packets, and publish completed scans."""
        self._buffer.extend(data)

        while True:
            header = self._buffer.find(b"\x54\x2C")
            if header < 0:
                # Keep a trailing 0x54 in case the header is split across reads.
                self._buffer[:] = b"\x54" if self._buffer[-1:] == b"\x54" else b""
                return

            del self._buffer[:header]
            if len(self._buffer) < PACKET_SIZE:
                return

            packet = bytes(self._buffer[:PACKET_SIZE])
            if crc8(packet[:-1]) != packet[-1]:
                self._crc_failure_count += 1
                if self._crc_failure_count == 1 or self._crc_failure_count % 100 == 0:
                    logger.warning(
                        "LiDAR CRC failures=%d; discarding packets and realigning",
                        self._crc_failure_count,
                    )
                del self._buffer[0]
                continue

            del self._buffer[:PACKET_SIZE]
            packet_timestamp = time.time()
            points = decode_packet(packet, packet_timestamp)
            self._publish_completed_scans(self._add_points(points))

    def _add_points(self, points: list[LidarPoint]) -> list[list[LidarPoint]]:
        completed_scans = []
        for point in points:
            if (
                self._previous_angle is not None
                and point.angle_deg < self._previous_angle
            ):
                if self._started:
                    completed_scans.append(self._points)
                self._started = True
                self._points = []

            self._points.append(point)
            self._previous_angle = point.angle_deg

        return completed_scans

    def _publish_completed_scans(self, scans: list[list[LidarPoint]]) -> None:
        if not scans:
            return
        if self.mqtt_client is None:
            raise RuntimeError("LiDAR service must be running before publishing scans")

        for scan in scans:
            current_time = time.monotonic()
            if current_time - self._last_publish_time < self.publish_interval:
                continue
            self._last_publish_time = current_time
            message = Message([asdict(point) for point in scan])
            self.mqtt_client.publish(self.topic, message.to_json())
            self._publish_count += 1
            logger.debug(
                "Published LiDAR scan with %d points; publish_count=%d",
                len(scan),
                self._publish_count,
            )
