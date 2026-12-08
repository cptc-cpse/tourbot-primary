import logging
import time
from collections.abc import Iterable
from typing import NoReturn

import serial

from communication.mqtt_client import Client
from configuration import get_config_value
from communication.message import Message
from services.lidar.lidar_point import LidarPoint

logger = logging.getLogger(__name__)

PORT: str = get_config_value("lidar_port")
BAUD: int = 230400
PACKET_SIZE: int = 47  # 2-byte header + 45 bytes from the tutorial
PUBLISH_INTERVAL: float = get_config_value("lidar_publish_interval_s")
LIDAR_TOPIC: str = get_config_value("lidar_topic")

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
            LidarPoint(angle_degrees, distance_mm, intensity, timestamp)
        )

    return points


class ScanAccumulator:
    """Collect lidar points and emit a scan at each full rotation."""

    def __init__(self) -> None:
        self._points: list[LidarPoint] = []
        self._previous_angle: float | None = None
        self._started = False

    def add(self, points: Iterable[LidarPoint]) -> list[list[LidarPoint]]:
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


def stream_data() -> NoReturn:
    publisher = Client(qos=0, retain=False, process_id="lidar_data_collection")
    buffer = bytearray()
    scan_accumulator = ScanAccumulator()
    last_publish_time = 0.0
    crc_failure_count = 0
    publish_count = 0

    try:
        lidar = serial.Serial(PORT, BAUD, timeout=0.1)
    except serial.SerialException:
        logger.exception(
            "Unable to open LiDAR serial port %s at %d baud",
            PORT,
            BAUD,
        )
        raise

    with lidar:
        logger.info("Reading from %s; press Ctrl+C to stop.", PORT)
        while True:
            buffer.extend(lidar.read(256))

            while True:
                header = buffer.find(b"\x54\x2C")
                if header < 0:
                    # Keep a trailing 0x54 in case the header is split across reads.
                    buffer[:] = b"\x54" if buffer[-1:] == b"\x54" else b""
                    break

                del buffer[:header]
                if len(buffer) < PACKET_SIZE:
                    break

                packet = bytes(buffer[:PACKET_SIZE])
                if crc8(packet[:-1]) != packet[-1]:
                    # Shift by one byte and search again to regain alignment.
                    crc_failure_count += 1
                    if crc_failure_count == 1 or crc_failure_count % 100 == 0:
                        logger.warning(
                            "LiDAR CRC failures=%d; discarding packets and realigning",
                            crc_failure_count,
                        )
                    del buffer[0]
                    continue

                del buffer[:PACKET_SIZE]
                packet_timestamp = time.time()
                points = decode_packet(packet, packet_timestamp)
                for scan in scan_accumulator.add(points):
                    current_time = time.monotonic()
                    if current_time - last_publish_time < PUBLISH_INTERVAL:
                        continue
                    last_publish_time = current_time
                    message = Message(scan)
                    publisher.publish(LIDAR_TOPIC, message.to_json())
                    publish_count += 1
                    logger.debug(
                        "Published LiDAR scan with %d points; publish_count=%d",
                        len(scan),
                        publish_count,
                    )
