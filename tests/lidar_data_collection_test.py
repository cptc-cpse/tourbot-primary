import sys
from pathlib import Path
from unittest.mock import MagicMock

import pytest

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from communication.message import Message
from services.lidar import lidar_data_collection as lidar_module
from services.lidar.lidar_data_collection import LidarDataService
from services.lidar.lidar_point import LidarPoint


def make_packet(start_angle: int = 1000, end_angle: int = 2100) -> bytes:
    packet = bytearray(lidar_module.PACKET_SIZE)
    packet[:2] = b"\x54\x2C"
    packet[4:6] = start_angle.to_bytes(2, "little")
    for index in range(12):
        offset = 6 + 3 * index
        packet[offset:offset + 2] = (1000 + index).to_bytes(2, "little")
        packet[offset + 2] = index
    packet[42:44] = end_angle.to_bytes(2, "little")
    packet[-1] = lidar_module.crc8(packet[:-1])
    return bytes(packet)


def test_process_bytes_buffers_partial_packet_and_decodes_points(monkeypatch):
    service = LidarDataService()
    publish_scans = MagicMock()
    service._publish_completed_scans = publish_scans
    monkeypatch.setattr(lidar_module.time, "time", lambda: 123.5)
    packet = make_packet()

    service.process_bytes(packet[:20])

    assert service._buffer == packet[:20]
    assert service._points == []

    service.process_bytes(packet[20:])

    assert len(service._points) == 12
    assert service._points[0].angle_deg == 10
    assert service._points[-1].angle_deg == 21
    assert service._points[0].distance_mm == 1000
    assert service._points[0].timestamp == 123.5
    assert service._buffer == b""
    publish_scans.assert_called_once_with([])


def test_decode_packet_supplies_timestamp_when_omitted(monkeypatch):
    monkeypatch.setattr(lidar_module.time, "time", lambda: 123.5)

    points = lidar_module.decode_packet(make_packet())

    assert len(points) == 12
    assert all(point.timestamp == 123.5 for point in points)


def test_process_bytes_skips_bad_crc_and_recovers_packet_alignment():
    service = LidarDataService()
    service._publish_completed_scans = MagicMock()
    invalid_packet = bytearray(make_packet())
    invalid_packet[-1] ^= 0x01

    service.process_bytes(bytes(invalid_packet) + make_packet())

    assert service._crc_failure_count >= 1
    assert len(service._points) == 12
    service._publish_completed_scans.assert_called_once_with([])


def test_scan_accumulation_emits_points_at_rotation_boundary():
    service = LidarDataService()

    initial_scans = service._add_points(
        [LidarPoint(angle, 100, 1, 1.0) for angle in (350, 355, 0, 5)]
    )
    completed_scans = service._add_points(
        [LidarPoint(angle, 100, 1, 2.0) for angle in (10, 355, 0)]
    )

    assert initial_scans == []
    assert [[point.angle_deg for point in scan] for scan in completed_scans] == [
        [0, 5, 10, 355]
    ]


def test_publish_completed_scans_serializes_lidar_points(monkeypatch):
    service = LidarDataService(topic="test/lidar")
    service.mqtt_client = MagicMock()
    monkeypatch.setattr(lidar_module.time, "monotonic", lambda: 1.0)
    point = LidarPoint(1.5, 250, 12, 123.5)

    service._publish_completed_scans([[point]])

    service.mqtt_client.publish.assert_called_once()
    topic, payload = service.mqtt_client.publish.call_args.args
    assert topic == "test/lidar"
    assert Message.from_json(payload).payload == [
        {
            "angle_deg": 1.5,
            "distance_mm": 250,
            "intensity": 12,
            "timestamp": 123.5,
        }
    ]

def test_start_logs_and_reraises_serial_open_error(monkeypatch, caplog):
    monkeypatch.setattr(lidar_module, "Client", MagicMock())
    monkeypatch.setattr(
        lidar_module.serial,
        "Serial",
        MagicMock(side_effect=lidar_module.serial.SerialException("port unavailable")),
    )

    with caplog.at_level("ERROR"):
        with pytest.raises(lidar_module.serial.SerialException, match="port unavailable"):
            LidarDataService(port="COM_TEST", baud=230400).start()

    assert "Unable to open LiDAR serial port COM_TEST at 230400 baud" in caplog.text


if __name__ == "__main__":
    raise SystemExit(pytest.main([str(Path(__file__).resolve()), "-v"]))
