import logging
import sys
from pathlib import Path
from unittest.mock import MagicMock

import pytest

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from communication.message import Message
from services.lidar.lidar_point import LidarPoint
from services.mapping import mapping as mapping_state_module
from services.mapping.mapping import MappingService
from services.mapping.pose_sample import PoseSample


def make_oak_message(
    grid: list[list[int]] | None = None,
    timestamp: float = 1.0,
    map_width: int | None = None,
) -> Message:
    grid = [[100]] if grid is None else grid
    height = len(grid)
    width = len(grid[0]) if map_width is None else map_width
    return Message(
        {
            "map": grid,
            "map_origin": {"x": 0.0, "y": 0.0},
            "map_width": width,
            "map_height": height,
            "position": {"x": 0.1, "y": 0.1, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        },
        timestamp=timestamp,
    )


def test_publish_map_does_not_publish_without_map_bounds():
    state = MappingService()
    client = MagicMock()

    published = state.publish_map(client, "tourbot/maps")

    assert published is False
    client.publish.assert_not_called()


def test_publish_map_serializes_and_publishes_current_snapshot():
    state = MappingService()
    state.receive_oak(
        Message(
            {
                "map": [[100]],
                "map_origin": {"x": 0.0, "y": 0.0},
                "map_width": 1,
                "map_height": 1,
                "position": {"x": 0.1, "y": 0.1, "z": 0.0},
                "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
            },
            timestamp=1.0,
        )
    )
    client = MagicMock()

    published = state.publish_map(client, "tourbot/maps")

    assert published is True
    client.publish.assert_called_once()
    topic, serialized_message = client.publish.call_args.args
    assert topic == "tourbot/maps"
    assert Message.from_json(serialized_message).payload == state.get_map_snapshot()


def test_start_subscribes_to_sensor_topics_before_publishing(monkeypatch):
    state = MappingService()
    client = MagicMock()
    monkeypatch.setattr(
        mapping_state_module,
        "Client",
        MagicMock(return_value=client),
    )

    class StopLoop(Exception):
        pass

    def stop_after_first_iteration(_interval):
        raise StopLoop

    monkeypatch.setattr(
        mapping_state_module.time,
        "sleep",
        stop_after_first_iteration,
    )

    with pytest.raises(StopLoop):
        state.start()

    assert client.subscribe.call_count == 2
    lidar_topic, lidar_callback = client.subscribe.call_args_list[0].args
    oak_topic, oak_callback = client.subscribe.call_args_list[1].args
    assert lidar_topic == mapping_state_module.LIDAR_TOPIC
    assert oak_topic == mapping_state_module.OAK_TOPIC
    assert lidar_callback.__self__ is state
    assert oak_callback.__self__ is state


def test_receive_oak_updates_cells_pose_and_position_history():
    state = MappingService(map_resolution_m=0.05, testing_static_lidar=False)
    message = make_oak_message(
        grid=[[100, 80], [89, 0]],
        timestamp=2.0,
    )

    state.receive_oak(message)

    assert state._map_cells == {
        (0, 1): 0,
        (1, 1): 2,
        (1, 0): 2,
    }
    assert state._current_pose == PoseSample(2.0, 2.0, 2.0, 90.0)
    assert list(state._position_history) == [state._current_pose]
    assert state._map_bounds is not None


@pytest.mark.parametrize("payload", [None, {}, {"map": [[100]]}])
def test_receive_oak_ignores_payloads_missing_required_fields(payload, caplog):
    state = MappingService(map_resolution_m=0.05, testing_static_lidar=False)

    with caplog.at_level(logging.WARNING):
        state.receive_oak(Message(payload, timestamp=2.0))

    assert state._map_bounds is None
    assert state._current_pose is None
    assert "without required mapping data" in caplog.text


def test_receive_oak_ignores_map_with_inconsistent_dimensions(caplog):
    state = MappingService(map_resolution_m=0.05, testing_static_lidar=False)
    message = make_oak_message(grid=[[100]], map_width=2)

    with caplog.at_level(logging.WARNING):
        state.receive_oak(message)

    assert state._map_bounds is None
    assert state._current_pose is None
    assert "dimensions do not match" in caplog.text


@pytest.mark.parametrize("lidar_first", [True, False])
def test_receive_lidar_matches_scan_with_oak_pose(lidar_first):
    state = MappingService(map_resolution_m=0.05, testing_static_lidar=False)
    points = [LidarPoint(0.0, 1000, 15, 1.0)]
    lidar_message = Message(points, timestamp=1.0)
    oak_message = make_oak_message(timestamp=1.0)

    if lidar_first:
        state.receive_lidar(lidar_message)
        assert list(state._pending_lidar_scans) == [(1.0, points)]
        state.receive_oak(oak_message)
    else:
        state.receive_oak(oak_message)
        state.receive_lidar(lidar_message)

    assert not state._pending_lidar_scans
    assert state._map_cells[(22, 2)] == 2


def test_receive_lidar_drops_oldest_scan_when_pending_queue_is_full():
    state = MappingService(map_resolution_m=0.05, testing_static_lidar=False)
    pending_limit = state._pending_lidar_scans.maxlen
    assert pending_limit is not None

    for timestamp in range(pending_limit + 1):
        state.receive_lidar(Message([], timestamp=float(timestamp)))

    assert len(state._pending_lidar_scans) == pending_limit
    assert state._pending_lidar_scans[0][0] == 1.0
    assert state._pending_lidar_scans[-1][0] == float(pending_limit)


if __name__ == "__main__":
    raise SystemExit(pytest.main([str(Path(__file__).resolve()), "-v"]))
