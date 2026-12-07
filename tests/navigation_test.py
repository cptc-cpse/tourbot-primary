import math
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from communication.message import Message
from services.navigation import navigation as navigation_module
from services.navigation.navigation import NavigationService


@pytest.fixture
def navigation():
    hmi = SimpleNamespace(
        latest_command=None,
        publish_response=MagicMock(),
    )
    plc = SimpleNamespace(
        send_command=MagicMock(return_value=True),
        stop=MagicMock(return_value=True),
    )
    mqtt = SimpleNamespace(subscribe=MagicMock())

    service = NavigationService(hmi, plc, mqtt)
    return service, hmi, plc, mqtt


def test_constructor_subscribes_to_configured_map_topic(navigation):
    _service, _hmi, _plc, mqtt = navigation

    mqtt.subscribe.assert_called_once()
    topic, callback = mqtt.subscribe.call_args.args
    assert topic == "tourbot/v1/maps/snapshot"
    assert callable(callback)


@pytest.mark.parametrize("payload", [None, "not a map", [], {"map": []}, {"map": "bad"}])
def test_map_callback_ignores_invalid_payloads(navigation, payload):
    service, _hmi, _plc, _mqtt = navigation

    service._on_map_message(Message(payload))

    assert service.get_latest_map() is None


def test_map_callback_stores_latest_valid_map(navigation):
    service, _hmi, _plc, _mqtt = navigation
    payload = {
        "map": [[0]],
        "pose": {"orientation": 0},
        "tourbot_forward_edge": [{"x": 0, "y": 0}],
    }

    service._on_map_message(Message(payload))

    assert service.get_latest_map() is payload


@pytest.mark.parametrize(
    ("heading", "obstacle_x", "obstacle_y"),
    [
        (0, 5, 4),
        (90, 6, 5),
        (180, 5, 6),
        (270, 4, 5),
    ],
)
def test_detect_obstacle_checks_forward_cells(
    navigation, monkeypatch, heading, obstacle_x, obstacle_y
):
    service, _hmi, _plc, _mqtt = navigation
    monkeypatch.setattr(
        navigation_module,
        "get_config_value",
        lambda key: 0.5 if key == "obstacle_detection_range_m"
        else 0.05 if key == "map_resolution_m"
        else pytest.fail(f"Unexpected config key: {key}"),
    )

    grid = [[0 for _ in range(11)] for _ in range(11)]
    grid[obstacle_y][obstacle_x] = 2
    service._latest_map = {
        "map": grid,
        "pose": {"orientation": heading},
        "tourbot_forward_edge": [{"x": 5, "y": 5}],
    }

    assert service.detect_obstacle() is True


def test_detect_obstacle_returns_false_for_clear_map(navigation, monkeypatch):
    service, _hmi, _plc, _mqtt = navigation
    monkeypatch.setattr(
        navigation_module,
        "get_config_value",
        lambda key: 0.5 if key == "obstacle_detection_range_m"
        else 0.05 if key == "map_resolution_m"
        else pytest.fail(f"Unexpected config key: {key}"),
    )
    service._latest_map = {
        "map": [[0 for _ in range(11)] for _ in range(11)],
        "pose": {"orientation": 0},
        "tourbot_forward_edge": [{"x": 5, "y": 5}],
    }

    assert service.detect_obstacle() is False


@pytest.mark.parametrize(
    "latest_map",
    [
        None,
        {"map": [], "pose": {"orientation": 0}, "tourbot_forward_edge": [{"x": 0, "y": 0}]},
        {"map": [[0]], "pose": None, "tourbot_forward_edge": [{"x": 0, "y": 0}]},
        {"map": [[0]], "pose": {"orientation": math.nan}, "tourbot_forward_edge": [{"x": 0, "y": 0}]},
        {"map": [[0]], "pose": {"orientation": 0}, "tourbot_forward_edge": "bad"},
    ],
)
def test_detect_obstacle_safely_handles_missing_or_invalid_map(navigation, latest_map):
    service, _hmi, _plc, _mqtt = navigation
    service._latest_map = latest_map

    assert service.detect_obstacle() is False


def test_take_control_sends_command_and_enters_manual_mode(navigation):
    service, hmi, plc, _mqtt = navigation
    hmi.latest_command = "TAKE_CONTROL"

    service.update_navigation_state("TAKE_CONTROL")

    plc.send_command.assert_called_once_with("TAKE_CONTROL")
    assert service.navigation_state == "manual"


def test_failed_take_control_keeps_navigation_idle(navigation):
    service, hmi, plc, _mqtt = navigation
    hmi.latest_command = "TAKE_CONTROL"
    plc.send_command.return_value = False

    service.update_navigation_state("TAKE_CONTROL")

    assert service.navigation_state == "idle"


def test_release_control_stops_and_enters_idle(navigation):
    service, hmi, plc, _mqtt = navigation
    hmi.latest_command = "RELEASE_CONTROL"
    service.navigation_state = "manual"

    service.update_navigation_state("RELEASE_CONTROL")

    plc.stop.assert_called_once_with()
    assert service.navigation_state == "idle"
    assert service.last_sent_command == "STOP"


def test_start_autonomous_requires_idle_state(navigation):
    service, hmi, _plc, _mqtt = navigation
    hmi.latest_command = "START_AUTONOMOUS"

    service.update_navigation_state("START_AUTONOMOUS")

    assert service.navigation_state == "autonomous"

    service.navigation_state = "manual"
    service.update_navigation_state("START_AUTONOMOUS")

    hmi.publish_response.assert_called_once_with(
        "Tourbot needs to be idle to enter autonomous mode"
    )


def test_end_autonomous_stops_and_enters_idle(navigation):
    service, hmi, plc, _mqtt = navigation
    hmi.latest_command = "END_AUTONOMOUS"
    service.navigation_state = "autonomous"

    service.update_navigation_state("END_AUTONOMOUS")

    plc.stop.assert_called_once_with()
    assert service.navigation_state == "idle"


def test_process_hmi_input_ignores_duplicate_command(navigation, monkeypatch):
    service, hmi, _plc, _mqtt = navigation
    hmi.latest_command = "FORWARD"
    service.last_sent_command = "FORWARD"
    navigate = MagicMock()
    monkeypatch.setattr(service, "navigate", navigate)

    service.process_hmi_input()

    navigate.assert_not_called()


@pytest.mark.parametrize(
    "command",
    ["TAKE_CONTROL", "RELEASE_CONTROL", "START_AUTONOMOUS", "END_AUTONOMOUS"],
)
def test_process_hmi_input_updates_navigation_state_commands(navigation, command):
    service, hmi, _plc, _mqtt = navigation
    hmi.latest_command = command
    service.last_sent_command = None

    update_state = MagicMock()
    service.update_navigation_state = update_state

    service.process_hmi_input()

    update_state.assert_called_once_with(command)


def test_process_hmi_input_navigates_for_drive_command(navigation, monkeypatch):
    service, hmi, _plc, _mqtt = navigation
    hmi.latest_command = "FORWARD"
    navigate = MagicMock()
    monkeypatch.setattr(service, "navigate", navigate)

    service.process_hmi_input()

    navigate.assert_called_once_with()


def test_manual_navigation_sends_new_command_once(navigation):
    service, hmi, plc, _mqtt = navigation
    hmi.latest_command = "FORWARD"
    service.obstacle_detected = False

    service.manual_navigation()
    service.manual_navigation()

    plc.send_command.assert_called_once_with("FORWARD")
    assert service.last_sent_command == "FORWARD"


def test_manual_navigation_does_not_move_when_obstacle_detected(navigation):
    service, hmi, plc, _mqtt = navigation
    hmi.latest_command = "FORWARD"
    service.obstacle_detected = True

    service.manual_navigation()

    plc.send_command.assert_not_called()
    assert service.last_sent_command is None


def test_autonomous_navigation_starts_then_stops_at_obstacle(navigation, monkeypatch):
    service, _hmi, plc, _mqtt = navigation
    monkeypatch.setattr(navigation_module.time, "sleep", lambda _seconds: None)
    detect_obstacle = MagicMock(side_effect=[True])
    monkeypatch.setattr(service, "detect_obstacle", detect_obstacle)

    service.autonomous_navigation()

    plc.send_command.assert_called_once_with("START")
    plc.stop.assert_called_once_with()
    detect_obstacle.assert_called_once_with()


if __name__ == "__main__":
    raise SystemExit(pytest.main([str(Path(__file__).resolve()), "-v"]))