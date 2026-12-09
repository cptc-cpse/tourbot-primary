import sys
from pathlib import Path
from unittest.mock import MagicMock

import pytest

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from communication.message import Message
from services.hmi import hmi_interface
from services.hmi.hmi_interface import HMIInterface


@pytest.fixture
def hmi(monkeypatch):
    topics = {
        "hmi_command_topic": "test/command",
        "hmi_response_topic": "test/response",
    }

    def get_config_value(key):
        return topics[key]

    monkeypatch.setattr(hmi_interface, "get_config_value", get_config_value)
    client = MagicMock()
    return HMIInterface(client), client


def test_start_subscribes_to_command_topic_with_receive_callback(hmi):
    interface, client = hmi

    interface.start()

    client.subscribe.assert_called_once_with("test/command", interface.receive_command)


def test_process_command_strips_surrounding_whitespace():
    assert HMIInterface.process_command("  FORWARD \n") == "FORWARD"


@pytest.mark.parametrize("command", [None, "", " \t\n", 12, [], {}])
def test_process_command_returns_invalid_command_response(command):
    assert HMIInterface.process_command(command) == " Empty or invalid command"


def test_publish_response_uses_response_topic(hmi):
    interface, client = hmi

    interface.publish_response("FORWARD")

    client.publish.assert_called_once_with("test/response", "FORWARD")


def test_receive_command_publishes_trimmed_response_and_updates_latest_command(hmi):
    interface, client = hmi

    interface.receive_command(Message("  FORWARD  "))

    client.publish.assert_called_once_with("test/response", "FORWARD")
    assert interface.latest_command == "FORWARD"


def test_receive_invalid_command_publishes_acknowledgement_and_updates_latest(hmi):
    interface, client = hmi

    interface.receive_command(Message("   "))

    client.publish.assert_called_once_with(
        "test/response", " Empty or invalid command"
    )
    assert interface.latest_command == " Empty or invalid command"


if __name__ == "__main__":
    raise SystemExit(pytest.main([str(Path(__file__).resolve()), "-v"]))
