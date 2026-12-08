import logging
import logging.handlers
import os
import time
import threading

from communication.mqtt_client import Client
from configuration import get_config_value
from communication.message import Message
import services.oak.oak_data_collection as oak
from services.lidar.lidar_data_collection import LidarDataService
from services.hmi.hmi_interface import HMIInterface
from services.mapping.mapping import MappingService
from services.navigation.navigation import NavigationService
from services.plc.plc_motor_client import PLCMotorClient

logger = logging.getLogger(__name__)


def run_service_thread(name: str, target) -> threading.Thread:
    """Run a named service thread and log lifecycle and unexpected exits."""
    def run() -> None:
        logger.info("Service thread starting: %s", name)
        try:
            target()
        except Exception:
            logger.exception("Service thread stopped unexpectedly: %s", name)
            raise
        else:
            logger.info("Service thread stopped: %s", name)

    thread = threading.Thread(target=run, name=name)
    thread.start()
    return thread


def test_subscribe(message: Message) -> None:
    logger.info("Callback received: %s", message.payload)

def main():
    logger.info(
        "Starting Tourbot services; MQTT=%s:%s, PLC=%s:%s, LiDAR=%s",
        get_config_value("mqtt_broker"),
        get_config_value("mqtt_port"),
        "192.168.0.2",
        5005,
        get_config_value("lidar_port"),
    )
    client = Client(qos=0, retain=False, process_id="main")
    hmi_interface = HMIInterface(client)
    hmi_interface.start()
    logger.info("HMI interface subscription started")

    plc = PLCMotorClient(host="192.168.0.2", port=5005)
    if not plc.connect():
        logger.warning("PLC is unavailable during startup; automatic reconnect is enabled")

    #client.subscribe(get_config_value("oak_topic"), test_subscribe)
    run_service_thread("oak-data", oak.stream_data)

    #client.subscribe(get_config_value("lidar_topic"), test_subscribe)
    lidar_data_service = LidarDataService()
    run_service_thread("lidar-data", lidar_data_service.start)

    #client.subscribe(get_config_value("map_topic"), test_subscribe)
    mapping_state = MappingService()
    run_service_thread("mapping", mapping_state.start)

    navigation_service = NavigationService(hmi_interface, plc, client)
    run_service_thread("navigation", navigation_service.start)
    logger.info("Tourbot service startup complete")


if __name__ == "__main__":
    log_level = get_config_value("logging_level")
    log_path = get_config_value("logging_filepath")
    log_directory = os.path.dirname(os.path.abspath(log_path))
    os.makedirs(log_directory, exist_ok=True)

    formatter = logging.Formatter(
        "%(asctime)s [%(levelname)s] %(process)d:%(threadName)s %(name)s: %(message)s",
        datefmt="%m-%d-%Y %H:%M:%S",
    )
    root_logger = logging.getLogger()
    root_logger.setLevel(log_level)

    file_handler = logging.handlers.RotatingFileHandler(
        log_path,
        maxBytes=5 * 1024 * 1024,
        backupCount=5,
        encoding="utf-8",
    )
    file_handler.setFormatter(formatter)
    console_handler = logging.StreamHandler()
    console_handler.setFormatter(formatter)
    root_logger.addHandler(file_handler)
    root_logger.addHandler(console_handler)

    logger.info("Logging initialized at level %s; file=%s", log_level, log_path)
    main()