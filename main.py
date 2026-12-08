import logging
import logging.handlers
import os
import logging.handlers
import os
import time
import threading
from collections.abc import Callable
from queue import Queue
from types import TracebackType
from typing import NoReturn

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

ServiceFailure = tuple[str, BaseException, TracebackType | None]


def run_service_thread(
    name: str,
    target: Callable[[], object],
    failures: Queue[ServiceFailure],
) -> threading.Thread:
    """Run a named service thread and log lifecycle and unexpected exits."""
    def run() -> None:
        logger.info("Service thread starting: %s", name)
        try:
            target()
        except BaseException as error:
            logger.exception("Service thread stopped unexpectedly: %s", name)
            failures.put((name, error, error.__traceback__))
        else:
            logger.info("Service thread stopped: %s", name)

    thread = threading.Thread(target=run, name=name, daemon=True)
    thread.start()
    return thread


def wait_for_service_failure(
    failures: Queue[ServiceFailure],
    plc: PLCMotorClient,
    client: Client,
) -> NoReturn:
    """Stop the robot and propagate a worker failure in the main thread."""
    noncritical_threads = get_config_value("noncritical_threads")
    while True:
        name, error, traceback = failures.get()
        if name in noncritical_threads:
            logger.error(
                "Noncritical service thread %s failed; application will continue: %s",
                name,
                error,
            )
            continue
        break

    logger.critical("Service thread %s failed; stopping the application", name)

    try:
        if not plc.stop():
            logger.error("Failed to stop PLC after service thread %s failed", name)
    except Exception:
        logger.exception("Error stopping PLC after service thread %s failed", name)

    try:
        client.close()
    except Exception:
        logger.exception("Error closing MQTT client after service thread %s failed", name)

    raise error.with_traceback(traceback)


def test_subscribe(message: Message) -> None:
    logger.info("Callback received: %s", message.payload)

def main():
    logger.info(
        "Starting Tourbot services; MQTT=%s:%s, PLC=%s:%s, LiDAR=%s",
        get_config_value("mqtt_broker"),
        get_config_value("mqtt_port"),
        get_config_value("plc_ip"),
        get_config_value("plc_port"),
        get_config_value("lidar_port"),
    )
    client = Client(qos=0, retain=False, process_id="main")
    hmi_interface = HMIInterface(client)
    hmi_interface.start()
    logger.info("HMI interface subscription started")

    plc = PLCMotorClient(host=get_config_value("plc_ip"), port=get_config_value("plc_port"))
    if not plc.connect():
        logger.warning("PLC is unavailable during startup; automatic reconnect is enabled")
    service_failures: Queue[ServiceFailure] = Queue()

    #client.subscribe(get_config_value("oak_topic"), test_subscribe)
    run_service_thread("oak-data", oak.stream_data, service_failures)

    #client.subscribe(get_config_value("lidar_topic"), test_subscribe)
    lidar_data_service = LidarDataService()
    run_service_thread("lidar-data", lidar_data_service.start, service_failures)

    #client.subscribe(get_config_value("map_topic"), test_subscribe)
    mapping_state = MappingService()
    run_service_thread("mapping", mapping_state.start, service_failures)

    navigation_service = NavigationService(hmi_interface, plc, client)
    run_service_thread("navigation", navigation_service.start, service_failures)
    logger.info("Tourbot service startup complete")
    wait_for_service_failure(service_failures, plc, client)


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