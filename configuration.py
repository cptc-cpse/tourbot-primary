import logging
import os
from typing import Any

logger = logging.getLogger(__name__)

DEFAULT_CONFIG = {
    "mqtt_broker": "localhost",
    "mqtt_port": 1883,
    "mqtt_username": "",
    "mqtt_password": "",
    "lidar_port": os.environ.get(
        "LIDAR_PORT",
        "COM3" if os.name == "nt" else "/dev/ttyUSB0",
    ),
    "plc_ip": "192.168.0.2",
    "plc_port": 5005,
    "oak_camera_fps": 60,
    "oak_image_width": 640,
    "oak_image_height": 400,
    "oak_imu_frequency": 200,
    "lidar_publish_interval_s": .1,
    "oak_publish_interval_s": .1,
    "map_publish_interval_s": .1,
    "map_resolution_m": 0.05,
    "map_position_history_length": 100,
    "map_pending_lidar_limit": 32,
    "obstacle_detection_range_m": ".5",
    "lidar_topic": "tourbot/v1/sensors/lidar/scan",
    "oak_topic": "tourbot/v1/sensors/oak/scan",
    "map_topic": "tourbot/v1/maps/snapshot",
    "hmi_command_topic": "tourbot/dashboard/manualControl",
    "hmi_response_topic": "tourbot/dashboard/pcResponse",
    "logging_level": "INFO",
    "logging_filepath": "logs/tourbot.log",
    "noncritical_threads": [
        "lidar-data",
    ],
    "testing_static_lidar": False
}


def get_config_value(key: str) -> Any:
    """Retrieve a configuration value with a fallback to the default."""
    try:
        return DEFAULT_CONFIG[key]
    except KeyError as error:
        logger.error("Configuration key not found: %s", key)
        raise ValueError(f"Configuration key not found: {key}") from error
