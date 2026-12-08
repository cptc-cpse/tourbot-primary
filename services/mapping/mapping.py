import time
import logging

from communication.message import Message
from communication.mqtt_client import Client
from configuration import get_config_value
from services.mapping.mapping_state import MappingState

LIDAR_TOPIC: str = get_config_value("lidar_topic")
OAK_TOPIC: str = get_config_value("oak_topic")
MAP_TOPIC: str = get_config_value("map_topic")
PUBLISH_INTERVAL: float = get_config_value("map_publish_interval_s")
logger = logging.getLogger(__name__)

def maintain_map() -> None:
    """Maintain a map by subscribing to LIDAR and OAK topics and publishing snapshots."""
    logger.info("Starting mapping service; publish_interval=%.3fs", PUBLISH_INTERVAL)
    client = Client(qos=0, retain=False, process_id="mapping_service")
    state = MappingState()

    client.subscribe(LIDAR_TOPIC, state.receive_lidar)
    client.subscribe(OAK_TOPIC, state.receive_oak)
    publish_count = 0

    while True:
        payload = state.get_map_snapshot()
        if payload is not None:
            client.publish(MAP_TOPIC, Message(payload).to_json())
            publish_count += 1
            if publish_count == 1 or publish_count % 100 == 0:
                logger.debug(
                    "Published map snapshot; publish_count=%d",
                    publish_count,
                )
        time.sleep(PUBLISH_INTERVAL)
