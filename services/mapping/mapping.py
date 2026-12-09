import logging
import math
import time
from collections import deque
from threading import RLock
from typing import Any, NoReturn

from communication.mqtt_client import Client
from communication.message import Message
from configuration import get_config_value
from services.lidar.lidar_point import LidarPoint
from services.mapping.matched_lidar_scan import MatchedLidarScan
from services.mapping.mapping_utils import (
    bresenham_cells,
    cell_index,
    classify_oak_cell,
    interpolate_from_samples,
    quaternion_to_map_heading_deg,
    tourbot_edge_cells,
    tourbot_footprint_cells,
)
from services.mapping.pose_sample import PoseSample

LIDAR_TOPIC: str = get_config_value("lidar_topic")
OAK_TOPIC: str = get_config_value("oak_topic")
MAP_TOPIC: str = get_config_value("map_topic")
PUBLISH_INTERVAL: float = get_config_value("map_publish_interval_s")
logger = logging.getLogger(__name__)

# Constants for the Tourbot's approximate physical dimensions in meters
TOURBOT_BASE_WIDTH_M = 0.5
TOURBOT_BASE_LENGTH_M = 0.6
TOURBOT_BODY_LENGTH_M = 0.3 # Should be the distance between OAK cameras

class MappingService:
    """Own the occupancy map and match incoming LiDAR scans to pose history."""

    def __init__(
        self,
        map_resolution_m: float = get_config_value("map_resolution_m"),
        testing_static_lidar: bool = get_config_value("testing_static_lidar"),
        pose_history_limit = get_config_value("map_position_history_length"),
        pending_lidar_limit = get_config_value("map_pending_lidar_limit"),
    ) -> None:
        self.map_resolution_m = map_resolution_m
        self.testing_static_lidar = testing_static_lidar
        self._base_width_cells = round(TOURBOT_BASE_WIDTH_M / self.map_resolution_m)
        self._base_length_cells = round(TOURBOT_BASE_LENGTH_M / self.map_resolution_m)
        self._map_cells: dict[tuple[int, int], int] = {}
        self._cell_timestamps: dict[tuple[int, int], float] = {}
        self._map_bounds: tuple[int, int, int, int] | None = None
        self._current_pose: PoseSample | None = None
        self._static_lidar_pose: PoseSample | None = None
        self._position_history: deque[PoseSample] = deque(maxlen=pose_history_limit)
        self._pending_lidar_scans: deque[tuple[float, list[LidarPoint]]] = deque(maxlen=pending_lidar_limit)
        self._lock = RLock()

    def start(self) -> NoReturn:
        """Subscribe to sensor topics and continuously publish map snapshots."""
        logger.info("Starting mapping service; publish_interval=%.3fs", PUBLISH_INTERVAL)
        client = Client(qos=0, retain=False, process_id="mapping_service")
        client.subscribe(LIDAR_TOPIC, self.receive_lidar)
        client.subscribe(OAK_TOPIC, self.receive_oak)
        publish_count = 0

        while True:
            if self.publish_map(client, MAP_TOPIC):
                publish_count += 1
                if publish_count == 1 or publish_count % 100 == 0:
                    logger.debug(
                        "Published map snapshot; publish_count=%d",
                        publish_count,
                    )
            time.sleep(PUBLISH_INTERVAL)

    def receive_lidar(self, message: Message) -> None:
        if not isinstance(message.payload, list):
            logger.warning(
                "Ignoring LiDAR scan at %.6f: expected a list of points",
                message.timestamp,
            )
            return

        points: list[LidarPoint] = []
        invalid_points = 0
        for point in message.payload:
            if isinstance(point, LidarPoint):
                points.append(point)
            elif isinstance(point, dict):
                try:
                    points.append(
                        LidarPoint(
                            angle_deg=point["angle_deg"],
                            distance_mm=point["distance_mm"],
                            intensity=point["intensity"],
                            timestamp=point.get("timestamp", message.timestamp),
                        )
                    )
                except (KeyError, TypeError):
                    logger.debug(
                        "Ignoring malformed LiDAR point in scan at %.6f: %s",
                        message.timestamp,
                        point,
                    )
                    invalid_points += 1
            else:
                logger.debug(
                    "Ignoring LiDAR point of unexpected type %s in scan at %.6f",
                    type(point).__name__,
                    message.timestamp,
                )
                invalid_points += 1

        if invalid_points:
            logger.warning(
                "Ignoring %d malformed points in LiDAR scan at %.6f",
                invalid_points,
                message.timestamp,
            )

        with self._lock:
            self._pending_lidar_scans.append((message.timestamp, points))
            self._match_pending_lidar_scans()

    def receive_oak(self, message: Message) -> None:
        payload = message.payload
        try:
            oak_map = payload["map"]
            map_origin = payload["map_origin"]
            map_width = payload["map_width"]
            map_height = payload["map_height"]
            position = payload["position"]
            orientation = payload["orientation"]
        except (KeyError, TypeError):
            logger.warning("Received OAK message without required mapping data")
            return

        grid_x = position["x"] / self.map_resolution_m
        grid_y = position["y"] / self.map_resolution_m
        heading_degrees = quaternion_to_map_heading_deg(orientation)
        try:
            origin_x = round(map_origin["x"] / self.map_resolution_m)
            origin_y = round(map_origin["y"] / self.map_resolution_m)
            if (
                not isinstance(map_width, int)
                or not isinstance(map_height, int)
                or map_width <= 0
                or map_height <= 0
                or len(oak_map) != map_height
                or any(len(row) != map_width for row in oak_map)
            ):
                raise ValueError("OAK map dimensions do not match its grid")
        except (KeyError, TypeError, ValueError) as error:
            logger.warning("Ignoring invalid OAK map dimensions or origin: %s", error)
            return

        with self._lock:
            self._include_bounds(
                origin_x,
                origin_y,
                origin_x + map_width - 1,
                origin_y + map_height - 1,
            )
            for y, row in enumerate(oak_map):
                for x, value in enumerate(row):
                    cell_value = classify_oak_cell(value)
                    if cell_value is None:
                        continue
                    # The OAK publisher flips the RTAB-Map image vertically;
                    # its row 0 therefore represents the highest world Y.
                    self._update_cell(
                        (origin_x + x, origin_y + map_height - 1 - y),
                        cell_value,
                        message.timestamp,
                    )

            self._current_pose = PoseSample(
                timestamp=message.timestamp,
                x=grid_x,
                y=grid_y,
                heading_degrees=heading_degrees,
            )
            if self.testing_static_lidar and self._static_lidar_pose is None:
                self._static_lidar_pose = self._current_pose
                logger.info(
                    "Locked static LiDAR pose at x=%.3f, y=%.3f, heading=%.1f°",
                    self._static_lidar_pose.x,
                    self._static_lidar_pose.y,
                    self._static_lidar_pose.heading_degrees,
                )
            footprint_cells = tourbot_footprint_cells(
                grid_x,
                grid_y,
                heading_degrees,
                self._base_width_cells,
                self._base_length_cells,
            )
            if footprint_cells:
                self._include_bounds(
                    min(cell[0] for cell in footprint_cells),
                    min(cell[1] for cell in footprint_cells),
                    max(cell[0] for cell in footprint_cells),
                    max(cell[1] for cell in footprint_cells),
                )
            self._record_pose(
                self._current_pose
            )

    def interpolate_position_at(self, timestamp: float) -> PoseSample | None:
        with self._lock:
            samples = tuple(self._position_history)
            timestamps = [sample.timestamp for sample in samples]
            return interpolate_from_samples(timestamp, samples, timestamps)

    def get_map_snapshot(self) -> dict[str, Any] | None:
        with self._lock:
            if self._map_bounds is None:
                return None

            min_x, min_y, max_x, max_y = self._map_bounds
            width = max_x - min_x + 1
            height = max_y - min_y + 1
            grid = [[-1 for _ in range(width)] for _ in range(height)]

            for (world_x, world_y), value in self._map_cells.items():
                grid_y = max_y - world_y
                grid_x = world_x - min_x
                grid[grid_y][grid_x] = value

            pose: dict[str, int | float] | None = None
            robot_edge_cells: list[dict[str, int]] | None = None
            robot_forward_edge_cells: list[dict[str, int]] | None = None
            if self._current_pose is not None:
                pose = {
                    "x": math.floor(self._current_pose.x) - min_x,
                    "y": max_y - math.floor(self._current_pose.y),
                    "orientation": self._current_pose.heading_degrees,
                }
                robot_cells = tourbot_footprint_cells(
                    self._current_pose.x,
                    self._current_pose.y,
                    self._current_pose.heading_degrees,
                    self._base_width_cells,
                    self._base_length_cells,
                )
                for world_x, world_y in robot_cells:
                    grid[max_y - world_y][world_x - min_x] = 1
                edge_cells, forward_edge_cells = tourbot_edge_cells(
                    robot_cells,
                    self._current_pose.x,
                    self._current_pose.y,
                    self._current_pose.heading_degrees,
                    self._base_width_cells,
                    self._base_length_cells,
                )
                robot_edge_cells = [
                    {
                        "x": x - min_x,
                        "y": max_y - y,
                    }
                    for x, y in sorted(edge_cells)
                ]
                robot_forward_edge_cells = [
                    {
                        "x": x - min_x,
                        "y": max_y - y,
                    }
                    for x, y in sorted(forward_edge_cells)
                ]

            return {
                "map": grid,
                "map_origin": {
                    "x": min_x * self.map_resolution_m,
                    "y": min_y * self.map_resolution_m,
                },
                "pose": pose,
                "tourbot_edge": robot_edge_cells,
                "tourbot_forward_edge": robot_forward_edge_cells,
            }

    def publish_map(self, client: Client, topic: str) -> bool:
        """Publish the current map snapshot when map bounds are available."""
        payload = self.get_map_snapshot()
        if payload is None:
            return False

        client.publish(topic, Message(payload).to_json())
        return True

    def _record_pose(self, sample: PoseSample) -> None:
        if (
            self._position_history
            and sample.timestamp < self._position_history[-1].timestamp
        ):
            logger.warning(
                "Ignoring out-of-order pose at %.6f; latest pose is %.6f",
                sample.timestamp,
                self._position_history[-1].timestamp,
            )
            return
        if (
            self._position_history
            and sample.timestamp == self._position_history[-1].timestamp
        ):
            self._position_history[-1] = sample
        else:
            self._position_history.append(sample)
        self._match_pending_lidar_scans()

    def _match_pending_lidar_scans(self) -> None:
        while self._pending_lidar_scans and self._position_history:
            scan_timestamp, scan_points = self._pending_lidar_scans[0]
            if self.testing_static_lidar and self._static_lidar_pose is not None:
                position = PoseSample(
                    timestamp=scan_timestamp,
                    x=self._static_lidar_pose.x,
                    y=self._static_lidar_pose.y,
                    heading_degrees=self._static_lidar_pose.heading_degrees,
                )
            else:
                if scan_timestamp < self._position_history[0].timestamp:
                    self._pending_lidar_scans.popleft()
                    logger.warning(
                        "Dropping LiDAR scan at %.6f: it predates retained pose history",
                        scan_timestamp,
                    )
                    continue

                position = self.interpolate_position_at(scan_timestamp)
                if position is None:
                    if scan_timestamp > self._position_history[-1].timestamp:
                        return
                    self._pending_lidar_scans.popleft()
                    logger.warning(
                        "Dropping LiDAR scan at %.6f: no bracketing poses are available",
                        scan_timestamp,
                    )
                    continue

                if self.testing_static_lidar:
                    self._static_lidar_pose = position

            matched_scan = MatchedLidarScan(
                timestamp=scan_timestamp,
                points=scan_points,
                position=position,
            )
            self._integrate_lidar_scan(matched_scan)
            self._pending_lidar_scans.popleft()

    def _integrate_lidar_scan(self, scan: MatchedLidarScan) -> None:
        invalid_points = 0
        unmatched_points = 0
        pose_samples = tuple(self._position_history)
        pose_timestamps = [sample.timestamp for sample in pose_samples]
        interpolated_poses: dict[float, PoseSample | None] = {}
        for point in scan.points:
            angle_degrees = point.angle_deg
            distance_mm = point.distance_mm
            point_timestamp = point.timestamp
            if (
                isinstance(angle_degrees, bool)
                or not isinstance(angle_degrees, (int, float))
                or isinstance(distance_mm, bool)
                or not isinstance(distance_mm, (int, float))
                or isinstance(point_timestamp, bool)
                or not isinstance(point_timestamp, (int, float))
                or not math.isfinite(angle_degrees)
                or not math.isfinite(distance_mm)
                or not math.isfinite(point_timestamp)
                or distance_mm <= 0
            ):
                invalid_points += 1
                continue

            point_pose = scan.position
            if not self.testing_static_lidar:
                if point_timestamp not in interpolated_poses:
                    interpolated_poses[point_timestamp] = interpolate_from_samples(
                        point_timestamp,
                        pose_samples,
                        pose_timestamps,
                    )
                matched_pose = interpolated_poses[point_timestamp]
                if matched_pose is None:
                    unmatched_points += 1
                    continue
                point_pose = matched_pose

            # LiDAR zero degrees is assumed to point along the robot's forward axis.
            angle = math.radians(
                (point_pose.heading_degrees + angle_degrees) % 360.0
            )
            distance_cells = distance_mm / 1000.0 / self.map_resolution_m
            start = (math.floor(point_pose.x), math.floor(point_pose.y))
            endpoint = (
                cell_index(
                    point_pose.x + distance_cells * math.sin(angle)
                ),
                cell_index(
                    point_pose.y + distance_cells * math.cos(angle)
                ),
            )
            ray = bresenham_cells(start, endpoint)
            for cell in ray[:-1]:
                self._update_cell(cell, 0, point_timestamp)
                self._include_cell(cell)
            self._update_cell(endpoint, 2, point_timestamp)
            self._include_cell(endpoint)

        if invalid_points:
            logger.warning(
                "Ignored %d invalid points in LiDAR scan at %.6f",
                invalid_points,
                scan.timestamp,
            )
        if unmatched_points:
            logger.warning(
                "Ignored %d LiDAR points without a pose at their acquisition time in scan at %.6f",
                unmatched_points,
                scan.timestamp,
            )

    def _update_cell(
        self,
        cell: tuple[int, int],
        value: int,
        timestamp: float,
    ) -> None:
        previous_timestamp = self._cell_timestamps.get(cell)
        if previous_timestamp is not None:
            if timestamp < previous_timestamp:
                return
            if (
                timestamp == previous_timestamp
                and self._map_cells.get(cell) == 2
                and value == 0
            ):
                return

        self._map_cells[cell] = value
        self._cell_timestamps[cell] = timestamp

    def _include_cell(self, cell: tuple[int, int]) -> None:
        self._include_bounds(cell[0], cell[1], cell[0], cell[1])

    def _include_bounds(
        self,
        min_x: int,
        min_y: int,
        max_x: int,
        max_y: int,
    ) -> None:
        if self._map_bounds is None:
            self._map_bounds = (min_x, min_y, max_x, max_y)
            return

        old_min_x, old_min_y, old_max_x, old_max_y = self._map_bounds
        self._map_bounds = (
            min(old_min_x, min_x),
            min(old_min_y, min_y),
            max(old_max_x, max_x),
            max(old_max_y, max_y),
        )
