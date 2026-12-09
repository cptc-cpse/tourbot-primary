import logging
import math
from bisect import bisect_right

from services.mapping.pose_sample import PoseSample

logger = logging.getLogger(__name__)


def classify_oak_cell(value: int) -> int | None:
    # RTAB-Map's 8-bit map image uses 89 for unknown, darker for occupied,
    # and brighter for free cells.
    if value == 89 or value == -1:
        return None
    return 2 if value < 89 else 0


def cell_index(coordinate: float) -> int:
    return math.floor(coordinate + 1e-9)


def interpolate_from_samples(
    timestamp: float,
    samples: tuple[PoseSample, ...],
    timestamps: list[float],
) -> PoseSample | None:
    if not samples or timestamp < timestamps[0] or timestamp > timestamps[-1]:
        return None

    after_index = bisect_right(timestamps, timestamp)
    before = samples[after_index - 1]
    if before.timestamp == timestamp or after_index == len(samples):
        return before

    after = samples[after_index]
    fraction = (timestamp - before.timestamp) / (
        after.timestamp - before.timestamp
    )
    heading_delta = (
        (after.heading_degrees - before.heading_degrees + 180.0) % 360.0
    ) - 180.0
    return PoseSample(
        timestamp=timestamp,
        x=before.x + (after.x - before.x) * fraction,
        y=before.y + (after.y - before.y) * fraction,
        heading_degrees=(
            before.heading_degrees + heading_delta * fraction
        )
        % 360.0,
    )


def bresenham_cells(
    start: tuple[int, int],
    end: tuple[int, int],
) -> list[tuple[int, int]]:
    x, y = start
    end_x, end_y = end
    delta_x = abs(end_x - x)
    step_x = 1 if x < end_x else -1
    delta_y = -abs(end_y - y)
    step_y = 1 if y < end_y else -1
    error = delta_x + delta_y
    cells = []

    while True:
        cells.append((x, y))
        if x == end_x and y == end_y:
            return cells

        doubled_error = 2 * error
        if doubled_error >= delta_y:
            error += delta_y
            x += step_x
        if doubled_error <= delta_x:
            error += delta_x
            y += step_y


def tourbot_footprint_cells(
    center_x: float,
    center_y: float,
    heading_degrees: float,
    base_width_cells: int,
    base_length_cells: int,
) -> set[tuple[int, int]]:
    angle = math.radians(heading_degrees)
    forward_x = math.sin(angle)
    forward_y = math.cos(angle)
    side_x = math.cos(angle)
    side_y = -math.sin(angle)
    half_length = base_length_cells / 2.0
    half_width = base_width_cells / 2.0
    extent_x = abs(forward_x) * half_length + abs(side_x) * half_width
    extent_y = abs(forward_y) * half_length + abs(side_y) * half_width
    min_x = math.floor(center_x - extent_x) - 1
    min_y = math.floor(center_y - extent_y) - 1
    max_x = math.ceil(center_x + extent_x) + 1
    max_y = math.ceil(center_y + extent_y) + 1

    cells: set[tuple[int, int]] = set()
    for y in range(min_y, max_y + 1):
        offset_y = y + 0.5 - center_y
        for x in range(min_x, max_x + 1):
            offset_x = x + 0.5 - center_x
            forward_offset = offset_x * forward_x + offset_y * forward_y
            side_offset = offset_x * side_x + offset_y * side_y
            if (
                abs(forward_offset) <= half_length
                and abs(side_offset) <= half_width
            ):
                cells.add((x, y))
    return cells


def tourbot_edge_cells(
    footprint_cells: set[tuple[int, int]],
    center_x: float,
    center_y: float,
    heading_degrees: float,
    base_width_cells: int,
    base_length_cells: int,
) -> tuple[set[tuple[int, int]], set[tuple[int, int]]]:
    edge_cells = {
        cell
        for cell in footprint_cells
        if any(
            (cell[0] + offset_x, cell[1] + offset_y) not in footprint_cells
            for offset_x in (-1, 0, 1)
            for offset_y in (-1, 0, 1)
            if offset_x != 0 or offset_y != 0
        )
    }

    angle = math.radians(heading_degrees)
    forward_x = math.sin(angle)
    forward_y = math.cos(angle)
    side_x = math.cos(angle)
    side_y = -math.sin(angle)
    half_length = base_length_cells / 2.0
    half_width = base_width_cells / 2.0
    forward_cell_radius = (abs(forward_x) + abs(forward_y)) / 2.0
    side_cell_radius = (abs(side_x) + abs(side_y)) / 2.0
    forward_edge_cells: set[tuple[int, int]] = set()
    for x, y in edge_cells:
        offset_x = x + 0.5 - center_x
        offset_y = y + 0.5 - center_y
        forward_offset = offset_x * forward_x + offset_y * forward_y
        side_offset = offset_x * side_x + offset_y * side_y
        if (
            forward_offset + forward_cell_radius >= half_length - 1e-9
            and abs(side_offset) <= half_width + side_cell_radius + 1e-9
        ):
            forward_edge_cells.add((x, y))

    return edge_cells, forward_edge_cells


def quaternion_to_map_heading_deg(orientation: dict[str, float]) -> float:
    """Convert an FLU-frame quaternion to clockwise map heading from -Y."""
    x, y, z, w = (
        orientation["x"],
        orientation["y"],
        orientation["z"],
        orientation["w"],
    )
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(norm) or norm == 0.0:
        error = "Orientation quaternion must have a finite, non-zero norm"
        logger.error(error)
        raise ValueError(error)

    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    yaw = math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z),
    )
    heading_degrees = (90 - math.degrees(yaw)) % 360.0
    if math.isclose(heading_degrees, 360.0, rel_tol=0.0, abs_tol=1e-12):
        return 0.0
    return heading_degrees
