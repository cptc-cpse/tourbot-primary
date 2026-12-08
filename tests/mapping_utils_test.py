import sys
from pathlib import Path

import pytest

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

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


@pytest.mark.parametrize(
    ("value", "expected"),
    [(89, None), (-1, None), (0, 2), (88, 2), (90, 0), (255, 0)],
)
def test_classify_oak_cell(value, expected):
    assert classify_oak_cell(value) == expected


@pytest.mark.parametrize(
    ("coordinate", "expected"),
    [(1.2, 1), (-1.2, -2), (0.9999999995, 1)],
)
def test_cell_index(coordinate, expected):
    assert cell_index(coordinate) == expected


def test_interpolate_from_samples_interpolates_pose_and_shortest_heading():
    samples = (
        PoseSample(1.0, 0.0, 2.0, 350.0),
        PoseSample(3.0, 4.0, 6.0, 10.0),
    )

    pose = interpolate_from_samples(2.0, samples, [1.0, 3.0])

    assert pose == PoseSample(2.0, 2.0, 4.0, 0.0)
    assert interpolate_from_samples(4.0, samples, [1.0, 3.0]) is None


def test_bresenham_cells_includes_start_and_end():
    assert bresenham_cells((0, 0), (2, 2)) == [
        (0, 0),
        (1, 1),
        (2, 2),
    ]


def test_tourbot_edge_cells_are_subset_of_footprint():
    footprint = tourbot_footprint_cells(0.5, 0.5, 0.0, 4, 6)

    edge_cells, forward_edge_cells = tourbot_edge_cells(
        footprint,
        0.5,
        0.5,
        0.0,
        4,
        6,
    )

    assert edge_cells
    assert edge_cells <= footprint
    assert forward_edge_cells
    assert forward_edge_cells <= edge_cells


def test_quaternion_to_map_heading_and_invalid_quaternion():
    assert quaternion_to_map_heading_deg(
        {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}
    ) == 90.0
    with pytest.raises(ValueError, match="finite, non-zero norm"):
        quaternion_to_map_heading_deg(
            {"x": 0.0, "y": 0.0, "z": 0.0, "w": 0.0}
        )


if __name__ == "__main__":
    raise SystemExit(pytest.main([str(Path(__file__).resolve()), "-v"]))
