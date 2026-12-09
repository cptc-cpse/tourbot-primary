from dataclasses import dataclass

from services.lidar.lidar_point import LidarPoint
from services.mapping.pose_sample import PoseSample


@dataclass(frozen=True)
class MatchedLidarScan:
    timestamp: float
    points: list[LidarPoint]
    position: PoseSample
