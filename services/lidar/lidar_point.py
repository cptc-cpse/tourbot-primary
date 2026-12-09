from dataclasses import dataclass

@dataclass(frozen=True)
class LidarPoint:
    angle_deg: float
    distance_mm: int
    intensity: int
    timestamp: float