"""Timestamped rigid-body transforms for a map <-> base_link ego-frame contract."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Pose2D:
    x_m: float
    y_m: float
    yaw_rad: float
    frame: str
    stamp_s: float


def transform_point(pose: Pose2D, point_xy: tuple[float, float], target_frame: str) -> tuple[float, float]:
    """Transform between map and base_link using the requested target frame.

    A target of ``map`` consumes a base_link point; a target of ``base_link``
    consumes a map point. Keeping that direction explicit prevents accidentally
    treating the pose's own frame label as the input point's frame.
    """
    if pose.stamp_s < 0:
        raise ValueError("timestamp must be non-negative")
    if pose.frame not in {"map", "base_link"} or target_frame not in {"map", "base_link"}:
        raise ValueError("only map and base_link are supported by this lab")
    c, s = math.cos(pose.yaw_rad), math.sin(pose.yaw_rad)
    x, y = point_xy
    if pose.frame == "base_link" and target_frame == "map":
        return (pose.x_m + c * x - s * y, pose.y_m + s * x + c * y)
    dx, dy = x - pose.x_m, y - pose.y_m
    return (c * dx + s * dy, -s * dx + c * dy)


def assert_time_aligned(a: Pose2D, b: Pose2D, tolerance_s: float = 0.02) -> None:
    if abs(a.stamp_s - b.stamp_s) > tolerance_s:
        raise ValueError("frame transform inputs are not time-aligned")


if __name__ == "__main__":
    ego = Pose2D(10.0, 4.0, math.pi / 2, "base_link", 2.0)
    print(transform_point(ego, (2.0, 0.0), "map"))
