import math
import pytest
from frames import Pose2D, assert_time_aligned, transform_point


def test_forward_point_rotates_and_translates():
    pose = Pose2D(10.0, 4.0, math.pi / 2, "base_link", 2.0)
    assert transform_point(pose, (2.0, 0.0), "map") == pytest.approx((10.0, 6.0))


def test_inverse_transform_recovers_point():
    pose = Pose2D(10.0, 4.0, 0.3, "base_link", 2.0)
    point = (1.2, -0.4)
    assert transform_point(pose, transform_point(pose, point, "map"), "base_link") == pytest.approx(point)


def test_time_alignment_rejects_stale_measurement():
    a = Pose2D(0, 0, 0, "map", 2.0)
    b = Pose2D(0, 0, 0, "base_link", 2.1)
    with pytest.raises(ValueError, match="time-aligned"):
        assert_time_aligned(a, b)


def test_unknown_frame_is_rejected():
    with pytest.raises(ValueError, match="only map"):
        transform_point(Pose2D(0, 0, 0, "camera", 0), (1, 2), "map")
