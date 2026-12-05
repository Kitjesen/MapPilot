from __future__ import annotations

from runtime.msgs.gnss import GnssFix, GnssFixType


def test_gnss_fix_ros_dict_shape() -> None:
    fix = GnssFix(
        lat=30.0,
        lon=120.0,
        alt=12.5,
        fix_type=GnssFixType.RTK_FIXED,
        covariance=(0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.04),
        ts=1.25,
        frame_id="gnss",
    )

    ros = fix.to_ros_dict()

    assert set(ros) == {
        "header",
        "status",
        "latitude",
        "longitude",
        "altitude",
        "position_covariance",
        "position_covariance_type",
    }
    assert ros["header"] == {"stamp": {"sec": 1, "nanosec": 250_000_000}, "frame_id": "gnss"}
    assert ros["status"] == {"status": 2, "service": 1}
    assert ros["position_covariance_type"] == 3
