from types import SimpleNamespace

import pytest

from runtime.msgs.geometry import Transform, Vector3
from runtime.tf.conversions import TFMessage, tf_message_from_any, transform_from_stamped


def test_tf_message_round_trips_dict() -> None:
    msg = TFMessage(
        (
            Transform(
                translation=Vector3(1.0, 2.0, 3.0),
                frame_id="map",
                child_frame_id="odom",
                ts=9.0,
            ),
        )
    )

    decoded = TFMessage.from_dict(msg.to_dict())

    assert decoded.transforms[0].frame_id == "map"
    assert decoded.transforms[0].child_frame_id == "odom"
    assert decoded.transforms[0].translation.y == pytest.approx(2.0)
    assert decoded.transforms[0].ts == pytest.approx(9.0)


def test_duck_typed_tf_message_conversion() -> None:
    stamped = SimpleNamespace(
        header=SimpleNamespace(
            frame_id="map",
            stamp=SimpleNamespace(sec=12, nanosec=500_000_000),
        ),
        child_frame_id="odom",
        transform=SimpleNamespace(
            translation=SimpleNamespace(x=1.0, y=2.0, z=3.0),
            rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
        ),
    )
    msg = SimpleNamespace(transforms=[stamped])

    transform = transform_from_stamped(stamped)
    tf_msg = tf_message_from_any(msg)

    assert transform.frame_id == "map"
    assert transform.child_frame_id == "odom"
    assert transform.ts == pytest.approx(12.5)
    assert tf_msg.transforms[0].translation.z == pytest.approx(3.0)
