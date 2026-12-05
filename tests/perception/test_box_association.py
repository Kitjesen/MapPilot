"""Exercise association through the public frame update in both backend modes."""

import numpy as np

from perception.tracking.instance_tracker import InstanceTracker
from perception.tracking.projection import Detection3D


def test_box_track_identity():
    tracker = InstanceTracker(
        merge_distance=1.0, iou_threshold=0.3, use_hungarian_matching=False, enable_dedup_merge=False
    )

    def observation(x, pixels):
        return Detection3D(np.array([x, 0.0, 1.0]), "crate", 0.9, np.array([0, 0, pixels, pixels]), 2.0, np.array([]))

    first = tracker.update([observation(0.0, 240), observation(0.12, 60)], intrinsics_fx=600)
    assert len({obj.object_id for obj in first}) == 2
    np.testing.assert_allclose(first[1].extent, [0.1] * 3)
    second = tracker.update([observation(0.03, 60), observation(0.10, 240)], intrinsics_fx=600)
    assert [obj.object_id for obj in second] == [first[1].object_id, first[0].object_id]
