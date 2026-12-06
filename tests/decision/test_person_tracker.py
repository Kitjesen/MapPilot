"""Decision module."""

import math
import time
from unittest.mock import MagicMock, patch

import numpy as np
import pytest

import decision.vision.person as person_module
from decision.vision.person import PersonTracker, TrackedPerson


def _person_obj(x: float, y: float, z: float = 0.0, conf: float = 0.9, label: str = "person"):
    return {"label": label, "position": [x, y, z], "confidence": conf}


class TestPersonTrackerUpdate:
    def test_strong_dino_reacquire_does_not_wait_for_remote_identity(self):
        tracker = PersonTracker()
        tracker.set_dino_encoder(type("Dino", (), {"encode": staticmethod(lambda _crop: np.array([1.0, 0.0]))})())
        tracker.lock_target({"id": "original", "label": "person", "position": [4.0, 0.0, 0.0],
                             "bbox": [0, 0, 16, 16], "ts": 1.0}, np.ones((16, 16, 3), dtype=np.uint8))
        candidate = {"id": "new-track", "label": "person", "position": [4.1, 0.0, 0.0],
                     "bbox": [0, 0, 16, 16]}
        for timestamp in (2.0, 3.0, 4.0):
            candidate["ts"] = timestamp
            accepted = tracker.update([candidate], np.ones((16, 16, 3), dtype=np.uint8))
            assert accepted is (timestamp == 4.0)
        assert tracker.status()["id"] == "new-track"
        assert tracker.status()["dino_event"] == "matched_local"
        assert tracker.identity_candidate() is None

    def test_unlocked_update_returns_false(self):
        """Unlocked tracker must not implicitly auto-pick a person."""
        tracker = PersonTracker()
        objects = [
            _person_obj(5.0, 3.0),
            {"label": "chair", "position": [1, 2, 0], "confidence": 0.8},
        ]
        assert tracker.update(objects) is False
        assert tracker.get_person_position() is None

    def test_update_no_person_returns_false(self):
        """Test update no person returns false."""
        tracker = PersonTracker()
        objects = [
            {"label": "chair", "position": [1, 2, 0], "confidence": 0.8},
            {"label": "table", "position": [3, 4, 0], "confidence": 0.7},
        ]
        assert tracker.update(objects) is False
        assert tracker.get_person_position() is None

    def test_update_tracks_locked_person_by_id(self):
        """Locked tracker updates only the matched locked person."""
        tracker = PersonTracker()
        tracker.lock_target({"id": "target", "label": "person", "position": [1.0, 1.0, 0.0], "confidence": 0.5, "ts": 1.0})
        objects = [
            {"id": "target", "label": "person", "position": [1.1, 1.0, 0.0], "confidence": 0.5, "ts": 2.0},
            {"id": "other", "label": "person", "position": [10.0, 10.0, 0.0], "confidence": 0.95, "ts": 2.0},
        ]
        assert tracker.update(objects) is True
        pos = tracker.get_person_position()
        assert pos is not None
        assert abs(pos[0] - 1.04) < 0.01

    def test_update_recognizes_synonyms(self):
        """Test update recognizes synonyms."""
        tracker = PersonTracker()
        for label in ("person", "people", "human", "pedestrian"):
            tracker.reset()
            tracker.lock_target(_person_obj(1, 1, label=label))
            assert tracker.update([_person_obj(1, 1, label=label)]) is True

    def test_different_non_empty_track_id_cannot_replace_the_locked_person_by_distance(self):
        tracker = PersonTracker()
        tracker.lock_target(
            {
                "id": "person-a",
                "label": "person",
                "position": [1.0, 0.0, 0.0],
                "confidence": 0.9,
                "ts": 20.0,
            }
        )

        assert (
            tracker.update(
                [
                    {
                        "id": "person-b",
                        "label": "person",
                        "position": [1.2, 0.0, 0.0],
                        "confidence": 0.9,
                        "ts": 21.0,
                    }
                ]
            )
            is False
        )
        assert tracker._person.obj_id == "person-a"
        assert tracker._person.position == [1.0, 0.0, 0.0]

    def test_changed_track_id_requires_three_consistent_frames_to_reacquire(self):
        tracker = PersonTracker()
        tracker.lock_target(
            {
                "id": "person-a",
                "label": "person",
                "position": [1.0, 0.0, 0.0],
                "confidence": 0.9,
                "ts": 20.0,
            }
        )

        for timestamp in (21.0, 22.0):
            assert tracker.update(
                [
                    {
                        "id": "person-b",
                        "label": "person",
                        "position": [1.1, 0.0, 0.0],
                        "confidence": 0.9,
                        "ts": timestamp,
                    }
                ]
            ) is False
            assert tracker._person.obj_id == "person-a"

        assert tracker.update(
            [
                {
                    "id": "person-b",
                    "label": "person",
                    "position": [1.2, 0.0, 0.0],
                    "confidence": 0.9,
                    "ts": 23.0,
                }
            ]
        ) is True
        assert tracker._person.obj_id == "person-b"

    @staticmethod
    def _seen(identifier, x, ts):
        return {"id": identifier, "label": "person", "position": [x, 0.0, 0.0], "confidence": 0.9, "ts": ts}

    def _locked(self):
        tracker = PersonTracker()
        tracker.lock_target(self._seen("target", 1.0, 20.0))
        return tracker

    def test_a_short_detector_id_break_continues_the_target_immediately(self):
        tracker = self._locked()

        assert tracker.update([self._seen("fragment", 1.05, 20.1)]) is True
        assert tracker._person.obj_id == "fragment"

    def test_a_person_seen_beside_the_target_cannot_take_over_by_motion(self):
        tracker = self._locked()
        assert tracker.update([self._seen("target", 1.0, 20.1), self._seen("neighbour", 1.4, 20.1)]) is True

        for timestamp in (20.2, 20.3, 20.4, 20.5):
            assert tracker.update([self._seen("neighbour", 1.1, timestamp)]) is False
        assert tracker._person.obj_id == "target"

    def test_a_new_person_after_a_long_absence_needs_identity_evidence(self):
        tracker = self._locked()

        for timestamp in (23.0, 23.1, 23.2, 23.3):
            assert tracker.update([self._seen("entrant", 1.1, timestamp)]) is False
        assert tracker._person.obj_id == "target"

    def test_anonymous_crossing_does_not_switch_the_locked_person(self):
        tracker = PersonTracker()
        tracker.lock_target(
            {
                "label": "person",
                "position": [1.0, 0.0, 0.0],
                "confidence": 0.9,
                "ts": 20.0,
            }
        )

        assert tracker.update(
            [
                {"label": "person", "position": [1.1, 0.0, 0.0], "ts": 21.0},
                {"label": "person", "position": [1.2, 0.0, 0.0], "ts": 21.0},
            ]
        ) is False
        assert tracker._person.position == [1.0, 0.0, 0.0]

    def test_missing_track_id_does_not_erase_a_locked_identity(self):
        tracker = PersonTracker()
        tracker.lock_target(
            {
                "id": "person-a",
                "label": "person",
                "position": [1.0, 0.0, 0.0],
                "confidence": 0.9,
                "ts": 20.0,
            }
        )

        assert tracker.update(
            [
                {
                    "id": "",
                    "label": "person",
                    "position": [1.1, 0.0, 0.0],
                    "confidence": 0.9,
                    "ts": 21.0,
                }
            ]
        ) is True
        assert tracker._person.obj_id == "person-a"


    def test_two_nearby_new_tracks_do_not_replace_the_locked_person(self):
        tracker = PersonTracker()
        tracker.lock_target(
            {
                "id": "person-a",
                "label": "person",
                "position": [1.0, 0.0, 0.0],
                "confidence": 0.9,
                "ts": 20.0,
            }
        )

        for timestamp in (21.0, 22.0, 23.0):
            assert tracker.update(
                [
                    {
                        "id": "person-b",
                        "label": "person",
                        "position": [1.1, 0.0, 0.0],
                        "confidence": 0.9,
                        "ts": timestamp,
                    },
                    {
                        "id": "person-c",
                        "label": "person",
                        "position": [1.2, 0.0, 0.0],
                        "confidence": 0.9,
                        "ts": timestamp,
                    },
                ]
            ) is False

        assert tracker._person.obj_id == "person-a"

    def test_ema_smoothing(self):
        """Test ema smoothing."""
        tracker = PersonTracker()
        tracker.lock_target(_person_obj(0.0, 0.0) | {"id": "p1"})
        time.sleep(0.02)
        tracker.update([_person_obj(10.0, 0.0) | {"id": "p1"}])
        pos = tracker.get_person_position()
        # EMA alpha=0.4: 0.4*10 + 0.6*0 = 4.0
        assert pos is not None
        assert abs(pos[0] - 4.0) < 0.5  # some tolerance for timing

    def test_vertical_depth_jitter_does_not_reject_stationary_person(self):
        tracker = PersonTracker()
        tracker.lock_target(
            {
                "id": "person-a",
                "label": "person",
                "position": [1.0, 0.0, 1.0],
                "confidence": 0.9,
                "ts": 20.0,
            }
        )

        assert tracker.update(
            [
                {
                    "id": "person-a",
                    "label": "person",
                    "position": [1.1, 0.0, 4.0],
                    "confidence": 0.9,
                    "ts": 21.0,
                }
            ]
        ) is True
        assert tracker._person.position[0] > 1.0

    def test_motion_match_allows_long_source_gap_within_speed_limit(self):
        tracker = PersonTracker()
        tracker.lock_target(
            {
                "id": "",
                "label": "person",
                "position": [0.0, 0.0, 0.0],
                "confidence": 0.9,
                "ts": 20.0,
            }
        )

        assert tracker.update(
            [
                {
                    "id": "",
                    "label": "person",
                    "position": [2.8, 0.0, 0.0],
                    "confidence": 0.9,
                    "ts": 21.0,
                }
            ]
        ) is True


class TestPersonTrackerWaypoint:
    def test_get_follow_waypoint_basic(self):
        """Test get follow waypoint basic."""
        tracker = PersonTracker(follow_distance=2.0)
        tracker.lock_target(_person_obj(10.0, 0.0))
        wp = tracker.get_follow_waypoint([0.0, 0.0, 0.0])
        assert wp is not None

        assert wp["x"] < 10.0
        assert wp["x"] > 0.0

    def test_get_follow_waypoint_behind_person(self):
        """Test get follow waypoint behind person."""
        tracker = PersonTracker(follow_distance=1.5)
        tracker.lock_target(_person_obj(5.0, 0.0))
        robot_pos = [0.0, 0.0, 0.0]
        wp = tracker.get_follow_waypoint(robot_pos)
        assert wp is not None

        # fx = 5 + (-1)*1.5 = 3.5

        assert abs(wp["x"] - 3.5) < 0.5  # tolerance for velocity prediction

    def test_get_follow_waypoint_returns_none_when_lost(self):
        """Test get follow waypoint returns none when lost."""
        tracker = PersonTracker(lost_timeout=0.05)
        tracker.lock_target(_person_obj(5.0, 3.0))
        time.sleep(0.1)
        wp = tracker.get_follow_waypoint([0.0, 0.0, 0.0])
        assert wp is None

    def test_get_follow_waypoint_returns_none_no_person(self):
        """Test get follow waypoint returns none no person."""
        tracker = PersonTracker()
        assert tracker.get_follow_waypoint([0, 0, 0]) is None

    def test_follow_distance_respected(self):
        """Test follow distance respected."""
        for dist in (1.0, 2.0, 3.0):
            tracker = PersonTracker(follow_distance=dist)
            tracker.lock_target(_person_obj(10.0, 0.0))
            wp = tracker.get_follow_waypoint([0.0, 0.0, 0.0], predict_dt=0.0)
            assert wp is not None

            assert abs(wp["x"] - (10.0 - dist)) < 0.01

    def test_person_inside_follow_distance_keeps_the_robot_in_place(self):
        tracker = PersonTracker(follow_distance=1.5)
        tracker.lock_target(_person_obj(1.0, 0.0, 1.2))

        wp = tracker.get_follow_waypoint([0.0, 0.0, 0.2], predict_dt=0.0)

        assert wp == {"x": 0.0, "y": 0.0, "z": 0.2}


class TestPersonTrackerLostState:
    def test_is_lost_initially(self):
        """Test is lost initially."""
        tracker = PersonTracker()
        assert tracker.is_lost() is True

    def test_not_lost_after_update(self):
        """Test not lost after update."""
        tracker = PersonTracker(lost_timeout=5.0)
        tracker.lock_target(_person_obj(1.0, 2.0))
        assert tracker.is_lost() is False

    def test_lost_after_timeout(self):
        """Test lost after timeout."""
        tracker = PersonTracker(lost_timeout=0.05)
        tracker.lock_target(_person_obj(1.0, 2.0))
        assert tracker.is_lost() is False
        time.sleep(0.1)
        assert tracker.is_lost() is True

    def test_reset_clears_state(self):
        """Test reset clears state."""
        tracker = PersonTracker()
        tracker.lock_target(_person_obj(5.0, 5.0))
        assert tracker.get_person_position() is not None
        tracker.reset()
        assert tracker.get_person_position() is None
        assert tracker.is_lost() is True


class TestVelocityPrediction:
    def test_velocity_uses_source_observation_interval_not_callback_time(self, monkeypatch):
        now = [100.0]
        monkeypatch.setattr(person_module.time, "time", lambda: now[0])
        tracker = PersonTracker()
        first = _person_obj(0.0, 0.0)
        first["id"] = "person-1"
        first["ts"] = 20.0
        tracker.lock_target(first)

        now[0] = 100.01
        second = _person_obj(1.0, 0.0)
        second["id"] = "person-1"
        second["ts"] = 21.0
        tracker.update([second])

        assert tracker._person.velocity[0] == 0.3

    def test_non_increasing_source_time_is_not_a_reliable_current_observation(
        self,
        monkeypatch,
    ):
        now = [100.0]
        monkeypatch.setattr(person_module.time, "time", lambda: now[0])
        tracker = PersonTracker()
        tracker.lock_target(
            {
                "id": "person-1",
                "label": "person",
                "position": [1.0, 0.0, 0.0],
                "confidence": 0.9,
                "ts": 20.0,
            }
        )
        original_last_seen = tracker._person.last_seen

        now[0] = 101.0
        assert (
            tracker.update(
                [
                    {
                        "id": "person-1",
                        "label": "person",
                        "position": [9.0, 0.0, 0.0],
                        "confidence": 0.9,
                        "ts": 20.0,
                    }
                ]
            )
            is False
        )

        assert tracker._person.position == [1.0, 0.0, 0.0]
        assert tracker._person.velocity == [0.0, 0.0]
        assert tracker._person.last_seen == original_last_seen

    def test_velocity_prediction(self):
        """Test velocity prediction."""
        tracker = PersonTracker(follow_distance=1.5)

        tracker.lock_target(_person_obj(0.0, 0.0))
        time.sleep(0.05)

        tracker.update([_person_obj(5.0, 0.0)])

        wp = tracker.get_follow_waypoint([-5.0, 0.0, 0.0], predict_dt=0.5)
        assert wp is not None

        ema_x = tracker.get_person_position()[0]

        assert wp["x"] > ema_x - tracker.follow_distance - 1.0  # loose bound


class TestPersonTrackerReID:
    @pytest.mark.parametrize("clip,dino,expected", [
        (False, False, "none"),
        (True, False, "clip"),
        (False, True, "dino"),
        (True, True, "dino"),
    ])
    def test_status_reports_attached_appearance_encoders(self, clip, dino, expected):
        tracker = PersonTracker()
        tracker.lock_target(_person_obj(1.0, 0.0))
        if clip:
            tracker.set_clip_encoder(MagicMock())
        if dino:
            tracker.set_dino_encoder(MagicMock())

        assert tracker.status()["appearance_backend"] == expected

    def test_adaptive_threshold_tracks_crowd_density(self):
        tracker = PersonTracker()
        assert tracker._adaptive_reid_threshold(2) == pytest.approx(0.55)
        assert tracker._adaptive_reid_threshold(3) == pytest.approx(0.60)
        assert tracker._adaptive_reid_threshold(5) == pytest.approx(0.70)

    def test_clip_ema_remains_unit_normalized(self):
        tracker = PersonTracker()
        clip_encoder = MagicMock()
        clip_encoder.encode_image.side_effect = [
            np.array([1.0, 0.0, 0.0], dtype=np.float32),
            np.array([0.0, 1.0, 0.0], dtype=np.float32),
            np.array([0.0, 1.0, 1.0], dtype=np.float32),
        ]
        tracker.set_clip_encoder(clip_encoder)
        crop = np.ones((20, 20, 3), dtype=np.uint8)
        tracker.lock_target({"id": "p1", "label": "person", "position": [1.0, 0.0, 0.0], "bbox": [0, 0, 20, 20], "ts": 1.0}, crop)
        for ts in (2.0, 3.0):
            assert tracker.update([{"id": "p1", "label": "person", "position": [1.0, 0.0, 0.0], "bbox": [0, 0, 20, 20], "ts": ts}], crop) is True
            assert np.linalg.norm(tracker._person.appearance) == pytest.approx(1.0, abs=1e-6)

    def test_motion_prediction_advances_by_velocity(self):
        tracker = PersonTracker()
        tracker._person = TrackedPerson(position=[2.0, 3.0, 0.0], velocity=[1.0, -0.5])
        assert tracker._predict_position(dt=0.3) == pytest.approx([2.3, 2.85, 0.0])

    def test_reid_stats_start_at_zero(self):
        assert PersonTracker()._reid_stats == {
            "clip_fallback": 0,
            "motion_dominant": 0,
            "lost": 0,
            "dino_match": 0,
            "dino_rejected": 0,
            "track_continuation": 0,
        }
