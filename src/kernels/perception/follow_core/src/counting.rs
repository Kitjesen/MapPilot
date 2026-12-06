//! Person occupancy and line-crossing metrics over stable 2D track IDs.

use std::collections::{HashMap, HashSet};

use crate::types::{is_person_label, Detection2D};

#[derive(Debug, Clone, Copy)]
struct CrossingState {
    stable_side: i32,
    last_crossing_frame: i64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PersonCounts {
    pub active: usize,
    pub unique_tracks: usize,
    pub entered: usize,
    pub exited: usize,
}

#[derive(Debug)]
pub struct PersonTrackCounter {
    pub line_y_ratio: f64,
    pub hysteresis_px: f64,
    pub min_crossing_gap_frames: i64,
    frame_index: i64,
    unique_track_ids: HashSet<i64>,
    crossing_states: HashMap<i64, CrossingState>,
    entered: usize,
    exited: usize,
    latest: PersonCounts,
}

impl Default for PersonTrackCounter {
    fn default() -> Self {
        Self::new(0.5, 4.0, 2).expect("default PersonTrackCounter config is valid")
    }
}

impl PersonTrackCounter {
    pub fn new(
        line_y_ratio: f64,
        hysteresis_px: f64,
        min_crossing_gap_frames: i64,
    ) -> Result<Self, &'static str> {
        if !(0.0..=1.0).contains(&line_y_ratio) {
            return Err("line_y_ratio must be between 0 and 1");
        }
        Ok(Self {
            line_y_ratio,
            hysteresis_px: hysteresis_px.max(0.0),
            min_crossing_gap_frames: min_crossing_gap_frames.max(0),
            frame_index: 0,
            unique_track_ids: HashSet::new(),
            crossing_states: HashMap::new(),
            entered: 0,
            exited: 0,
            latest: PersonCounts {
                active: 0,
                unique_tracks: 0,
                entered: 0,
                exited: 0,
            },
        })
    }

    pub fn update(&mut self, tracks: &[Detection2D], frame_height: usize) -> PersonCounts {
        self.frame_index += 1;
        let line_y = (frame_height as f64) * self.line_y_ratio;
        let mut active = 0usize;
        for track in tracks {
            if !is_person_label(&track.label) && track.class_id != 0 {
                continue;
            }
            if let Some(track_id) = track.track_id {
                active += 1;
                self.record_track(track_id, track.bbox[3] as f64, line_y);
            }
        }
        self.finish_frame(active)
    }

    pub fn update_raw(&mut self, rows: &[(i64, f64, &str, i32)], frame_height: usize) -> PersonCounts {
        self.frame_index += 1;
        let line_y = (frame_height as f64) * self.line_y_ratio;
        let mut active = 0usize;
        for &(track_id, bottom_y, label, class_id) in rows {
            if !is_person_label(label) && class_id != 0 {
                continue;
            }
            active += 1;
            self.record_track(track_id, bottom_y, line_y);
        }
        self.finish_frame(active)
    }

    fn record_track(&mut self, track_id: i64, bottom_y: f64, line_y: f64) {
        self.unique_track_ids.insert(track_id);
        let side = self.side(bottom_y, line_y);
        if side == 0 {
            return;
        }
        match self.crossing_states.get_mut(&track_id) {
            None => {
                self.crossing_states.insert(
                    track_id,
                    CrossingState {
                        stable_side: side,
                        last_crossing_frame: -1_000_000,
                    },
                );
            }
            Some(state) => {
                if side == state.stable_side {
                    return;
                }
                if self.frame_index - state.last_crossing_frame >= self.min_crossing_gap_frames {
                    if state.stable_side < 0 && side > 0 {
                        self.entered += 1;
                    } else if state.stable_side > 0 && side < 0 {
                        self.exited += 1;
                    }
                    state.last_crossing_frame = self.frame_index;
                }
                state.stable_side = side;
            }
        }
    }

    fn finish_frame(&mut self, active: usize) -> PersonCounts {
        self.latest = PersonCounts {
            active,
            unique_tracks: self.unique_track_ids.len(),
            entered: self.entered,
            exited: self.exited,
        };
        self.latest
    }

    pub fn snapshot(&self) -> PersonCounts {
        self.latest
    }

    pub fn reset(&mut self) {
        self.frame_index = 0;
        self.unique_track_ids.clear();
        self.crossing_states.clear();
        self.entered = 0;
        self.exited = 0;
        self.latest = PersonCounts {
            active: 0,
            unique_tracks: 0,
            entered: 0,
            exited: 0,
        };
    }

    fn side(&self, bottom_y: f64, line_y: f64) -> i32 {
        if bottom_y < line_y - self.hysteresis_px {
            -1
        } else if bottom_y > line_y + self.hysteresis_px {
            1
        } else {
            0
        }
    }
}
