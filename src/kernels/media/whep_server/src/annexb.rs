//! Annex-B H.264 NAL parser and keyframe access-unit cache.

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct AnnexBInfo {
    pub has_sps: bool,
    pub has_pps: bool,
    pub has_idr: bool,
    pub has_slice: bool,
    pub nalu_count: usize,
}

#[derive(Debug, Clone)]
pub struct CachedKeyframe {
    pub generation: u64,
    pub sequence: u64,
    pub width: u32,
    pub height: u32,
    pub annexb: Vec<u8>,
}

/// Retains latest SPS/PPS and keyframe for the current encoder generation.
#[derive(Debug, Default)]
pub struct AccessUnitCache {
    generation: Option<u64>,
    sps_nalu: Option<Vec<u8>>,
    pps_nalu: Option<Vec<u8>>,
    last_keyframe: Option<CachedKeyframe>,
}

impl AccessUnitCache {
    /// Inspect an incoming Annex-B access unit, normalize keyframes with cached
    /// SPS/PPS if missing, and update the per-generation keyframe cache.
    pub fn prepare_frame(
        &mut self,
        generation: u64,
        sequence: u64,
        width: u32,
        height: u32,
        hint_keyframe: bool,
        payload: &[u8],
    ) -> (Vec<u8>, bool) {
        if self.generation != Some(generation) {
            self.generation = Some(generation);
            self.sps_nalu = None;
            self.pps_nalu = None;
            self.last_keyframe = None;
        }

        let mut info = AnnexBInfo::default();
        for nalu in iter_nalus(payload) {
            if nalu.is_empty() {
                continue;
            }
            info.nalu_count += 1;
            match nalu[0] & 0x1f {
                1 => info.has_slice = true,
                5 => info.has_idr = true,
                7 => {
                    info.has_sps = true;
                    self.sps_nalu = Some(nalu.to_vec());
                }
                8 => {
                    info.has_pps = true;
                    self.pps_nalu = Some(nalu.to_vec());
                }
                _ => {}
            }
        }

        // Never treat header-only (SPS/PPS without an IDR slice) buffers as keyframes.
        let _ = hint_keyframe;
        let is_keyframe = info.has_idr;
        let normalized = if is_keyframe && (!info.has_sps || !info.has_pps) {
            if let (Some(sps), Some(pps)) = (&self.sps_nalu, &self.pps_nalu) {
                let mut buf =
                    Vec::with_capacity(8 + sps.len() + pps.len() + payload.len());
                buf.extend_from_slice(&[0, 0, 0, 1]);
                buf.extend_from_slice(sps);
                buf.extend_from_slice(&[0, 0, 0, 1]);
                buf.extend_from_slice(pps);
                for nalu in iter_nalus(payload) {
                    if nalu.is_empty() || matches!(nalu[0] & 0x1f, 7 | 8) {
                        continue;
                    }
                    buf.extend_from_slice(&[0, 0, 0, 1]);
                    buf.extend_from_slice(nalu);
                }
                buf
            } else {
                payload.to_vec()
            }
        } else {
            payload.to_vec()
        };

        if is_keyframe && !normalized.is_empty() {
            self.last_keyframe = Some(CachedKeyframe {
                generation,
                sequence,
                width,
                height,
                annexb: normalized.clone(),
            });
        }

        (normalized, is_keyframe)
    }

    pub fn cached_keyframe(&self) -> Option<&CachedKeyframe> {
        self.last_keyframe.as_ref()
    }

    pub fn has_param_sets(&self) -> bool {
        self.sps_nalu.is_some() && self.pps_nalu.is_some()
    }
}

/// Iterate raw NAL payloads (without start codes) in an Annex-B byte buffer.
pub fn iter_nalus(data: &[u8]) -> Vec<&[u8]> {
    let mut nalus = Vec::new();
    let mut pos = 0usize;
    let mut cur_start: Option<usize> = None;

    while pos < data.len() {
        if let Some(sc_len) = start_code_len(data, pos) {
            if let Some(start) = cur_start {
                let trimmed = trim_trailing_zeros(&data[start..pos]);
                if !trimmed.is_empty() {
                    nalus.push(trimmed);
                }
            }
            pos += sc_len;
            cur_start = Some(pos);
        } else {
            pos += 1;
        }
    }
    if let Some(start) = cur_start {
        let trimmed = trim_trailing_zeros(&data[start..]);
        if !trimmed.is_empty() {
            nalus.push(trimmed);
        }
    } else {
        let trimmed = trim_trailing_zeros(data);
        if !trimmed.is_empty() {
            nalus.push(trimmed);
        }
    }
    nalus
}

fn trim_trailing_zeros(mut slice: &[u8]) -> &[u8] {
    while let Some(&0) = slice.last() {
        slice = &slice[..slice.len() - 1];
    }
    slice
}

fn start_code_len(data: &[u8], pos: usize) -> Option<usize> {
    if pos + 3 <= data.len() && data[pos] == 0 && data[pos + 1] == 0 && data[pos + 2] == 1 {
        return Some(3);
    }
    if pos + 4 <= data.len()
        && data[pos] == 0
        && data[pos + 1] == 0
        && data[pos + 2] == 0
        && data[pos + 3] == 1
    {
        return Some(4);
    }
    None
}
