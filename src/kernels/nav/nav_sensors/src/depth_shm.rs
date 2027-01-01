//! Thin `DepthFrame` adapter over `lingtu_zenoh_bus::camera_shm` (`LTCSHM01`).

use crate::depth_supplement::{depth_encoding_bpp, DepthFrame, DepthIntrinsics};
pub use lingtu_zenoh_bus::camera_shm::{
    ring_byte_size, validate_shm_name, CameraShmFrame, CameraShmReader, RingFrameReaderCore,
    SharedHeader, SlotHeader, SHM_MAGIC, SHM_SCHEMA_VERSION, STREAM_KIND_DEPTH,
};

fn valid_depth_layout(encoding: &str, slot: &SlotHeader) -> bool {
    let Some(bpp) = depth_encoding_bpp(encoding) else {
        return false;
    };
    slot.width >= 3
        && slot.height >= 3
        && (slot.width as usize)
            .checked_mul(bpp)
            .is_some_and(|min_stride| (slot.stride as usize) >= min_stride)
        && (slot.stride as usize).checked_mul(slot.height as usize)
            == Some(slot.payload_size as usize)
}

fn to_depth_frame(frame: CameraShmFrame) -> DepthFrame {
    let slot = frame.slot;
    let intr = DepthIntrinsics {
        width: slot.width,
        height: slot.height,
        fx: slot.fx,
        fy: slot.fy,
        cx: slot.cx,
        cy: slot.cy,
        depth_scale: if slot.depth_scale.is_finite() && slot.depth_scale > 0.0 {
            slot.depth_scale
        } else {
            0.0
        },
    };
    DepthFrame {
        stamp_s: (slot.timestamp_ns as f64) * 1e-9,
        width: slot.width,
        height: slot.height,
        step: slot.stride as usize,
        encoding: frame.encoding,
        data: frame.payload,
        source: "shm",
        inline_intrinsics: intr.is_valid().then_some(intr),
    }
}

#[derive(Default)]
pub struct RingDepthReaderCore(RingFrameReaderCore);

impl RingDepthReaderCore {
    pub fn new() -> Self {
        Self::default()
    }

    /// # Safety
    /// `base` must be readable for `mapping_size` bytes.
    pub unsafe fn read_latest(
        &mut self,
        base: *const u8,
        mapping_size: usize,
        now_ns: u64,
        max_age_ns: u64,
    ) -> Option<DepthFrame> {
        self.0
            .read_latest(
                base,
                mapping_size,
                STREAM_KIND_DEPTH,
                now_ns,
                max_age_ns,
                valid_depth_layout,
            )
            .map(to_depth_frame)
    }
}

pub struct DepthShmReader(CameraShmReader);

impl DepthShmReader {
    pub fn new(name: &str) -> Result<Self, String> {
        CameraShmReader::new(name).map(Self)
    }

    pub fn read_latest(&mut self, now_ns: u64, max_age_ns: u64) -> Option<DepthFrame> {
        self.0
            .read_latest(STREAM_KIND_DEPTH, now_ns, max_age_ns, valid_depth_layout)
            .map(to_depth_frame)
    }
}
