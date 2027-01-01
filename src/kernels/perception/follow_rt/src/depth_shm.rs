//! Thin aligned-depth `LTCSHM01` SHM adapter over `lingtu_zenoh_bus::camera_shm`.

#[cfg(any(unix, test))]
use crate::intake::decode_depth;
use lingtu_follow_core::{CameraIntrinsics, DepthBuffer};
#[cfg(unix)]
use lingtu_zenoh_bus::camera_shm::CameraShmReader;
#[cfg(any(unix, test))]
use lingtu_zenoh_bus::camera_shm::{CameraShmFrame, STREAM_KIND_DEPTH};

pub struct DepthFrameSample {
    pub sequence: u64,
    pub source_generation: u64,
    pub buffer: DepthBuffer,
    pub intrinsics: Option<CameraIntrinsics>,
}

#[cfg(any(unix, test))]
fn to_depth_sample(frame: CameraShmFrame) -> Option<DepthFrameSample> {
    let slot = frame.slot;
    let buffer = decode_depth(
        &frame.payload,
        &frame.encoding,
        slot.width,
        slot.height,
        slot.stride,
        slot.timestamp_ns as f64 * 1e-9,
        slot.depth_scale,
    )?;
    let intrinsics = (slot.fx.is_finite()
        && slot.fy.is_finite()
        && slot.cx.is_finite()
        && slot.cy.is_finite()
        && slot.fx > 1.0
        && slot.fy > 1.0)
        .then_some(CameraIntrinsics {
            width: slot.width,
            height: slot.height,
            fx: slot.fx,
            fy: slot.fy,
            cx: slot.cx,
            cy: slot.cy,
            depth_scale: buffer.scale_m,
            dist: [
                slot.dist_k1,
                slot.dist_k2,
                slot.dist_p1,
                slot.dist_p2,
                slot.dist_k3,
            ],
        });
    Some(DepthFrameSample {
        sequence: frame.sequence,
        source_generation: frame.source_generation,
        buffer,
        intrinsics,
    })
}

#[cfg(any(unix, test))]
pub(crate) mod ring {
    use super::*;
    use lingtu_zenoh_bus::camera_shm::RingFrameReaderCore;

    #[derive(Default)]
    pub(crate) struct DepthRing(RingFrameReaderCore);

    impl DepthRing {
        /// Read from a live SHM region or an in-memory ring with the same layout.
        ///
        /// # Safety
        /// `base` must be readable for `len` bytes.
        pub(crate) unsafe fn read_latest(
            &mut self,
            base: *const u8,
            len: usize,
            now_ns: u64,
            max_age_ns: u64,
        ) -> Option<DepthFrameSample> {
            self.0
                .read_latest(base, len, STREAM_KIND_DEPTH, now_ns, max_age_ns, |_, _| true)
                .and_then(to_depth_sample)
        }
    }
}

pub struct DepthShmReader(#[cfg(unix)] CameraShmReader);

impl DepthShmReader {
    pub fn new(name: &str) -> Result<Self, String> {
        #[cfg(unix)]
        {
            CameraShmReader::new(name).map(Self)
        }
        #[cfg(not(unix))]
        {
            let _ = name;
            Err("depth POSIX SHM requires Unix".to_owned())
        }
    }

    pub fn read_latest(&mut self, now_ns: u64, max_age_ns: u64) -> Option<DepthFrameSample> {
        #[cfg(unix)]
        {
            self.0
                .read_latest(STREAM_KIND_DEPTH, now_ns, max_age_ns, |_, _| true)
                .and_then(to_depth_sample)
        }
        #[cfg(not(unix))]
        {
            let _ = (now_ns, max_age_ns);
            None
        }
    }
}
