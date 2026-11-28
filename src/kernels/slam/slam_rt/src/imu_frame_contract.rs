#![forbid(unsafe_code)]

//! IMU frame identifier contract ported from
//! `src/localization/slam/cpp/imu_frame_contract.hpp`.

pub const IMU_FRAME_ID: &str = "imu_link";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ImuFrameValidation {
    Accepted,
    Missing,
    Mismatch,
}

pub fn validate_imu_frame(frame_id: Option<&str>) -> ImuFrameValidation {
    match frame_id {
        None | Some("") => ImuFrameValidation::Missing,
        Some(id) if id == IMU_FRAME_ID => ImuFrameValidation::Accepted,
        Some(_) => ImuFrameValidation::Mismatch,
    }
}

pub fn imu_frame_rejection_reason(validation: ImuFrameValidation) -> &'static str {
    match validation {
        ImuFrameValidation::Missing => "imu_frame_missing",
        ImuFrameValidation::Mismatch => "imu_frame_mismatch",
        ImuFrameValidation::Accepted => "",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_cpp_imu_frame_contract() {
        assert_eq!(
            validate_imu_frame(Some("imu_link")),
            ImuFrameValidation::Accepted
        );
        assert_eq!(validate_imu_frame(None), ImuFrameValidation::Missing);
        assert_eq!(validate_imu_frame(Some("")), ImuFrameValidation::Missing);
        assert_eq!(
            validate_imu_frame(Some("lidar_link")),
            ImuFrameValidation::Mismatch
        );
        assert_eq!(
            validate_imu_frame(Some("/imu_link")),
            ImuFrameValidation::Mismatch
        );
        assert_eq!(
            imu_frame_rejection_reason(ImuFrameValidation::Missing),
            "imu_frame_missing"
        );
        assert_eq!(
            imu_frame_rejection_reason(ImuFrameValidation::Mismatch),
            "imu_frame_mismatch"
        );
        assert!(imu_frame_rejection_reason(ImuFrameValidation::Accepted).is_empty());
    }
}
