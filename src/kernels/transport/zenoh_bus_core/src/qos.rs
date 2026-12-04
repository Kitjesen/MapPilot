//! Named QoS profiles mirroring `src/transport/dds/profile.hpp` and `qos.hpp`.
//! Discriminant values match `lingtu::dds::QosProfile` 1:1 across C ABI.

use zenoh::qos::{CongestionControl, Priority};

#[repr(u32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QosProfile {
    Default = 0,
    SensorStream = 1,
    RawLidarStream = 2,
    HighFreqState = 3,
    LocalizationHealth = 4,
    ControlCommand = 5,
    FinalVelocityCommand = 6,
    CommandRequest = 7,
    CommandAck = 8,
    OperatorMotionControl = 9,
    OperatorMotionSample = 10,
    OperatorMotionAck = 11,
    OperatorMotionStatus = 12,
    InspectionEvidence = 13,
    TaskEvent = 14,
    CameraStream = 15,
    CameraInfo = 16,
    GlobalPath = 17,
    SystemStatus = 18,
    Event = 19,
    MapGrid = 20,
    LocalRiskGrid = 21,
    TfDynamic = 22,
    TfStatic = 23,
    LidarPointcloud = 24,
    MapCloud = 25,
    MapScene = 26,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QosSpec {
    pub reliable: bool,
    pub transient_local: bool,
    pub history: usize,
    pub priority: Priority,
    pub congestion: CongestionControl,
    pub prefer_shm: bool,
}

impl QosProfile {
    pub fn from_u32(v: u32) -> Self {
        match v {
            1 => Self::SensorStream,
            2 => Self::RawLidarStream,
            3 => Self::HighFreqState,
            4 => Self::LocalizationHealth,
            5 => Self::ControlCommand,
            6 => Self::FinalVelocityCommand,
            7 => Self::CommandRequest,
            8 => Self::CommandAck,
            9 => Self::OperatorMotionControl,
            10 => Self::OperatorMotionSample,
            11 => Self::OperatorMotionAck,
            12 => Self::OperatorMotionStatus,
            13 => Self::InspectionEvidence,
            14 => Self::TaskEvent,
            15 => Self::CameraStream,
            16 => Self::CameraInfo,
            17 => Self::GlobalPath,
            18 => Self::SystemStatus,
            19 => Self::Event,
            20 => Self::MapGrid,
            21 => Self::LocalRiskGrid,
            22 => Self::TfDynamic,
            23 => Self::TfStatic,
            24 => Self::LidarPointcloud,
            25 => Self::MapCloud,
            26 => Self::MapScene,
            _ => Self::Default,
        }
    }

    pub fn spec(self) -> QosSpec {
        let mk = |reliable: bool,
                  transient_local: bool,
                  history: usize,
                  priority: Priority,
                  prefer_shm: bool| QosSpec {
            reliable,
            transient_local,
            history: history.max(1),
            priority,
            congestion: if reliable {
                CongestionControl::Block
            } else {
                CongestionControl::Drop
            },
            prefer_shm,
        };
        match self {
            Self::Default => mk(true, false, 16, Priority::Data, false),
            Self::SensorStream => mk(false, false, 256, Priority::Data, true),
            Self::RawLidarStream => mk(false, false, 2, Priority::RealTime, true),
            Self::HighFreqState => mk(false, false, 5, Priority::RealTime, false),
            Self::LocalizationHealth => mk(true, false, 10, Priority::DataHigh, false),
            Self::ControlCommand => mk(true, false, 1, Priority::InteractiveHigh, false),
            Self::FinalVelocityCommand => mk(false, false, 1, Priority::RealTime, false),
            Self::CommandRequest => mk(true, false, 32, Priority::InteractiveHigh, false),
            Self::CommandAck => mk(true, true, 64, Priority::InteractiveHigh, false),
            Self::OperatorMotionControl => mk(true, false, 32, Priority::InteractiveHigh, false),
            Self::OperatorMotionSample => mk(false, false, 1, Priority::RealTime, false),
            Self::OperatorMotionAck => mk(true, true, 64, Priority::InteractiveHigh, false),
            Self::OperatorMotionStatus => mk(true, true, 1, Priority::DataHigh, false),
            Self::InspectionEvidence => mk(true, true, 32, Priority::DataHigh, false),
            Self::TaskEvent => mk(true, true, 512, Priority::DataHigh, false),
            Self::CameraStream => mk(false, false, 1, Priority::Data, true),
            Self::CameraInfo => mk(true, true, 1, Priority::Data, false),
            Self::GlobalPath => mk(true, true, 1, Priority::DataHigh, false),
            Self::SystemStatus => mk(true, true, 1, Priority::DataHigh, false),
            Self::Event => mk(true, true, 1, Priority::DataHigh, false),
            Self::MapGrid => mk(true, true, 1, Priority::Data, true),
            Self::LocalRiskGrid => mk(false, false, 1, Priority::RealTime, true),
            Self::TfDynamic => mk(false, false, 100, Priority::DataHigh, false),
            Self::TfStatic => mk(true, true, 1, Priority::DataHigh, false),
            Self::LidarPointcloud => mk(false, false, 2, Priority::Data, true),
            Self::MapCloud => mk(false, false, 1, Priority::Data, true),
            Self::MapScene => mk(true, true, 1, Priority::Data, true),
        }
    }
}
