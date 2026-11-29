#![forbid(unsafe_code)]

//! Zenoh publisher for typed Thermal, Acoustic, and Semantic measurements (`measurement_dds_writer.cpp`).

use std::sync::Arc;

use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, TypedPublisher};

use crate::measurement_protocol::{MeasurementModality, MeasurementRecord};

pub struct MeasurementDdsWriter {
    _session: Arc<BusSession>,
    thermal: TypedPublisher<msg::ThermalImage>,
    acoustic: TypedPublisher<msg::AcousticBlock>,
    semantic: TypedPublisher<msg::SemanticImage>,
}

impl MeasurementDdsWriter {
    pub fn new(domain_id: i32) -> Result<Self, String> {
        Self::with_session(Arc::new(BusSession::open(domain_id, None)?))
    }

    pub fn with_session(session: Arc<BusSession>) -> Result<Self, String> {
        let thermal = session.declare_typed_publisher::<msg::ThermalImage>(
            topics::SENSOR_THERMAL.wire_key,
            topics::SENSOR_THERMAL.qos,
        )?;
        let acoustic = session.declare_typed_publisher::<msg::AcousticBlock>(
            topics::SENSOR_ACOUSTIC.wire_key,
            topics::SENSOR_ACOUSTIC.qos,
        )?;
        let semantic = session.declare_typed_publisher::<msg::SemanticImage>(
            topics::SENSOR_SEMANTIC.wire_key,
            topics::SENSOR_SEMANTIC.qos,
        )?;
        Ok(Self {
            _session: session,
            thermal,
            acoustic,
            semantic,
        })
    }

    pub fn write(&self, r: &MeasurementRecord) -> Result<(), String> {
        let header = msg::Header {
            stamp: msg::Time {
                sec: (r.sim_time_ns / 1_000_000_000) as i32,
                nanosec: (r.sim_time_ns % 1_000_000_000) as u32,
            },
            frame_id: r.frame_id.clone(),
        };
        let identity = msg::MeasurementIdentity {
            product_session_id: r.product_session_id.clone(),
            session_id: r.session_id.clone(),
            instance_id: r.instance_id.clone(),
            model_generation: r.model_generation,
            reset_generation: r.reset_generation,
            sample_sequence: r.sequence,
            sim_time_ns: r.sim_time_ns,
        };
        match r.modality {
            MeasurementModality::Thermal => {
                let message = msg::ThermalImage {
                    sensor_id: r.sensor_id.clone(),
                    header,
                    identity,
                    width: r.columns,
                    height: r.rows,
                    temperature_k: r.primary.clone(),
                    valid_mask: r.valid_mask.clone(),
                    metadata_json: r.metadata_json.clone(),
                };
                self.thermal
                    .publish(&message)
                    .map_err(|e| format!("publish(thermal): {e}"))
            }
            MeasurementModality::Acoustic => {
                let message = msg::AcousticBlock {
                    sensor_id: r.sensor_id.clone(),
                    header,
                    identity,
                    sample_rate_hz: r.sample_rate_hz,
                    channels: r.rows,
                    samples: r.columns,
                    pressure_pa: r.primary.clone(),
                    valid_mask: r.valid_mask.clone(),
                    voltage_v: r.voltage_v.clone(),
                    metadata_json: r.metadata_json.clone(),
                };
                self.acoustic
                    .publish(&message)
                    .map_err(|e| format!("publish(acoustic): {e}"))
            }
            MeasurementModality::Semantic => {
                let message = msg::SemanticImage {
                    sensor_id: r.sensor_id.clone(),
                    header,
                    identity,
                    width: r.columns,
                    height: r.rows,
                    class_ids: r.class_ids.clone(),
                    instance_ids: r.instance_ids.clone(),
                    valid_mask: r.valid_mask.clone(),
                    metadata_json: r.metadata_json.clone(),
                };
                self.semantic
                    .publish(&message)
                    .map_err(|e| format!("publish(semantic): {e}"))
            }
        }
    }
}
