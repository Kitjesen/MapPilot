#![forbid(unsafe_code)]

//! LTM1 binary measurement protocol codec and per-sensor stream validator.

use std::collections::HashMap;

pub const MEASUREMENT_HEADER_BYTES: usize = 76;
pub const MAX_MEASUREMENT_PAYLOAD_BYTES: u32 = 32 * 1024 * 1024;
pub const MAX_MEASUREMENT_METADATA_BYTES: u32 = 1024 * 1024;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum MeasurementModality {
    Thermal = 1,
    Acoustic = 2,
    Semantic = 3,
}

impl MeasurementModality {
    pub fn from_u16(value: u16) -> Option<Self> {
        match value {
            1 => Some(Self::Thermal),
            2 => Some(Self::Acoustic),
            3 => Some(Self::Semantic),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct MeasurementRecord {
    pub modality: MeasurementModality,
    pub product_session_id: String,
    pub session_id: String,
    pub instance_id: String,
    pub sensor_id: String,
    pub frame_id: String,
    pub model_generation: u64,
    pub reset_generation: u64,
    pub sequence: u64,
    pub sim_time_ns: u64,
    pub rows: u32,
    pub columns: u32,
    pub sample_rate_hz: u32,
    /// Empty `voltage_v` means bit0 was absent. Semantic IDs never pass through float.
    pub primary: Vec<f32>,
    pub voltage_v: Vec<f32>,
    pub class_ids: Vec<u32>,
    pub instance_ids: Vec<u32>,
    pub valid_mask: Vec<u8>,
    pub metadata_json: String,
}

impl Default for MeasurementRecord {
    fn default() -> Self {
        Self {
            modality: MeasurementModality::Thermal,
            product_session_id: String::new(),
            session_id: String::new(),
            instance_id: String::new(),
            sensor_id: String::new(),
            frame_id: String::new(),
            model_generation: 0,
            reset_generation: 0,
            sequence: 0,
            sim_time_ns: 0,
            rows: 0,
            columns: 0,
            sample_rate_hz: 0,
            primary: Vec::new(),
            voltage_v: Vec::new(),
            class_ids: Vec::new(),
            instance_ids: Vec::new(),
            valid_mask: Vec::new(),
            metadata_json: String::new(),
        }
    }
}

fn require(ok: bool, message: &str) -> Result<(), String> {
    if ok {
        Ok(())
    } else {
        Err(format!("LTM1: {message}"))
    }
}

fn is_ltm_whitespace(c: char) -> bool {
    let cp = c as u32;
    (9..=13).contains(&cp)
        || (0x1c..=0x20).contains(&cp)
        || cp == 0x85
        || cp == 0xa0
        || cp == 0x1680
        || (0x2000..=0x200a).contains(&cp)
        || matches!(cp, 0x2028 | 0x2029 | 0x202f | 0x205f | 0x3000)
}

fn valid_text_bytes(raw: &[u8], identifier: bool) -> Option<String> {
    if raw.is_empty() || (identifier && raw.len() > 255) {
        return None;
    }
    let s = std::str::from_utf8(raw).ok()?;
    if s.contains('\0') {
        return None;
    }
    if identifier {
        let first = s.chars().next()?;
        let last = s.chars().next_back()?;
        if is_ltm_whitespace(first) || is_ltm_whitespace(last) {
            return None;
        }
    }
    Some(s.to_owned())
}

fn valid_text_str(s: &str, identifier: bool) -> bool {
    if s.is_empty() || (identifier && s.len() > 255) || s.contains('\0') {
        return false;
    }
    if identifier {
        let Some(first) = s.chars().next() else {
            return false;
        };
        let Some(last) = s.chars().next_back() else {
            return false;
        };
        if is_ltm_whitespace(first) || is_ltm_whitespace(last) {
            return false;
        }
    }
    true
}

pub fn decode_measurement_payload(payload: &[u8]) -> Result<MeasurementRecord, String> {
    require(
        payload.len() >= MEASUREMENT_HEADER_BYTES
            && payload.len() <= MAX_MEASUREMENT_PAYLOAD_BYTES as usize,
        "payload outside 76-byte/32 MiB limits",
    )?;
    require(&payload[0..4] == b"LTM1", "bad magic")?;

    let u16_at = |o: usize| u16::from_le_bytes([payload[o], payload[o + 1]]);
    let u32_at = |o: usize| {
        u32::from_le_bytes([payload[o], payload[o + 1], payload[o + 2], payload[o + 3]])
    };
    let u64_at = |o: usize| {
        u64::from_le_bytes([
            payload[o],
            payload[o + 1],
            payload[o + 2],
            payload[o + 3],
            payload[o + 4],
            payload[o + 5],
            payload[o + 6],
            payload[o + 7],
        ])
    };
    let f32_at = |o: usize| {
        f32::from_le_bytes([payload[o], payload[o + 1], payload[o + 2], payload[o + 3]])
    };

    require(u16_at(4) == 1, "unsupported version")?;
    let modality = MeasurementModality::from_u16(u16_at(6))
        .ok_or_else(|| "LTM1: unknown modality".to_owned())?;
    let header_bytes = u32_at(8) as u64;
    let metadata_bytes = u32_at(12);
    require(
        metadata_bytes > 0 && metadata_bytes <= MAX_MEASUREMENT_METADATA_BYTES,
        "metadata outside 1-byte/1 MiB limits",
    )?;

    let rows = u32_at(16);
    let columns = u32_at(20);
    let sample_rate_hz = u32_at(24);
    let flags = u32_at(28);
    let acoustic = modality == MeasurementModality::Acoustic;
    let semantic = modality == MeasurementModality::Semantic;

    require(rows > 0 && columns > 0, "shape must be positive")?;
    require(
        if acoustic {
            sample_rate_hz > 0
        } else {
            sample_rate_hz == 0
        },
        "invalid sample rate for modality",
    )?;
    require(
        if acoustic { flags <= 1 } else { flags == 0 },
        "unsupported flags",
    )?;

    let n = (rows as u64) * (columns as u64);
    let stride: u64 = if semantic || flags == 1 { 9 } else { 5 };
    require(
        n <= (MAX_MEASUREMENT_PAYLOAD_BYTES as u64) / stride,
        "shape exceeds payload limit",
    )?;

    let model_generation = u64_at(32);
    let reset_generation = u64_at(40);
    let sequence = u64_at(48);
    let sim_time_ns = u64_at(56);
    require(sequence <= u32::MAX as u64, "sequence exceeds LTU1 uint32")?;
    require(
        sim_time_ns / 1_000_000_000 <= i32::MAX as u64,
        "time outside IDL int32 seconds",
    )?;
    require(
        payload[74] == 0 && payload[75] == 0,
        "reserved bytes must be zero",
    )?;

    let mut lengths = [0usize; 5];
    let mut total_header = MEASUREMENT_HEADER_BYTES;
    for (i, slot) in lengths.iter_mut().enumerate() {
        let len = u16_at(64 + i * 2) as usize;
        require(len > 0 && len <= 255, "identifier length outside 1..255")?;
        *slot = len;
        total_header += len;
    }
    require(
        header_bytes == total_header as u64,
        "header_bytes disagrees with identifier lengths",
    )?;
    let expected_size = header_bytes + (metadata_bytes as u64) + n * stride;
    require(
        expected_size == payload.len() as u64,
        "payload size/shape mismatch",
    )?;

    let mut offset = MEASUREMENT_HEADER_BYTES;
    let mut ids = Vec::with_capacity(5);
    for len in lengths {
        let s = valid_text_bytes(&payload[offset..offset + len], true)
            .ok_or_else(|| "LTM1: identifier must be trimmed nonempty UTF-8 without NUL".to_owned())?;
        ids.push(s);
        offset += len;
    }
    let metadata_json = valid_text_bytes(&payload[offset..offset + metadata_bytes as usize], false)
        .ok_or_else(|| "LTM1: metadata must be UTF-8 without NUL".to_owned())?;
    offset += metadata_bytes as usize;

    let count = n as usize;
    let mask_offset = offset + count * 4;
    let secondary_offset = mask_offset + count;
    let valid_mask = payload[mask_offset..mask_offset + count].to_vec();

    let mut primary = Vec::new();
    let mut voltage_v = Vec::new();
    let mut class_ids = Vec::new();
    let mut instance_ids = Vec::new();
    if semantic {
        class_ids.reserve(count);
        instance_ids.reserve(count);
    } else {
        primary.reserve(count);
        if flags == 1 {
            voltage_v.reserve(count);
        }
    }

    for (i, &m) in valid_mask.iter().enumerate() {
        require(m <= 1, "mask must contain only 0 or 1")?;
        if semantic {
            let cls = u32_at(offset + i * 4);
            let inst = u32_at(secondary_offset + i * 4);
            let ok = if m != 0 {
                cls > 0 && inst > 0 && cls <= 0x7fff_ffff && inst <= 0x7fff_ffff
            } else {
                cls == 0 && inst == 0
            };
            require(ok, "invalid semantic labels")?;
            class_ids.push(cls);
            instance_ids.push(inst);
        } else {
            let value = f32_at(offset + i * 4);
            let ok = if m != 0 {
                value.is_finite() && (acoustic || value > 0.0)
            } else {
                value.is_nan()
            };
            require(
                ok,
                "valid values must be finite (Kelvin >0), invalid values NaN",
            )?;
            primary.push(value);
            if flags == 1 {
                let volts = f32_at(secondary_offset + i * 4);
                let volts_ok = if m != 0 {
                    volts.is_finite()
                } else {
                    volts.is_nan()
                };
                require(volts_ok, "invalid voltage/mask value")?;
                voltage_v.push(volts);
            }
        }
    }

    let mut id_iter = ids.into_iter();
    Ok(MeasurementRecord {
        modality,
        product_session_id: id_iter.next().unwrap(),
        session_id: id_iter.next().unwrap(),
        instance_id: id_iter.next().unwrap(),
        sensor_id: id_iter.next().unwrap(),
        frame_id: id_iter.next().unwrap(),
        model_generation,
        reset_generation,
        sequence,
        sim_time_ns,
        rows,
        columns,
        sample_rate_hz,
        primary,
        voltage_v,
        class_ids,
        instance_ids,
        valid_mask,
        metadata_json,
    })
}

pub fn encode_measurement_payload(r: &MeasurementRecord) -> Result<Vec<u8>, String> {
    let acoustic = r.modality == MeasurementModality::Acoustic;
    let semantic = r.modality == MeasurementModality::Semantic;
    require(r.rows > 0 && r.columns > 0, "shape must be positive")?;
    require(
        if acoustic {
            r.sample_rate_hz > 0
        } else {
            r.sample_rate_hz == 0
        },
        "invalid sample rate for modality",
    )?;
    let voltage = !r.voltage_v.is_empty();
    require(acoustic || !voltage, "voltage only belongs to acoustic")?;
    let n = (r.rows as u64) * (r.columns as u64);
    let stride: u64 = if semantic || voltage { 9 } else { 5 };
    require(
        n <= (MAX_MEASUREMENT_PAYLOAD_BYTES as u64) / stride,
        "shape exceeds payload limit",
    )?;
    require(r.valid_mask.len() as u64 == n, "mask size/shape mismatch")?;
    require(
        if semantic {
            r.class_ids.len() as u64 == n
                && r.instance_ids.len() as u64 == n
                && r.primary.is_empty()
        } else {
            r.primary.len() as u64 == n && r.class_ids.is_empty() && r.instance_ids.is_empty()
        },
        "array size/modality mismatch",
    )?;
    require(
        !voltage || r.voltage_v.len() as u64 == n,
        "voltage size/shape mismatch",
    )?;

    let ids = [
        &r.product_session_id,
        &r.session_id,
        &r.instance_id,
        &r.sensor_id,
        &r.frame_id,
    ];
    let mut header = MEASUREMENT_HEADER_BYTES;
    for id in &ids {
        require(
            valid_text_str(id, true),
            "identifier must be trimmed nonempty UTF-8 without NUL",
        )?;
        header += id.len();
    }
    require(
        !r.metadata_json.is_empty() && r.metadata_json.len() <= MAX_MEASUREMENT_METADATA_BYTES as usize,
        "metadata outside 1-byte/1 MiB limits",
    )?;
    let total_size = (header as u64) + (r.metadata_json.len() as u64) + n * stride;
    require(
        total_size <= MAX_MEASUREMENT_PAYLOAD_BYTES as u64,
        "payload exceeds 32 MiB",
    )?;
    require(
        valid_text_str(&r.metadata_json, false),
        "metadata must be UTF-8 without NUL",
    )?;
    require(r.sequence <= u32::MAX as u64, "sequence exceeds LTU1 uint32")?;
    require(
        r.sim_time_ns / 1_000_000_000 <= i32::MAX as u64,
        "time outside IDL int32 seconds",
    )?;

    for i in 0..(n as usize) {
        let mask = r.valid_mask[i];
        require(mask <= 1, "mask must contain only 0 or 1")?;
        if semantic {
            let cls = r.class_ids[i];
            let inst = r.instance_ids[i];
            let ok = if mask != 0 {
                cls > 0 && inst > 0 && cls <= 0x7fff_ffff && inst <= 0x7fff_ffff
            } else {
                cls == 0 && inst == 0
            };
            require(ok, "invalid semantic labels")?;
        } else {
            let value = r.primary[i];
            let ok = if mask != 0 {
                value.is_finite() && (acoustic || value > 0.0)
            } else {
                value.is_nan()
            };
            require(
                ok,
                "valid values must be finite (Kelvin >0), invalid values NaN",
            )?;
            if voltage {
                let volts = r.voltage_v[i];
                let ok_v = if mask != 0 {
                    volts.is_finite()
                } else {
                    volts.is_nan()
                };
                require(ok_v, "invalid voltage/mask value")?;
            }
        }
    }

    let mut out = Vec::with_capacity(total_size as usize);
    out.extend_from_slice(b"LTM1");
    out.extend_from_slice(&1u16.to_le_bytes());
    out.extend_from_slice(&(r.modality as u16).to_le_bytes());
    out.extend_from_slice(&(header as u32).to_le_bytes());
    out.extend_from_slice(&(r.metadata_json.len() as u32).to_le_bytes());
    out.extend_from_slice(&r.rows.to_le_bytes());
    out.extend_from_slice(&r.columns.to_le_bytes());
    out.extend_from_slice(&r.sample_rate_hz.to_le_bytes());
    out.extend_from_slice(&(if voltage { 1u32 } else { 0u32 }).to_le_bytes());
    out.extend_from_slice(&r.model_generation.to_le_bytes());
    out.extend_from_slice(&r.reset_generation.to_le_bytes());
    out.extend_from_slice(&r.sequence.to_le_bytes());
    out.extend_from_slice(&r.sim_time_ns.to_le_bytes());
    for id in &ids {
        out.extend_from_slice(&(id.len() as u16).to_le_bytes());
    }
    out.extend_from_slice(&0u16.to_le_bytes());
    for id in &ids {
        out.extend_from_slice(id.as_bytes());
    }
    out.extend_from_slice(r.metadata_json.as_bytes());
    if semantic {
        for &v in &r.class_ids {
            out.extend_from_slice(&v.to_le_bytes());
        }
    } else {
        for &v in &r.primary {
            out.extend_from_slice(&v.to_le_bytes());
        }
    }
    out.extend_from_slice(&r.valid_mask);
    if semantic {
        for &v in &r.instance_ids {
            out.extend_from_slice(&v.to_le_bytes());
        }
    } else if voltage {
        for &v in &r.voltage_v {
            out.extend_from_slice(&v.to_le_bytes());
        }
    }
    Ok(out)
}

#[derive(Debug, Clone)]
struct SensorState {
    modality: MeasurementModality,
    instance_id: String,
    frame_id: String,
    model_generation: u64,
    reset_generation: u64,
    sequence: u64,
    sim_time_ns: u64,
    columns: u32,
    sample_rate_hz: u32,
}

#[derive(Debug, Clone)]
pub struct MeasurementStreamValidator {
    product_session_id: String,
    session_id: String,
    sensors: HashMap<String, SensorState>,
}

impl MeasurementStreamValidator {
    pub fn new(
        expected_product_session_id: impl Into<String>,
        expected_session_id: impl Into<String>,
    ) -> Self {
        Self {
            product_session_id: expected_product_session_id.into(),
            session_id: expected_session_id.into(),
            sensors: HashMap::new(),
        }
    }

    pub fn accept(&mut self, r: &MeasurementRecord) -> Result<(), String> {
        if self.product_session_id.is_empty() || r.product_session_id != self.product_session_id {
            return Err("measurement product session id mismatch".to_owned());
        }
        if self.session_id.is_empty() || r.session_id != self.session_id {
            return Err("measurement source session id mismatch".to_owned());
        }
        if let Some(prev) = self.sensors.get(&r.sensor_id) {
            if r.instance_id != prev.instance_id
                || r.frame_id != prev.frame_id
                || r.modality != prev.modality
            {
                return Err("measurement sensor instance/frame/modality changed".to_owned());
            }
            if r.model_generation < prev.model_generation
                || (r.model_generation == prev.model_generation
                    && r.reset_generation < prev.reset_generation)
            {
                return Err("measurement generation moved backward".to_owned());
            }
            let same_generation = r.model_generation == prev.model_generation
                && r.reset_generation == prev.reset_generation;
            if same_generation {
                if r.sequence <= prev.sequence || r.sim_time_ns <= prev.sim_time_ns {
                    return Err(
                        "measurement sequence/time must increase within generation".to_owned(),
                    );
                }
                if r.modality == MeasurementModality::Acoustic {
                    let min_delta =
                        (prev.columns as u64) * 1_000_000_000 / (prev.sample_rate_hz as u64);
                    if r.sim_time_ns - prev.sim_time_ns < min_delta {
                        return Err(
                            "measurement acoustic blocks overlap their sample duration".to_owned(),
                        );
                    }
                }
            }
        }
        self.sensors.insert(
            r.sensor_id.clone(),
            SensorState {
                modality: r.modality,
                instance_id: r.instance_id.clone(),
                frame_id: r.frame_id.clone(),
                model_generation: r.model_generation,
                reset_generation: r.reset_generation,
                sequence: r.sequence,
                sim_time_ns: r.sim_time_ns,
                columns: r.columns,
                sample_rate_hz: r.sample_rate_hz,
            },
        );
        Ok(())
    }
}
