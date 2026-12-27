//! Strict parser for independent pose-graph constraints
//! (`LINGTU_PGO_CONSTRAINTS_V1`), matching `constraints.cpp` and `assembly.cpp`.
//!
//! Pure safe Rust (`0 unsafe`, `std` only).

use std::fs::File;
use std::io::{BufRead, BufReader};
use std::path::Path;

use crate::pgo::{valid_information_upper, LtMapOptEdge, LT_MAP_OPT_KERNEL_L2};
use crate::se3::LtMapOptPose;

pub const CONSTRAINTS_HEADER: [&str; 4] = [
    "LINGTU_PGO_CONSTRAINTS_V1",
    "T_from_to tx ty tz qw qx qy qz",
    "RIGHT_TANGENT omega_x omega_y omega_z upsilon_x upsilon_y upsilon_z",
    "UPPER_TRIANGLE row_major 21",
];

fn parse_double(token: &str, line: usize) -> Result<f64, String> {
    let value: f64 = token
        .parse()
        .map_err(|_| format!("invalid finite number on constraints line {line}"))?;
    if !value.is_finite() {
        return Err(format!("invalid finite number on constraints line {line}"));
    }
    Ok(value)
}

fn parse_index(token: &str, line: usize) -> Result<usize, String> {
    if token.is_empty() || token.starts_with('-') || token.starts_with('+') {
        return Err(format!("invalid index on constraints line {line}"));
    }
    token
        .parse::<usize>()
        .map_err(|_| format!("invalid index on constraints line {line}"))
}

/// Reads and strictly validates all pose-graph edges in `LINGTU_PGO_CONSTRAINTS_V1` format.
pub fn read_constraints(path: &Path) -> Result<Vec<LtMapOptEdge>, String> {
    let file = File::open(path)
        .map_err(|_| format!("failed to open constraints file: {}", path.display()))?;
    let mut reader = BufReader::new(file);
    let mut line = String::new();

    for (i, expected) in CONSTRAINTS_HEADER.iter().enumerate() {
        line.clear();
        let n = reader
            .read_line(&mut line)
            .map_err(|_| "constraints header is incomplete".to_string())?;
        if n == 0 {
            return Err("constraints header is incomplete".to_string());
        }
        let trimmed = line.trim_end_matches(&['\r', '\n'][..]);
        if trimmed != *expected {
            return Err(format!("constraints header mismatch on line {}", i + 1));
        }
    }

    let mut constraints = Vec::new();
    let mut line_number = CONSTRAINTS_HEADER.len();
    loop {
        line.clear();
        let n = reader
            .read_line(&mut line)
            .map_err(|e| format!("failed reading constraints file: {e}"))?;
        if n == 0 {
            break;
        }
        line_number += 1;
        let trimmed = line.trim_end_matches(&['\r', '\n'][..]);
        if trimmed.is_empty() {
            continue;
        }
        let row: Vec<&str> = trimmed.split_ascii_whitespace().collect();
        if row.len() != 30 {
            return Err(format!(
                "constraints row must contain 30 fields on line {line_number}"
            ));
        }
        let from_index = parse_index(row[0], line_number)?;
        let to_index = parse_index(row[1], line_number)?;
        let x = parse_double(row[2], line_number)?;
        let y = parse_double(row[3], line_number)?;
        let z = parse_double(row[4], line_number)?;
        let qw = parse_double(row[5], line_number)?;
        let qx = parse_double(row[6], line_number)?;
        let qy = parse_double(row[7], line_number)?;
        let qz = parse_double(row[8], line_number)?;
        let qnorm = (qw * qw + qx * qx + qy * qy + qz * qz).sqrt();
        if !qnorm.is_finite() || !(0.9..=1.1).contains(&qnorm) {
            return Err(format!(
                "constraint quaternion is not unit length on line {line_number}"
            ));
        }
        let mut info = [0.0_f64; 21];
        for (i, slot) in info.iter_mut().enumerate() {
            *slot = parse_double(row[9 + i], line_number)?;
        }
        if !valid_information_upper(&info) {
            return Err(format!(
                "constraint information must be finite, nonzero, and PSD on line {line_number}"
            ));
        }
        constraints.push(LtMapOptEdge {
            from_index,
            to_index,
            pose_from_to: LtMapOptPose {
                x,
                y,
                z,
                qw: qw / qnorm,
                qx: qx / qnorm,
                qy: qy / qnorm,
                qz: qz / qnorm,
            },
            information_upper: info,
            robust_kernel: LT_MAP_OPT_KERNEL_L2,
            _pad: 0,
            robust_delta: 0.0,
        });
    }
    Ok(constraints)
}
