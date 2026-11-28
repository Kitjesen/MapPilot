#![forbid(unsafe_code)]

//! LTLIO localizability geometry JSON serializer ported from
//! `src/localization/slam/cpp/ltlio_geometry_json.hpp`.

use std::fmt::Write;

use crate::json_escape::json_escape;
use crate::types::SlamOutputs;

fn push_number(out: &mut String, value: f64) {
    if value.is_finite() {
        let _ = write!(out, "{value}");
    } else {
        out.push_str("null");
    }
}

fn push_values(out: &mut String, data: &[f64; 6]) {
    out.push('[');
    for (axis, &value) in data.iter().enumerate() {
        if axis > 0 {
            out.push(',');
        }
        push_number(out, value);
    }
    out.push(']');
}

fn push_quoted(out: &mut String, text: &str) {
    out.push('"');
    out.push_str(&json_escape(text));
    out.push('"');
}

/// Shared by the native status publisher and diagnostics contract tests.
pub fn ltlio_geometry_json(out: &SlamOutputs) -> String {
    let mut json = String::with_capacity(512);
    let _ = write!(
        json,
        "{{\"available\":{},\"detected\":{},\"degenerate_dof_count\":{},\"direction_frame\":\"imu\",\"condition_number\":",
        out.ltlio_geometry_available,
        out.ltlio_degeneracy_detected,
        out.ltlio_degenerate_dof_count
    );
    if out.ltlio_geometry_available {
        push_number(&mut json, out.ltlio_condition_number);
    } else {
        json.push_str("null");
    }
    json.push_str(",\"min_eigenvalue\":");
    if out.ltlio_geometry_available {
        push_number(&mut json, out.ltlio_min_eigenvalue);
    } else {
        json.push_str("null");
    }
    json.push_str(",\"max_eigenvalue\":");
    if out.ltlio_geometry_available {
        push_number(&mut json, out.ltlio_max_eigenvalue);
    } else {
        json.push_str("null");
    }
    json.push_str(",\"rotation_scale_m\":");
    if out.ltlio_geometry_available {
        push_number(&mut json, out.ltlio_rotation_scale_m);
    } else {
        json.push_str("null");
    }
    json.push_str(",\"eigenvalues\":");
    if out.ltlio_geometry_available {
        push_values(&mut json, &out.ltlio_geometry_eigenvalues);
    } else {
        json.push_str("null");
    }
    json.push_str(",\"principal_directions\":");
    if out.ltlio_geometry_available {
        json.push('[');
        for (mode, dir) in out.ltlio_principal_directions.iter().enumerate() {
            if mode > 0 {
                json.push(',');
            }
            push_values(&mut json, dir);
        }
        json.push(']');
    } else {
        json.push_str("null");
    }
    json.push_str(",\"categories\":");
    if out.ltlio_geometry_available {
        json.push('[');
        for (mode, category) in out.ltlio_geometry_categories.iter().enumerate() {
            if mode > 0 {
                json.push(',');
            }
            push_quoted(&mut json, category);
        }
        json.push(']');
    } else {
        json.push_str("null");
    }
    json.push_str(",\"support_ratios\":");
    if out.ltlio_geometry_available {
        push_values(&mut json, &out.ltlio_geometry_support_ratios);
    } else {
        json.push_str("null");
    }
    let _ = write!(
        json,
        ",\"update_applied\":{},\"guidance\":",
        out.ltlio_geometry_update_applied
    );
    push_quoted(&mut json, &out.ltlio_geometry_guidance);
    json.push_str(",\"effective_ratio\":");
    push_number(&mut json, out.ltlio_effective_ratio);
    json.push_str(",\"pos_cov_trace\":");
    push_number(&mut json, out.ltlio_pos_cov_trace);
    let _ = write!(
        json,
        ",\"iter_num\":{},\"converged\":{}}}",
        out.ltlio_iter_num, out.ltlio_converged
    );
    json
}

#[cfg(test)]
mod tests {
    use serde_json::Value;

    use super::*;

    #[test]
    fn default_unavailable_payload_emits_null_geometry_fields() {
        let out = SlamOutputs::default();
        let raw = ltlio_geometry_json(&out);
        let parsed: Value = serde_json::from_str(&raw).expect("valid json");
        assert_eq!(parsed["available"], false);
        assert_eq!(parsed["detected"], false);
        assert_eq!(parsed["direction_frame"], "imu");
        assert!(parsed["condition_number"].is_null());
        assert!(parsed["eigenvalues"].is_null());
        assert!(parsed["principal_directions"].is_null());
        assert!(parsed["categories"].is_null());
        assert!(parsed["support_ratios"].is_null());
        assert_eq!(parsed["guidance"], "awaiting_lidar_geometry");
        assert_eq!(parsed["converged"], true);
    }

    #[test]
    fn rank_deficient_non_finite_values_emit_valid_json_nulls() {
        let mut out = SlamOutputs {
            ltlio_geometry_available: true,
            ltlio_degeneracy_detected: true,
            ltlio_degenerate_dof_count: 1,
            ltlio_condition_number: f64::INFINITY,
            ltlio_min_eigenvalue: 0.0,
            ltlio_max_eigenvalue: 12.5,
            ltlio_rotation_scale_m: 1.75,
            ltlio_geometry_eigenvalues: [0.0, 2.0, 3.0, 4.0, 5.0, 12.5],
            ltlio_geometry_support_ratios: [0.0, 0.8, 0.9, 1.0, 1.0, 1.0],
            ltlio_geometry_guidance: "corridor \"weak\" x".to_owned(),
            ltlio_effective_ratio: f64::NAN,
            ltlio_pos_cov_trace: 0.025,
            ltlio_iter_num: 4,
            ltlio_converged: true,
            ..SlamOutputs::default()
        };
        out.ltlio_principal_directions[0][3] = 1.0;
        out.ltlio_geometry_categories = [
            "UNOBSERVABLE".to_owned(),
            "OBSERVABLE".to_owned(),
            "OBSERVABLE".to_owned(),
            "OBSERVABLE".to_owned(),
            "OBSERVABLE".to_owned(),
            "OBSERVABLE".to_owned(),
        ];

        let raw = ltlio_geometry_json(&out);
        assert!(raw.contains("\"condition_number\":null"));
        assert!(!raw.contains("inf"));
        assert!(!raw.contains("NaN"));
        let parsed: Value = serde_json::from_str(&raw).expect("valid json");
        assert_eq!(parsed["available"], true);
        assert_eq!(parsed["detected"], true);
        assert_eq!(parsed["degenerate_dof_count"], 1);
        assert!(parsed["condition_number"].is_null());
        assert!(parsed["effective_ratio"].is_null());
        assert_eq!(parsed["categories"][0], "UNOBSERVABLE");
        assert_eq!(parsed["principal_directions"][0][3], 1.0);
        assert_eq!(parsed["guidance"], "corridor \"weak\" x");
        assert_eq!(parsed["iter_num"], 4);
    }
}
