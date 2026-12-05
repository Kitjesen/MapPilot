#![forbid(unsafe_code)]

//! Parser and validator for `MID360_config.json` matching Livox-SDK2
//! (`parse_cfg_file.cpp`, `params_check.cpp`) and `runtime/utils/livox_config.py`.

use std::collections::HashSet;
use std::fs;
use std::net::Ipv4Addr;
use std::path::Path;

use serde_json::Value;

use crate::protocol::{
    is_mid360_family, InstallAttitude, DEV_TYPE_INDUSTRIAL_HAP, DEV_TYPE_MID360, DEV_TYPE_MID360S,
    MID360_LIDAR_CMD_PORT, MID360_LIDAR_IMU_PORT, MID360_LIDAR_LOG_PORT, MID360_LIDAR_POINT_PORT,
    MID360_LIDAR_PUSH_PORT,
};

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LidarNetInfo {
    pub lidar_ip: Option<Ipv4Addr>,
    pub cmd_data_port: u16,
    pub push_msg_port: u16,
    pub point_data_port: u16,
    pub imu_data_port: u16,
    pub log_data_port: u16,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HostNetInfo {
    pub host_ip: Option<Ipv4Addr>,
    pub multicast_ip: Option<Ipv4Addr>,
    pub cmd_data_port: u16,
    pub push_msg_port: u16,
    pub point_data_port: u16,
    pub imu_data_port: u16,
    pub log_data_port: u16,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LidarEndpointConfig {
    pub device_type: u8,
    pub lidar_net: LidarNetInfo,
    pub host_net: HostNetInfo,
}

#[derive(Debug, Clone, PartialEq)]
pub struct LidarParamConfig {
    pub ip: Option<Ipv4Addr>,
    pub pcl_data_type: Option<u8>,
    pub pattern_mode: Option<u8>,
    pub install_attitude: Option<InstallAttitude>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct LivoxConfig {
    pub master_sdk: bool,
    pub type_configs: Vec<LidarEndpointConfig>,
    pub custom_configs: Vec<LidarEndpointConfig>,
    pub param_configs: Vec<LidarParamConfig>,
}

impl LivoxConfig {
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self, String> {
        let text = fs::read_to_string(path.as_ref())
            .map_err(|e| format!("failed to read {}: {e}", path.as_ref().display()))?;
        Self::from_json_str(&text)
    }

    pub fn from_json_str(text: &str) -> Result<Self, String> {
        let root: Value =
            serde_json::from_str(text).map_err(|e| format!("invalid Livox JSON config: {e}"))?;
        let obj = root
            .as_object()
            .ok_or_else(|| "Livox JSON root must be an object".to_owned())?;

        let master_sdk = match obj.get("master_sdk") {
            None => true,
            Some(v) => v
                .as_bool()
                .ok_or_else(|| "master_sdk must be a boolean".to_owned())?,
        };

        if let Some(log_en) = obj.get("lidar_log_enable") {
            if !log_en.is_boolean() {
                return Err("lidar_log_enable must be a boolean".to_owned());
            }
            if !obj
                .get("lidar_log_cache_size_MB")
                .is_some_and(Value::is_u64)
            {
                return Err("lidar_log_cache_size_MB must be an unsigned integer".to_owned());
            }
            if !obj.get("lidar_log_path").is_some_and(Value::is_string) {
                return Err("lidar_log_path must be a string".to_owned());
            }
        }

        let mut type_configs = Vec::new();
        let mut custom_configs = Vec::new();
        for &(section, dev_type) in &[
            ("HAP", DEV_TYPE_INDUSTRIAL_HAP),
            ("MID360", DEV_TYPE_MID360),
            ("Mid360s", DEV_TYPE_MID360S),
            ("MID360S", DEV_TYPE_MID360S),
        ] {
            if let Some(section_val) = obj.get(section) {
                let section_obj = section_val
                    .as_object()
                    .ok_or_else(|| format!("{section} section must be an object"))?;
                parse_section(
                    section_obj,
                    dev_type,
                    &mut type_configs,
                    &mut custom_configs,
                )?;
            }
        }

        if type_configs.is_empty() && custom_configs.is_empty() {
            return Err("Livox JSON config defines no lidar sections".to_owned());
        }

        let mut seen_ips = HashSet::new();
        for cfg in type_configs.iter().chain(custom_configs.iter()) {
            if let Some(ip) = cfg.lidar_net.lidar_ip {
                if !seen_ips.insert(ip) {
                    return Err(format!("duplicate lidar_ip in config: {ip}"));
                }
            }
        }

        let param_configs = parse_param_configs(obj.get("lidar_configs"))?;

        Ok(Self {
            master_sdk,
            type_configs,
            custom_configs,
            param_configs,
        })
    }

    /// Primary host IP used for discovery broadcast binding (first configured host_ip).
    pub fn detection_host_ip(&self) -> Option<Ipv4Addr> {
        self.type_configs
            .first()
            .or_else(|| self.custom_configs.first())
            .and_then(|c| c.host_net.host_ip)
    }

    /// Resolves the endpoint config for a discovered LiDAR IP and device type.
    /// Treats `Mid360` and `Mid360s` sections as interchangeable (matching Livox-SDK2).
    pub fn resolve_endpoint(&self, lidar_ip: Ipv4Addr, dev_type: u8) -> Option<LidarEndpointConfig> {
        if let Some(custom) = self
            .custom_configs
            .iter()
            .find(|c| c.lidar_net.lidar_ip == Some(lidar_ip))
        {
            return Some(custom.clone());
        }
        let exact = self
            .type_configs
            .iter()
            .find(|c| c.device_type == dev_type);
        let fallback_mid360 = if exact.is_none() && is_mid360_family(dev_type) {
            self.type_configs
                .iter()
                .find(|c| is_mid360_family(c.device_type))
        } else {
            None
        };
        exact.or(fallback_mid360).map(|cfg| {
            let mut resolved = cfg.clone();
            resolved.device_type = dev_type;
            resolved.lidar_net.lidar_ip = Some(lidar_ip);
            resolved
        })
    }

    /// Resolves per-device `lidar_configs` entry (exact IP match or single fallback entry).
    pub fn resolve_params(&self, lidar_ip: Ipv4Addr) -> Option<&LidarParamConfig> {
        self.param_configs
            .iter()
            .find(|p| p.ip == Some(lidar_ip))
            .or_else(|| {
                if self.param_configs.len() == 1 {
                    self.param_configs.first()
                } else {
                    None
                }
            })
    }

    /// Returns whether packets from `lidar_ip` are allowed by this configuration.
    pub fn accepts_lidar_ip(&self, lidar_ip: Ipv4Addr) -> bool {
        !self.type_configs.is_empty()
            || self
                .custom_configs
                .iter()
                .any(|c| c.lidar_net.lidar_ip == Some(lidar_ip))
    }

    /// Collects configured unicast LiDAR IPs (from pinned `host_net_info.lidar_ip`
    /// or `lidar_configs[].ip`) for directed discovery alongside broadcast.
    pub fn configured_lidar_ips(&self) -> Vec<Ipv4Addr> {
        let mut ips = Vec::new();
        for cfg in &self.custom_configs {
            if let Some(ip) = cfg.lidar_net.lidar_ip {
                if !ips.contains(&ip) {
                    ips.push(ip);
                }
            }
        }
        for p in &self.param_configs {
            if let Some(ip) = p.ip {
                if !ips.contains(&ip) {
                    ips.push(ip);
                }
            }
        }
        ips
    }
}

fn parse_section(
    section: &serde_json::Map<String, Value>,
    dev_type: u8,
    type_configs: &mut Vec<LidarEndpointConfig>,
    custom_configs: &mut Vec<LidarEndpointConfig>,
) -> Result<(), String> {
    let mut lidar_net = parse_lidar_net_info(section)?;
    if is_mid360_family(dev_type) {
        normalize_mid360_lidar_ports(&mut lidar_net);
    }

    let host_val = section
        .get("host_net_info")
        .ok_or_else(|| "missing host_net_info".to_owned())?;
    match host_val {
        Value::Object(host_obj) => {
            let host_net = parse_host_net_info(host_obj)?;
            type_configs.push(LidarEndpointConfig {
                device_type: dev_type,
                lidar_net,
                host_net,
            });
        }
        Value::Array(entries) => {
            for entry in entries {
                let host_obj = entry
                    .as_object()
                    .ok_or_else(|| "host_net_info entry must be an object".to_owned())?;
                let host_net = parse_host_net_info(host_obj)?;
                if let Some(ip_arr) = host_obj.get("lidar_ip").and_then(Value::as_array) {
                    for raw_ip in ip_arr {
                        let ip_str = raw_ip
                            .as_str()
                            .ok_or_else(|| "lidar_ip entries must be strings".to_owned())?;
                        let ip: Ipv4Addr = ip_str
                            .parse()
                            .map_err(|_| format!("invalid lidar_ip: {ip_str}"))?;
                        let mut custom_net = lidar_net.clone();
                        custom_net.lidar_ip = Some(ip);
                        custom_configs.push(LidarEndpointConfig {
                            device_type: dev_type,
                            lidar_net: custom_net,
                            host_net: host_net.clone(),
                        });
                    }
                } else {
                    type_configs.push(LidarEndpointConfig {
                        device_type: dev_type,
                        lidar_net: lidar_net.clone(),
                        host_net,
                    });
                }
            }
        }
        _ => return Err("host_net_info must be an object or array".to_owned()),
    }
    Ok(())
}

fn normalize_mid360_lidar_ports(net: &mut LidarNetInfo) {
    net.cmd_data_port = MID360_LIDAR_CMD_PORT;
    net.push_msg_port = MID360_LIDAR_PUSH_PORT;
    net.point_data_port = MID360_LIDAR_POINT_PORT;
    net.imu_data_port = MID360_LIDAR_IMU_PORT;
    net.log_data_port = MID360_LIDAR_LOG_PORT;
}

fn parse_lidar_net_info(section: &serde_json::Map<String, Value>) -> Result<LidarNetInfo, String> {
    let obj = section
        .get("lidar_net_info")
        .and_then(Value::as_object)
        .ok_or_else(|| "missing lidar_net_info object".to_owned())?;
    Ok(LidarNetInfo {
        lidar_ip: None,
        cmd_data_port: req_u16(obj, "cmd_data_port")?,
        push_msg_port: req_u16(obj, "push_msg_port")?,
        point_data_port: req_u16(obj, "point_data_port")?,
        imu_data_port: req_u16(obj, "imu_data_port")?,
        log_data_port: req_u16(obj, "log_data_port")?,
    })
}

fn parse_host_net_info(obj: &serde_json::Map<String, Value>) -> Result<HostNetInfo, String> {
    let raw_host_ip = match (obj.get("host_ip"), obj.get("cmd_data_ip")) {
        (Some(v), _) => Some(
            v.as_str()
                .ok_or_else(|| "host_ip must be a string".to_owned())?,
        ),
        (None, Some(v)) => Some(
            v.as_str()
                .ok_or_else(|| "cmd_data_ip must be a string".to_owned())?,
        ),
        (None, None) => return Err("host_net_info requires host_ip or cmd_data_ip".to_owned()),
    };
    let host_ip = match raw_host_ip {
        Some("") | Some("local") | None => None,
        Some(s) => Some(
            s.parse::<Ipv4Addr>()
                .map_err(|_| format!("invalid host_ip: {s}"))?,
        ),
    };

    let multicast_ip = match obj.get("multicast_ip") {
        None => None,
        Some(v) => {
            let s = v
                .as_str()
                .ok_or_else(|| "multicast_ip must be a string".to_owned())?;
            if s.is_empty() {
                None
            } else {
                let ip: Ipv4Addr = s
                    .parse()
                    .map_err(|_| format!("invalid multicast_ip: {s}"))?;
                let raw = u32::from(ip);
                if raw <= 0xE000_0000 || raw > 0xEFFF_FFFF {
                    return Err(format!("multicast_ip out of multicast range: {ip}"));
                }
                Some(ip)
            }
        }
    };

    Ok(HostNetInfo {
        host_ip,
        multicast_ip,
        cmd_data_port: req_u16(obj, "cmd_data_port")?,
        push_msg_port: req_u16(obj, "push_msg_port")?,
        point_data_port: req_u16(obj, "point_data_port")?,
        imu_data_port: req_u16(obj, "imu_data_port")?,
        log_data_port: req_u16(obj, "log_data_port")?,
    })
}

fn parse_param_configs(val: Option<&Value>) -> Result<Vec<LidarParamConfig>, String> {
    let Some(arr) = val.and_then(Value::as_array) else {
        return Ok(Vec::new());
    };
    let mut out = Vec::with_capacity(arr.len());
    for entry in arr {
        let Some(obj) = entry.as_object() else {
            continue;
        };
        let ip = obj
            .get("ip")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .and_then(|s| s.parse::<Ipv4Addr>().ok());
        let pcl_data_type = obj
            .get("pcl_data_type")
            .and_then(Value::as_u64)
            .and_then(|v| u8::try_from(v).ok());
        let pattern_mode = obj
            .get("pattern_mode")
            .and_then(Value::as_u64)
            .and_then(|v| u8::try_from(v).ok());
        let install_attitude = obj
            .get("extrinsic_parameter")
            .and_then(Value::as_object)
            .map(|ext| InstallAttitude {
                roll_deg: ext.get("roll").and_then(Value::as_f64).unwrap_or(0.0) as f32,
                pitch_deg: ext.get("pitch").and_then(Value::as_f64).unwrap_or(0.0) as f32,
                yaw_deg: ext.get("yaw").and_then(Value::as_f64).unwrap_or(0.0) as f32,
                x_mm: ext.get("x").and_then(Value::as_i64).unwrap_or(0) as i32,
                y_mm: ext.get("y").and_then(Value::as_i64).unwrap_or(0) as i32,
                z_mm: ext.get("z").and_then(Value::as_i64).unwrap_or(0) as i32,
            });
        out.push(LidarParamConfig {
            ip,
            pcl_data_type,
            pattern_mode,
            install_attitude,
        });
    }
    Ok(out)
}

fn req_u16(obj: &serde_json::Map<String, Value>, key: &str) -> Result<u16, String> {
    let raw = obj
        .get(key)
        .and_then(Value::as_u64)
        .ok_or_else(|| format!("missing or non-uint field: {key}"))?;
    u16::try_from(raw).map_err(|_| format!("port out of u16 range for {key}: {raw}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_lingtu_generated_mid360_config_for_thunder_and_go2() {
        // Exact schema produced by src/runtime/utils/livox_config.py for Thunder V4 / Go2.
        let json = r#"{
          "lidar_summary_info": {"lidar_type": 8},
          "MID360": {
            "lidar_net_info": {
              "cmd_data_port": 56100,
              "push_msg_port": 56200,
              "point_data_port": 56300,
              "imu_data_port": 56400,
              "log_data_port": 56500
            },
            "host_net_info": [
              {
                "host_ip": "192.168.1.5",
                "multicast_ip": "224.1.1.5",
                "cmd_data_port": 56101,
                "push_msg_port": 56201,
                "point_data_port": 56301,
                "imu_data_port": 56401,
                "log_data_port": 56501
              }
            ]
          },
          "lidar_configs": [
            {
              "ip": "192.168.1.178",
              "pcl_data_type": 1,
              "pattern_mode": 0,
              "extrinsic_parameter": {
                "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
                "x": 0, "y": 0, "z": 0
              }
            }
          ]
        }"#;
        let cfg = LivoxConfig::from_json_str(json).unwrap();
        assert!(cfg.master_sdk);
        assert_eq!(cfg.detection_host_ip(), Some(Ipv4Addr::new(192, 168, 1, 5)));
        assert_eq!(
            cfg.configured_lidar_ips(),
            vec![Ipv4Addr::new(192, 168, 1, 178)]
        );

        // Both Mid360 (9) and Mid360s (35) resolve cleanly against a MID360 section.
        let r360 = cfg
            .resolve_endpoint(Ipv4Addr::new(192, 168, 1, 178), DEV_TYPE_MID360)
            .unwrap();
        assert_eq!(r360.host_net.multicast_ip, Some(Ipv4Addr::new(224, 1, 1, 5)));
        let r360s = cfg
            .resolve_endpoint(Ipv4Addr::new(192, 168, 123, 20), DEV_TYPE_MID360S)
            .unwrap();
        assert_eq!(r360s.device_type, DEV_TYPE_MID360S);
        assert_eq!(r360s.lidar_net.point_data_port, 56300);

        let params = cfg.resolve_params(Ipv4Addr::new(192, 168, 1, 178)).unwrap();
        assert_eq!(params.pcl_data_type, Some(1));
        assert_eq!(params.pattern_mode, Some(0));
        assert!(params.install_attitude.unwrap().is_zero());
    }

    #[test]
    fn parses_mid360s_pinned_lidar_ip_and_rejects_bad_multicast() {
        let pinned_json = r#"{
          "Mid360s": {
            "lidar_net_info": {
              "cmd_data_port": 56100, "push_msg_port": 56200,
              "point_data_port": 56300, "imu_data_port": 56400, "log_data_port": 56500
            },
            "host_net_info": [{
              "host_ip": "192.168.123.18",
              "lidar_ip": ["192.168.123.20"],
              "cmd_data_port": 56101, "push_msg_port": 56201,
              "point_data_port": 56301, "imu_data_port": 56401, "log_data_port": 56501
            }]
          }
        }"#;
        let cfg = LivoxConfig::from_json_str(pinned_json).unwrap();
        assert_eq!(cfg.custom_configs.len(), 1);
        assert!(cfg
            .resolve_endpoint(Ipv4Addr::new(192, 168, 123, 20), DEV_TYPE_MID360S)
            .is_some());
        assert!(cfg
            .resolve_endpoint(Ipv4Addr::new(192, 168, 123, 99), DEV_TYPE_MID360S)
            .is_none());

        let bad_mcast = pinned_json.replace(
            "\"host_ip\": \"192.168.123.18\",",
            "\"host_ip\": \"192.168.123.18\", \"multicast_ip\": \"192.168.1.1\",",
        );
        assert!(LivoxConfig::from_json_str(&bad_mcast).is_err());
    }
}
