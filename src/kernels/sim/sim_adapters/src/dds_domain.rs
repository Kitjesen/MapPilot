#![forbid(unsafe_code)]

//! Supported DDS/Zenoh domain-ID parsing (`0..=232`).

pub const MIN_SUPPORTED_DDS_DOMAIN_ID: i32 = 0;
pub const MAX_SUPPORTED_DDS_DOMAIN_ID: i32 = 232;

pub fn parse_supported_dds_domain_id(value: &str) -> Result<i32, String> {
    if value.is_empty() {
        return Err("DDS domain id must be an integer between 0 and 232".to_owned());
    }
    let digits = value.strip_prefix('-').unwrap_or(value);
    if digits.is_empty() || !digits.bytes().all(|b| b.is_ascii_digit()) {
        return Err("DDS domain id must be an integer between 0 and 232".to_owned());
    }
    let domain_id: i32 = value
        .parse()
        .map_err(|_| "DDS domain id must be an integer between 0 and 232".to_owned())?;
    if !(MIN_SUPPORTED_DDS_DOMAIN_ID..=MAX_SUPPORTED_DDS_DOMAIN_ID).contains(&domain_id) {
        return Err("DDS domain id must be between 0 and 232".to_owned());
    }
    Ok(domain_id)
}
