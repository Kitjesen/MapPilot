#![forbid(unsafe_code)]

use std::collections::{BTreeMap, HashMap, HashSet};
use std::fmt;
use std::hash::{BuildHasherDefault, Hasher};

// Error codes matching include/lingtu_map_core.h
pub const LT_MAP_OK: i32 = 0;
pub const LT_MAP_ERR_NULL_PTR: i32 = -1;
pub const LT_MAP_ERR_INVALID_ARG: i32 = -2;
pub const LT_MAP_ERR_CAPACITY: i32 = -3;
pub const LT_MAP_ERR_OUT_OF_RANGE: i32 = -4;
pub const LT_MAP_ERR_OVERFLOW: i32 = -5;
pub const LT_MAP_ERR_FORMAT: i32 = -6;
pub const LT_MAP_ERR_IO: i32 = -7;
pub const LT_MAP_ERR_NO_MATCH: i32 = -8;
pub const LT_MAP_ERR_PANIC: i32 = -255;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MapError {
    pub code: i32,
    pub message: String,
}

impl MapError {
    pub fn invalid_arg(msg: impl Into<String>) -> Self {
        Self {
            code: LT_MAP_ERR_INVALID_ARG,
            message: msg.into(),
        }
    }

    pub fn capacity(msg: impl Into<String>) -> Self {
        Self {
            code: LT_MAP_ERR_CAPACITY,
            message: msg.into(),
        }
    }

    pub fn out_of_range(msg: impl Into<String>) -> Self {
        Self {
            code: LT_MAP_ERR_OUT_OF_RANGE,
            message: msg.into(),
        }
    }

    pub fn overflow(msg: impl Into<String>) -> Self {
        Self {
            code: LT_MAP_ERR_OVERFLOW,
            message: msg.into(),
        }
    }

    pub fn format(msg: impl Into<String>) -> Self {
        Self {
            code: LT_MAP_ERR_FORMAT,
            message: msg.into(),
        }
    }

    pub fn io(msg: impl Into<String>) -> Self {
        Self {
            code: LT_MAP_ERR_IO,
            message: msg.into(),
        }
    }

    pub fn no_match(msg: impl Into<String>) -> Self {
        Self {
            code: LT_MAP_ERR_NO_MATCH,
            message: msg.into(),
        }
    }
}

impl fmt::Display for MapError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for MapError {}

pub type MapResult<T> = Result<T, MapError>;

/// Fast zero-dependency FxHash multiplicative hasher for integer voxel/block/tile keys.
#[derive(Default)]
pub struct FastKeyHasher {
    state: u64,
}

impl FastKeyHasher {
    #[inline(always)]
    fn combine(&mut self, value: u64) {
        self.state = (self.state.rotate_left(5) ^ value).wrapping_mul(0x517c_c1b7_2722_0a95);
    }
}

impl Hasher for FastKeyHasher {
    #[inline(always)]
    fn write(&mut self, mut bytes: &[u8]) {
        while bytes.len() >= 8 {
            let w = u64::from_ne_bytes(bytes[..8].try_into().unwrap());
            self.combine(w);
            bytes = &bytes[8..];
        }
        if bytes.len() >= 4 {
            let w = u32::from_ne_bytes(bytes[..4].try_into().unwrap());
            self.combine(w as u64);
            bytes = &bytes[4..];
        }
        for &b in bytes {
            self.combine(b as u64);
        }
    }

    #[inline(always)]
    fn write_i32(&mut self, i: i32) {
        self.combine(i as u32 as u64);
    }

    #[inline(always)]
    fn write_u32(&mut self, i: u32) {
        self.combine(i as u64);
    }

    #[inline(always)]
    fn write_i64(&mut self, i: i64) {
        self.combine(i as u64);
    }

    #[inline(always)]
    fn write_u64(&mut self, i: u64) {
        self.combine(i);
    }

    #[inline(always)]
    fn write_usize(&mut self, i: usize) {
        self.combine(i as u64);
    }

    #[inline(always)]
    fn finish(&self) -> u64 {
        // Avalanche high bits into low bucket-index bits so single-word packed keys
        // (e.g. `(bx << 42) | (by << 21) | bz` or `(bx << 32) | by`) spread evenly
        // across both SwissTable bucket indices and top-7 h2 tags.
        let h = self.state ^ (self.state >> 27);
        h.wrapping_mul(0x94d0_49bb_1331_11eb) ^ (h >> 31)
    }
}

pub type FastHashMap<K, V> = HashMap<K, V, BuildHasherDefault<FastKeyHasher>>;
pub type FastHashSet<K> = HashSet<K, BuildHasherDefault<FastKeyHasher>>;

#[inline]
pub fn fast_map_with_capacity<K, V>(cap: usize) -> FastHashMap<K, V> {
    HashMap::with_capacity_and_hasher(cap, BuildHasherDefault::<FastKeyHasher>::default())
}

#[inline]
pub fn fast_set_with_capacity<K>(cap: usize) -> FastHashSet<K> {
    HashSet::with_capacity_and_hasher(cap, BuildHasherDefault::<FastKeyHasher>::default())
}

/// Branchless inline floor to `i64`, avoiding CRT `floor()` calls on targets without SSE4.1.
/// Exact for every finite `f64` in `[i64::MIN as f64, 9223372036854774784.0]`.
#[inline(always)]
pub fn fast_floor_i64(x: f64) -> i64 {
    let i = x as i64;
    i - i64::from(x < (i as f64))
}

/// Branchless inline floor to `i32`, avoiding CRT `floorf()` calls on targets without SSE4.1.
/// Exact for every finite `f32` in `[i32::MIN as f32, 2147483520.0]`.
#[inline(always)]
pub fn fast_floor_i32(x: f32) -> i32 {
    let i = x as i32;
    i - i32::from(x < (i as f32))
}

/// Tightly packed 3D float32 point matching `lingtu::maps::PointXyz`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapPointXyz {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

/// Axis-aligned 3D bounds matching `lingtu::maps::PcdBounds`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapBounds {
    pub enabled: u8,
    pub _pad: [u8; 7],
    pub min_x: f64,
    pub min_y: f64,
    pub min_z: f64,
    pub max_x: f64,
    pub max_y: f64,
    pub max_z: f64,
}

impl LtMapBounds {
    #[inline]
    pub fn contains_point(&self, p: LtMapPointXyz) -> bool {
        let x = p.x as f64;
        let y = p.y as f64;
        let z = p.z as f64;
        x >= self.min_x
            && x <= self.max_x
            && y >= self.min_y
            && y <= self.max_y
            && z >= self.min_z
            && z <= self.max_z
    }
}

/// Layout codes matching `lingtu::maps::CloudLayout`.
pub const LT_MAP_CLOUD_XYZ_F32_INTERLEAVED: u32 = 0;
pub const LT_MAP_CLOUD_XYZI_F32_INTERLEAVED: u32 = 1;
pub const LT_MAP_CLOUD_XYZ_F32_SOA: u32 = 2;
pub const LT_MAP_CLOUD_XYZI_F32_SOA: u32 = 3;

/// Safe Rust representation of a point cloud view passed across FFI.
pub struct CloudSlice<'a> {
    pub point_count: usize,
    pub layout: u32,
    pub interleaved: &'a [f32],
    pub x: &'a [f32],
    pub y: &'a [f32],
    pub z: &'a [f32],
    pub precise_xyz: Option<&'a [f64]>,
}

impl<'a> CloudSlice<'a> {
    #[inline]
    pub fn read_f32(&self, index: usize) -> Option<(f32, f32, f32)> {
        match self.layout {
            LT_MAP_CLOUD_XYZ_F32_INTERLEAVED => {
                let base = index.checked_mul(3)?;
                let z_idx = base.checked_add(2)?;
                if z_idx >= self.interleaved.len() {
                    return None;
                }
                Some((
                    self.interleaved[base],
                    self.interleaved[base + 1],
                    self.interleaved[z_idx],
                ))
            }
            LT_MAP_CLOUD_XYZI_F32_INTERLEAVED => {
                let base = index.checked_mul(4)?;
                let z_idx = base.checked_add(2)?;
                if z_idx >= self.interleaved.len() {
                    return None;
                }
                Some((
                    self.interleaved[base],
                    self.interleaved[base + 1],
                    self.interleaved[z_idx],
                ))
            }
            LT_MAP_CLOUD_XYZ_F32_SOA | LT_MAP_CLOUD_XYZI_F32_SOA => {
                if index >= self.x.len() || index >= self.y.len() || index >= self.z.len() {
                    return None;
                }
                Some((self.x[index], self.y[index], self.z[index]))
            }
            _ => None,
        }
    }

    #[inline]
    pub fn read_f64_checked(&self, index: usize) -> MapResult<(f64, f64, f64)> {
        if let Some(precise) = self.precise_xyz {
            let base = index
                .checked_mul(3)
                .ok_or_else(|| MapError::invalid_arg("precise XYZ index overflow"))?;
            let end = base
                .checked_add(2)
                .ok_or_else(|| MapError::invalid_arg("precise XYZ index overflow"))?;
            if end >= precise.len() {
                return Err(MapError::invalid_arg(
                    "rolling occupancy precise XYZ buffer is truncated",
                ));
            }
            return Ok((precise[base], precise[base + 1], precise[end]));
        }
        match self.layout {
            LT_MAP_CLOUD_XYZ_F32_INTERLEAVED => {
                let base = index.checked_mul(3).ok_or_else(|| {
                    MapError::invalid_arg("rolling occupancy XYZ cloud buffer is truncated")
                })?;
                if base + 2 >= self.interleaved.len() {
                    return Err(MapError::invalid_arg(
                        "rolling occupancy XYZ cloud buffer is truncated",
                    ));
                }
                Ok((
                    self.interleaved[base] as f64,
                    self.interleaved[base + 1] as f64,
                    self.interleaved[base + 2] as f64,
                ))
            }
            LT_MAP_CLOUD_XYZI_F32_INTERLEAVED => {
                let base = index.checked_mul(4).ok_or_else(|| {
                    MapError::invalid_arg("rolling occupancy XYZI cloud buffer is truncated")
                })?;
                if base + 2 >= self.interleaved.len() {
                    return Err(MapError::invalid_arg(
                        "rolling occupancy XYZI cloud buffer is truncated",
                    ));
                }
                Ok((
                    self.interleaved[base] as f64,
                    self.interleaved[base + 1] as f64,
                    self.interleaved[base + 2] as f64,
                ))
            }
            LT_MAP_CLOUD_XYZ_F32_SOA | LT_MAP_CLOUD_XYZI_F32_SOA => {
                if index >= self.x.len() || index >= self.y.len() || index >= self.z.len() {
                    return Err(MapError::invalid_arg(
                        "rolling occupancy SoA cloud buffer is truncated",
                    ));
                }
                Ok((
                    self.x[index] as f64,
                    self.y[index] as f64,
                    self.z[index] as f64,
                ))
            }
            _ => Err(MapError::invalid_arg(
                "rolling occupancy cloud layout is unsupported",
            )),
        }
    }
}

// ============================================================================
// Minimal Strict RFC 8259 JSON Parser & Escaper (Zero Dependencies)
// ============================================================================

#[derive(Clone, Debug, PartialEq)]
pub enum JsonVal {
    Null,
    Bool(bool),
    Number(f64),
    String(String),
    Array(Vec<JsonVal>),
    Object(BTreeMap<String, JsonVal>),
}

impl JsonVal {
    pub fn as_object(&self, ctx: &str) -> MapResult<&BTreeMap<String, JsonVal>> {
        match self {
            JsonVal::Object(m) => Ok(m),
            _ => Err(MapError::invalid_arg(format!("{ctx} must be a JSON object"))),
        }
    }

    pub fn as_array(&self, ctx: &str) -> MapResult<&[JsonVal]> {
        match self {
            JsonVal::Array(a) => Ok(a),
            _ => Err(MapError::invalid_arg(format!("{ctx} must be a JSON array"))),
        }
    }

    pub fn as_str(&self, ctx: &str) -> MapResult<&str> {
        match self {
            JsonVal::String(s) => Ok(s),
            _ => Err(MapError::invalid_arg(format!("{ctx} must be a JSON string"))),
        }
    }

    pub fn as_f64(&self, ctx: &str) -> MapResult<f64> {
        match self {
            JsonVal::Number(v) if v.is_finite() => Ok(*v),
            _ => Err(MapError::invalid_arg(format!("{ctx} must be a finite number"))),
        }
    }

    pub fn as_bool(&self, ctx: &str) -> MapResult<bool> {
        match self {
            JsonVal::Bool(b) => Ok(*b),
            _ => Err(MapError::invalid_arg(format!("{ctx} must be a JSON boolean"))),
        }
    }

    pub fn as_u64(&self, ctx: &str) -> MapResult<u64> {
        match self {
            JsonVal::Number(v)
                if v.is_finite() && *v >= 0.0 && v.floor() == *v && *v < 18446744073709551616.0 =>
            {
                Ok(*v as u64)
            }
            _ => Err(MapError::invalid_arg(format!(
                "{ctx} must be a non-negative integer"
            ))),
        }
    }
}

pub fn json_escape_into(value: &str, out: &mut String) {
    out.push('"');
    for ch in value.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\u{08}' => out.push_str("\\b"),
            '\u{0C}' => out.push_str("\\f"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                const HEX: &[u8; 16] = b"0123456789abcdef";
                let b = c as u8;
                out.push_str("\\u00");
                out.push(HEX[(b >> 4) as usize] as char);
                out.push(HEX[(b & 0x0f) as usize] as char);
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

pub fn format_f64_json(value: f64, out: &mut String) {
    use std::fmt::Write;
    if value == 0.0 {
        out.push('0');
    } else {
        let _ = write!(out, "{value}");
    }
}

struct JsonParser<'a> {
    bytes: &'a [u8],
    pos: usize,
    depth: usize,
}

const MAX_JSON_DEPTH: usize = 64;

impl<'a> JsonParser<'a> {
    fn new(input: &'a str) -> Self {
        Self {
            bytes: input.as_bytes(),
            pos: 0,
            depth: 0,
        }
    }

    fn fail(&self, msg: &str) -> MapError {
        MapError::invalid_arg(format!("JSON error at byte {}: {msg}", self.pos))
    }

    fn skip_ws(&mut self) {
        while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_whitespace() {
            self.pos += 1;
        }
    }

    fn consume(&mut self, ch: u8) -> bool {
        if self.pos < self.bytes.len() && self.bytes[self.pos] == ch {
            self.pos += 1;
            true
        } else {
            false
        }
    }

    fn require(&mut self, ch: u8) -> MapResult<()> {
        if self.consume(ch) {
            Ok(())
        } else {
            Err(self.fail(&format!("expected '{}'", ch as char)))
        }
    }

    fn parse_value(&mut self) -> MapResult<JsonVal> {
        if self.pos >= self.bytes.len() {
            return Err(self.fail("expected value"));
        }
        match self.bytes[self.pos] {
            b'{' => self.parse_object(),
            b'[' => self.parse_array(),
            b'"' => self.parse_string().map(JsonVal::String),
            b't' => {
                self.parse_literal(b"true")?;
                Ok(JsonVal::Bool(true))
            }
            b'f' => {
                self.parse_literal(b"false")?;
                Ok(JsonVal::Bool(false))
            }
            b'n' => {
                self.parse_literal(b"null")?;
                Ok(JsonVal::Null)
            }
            b'-' | b'0'..=b'9' => self.parse_number().map(JsonVal::Number),
            _ => Err(self.fail("unsupported value")),
        }
    }

    fn parse_literal(&mut self, lit: &[u8]) -> MapResult<()> {
        if self.bytes.get(self.pos..self.pos + lit.len()) != Some(lit) {
            return Err(self.fail("invalid literal"));
        }
        self.pos += lit.len();
        Ok(())
    }

    fn parse_object(&mut self) -> MapResult<JsonVal> {
        if self.depth >= MAX_JSON_DEPTH {
            return Err(self.fail("JSON nesting depth exceeded"));
        }
        self.depth += 1;
        self.require(b'{')?;
        self.skip_ws();
        let mut obj = BTreeMap::new();
        if self.consume(b'}') {
            self.depth -= 1;
            return Ok(JsonVal::Object(obj));
        }
        loop {
            self.skip_ws();
            if self.pos >= self.bytes.len() || self.bytes[self.pos] != b'"' {
                return Err(self.fail("object key must be a string"));
            }
            let key = self.parse_string()?;
            self.skip_ws();
            self.require(b':')?;
            self.skip_ws();
            let val = self.parse_value()?;
            if obj.insert(key, val).is_some() {
                return Err(self.fail("duplicate object key"));
            }
            self.skip_ws();
            if self.consume(b'}') {
                break;
            }
            self.require(b',')?;
        }
        self.depth -= 1;
        Ok(JsonVal::Object(obj))
    }

    fn parse_array(&mut self) -> MapResult<JsonVal> {
        if self.depth >= MAX_JSON_DEPTH {
            return Err(self.fail("JSON nesting depth exceeded"));
        }
        self.depth += 1;
        self.require(b'[')?;
        self.skip_ws();
        let mut arr = Vec::new();
        if self.consume(b']') {
            self.depth -= 1;
            return Ok(JsonVal::Array(arr));
        }
        loop {
            self.skip_ws();
            arr.push(self.parse_value()?);
            self.skip_ws();
            if self.consume(b']') {
                break;
            }
            self.require(b',')?;
        }
        self.depth -= 1;
        Ok(JsonVal::Array(arr))
    }

    fn parse_hex4(&mut self) -> MapResult<u32> {
        if self.bytes.len().saturating_sub(self.pos) < 4 {
            return Err(self.fail("truncated unicode escape"));
        }
        let mut val = 0u32;
        for _ in 0..4 {
            let b = self.bytes[self.pos];
            self.pos += 1;
            val <<= 4;
            val += match b {
                b'0'..=b'9' => (b - b'0') as u32,
                b'a'..=b'f' => (b - b'a' + 10) as u32,
                b'A'..=b'F' => (b - b'A' + 10) as u32,
                _ => return Err(self.fail("invalid unicode escape")),
            };
        }
        Ok(val)
    }

    fn parse_string(&mut self) -> MapResult<String> {
        self.require(b'"')?;
        let mut out = Vec::new();
        while self.pos < self.bytes.len() {
            let b = self.bytes[self.pos];
            self.pos += 1;
            if b == b'"' {
                return String::from_utf8(out).map_err(|_| self.fail("invalid UTF-8 in string"));
            }
            if b < 0x20 {
                return Err(self.fail("control character in string"));
            }
            if b != b'\\' {
                out.push(b);
                continue;
            }
            if self.pos >= self.bytes.len() {
                return Err(self.fail("truncated escape sequence"));
            }
            let esc = self.bytes[self.pos];
            self.pos += 1;
            match esc {
                b'"' => out.push(b'"'),
                b'\\' => out.push(b'\\'),
                b'/' => out.push(b'/'),
                b'b' => out.push(0x08),
                b'f' => out.push(0x0C),
                b'n' => out.push(b'\n'),
                b'r' => out.push(b'\r'),
                b't' => out.push(b'\t'),
                b'u' => {
                    let cp = self.parse_hex4()?;
                    if (0xD800..=0xDFFF).contains(&cp) {
                        return Err(self.fail("surrogate unicode escapes are not supported"));
                    }
                    let ch = char::from_u32(cp)
                        .ok_or_else(|| self.fail("invalid unicode codepoint"))?;
                    let mut buf = [0u8; 4];
                    out.extend_from_slice(ch.encode_utf8(&mut buf).as_bytes());
                }
                _ => return Err(self.fail("invalid escape sequence")),
            }
        }
        Err(self.fail("unterminated string"))
    }

    fn parse_number(&mut self) -> MapResult<f64> {
        let start = self.pos;
        if self.consume(b'-') && self.pos >= self.bytes.len() {
            return Err(self.fail("truncated number"));
        }
        if self.consume(b'0') {
            if self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
                return Err(self.fail("number has a leading zero"));
            }
        } else {
            if self.pos >= self.bytes.len() || !self.bytes[self.pos].is_ascii_digit() {
                return Err(self.fail("invalid number"));
            }
            while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
                self.pos += 1;
            }
        }
        if self.consume(b'.') {
            if self.pos >= self.bytes.len() || !self.bytes[self.pos].is_ascii_digit() {
                return Err(self.fail("invalid number fraction"));
            }
            while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
                self.pos += 1;
            }
        }
        if self.pos < self.bytes.len() && (self.bytes[self.pos] == b'e' || self.bytes[self.pos] == b'E') {
            self.pos += 1;
            if self.pos < self.bytes.len()
                && (self.bytes[self.pos] == b'+' || self.bytes[self.pos] == b'-')
            {
                self.pos += 1;
            }
            if self.pos >= self.bytes.len() || !self.bytes[self.pos].is_ascii_digit() {
                return Err(self.fail("invalid number exponent"));
            }
            while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
                self.pos += 1;
            }
        }
        let text = std::str::from_utf8(&self.bytes[start..self.pos])
            .map_err(|_| self.fail("invalid UTF-8 in number"))?;
        let val: f64 = text
            .parse()
            .map_err(|_| self.fail("invalid finite number"))?;
        if !val.is_finite() {
            return Err(self.fail("invalid finite number"));
        }
        Ok(val)
    }
}

pub fn parse_json(input: &str) -> MapResult<JsonVal> {
    let mut parser = JsonParser::new(input);
    parser.skip_ws();
    let val = parser.parse_value()?;
    parser.skip_ws();
    if parser.pos != parser.bytes.len() {
        return Err(parser.fail("unexpected trailing JSON data"));
    }
    Ok(val)
}
