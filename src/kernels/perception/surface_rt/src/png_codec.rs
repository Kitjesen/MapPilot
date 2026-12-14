use std::io::{Read, Write};

use flate2::read::ZlibDecoder;
use flate2::write::ZlibEncoder;
use flate2::Compression;

const PNG_SIG: [u8; 8] = [137, 80, 78, 71, 13, 10, 26, 10];
const MAX_PIXELS: usize = 64_000_000;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RgbImage {
    pub width: u32,
    pub height: u32,
    pub data: Vec<u8>,
}

impl RgbImage {
    pub fn new(width: u32, height: u32, data: Vec<u8>) -> Result<Self, String> {
        let expected = (width as usize)
            .checked_mul(height as usize)
            .and_then(|n| n.checked_mul(3))
            .ok_or_else(|| "rgb image dimension overflow".to_owned())?;
        if data.len() != expected {
            return Err(format!(
                "rgb byte length {} does not match {}x{}x3 ({expected})",
                data.len(),
                width,
                height
            ));
        }
        Ok(Self { width, height, data })
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DecodedPng {
    pub width: u32,
    pub height: u32,
    pub channels: u8,
    pub data: Vec<u8>,
}

fn push_chunk(out: &mut Vec<u8>, kind: [u8; 4], body: &[u8]) {
    out.extend_from_slice(&(body.len() as u32).to_be_bytes());
    let start = out.len();
    out.extend_from_slice(&kind);
    out.extend_from_slice(body);
    let crc = crc32fast::hash(&out[start..]);
    out.extend_from_slice(&crc.to_be_bytes());
}

pub fn encode_rgb_png(img: &RgbImage) -> Result<Vec<u8>, String> {
    if img.width == 0 || img.height == 0 {
        return Err("cannot encode empty image".to_owned());
    }
    let expected = (img.width as usize)
        .checked_mul(img.height as usize)
        .and_then(|n| n.checked_mul(3))
        .ok_or_else(|| "image byte count overflow".to_owned())?;
    if img.data.len() != expected {
        return Err("rgb image buffer length mismatch".to_owned());
    }

    let row_bytes = img.width as usize * 3;
    let mut raw = Vec::with_capacity((row_bytes + 1) * img.height as usize);
    for y in 0..img.height as usize {
        raw.push(0); // PNG filter type 0 (None)
        let off = y * row_bytes;
        raw.extend_from_slice(&img.data[off..off + row_bytes]);
    }

    let mut encoder = ZlibEncoder::new(Vec::new(), Compression::fast());
    encoder
        .write_all(&raw)
        .map_err(|e| format!("zlib compress failed: {e}"))?;
    let idat = encoder
        .finish()
        .map_err(|e| format!("zlib finish failed: {e}"))?;

    let mut ihdr = [0u8; 13];
    ihdr[0..4].copy_from_slice(&img.width.to_be_bytes());
    ihdr[4..8].copy_from_slice(&img.height.to_be_bytes());
    ihdr[8] = 8; // bit depth
    ihdr[9] = 2; // color type: truecolor RGB
    ihdr[10] = 0; // compression
    ihdr[11] = 0; // filter
    ihdr[12] = 0; // interlace

    let mut out = Vec::with_capacity(64 + idat.len());
    out.extend_from_slice(&PNG_SIG);
    push_chunk(&mut out, *b"IHDR", &ihdr);
    push_chunk(&mut out, *b"IDAT", &idat);
    push_chunk(&mut out, *b"IEND", &[]);
    Ok(out)
}

#[inline]
fn paeth(a: u8, b: u8, c: u8) -> u8 {
    let a = a as i32;
    let b = b as i32;
    let c = c as i32;
    let p = a + b - c;
    let pa = (p - a).abs();
    let pb = (p - b).abs();
    let pc = (p - c).abs();
    if pa <= pb && pa <= pc {
        a as u8
    } else if pb <= pc {
        b as u8
    } else {
        c as u8
    }
}

pub fn decode_png(bytes: &[u8]) -> Result<DecodedPng, String> {
    if bytes.len() < 8 || bytes[..8] != PNG_SIG {
        return Err("invalid PNG signature".to_owned());
    }
    let mut pos = 8usize;
    let mut width = 0u32;
    let mut height = 0u32;
    let mut channels = 0u8;
    let mut seen_ihdr = false;
    let mut idat = Vec::new();

    while pos + 12 <= bytes.len() {
        let len = u32::from_be_bytes(bytes[pos..pos + 4].try_into().unwrap()) as usize;
        pos += 4;
        let kind_start = pos;
        let kind = &bytes[pos..pos + 4];
        pos += 4;
        let body_end = pos
            .checked_add(len)
            .ok_or_else(|| "png chunk length overflow".to_owned())?;
        if body_end + 4 > bytes.len() {
            return Err("truncated PNG chunk".to_owned());
        }
        let body = &bytes[pos..body_end];
        let expected_crc = u32::from_be_bytes(bytes[body_end..body_end + 4].try_into().unwrap());
        let actual_crc = crc32fast::hash(&bytes[kind_start..body_end]);
        if actual_crc != expected_crc {
            return Err("PNG chunk CRC mismatch".to_owned());
        }
        pos = body_end + 4;

        match kind {
            b"IHDR" => {
                if len != 13 {
                    return Err("invalid PNG IHDR length".to_owned());
                }
                width = u32::from_be_bytes(body[0..4].try_into().unwrap());
                height = u32::from_be_bytes(body[4..8].try_into().unwrap());
                let bit_depth = body[8];
                let color_type = body[9];
                let compression = body[10];
                let filter = body[11];
                let interlace = body[12];
                if width == 0 || height == 0 || (width as usize).saturating_mul(height as usize) > MAX_PIXELS {
                    return Err(format!("unsupported PNG dimensions {width}x{height}"));
                }
                if bit_depth != 8 || compression != 0 || filter != 0 || interlace != 0 {
                    return Err(format!(
                        "unsupported PNG format depth={bit_depth} comp={compression} filter={filter} interlace={interlace}"
                    ));
                }
                channels = match color_type {
                    0 => 1,
                    2 => 3,
                    6 => 4,
                    other => return Err(format!("unsupported PNG color_type={other}")),
                };
                seen_ihdr = true;
            }
            b"IDAT" => idat.extend_from_slice(body),
            b"IEND" => break,
            _ => {}
        }
    }

    if !seen_ihdr || idat.is_empty() {
        return Err("missing PNG IHDR or IDAT chunk".to_owned());
    }

    let stride = width as usize * channels as usize;
    let expected_raw = (stride + 1)
        .checked_mul(height as usize)
        .ok_or_else(|| "png decoded size overflow".to_owned())?;
    let mut raw = Vec::with_capacity(expected_raw);
    let mut decoder = ZlibDecoder::new(idat.as_slice());
    decoder
        .read_to_end(&mut raw)
        .map_err(|e| format!("zlib decompress failed: {e}"))?;
    if raw.len() != expected_raw {
        return Err(format!(
            "decompressed PNG byte count {} != expected {expected_raw}",
            raw.len()
        ));
    }

    let bpp = channels as usize;
    let mut pixels = vec![0u8; stride * height as usize];
    for y in 0..height as usize {
        let src_row = &raw[y * (stride + 1) + 1..(y + 1) * (stride + 1)];
        let filter_type = raw[y * (stride + 1)];
        let row_off = y * stride;
        for x in 0..stride {
            let left = if x >= bpp { pixels[row_off + x - bpp] } else { 0 };
            let up = if y > 0 { pixels[row_off - stride + x] } else { 0 };
            let up_left = if y > 0 && x >= bpp {
                pixels[row_off - stride + x - bpp]
            } else {
                0
            };
            let v = src_row[x];
            pixels[row_off + x] = match filter_type {
                0 => v,
                1 => v.wrapping_add(left),
                2 => v.wrapping_add(up),
                3 => v.wrapping_add(((left as u16 + up as u16) / 2) as u8),
                4 => v.wrapping_add(paeth(left, up, up_left)),
                other => return Err(format!("unsupported PNG scanline filter {other}")),
            };
        }
    }

    Ok(DecodedPng {
        width,
        height,
        channels,
        data: pixels,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encode_and_decode_rgb_png_roundtrip() {
        let mut data = Vec::with_capacity(4 * 3 * 3);
        for y in 0..3u8 {
            for x in 0..4u8 {
                data.extend_from_slice(&[x * 50, y * 70, (x + y) * 30]);
            }
        }
        let img = RgbImage::new(4, 3, data.clone()).unwrap();
        let encoded = encode_rgb_png(&img).unwrap();
        let decoded = decode_png(&encoded).unwrap();
        assert_eq!(decoded.width, 4);
        assert_eq!(decoded.height, 3);
        assert_eq!(decoded.channels, 3);
        assert_eq!(decoded.data, data);
    }

    #[test]
    fn decode_handles_all_five_png_filters() {
        let width = 3u32;
        let height = 5u32;
        let stride = 3usize;
        let expected_rows: [[u8; 3]; 5] = [
            [10, 20, 30],
            [40, 15, 250],
            [41, 200, 12],
            [90, 95, 100],
            [120, 210, 80],
        ];
        let mut filtered_stream = Vec::new();
        for y in 0..height as usize {
            let f = y as u8;
            filtered_stream.push(f);
            for x in 0..stride {
                let cur = expected_rows[y][x];
                let left = if x >= 1 { expected_rows[y][x - 1] } else { 0 };
                let up = if y > 0 { expected_rows[y - 1][x] } else { 0 };
                let up_left = if y > 0 && x >= 1 { expected_rows[y - 1][x - 1] } else { 0 };
                let enc = match f {
                    0 => cur,
                    1 => cur.wrapping_sub(left),
                    2 => cur.wrapping_sub(up),
                    3 => cur.wrapping_sub(((left as u16 + up as u16) / 2) as u8),
                    4 => cur.wrapping_sub(paeth(left, up, up_left)),
                    _ => unreachable!(),
                };
                filtered_stream.push(enc);
            }
        }
        let mut encoder = ZlibEncoder::new(Vec::new(), Compression::default());
        encoder.write_all(&filtered_stream).unwrap();
        let idat = encoder.finish().unwrap();

        let mut ihdr = [0u8; 13];
        ihdr[0..4].copy_from_slice(&width.to_be_bytes());
        ihdr[4..8].copy_from_slice(&height.to_be_bytes());
        ihdr[8] = 8;
        ihdr[9] = 0; // grayscale
        let mut png = Vec::new();
        png.extend_from_slice(&PNG_SIG);
        push_chunk(&mut png, *b"IHDR", &ihdr);
        push_chunk(&mut png, *b"IDAT", &idat);
        push_chunk(&mut png, *b"IEND", &[]);

        let decoded = decode_png(&png).unwrap();
        assert_eq!(decoded.channels, 1);
        let flat: Vec<u8> = expected_rows.iter().flatten().copied().collect();
        assert_eq!(decoded.data, flat);
    }
}
