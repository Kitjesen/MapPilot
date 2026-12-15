//! Minimal uncompressed PNG writer (stored DEFLATE blocks) shared by camera
//! snapshots and saved-map minimaps; avoids adding an image crate dependency.

pub const COLOR_RGB: u8 = 2;
pub const COLOR_RGBA: u8 = 6;

const fn make_crc32_tables() -> [[u32; 256]; 4] {
    let mut tables = [[0u32; 256]; 4];
    let mut i = 0usize;
    while i < 256 {
        let mut crc = i as u32;
        let mut bit = 0;
        while bit < 8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320u32 & mask);
            bit += 1;
        }
        tables[0][i] = crc;
        i += 1;
    }
    let mut i = 0usize;
    while i < 256 {
        let mut crc = tables[0][i];
        let mut t = 1usize;
        while t < 4 {
            crc = tables[0][(crc & 0xFF) as usize] ^ (crc >> 8);
            tables[t][i] = crc;
            t += 1;
        }
        i += 1;
    }
    tables
}

const CRC32_TABLES: [[u32; 256]; 4] = make_crc32_tables();

fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    let chunks = data.chunks_exact(4);
    let rem = chunks.remainder();
    for c in chunks {
        let word = crc ^ u32::from_le_bytes([c[0], c[1], c[2], c[3]]);
        crc = CRC32_TABLES[3][(word & 0xFF) as usize]
            ^ CRC32_TABLES[2][((word >> 8) & 0xFF) as usize]
            ^ CRC32_TABLES[1][((word >> 16) & 0xFF) as usize]
            ^ CRC32_TABLES[0][(word >> 24) as usize];
    }
    for &b in rem {
        crc = CRC32_TABLES[0][((crc ^ u32::from(b)) & 0xFF) as usize] ^ (crc >> 8);
    }
    !crc
}

fn adler32(data: &[u8]) -> u32 {
    const MOD_ADLER: u32 = 65521;
    // RFC 1950 maximum bytes before adler_b can overflow u32.
    const NMAX: usize = 5552;
    let (mut a, mut b) = (1u32, 0u32);
    for chunk in data.chunks(NMAX) {
        for &byte in chunk {
            a += u32::from(byte);
            b += a;
        }
        a %= MOD_ADLER;
        b %= MOD_ADLER;
    }
    (b << 16) | a
}

fn push_chunk(out: &mut Vec<u8>, chunk_type: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    let crc_start = out.len();
    out.extend_from_slice(chunk_type);
    out.extend_from_slice(data);
    let crc = crc32_ieee(&out[crc_start..]);
    out.extend_from_slice(&crc.to_be_bytes());
}

/// Encode 8-bit scanlines that already carry a leading filter byte per row.
pub fn encode_scanlines(width: u32, height: u32, color_type: u8, raw: &[u8]) -> Vec<u8> {
    let mut zlib = Vec::with_capacity(raw.len() + (raw.len() / 65535 + 1) * 5 + 6);
    zlib.push(0x78);
    zlib.push(0x01);
    let adler = adler32(raw);
    let mut offset = 0usize;
    while offset < raw.len() {
        let end = (offset + 65535).min(raw.len());
        let len = (end - offset) as u16;
        zlib.push(u8::from(end == raw.len()));
        zlib.extend_from_slice(&len.to_le_bytes());
        zlib.extend_from_slice(&(!len).to_le_bytes());
        zlib.extend_from_slice(&raw[offset..end]);
        offset = end;
    }
    zlib.extend_from_slice(&adler.to_be_bytes());

    let mut png = Vec::with_capacity(zlib.len() + 64);
    png.extend_from_slice(b"\x89PNG\r\n\x1a\n");
    let mut ihdr = [0u8; 13];
    ihdr[0..4].copy_from_slice(&width.to_be_bytes());
    ihdr[4..8].copy_from_slice(&height.to_be_bytes());
    ihdr[8] = 8;
    ihdr[9] = color_type;
    push_chunk(&mut png, b"IHDR", &ihdr);
    push_chunk(&mut png, b"IDAT", &zlib);
    push_chunk(&mut png, b"IEND", &[]);
    png
}

/// Encode a tightly packed RGBA8 buffer.
pub fn encode_rgba(width: usize, height: usize, rgba: &[u8]) -> Vec<u8> {
    let row_bytes = width * 4;
    let mut raw = Vec::with_capacity((row_bytes + 1) * height);
    for row in rgba.chunks_exact(row_bytes).take(height) {
        raw.push(0);
        raw.extend_from_slice(row);
    }
    encode_scanlines(width as u32, height as u32, COLOR_RGBA, &raw)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ref_crc32(data: &[u8]) -> u32 {
        let mut crc = 0xFFFF_FFFFu32;
        for &b in data {
            crc ^= u32::from(b);
            for _ in 0..8 {
                let mask = (crc & 1).wrapping_neg();
                crc = (crc >> 1) ^ (0xEDB8_8320u32 & mask);
            }
        }
        !crc
    }

    fn ref_adler32(data: &[u8]) -> u32 {
        let (mut a, mut b) = (1u32, 0u32);
        for &byte in data {
            a = (a + u32::from(byte)) % 65521;
            b = (b + a) % 65521;
        }
        (b << 16) | a
    }

    #[test]
    fn crc32_and_adler32_match_ref() {
        assert_eq!(crc32_ieee(b"123456789"), 0xCBF4_3926);
        assert_eq!(adler32(b"Wikipedia"), 0x11E6_0398);
        for len in [0usize, 1, 3, 4, 7, 5551, 5552, 5553, 20_000] {
            let buf: Vec<u8> = (0..len).map(|i| ((i * 73 + 19) & 0xFF) as u8).collect();
            assert_eq!(crc32_ieee(&buf), ref_crc32(&buf), "crc32 len={len}");
            assert_eq!(adler32(&buf), ref_adler32(&buf), "adler32 len={len}");
        }
    }
}
