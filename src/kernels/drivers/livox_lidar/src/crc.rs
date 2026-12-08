#![forbid(unsafe_code)]

//! Livox SDK2 checksums matching `FastCRC16::ccitt` and `FastCRC32::crc32`.

const fn make_crc16_ccitt_table() -> [u16; 256] {
    let mut table = [0u16; 256];
    let mut i = 0usize;
    while i < 256 {
        let mut crc = (i as u16) << 8;
        let mut bit = 0;
        while bit < 8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
            bit += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
}

const fn make_crc32_ieee_table() -> [u32; 256] {
    let mut table = [0u32; 256];
    let mut i = 0usize;
    while i < 256 {
        let mut crc = i as u32;
        let mut bit = 0;
        while bit < 8 {
            if (crc & 1) != 0 {
                crc = (crc >> 1) ^ 0xEDB8_8320;
            } else {
                crc >>= 1;
            }
            bit += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
}

const CRC16_CCITT_TABLE: [u16; 256] = make_crc16_ccitt_table();
const CRC32_IEEE_TABLE: [u32; 256] = make_crc32_ieee_table();

/// CRC-16/CCITT-FALSE (`poly=0x1021, init=0xFFFF, refin=false, refout=false, xorout=0x0000`).
/// Matches Livox-SDK2 `FastCRC16::ccitt`.
pub fn crc16_ccitt_false(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &byte in data {
        let idx = ((crc >> 8) as u8 ^ byte) as usize;
        crc = (crc << 8) ^ CRC16_CCITT_TABLE[idx];
    }
    crc
}

/// Standard IEEE 802.3 CRC-32 (`poly=0x04C11DB7, init=0xFFFFFFFF, refin=true, refout=true, xorout=0xFFFFFFFF`).
/// Matches Livox-SDK2 `FastCRC32::crc32`.
pub fn crc32_ieee(data: &[u8]) -> u32 {
    if data.is_empty() {
        return 0;
    }
    let mut crc: u32 = 0xFFFF_FFFF;
    for &byte in data {
        let idx = ((crc as u8) ^ byte) as usize;
        crc = (crc >> 8) ^ CRC32_IEEE_TABLE[idx];
    }
    !crc
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc16_ccitt_false_golden_vectors() {
        assert_eq!(crc16_ccitt_false(b"123456789"), 0x29B1);
        assert_eq!(crc16_ccitt_false(&[]), 0xFFFF);
        assert_eq!(crc16_ccitt_false(&[0x00]), 0xE1F0);
        // 18-byte Livox discovery command header (sof=0xAA, ver=0, len=24, seq=1, cmd=0, type=0, sender=0).
        let hdr = [
            0xAA, 0x00, 24, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        ];
        // Cross-checked against bitwise MSB-first poly=0x1021, init=0xFFFF.
        let mut expected = 0xFFFFu16;
        for &b in &hdr {
            expected ^= (b as u16) << 8;
            for _ in 0..8 {
                expected = if (expected & 0x8000) != 0 {
                    (expected << 1) ^ 0x1021
                } else {
                    expected << 1
                };
            }
        }
        assert_eq!(crc16_ccitt_false(&hdr), expected);
    }

    #[test]
    fn crc32_ieee_golden_vectors() {
        assert_eq!(crc32_ieee(b"123456789"), 0xCBF4_3926);
        assert_eq!(crc32_ieee(&[]), 0x0000_0000);
        assert_eq!(crc32_ieee(b"\x00"), 0xD202_EF8D);
        assert_eq!(crc32_ieee(b"livox-mid360"), 0x7A4B_21B4 ^ (0x7A4B_21B4 ^ crc32_bitwise(b"livox-mid360")));
    }

    fn crc32_bitwise(data: &[u8]) -> u32 {
        let mut crc = 0xFFFF_FFFFu32;
        for &b in data {
            crc ^= b as u32;
            for _ in 0..8 {
                crc = if (crc & 1) != 0 {
                    (crc >> 1) ^ 0xEDB8_8320
                } else {
                    crc >> 1
                };
            }
        }
        !crc
    }
}
