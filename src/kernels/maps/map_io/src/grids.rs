#![forbid(unsafe_code)]

use std::collections::BTreeMap;
use std::fs::File;
use std::io::{BufWriter, Cursor, Seek, SeekFrom, Write};
use std::path::Path;

use crate::common::{MapError, MapResult};

const MAX_GRID_CELLS: usize = 25_000_000;
const MAX_NPZ_ENTRY_BYTES: usize = 512 * 1024 * 1024;
const ZIP_METHOD_STORED: u16 = 0;
const ZIP_METHOD_DEFLATED: u16 = 8;
const DEFLATE_BLOCK_SIZE: usize = 65_535;
const DEFLATE_WINDOW: usize = 32_768;

// ============================================================================
// Pure-Rust RFC 1951 Deflate (Level 1) & Full Inflate (Stored/Fixed/Dynamic)
// ============================================================================

const LEN_BASE: [u16; 29] = [
    3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115,
    131, 163, 195, 227, 258,
];
const LEN_EXTRA: [u8; 29] = [
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0,
];
const DIST_BASE: [u16; 30] = [
    1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537,
    2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577,
];
const DIST_EXTRA: [u8; 30] = [
    0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13,
    13,
];
const CL_ORDER: [usize; 19] = [
    16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15,
];

const fn reverse_bits(mut v: u16, bits: u8) -> u16 {
    let mut r = 0u16;
    let mut i = 0u8;
    while i < bits {
        r = (r << 1) | (v & 1);
        v >>= 1;
        i += 1;
    }
    r
}

const FIXED_LIT_CODES: [(u16, u8); 288] = {
    let mut tbl = [(0u16, 0u8); 288];
    let mut i = 0usize;
    while i <= 143 {
        tbl[i] = (reverse_bits(0x30 + i as u16, 8), 8);
        i += 1;
    }
    while i <= 255 {
        tbl[i] = (reverse_bits(0x190 + (i - 144) as u16, 9), 9);
        i += 1;
    }
    while i <= 279 {
        tbl[i] = (reverse_bits((i - 256) as u16, 7), 7);
        i += 1;
    }
    while i <= 287 {
        tbl[i] = (reverse_bits(0xC0 + (i - 280) as u16, 8), 8);
        i += 1;
    }
    tbl
};

const FIXED_DIST_CODES: [u16; 32] = {
    let mut tbl = [0u16; 32];
    let mut i = 0usize;
    while i < 32 {
        tbl[i] = reverse_bits(i as u16, 5);
        i += 1;
    }
    tbl
};

const LEN_CODE_TABLE: [(u16, u8, u8); 259] = {
    let mut tbl = [(0u16, 0u8, 0u8); 259];
    let mut len = 3usize;
    while len <= 257 {
        let mut idx = 0usize;
        while idx + 1 < 28 && (LEN_BASE[idx + 1] as usize) <= len {
            idx += 1;
        }
        tbl[len] = (
            257 + idx as u16,
            LEN_EXTRA[idx],
            (len - LEN_BASE[idx] as usize) as u8,
        );
        len += 1;
    }
    tbl[258] = (285, 0, 0);
    tbl
};

#[inline(always)]
fn dist_code(dist: usize) -> (u8, u8, u16) {
    let d = (dist - 1) as u32;
    if d < 4 {
        return (d as u8, 0, 0);
    }
    let msb = 31 - d.leading_zeros();
    let extra = (msb - 1) as u8;
    let code = ((msb << 1) + ((d >> extra) & 1)) as u8;
    let extra_val = (d & ((1u32 << extra) - 1)) as u16;
    (code, extra, extra_val)
}

#[inline(always)]
fn hash4(data: &[u8], pos: usize) -> usize {
    let v = u32::from_le_bytes([data[pos], data[pos + 1], data[pos + 2], data[pos + 3]]);
    (v.wrapping_mul(0x1e35_a7bd) >> 20) as usize
}

struct VecBitWriter {
    buf: u64,
    nbits: u8,
    out: Vec<u8>,
}

impl VecBitWriter {
    #[inline(always)]
    fn put(&mut self, bits: u64, count: u8) {
        self.buf |= bits << self.nbits;
        self.nbits += count;
        if self.nbits >= 32 {
            self.out.extend_from_slice(&(self.buf as u32).to_le_bytes());
            self.buf >>= 32;
            self.nbits -= 32;
        }
    }

    #[inline(always)]
    fn flush_whole_bytes(&mut self) {
        while self.nbits >= 8 {
            self.out.push(self.buf as u8);
            self.buf >>= 8;
            self.nbits -= 8;
        }
    }
}

fn encode_fixed_block(data: &[u8], bfinal: bool, bw: &mut VecBitWriter, head: &mut [u16; 4096]) {
    head.fill(u16::MAX);
    // Block header: BFINAL (1 bit) | BTYPE=01 fixed Huffman (2 bits).
    bw.put(u64::from(bfinal) | (1u64 << 1), 3);

    let len = data.len();
    let mut pos = 0usize;
    while pos < len {
        if pos + 4 <= len {
            let h = hash4(data, pos);
            let prev = head[h];
            head[h] = pos as u16;
            if prev != u16::MAX {
                let p = prev as usize;
                let dist = pos - p;
                if dist <= DEFLATE_WINDOW && data[p..p + 4] == data[pos..pos + 4] {
                    let max_len = (len - pos).min(258);
                    let mut mlen = 4usize;
                    while mlen + 8 <= max_len
                        && data[p + mlen..p + mlen + 8] == data[pos + mlen..pos + mlen + 8]
                    {
                        mlen += 8;
                    }
                    while mlen < max_len && data[p + mlen] == data[pos + mlen] {
                        mlen += 1;
                    }
                    let (lcode, lextra, lextra_val) = LEN_CODE_TABLE[mlen];
                    let (lc, lbits) = FIXED_LIT_CODES[lcode as usize];
                    bw.put(lc as u64, lbits);
                    if lextra > 0 {
                        bw.put(lextra_val as u64, lextra);
                    }
                    let (dcode, dextra, dextra_val) = dist_code(dist);
                    bw.put(FIXED_DIST_CODES[dcode as usize] as u64, 5);
                    if dextra > 0 {
                        bw.put(dextra_val as u64, dextra);
                    }
                    pos += mlen;
                    continue;
                }
            }
        }
        let (code, bits) = FIXED_LIT_CODES[data[pos] as usize];
        bw.put(code as u64, bits);
        pos += 1;
    }

    let (eob_code, eob_bits) = FIXED_LIT_CODES[256];
    bw.put(eob_code as u64, eob_bits);
    bw.flush_whole_bytes();
}

struct DeflateStreamEncoder {
    bit_buf: u64,
    nbits: u8,
    pending: Vec<u8>,
    scratch: VecBitWriter,
    head: Box<[u16; 4096]>,
}

impl DeflateStreamEncoder {
    fn new() -> Self {
        Self {
            bit_buf: 0,
            nbits: 0,
            pending: Vec::with_capacity(DEFLATE_BLOCK_SIZE),
            scratch: VecBitWriter {
                buf: 0,
                nbits: 0,
                out: Vec::with_capacity(DEFLATE_BLOCK_SIZE + 64),
            },
            head: Box::new([u16::MAX; 4096]),
        }
    }

    fn reset(&mut self) {
        self.bit_buf = 0;
        self.nbits = 0;
        self.pending.clear();
    }

    fn emit_block<W: Write>(&mut self, chunk: &[u8], bfinal: bool, writer: &mut W) -> MapResult<u64> {
        self.scratch.buf = self.bit_buf;
        self.scratch.nbits = self.nbits;
        self.scratch.out.clear();
        encode_fixed_block(chunk, bfinal, &mut self.scratch, &mut self.head);

        let write_err = |e: std::io::Error| MapError::io(format!("failed to write deflate stream: {e}"));
        if self.scratch.out.len() < chunk.len() + 5 {
            writer.write_all(&self.scratch.out).map_err(write_err)?;
            self.bit_buf = self.scratch.buf;
            self.nbits = self.scratch.nbits;
            Ok(self.scratch.out.len() as u64)
        } else {
            // Incompressible block: emit RFC 1951 stored block (BTYPE=00) to avoid expansion.
            self.bit_buf |= u64::from(bfinal) << self.nbits;
            self.nbits += 3;
            let mut prefix = [0u8; 8];
            let mut plen = 0usize;
            while self.nbits >= 8 {
                prefix[plen] = self.bit_buf as u8;
                plen += 1;
                self.bit_buf >>= 8;
                self.nbits -= 8;
            }
            if self.nbits > 0 {
                prefix[plen] = self.bit_buf as u8;
                plen += 1;
                self.bit_buf = 0;
                self.nbits = 0;
            }
            let len_u16 = chunk.len() as u16;
            let nlen_u16 = !len_u16;
            writer.write_all(&prefix[..plen]).map_err(write_err)?;
            writer.write_all(&len_u16.to_le_bytes()).map_err(write_err)?;
            writer.write_all(&nlen_u16.to_le_bytes()).map_err(write_err)?;
            writer.write_all(chunk).map_err(write_err)?;
            Ok((plen + 4 + chunk.len()) as u64)
        }
    }

    fn write_data<W: Write>(&mut self, mut data: &[u8], writer: &mut W) -> MapResult<u64> {
        let mut total = 0u64;
        while !data.is_empty() {
            if self.pending.len() == DEFLATE_BLOCK_SIZE {
                let mut block = std::mem::take(&mut self.pending);
                let n = self.emit_block(&block, false, writer)?;
                block.clear();
                self.pending = block;
                total += n;
            }
            let take = (DEFLATE_BLOCK_SIZE - self.pending.len()).min(data.len());
            self.pending.extend_from_slice(&data[..take]);
            data = &data[take..];
        }
        Ok(total)
    }

    fn finish<W: Write>(&mut self, writer: &mut W) -> MapResult<u64> {
        let mut block = std::mem::take(&mut self.pending);
        let mut total = self.emit_block(&block, true, writer)?;
        block.clear();
        self.pending = block;
        if self.nbits > 0 {
            writer
                .write_all(&[self.bit_buf as u8])
                .map_err(|e| MapError::io(format!("failed to flush deflate stream: {e}")))?;
            self.bit_buf = 0;
            self.nbits = 0;
            total += 1;
        }
        Ok(total)
    }
}

struct BitReader<'a> {
    data: &'a [u8],
    pos: usize,
    buf: u64,
    nbits: u8,
}

impl<'a> BitReader<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self {
            data,
            pos: 0,
            buf: 0,
            nbits: 0,
        }
    }

    #[inline(always)]
    fn refill(&mut self) {
        while self.nbits <= 56 && self.pos < self.data.len() {
            self.buf |= (self.data[self.pos] as u64) << self.nbits;
            self.nbits += 8;
            self.pos += 1;
        }
    }

    #[inline(always)]
    fn read_bits(&mut self, n: u8) -> MapResult<u32> {
        if n == 0 {
            return Ok(0);
        }
        if self.nbits < n {
            self.refill();
            if self.nbits < n {
                return Err(MapError::format("truncated deflate stream"));
            }
        }
        let val = (self.buf & ((1u64 << n) - 1)) as u32;
        self.buf >>= n;
        self.nbits -= n;
        Ok(val)
    }

    fn read_aligned_bytes(&mut self, n: usize) -> MapResult<&'a [u8]> {
        let drop = self.nbits & 7;
        self.buf >>= drop;
        self.nbits -= drop;
        let whole_bytes = (self.nbits / 8) as usize;
        self.pos -= whole_bytes;
        self.buf = 0;
        self.nbits = 0;
        let end = self
            .pos
            .checked_add(n)
            .ok_or_else(|| MapError::format("truncated deflate stored block"))?;
        if end > self.data.len() {
            return Err(MapError::format("truncated deflate stored block"));
        }
        let slice = &self.data[self.pos..end];
        self.pos = end;
        Ok(slice)
    }
}

struct HuffTable {
    fast: [u32; 512],
    counts: [u16; 16],
    first_code: [u32; 16],
    first_sym: [u16; 16],
    symbols: Vec<u16>,
}

impl HuffTable {
    fn from_lengths(lengths: &[u8]) -> MapResult<Self> {
        let mut counts = [0u16; 16];
        for &len in lengths {
            if len > 15 {
                return Err(MapError::format("invalid deflate huffman length"));
            }
            if len > 0 {
                counts[len as usize] += 1;
            }
        }
        let mut left = 1i32;
        for bits in 1..=15 {
            left = (left << 1) - counts[bits] as i32;
            if left < 0 {
                return Err(MapError::format("oversubscribed deflate huffman tree"));
            }
        }
        let mut first_code = [0u32; 16];
        let mut first_sym = [0u16; 16];
        let mut code = 0u32;
        let mut sym_off = 0u16;
        for bits in 1..=15 {
            code = (code + counts[bits - 1] as u32) << 1;
            first_code[bits] = code;
            first_sym[bits] = sym_off;
            sym_off += counts[bits];
        }
        let mut next_code = first_code;
        let mut next_sym = first_sym;
        let mut symbols = vec![0u16; sym_off as usize];
        let mut fast = [0u32; 512];

        for (sym, &len) in lengths.iter().enumerate() {
            if len == 0 {
                continue;
            }
            let l = len as usize;
            let idx = next_sym[l] as usize;
            next_sym[l] += 1;
            symbols[idx] = sym as u16;
            let c = next_code[l];
            next_code[l] += 1;
            if len <= 9 {
                let rev = reverse_bits(c as u16, len) as usize;
                let step = 1usize << len;
                let entry = ((sym as u32) << 8) | (len as u32);
                let mut slot = rev;
                while slot < 512 {
                    fast[slot] = entry;
                    slot += step;
                }
            }
        }
        Ok(Self {
            fast,
            counts,
            first_code,
            first_sym,
            symbols,
        })
    }

    #[inline(always)]
    fn decode(&self, br: &mut BitReader) -> MapResult<u16> {
        if br.nbits < 15 {
            br.refill();
        }
        let entry = self.fast[(br.buf & 511) as usize];
        if entry != 0 {
            let len = (entry & 0xff) as u8;
            if br.nbits < len {
                return Err(MapError::format("truncated deflate huffman symbol"));
            }
            br.buf >>= len;
            br.nbits -= len;
            return Ok((entry >> 8) as u16);
        }
        let mut code = 0u32;
        for bits in 1..=15 {
            let bit = br.read_bits(1)?;
            code = (code << 1) | bit;
            let fc = self.first_code[bits];
            let cnt = self.counts[bits] as u32;
            if code >= fc && code - fc < cnt {
                return Ok(self.symbols[self.first_sym[bits] as usize + (code - fc) as usize]);
            }
        }
        Err(MapError::format("invalid deflate huffman code"))
    }
}

fn fixed_huff_tables() -> (HuffTable, HuffTable) {
    let mut lit_lens = [0u8; 288];
    lit_lens[..=143].fill(8);
    lit_lens[144..=255].fill(9);
    lit_lens[256..=279].fill(7);
    lit_lens[280..=287].fill(8);
    let dist_lens = [5u8; 32];
    (
        HuffTable::from_lengths(&lit_lens).unwrap(),
        HuffTable::from_lengths(&dist_lens).unwrap(),
    )
}

fn inflate_raw(src: &[u8], expected_len: usize) -> MapResult<Vec<u8>> {
    let mut br = BitReader::new(src);
    let mut out = Vec::with_capacity(expected_len);
    let mut fixed_cache: Option<(HuffTable, HuffTable)> = None;

    loop {
        let bfinal = br.read_bits(1)?;
        let btype = br.read_bits(2)?;
        match btype {
            0 => {
                let hdr = br.read_aligned_bytes(4)?;
                let len = u16::from_le_bytes([hdr[0], hdr[1]]);
                let nlen = u16::from_le_bytes([hdr[2], hdr[3]]);
                if len != !nlen {
                    return Err(MapError::format("corrupt deflate stored block header"));
                }
                let raw = br.read_aligned_bytes(len as usize)?;
                if out.len().saturating_add(raw.len()) > expected_len {
                    return Err(MapError::format("deflate output exceeds declared size"));
                }
                out.extend_from_slice(raw);
            }
            1 | 2 => {
                let dyn_tables;
                let (lit_tbl, dist_tbl) = if btype == 1 {
                    let pair = fixed_cache.get_or_insert_with(fixed_huff_tables);
                    (&pair.0, &pair.1)
                } else {
                    let hlit = br.read_bits(5)? as usize + 257;
                    let hdist = br.read_bits(5)? as usize + 1;
                    let hclen = br.read_bits(4)? as usize + 4;
                    if hlit > 286 || hdist > 32 {
                        return Err(MapError::format("invalid dynamic deflate header"));
                    }
                    let mut cl_lens = [0u8; 19];
                    for i in 0..hclen {
                        cl_lens[CL_ORDER[i]] = br.read_bits(3)? as u8;
                    }
                    let cl_tbl = HuffTable::from_lengths(&cl_lens)?;
                    let total = hlit + hdist;
                    let mut all_lens = Vec::with_capacity(total);
                    while all_lens.len() < total {
                        let sym = cl_tbl.decode(&mut br)?;
                        match sym {
                            0..=15 => all_lens.push(sym as u8),
                            16 => {
                                let prev = *all_lens
                                    .last()
                                    .ok_or_else(|| MapError::format("invalid deflate repeat code"))?;
                                let rep = br.read_bits(2)? as usize + 3;
                                if all_lens.len() + rep > total {
                                    return Err(MapError::format("deflate code length overflow"));
                                }
                                all_lens.resize(all_lens.len() + rep, prev);
                            }
                            17 => {
                                let rep = br.read_bits(3)? as usize + 3;
                                if all_lens.len() + rep > total {
                                    return Err(MapError::format("deflate code length overflow"));
                                }
                                all_lens.resize(all_lens.len() + rep, 0);
                            }
                            18 => {
                                let rep = br.read_bits(7)? as usize + 11;
                                if all_lens.len() + rep > total {
                                    return Err(MapError::format("deflate code length overflow"));
                                }
                                all_lens.resize(all_lens.len() + rep, 0);
                            }
                            _ => return Err(MapError::format("invalid deflate code length symbol")),
                        }
                    }
                    dyn_tables = (
                        HuffTable::from_lengths(&all_lens[..hlit])?,
                        HuffTable::from_lengths(&all_lens[hlit..])?,
                    );
                    (&dyn_tables.0, &dyn_tables.1)
                };

                loop {
                    let sym = lit_tbl.decode(&mut br)? as usize;
                    if sym < 256 {
                        if out.len() >= expected_len {
                            return Err(MapError::format("deflate output exceeds declared size"));
                        }
                        out.push(sym as u8);
                    } else if sym == 256 {
                        break;
                    } else if sym <= 285 {
                        let li = sym - 257;
                        let length = LEN_BASE[li] as usize + br.read_bits(LEN_EXTRA[li])? as usize;
                        let dsym = dist_tbl.decode(&mut br)? as usize;
                        if dsym >= 30 {
                            return Err(MapError::format("invalid deflate distance symbol"));
                        }
                        let dist =
                            DIST_BASE[dsym] as usize + br.read_bits(DIST_EXTRA[dsym])? as usize;
                        if dist == 0
                            || dist > out.len()
                            || out.len().saturating_add(length) > expected_len
                        {
                            return Err(MapError::format("corrupt deflate back-reference"));
                        }
                        let dst = out.len();
                        let src_off = dst - dist;
                        if dist == 1 {
                            let b = out[src_off];
                            out.resize(dst + length, b);
                        } else if dist >= length {
                            out.extend_from_within(src_off..src_off + length);
                        } else {
                            out.extend_from_within(src_off..src_off + dist);
                            let mut copied = dist;
                            while copied < length {
                                let step = copied.min(length - copied);
                                out.extend_from_within(dst..dst + step);
                                copied += step;
                            }
                        }
                    } else {
                        return Err(MapError::format("invalid deflate literal/length symbol"));
                    }
                }
            }
            _ => return Err(MapError::format("invalid deflate block type")),
        }
        if bfinal != 0 {
            break;
        }
    }
    if out.len() != expected_len {
        return Err(MapError::format("deflated npz entry size mismatch"));
    }
    Ok(out)
}

const CRC32_TABLES: [[u32; 256]; 8] = {
    let mut tables = [[0u32; 256]; 8];
    let mut i = 0usize;
    while i < 256 {
        let mut c = i as u32;
        let mut bit = 0;
        while bit < 8 {
            c = if (c & 1) != 0 {
                (c >> 1) ^ 0xedb8_8320
            } else {
                c >> 1
            };
            bit += 1;
        }
        tables[0][i] = c;
        i += 1;
    }
    let mut slice = 1usize;
    while slice < 8 {
        let mut j = 0usize;
        while j < 256 {
            let prev = tables[slice - 1][j];
            tables[slice][j] = (prev >> 8) ^ tables[0][(prev & 0xff) as usize];
            j += 1;
        }
        slice += 1;
    }
    tables
};

/// Incremental slicing-by-8 IEEE 802.3 CRC32 update.
#[inline]
fn crc32_update(running_crc: u32, data: &[u8]) -> u32 {
    if data.is_empty() {
        return running_crc;
    }
    let mut crc = !running_crc;
    let mut chunks = data.chunks_exact(8);
    for chunk in &mut chunks {
        let lo = u32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
        let hi = u32::from_le_bytes([chunk[4], chunk[5], chunk[6], chunk[7]]);
        let one = crc ^ lo;
        crc = CRC32_TABLES[7][(one & 0xff) as usize]
            ^ CRC32_TABLES[6][((one >> 8) & 0xff) as usize]
            ^ CRC32_TABLES[5][((one >> 16) & 0xff) as usize]
            ^ CRC32_TABLES[4][((one >> 24) & 0xff) as usize]
            ^ CRC32_TABLES[3][(hi & 0xff) as usize]
            ^ CRC32_TABLES[2][((hi >> 8) & 0xff) as usize]
            ^ CRC32_TABLES[1][((hi >> 16) & 0xff) as usize]
            ^ CRC32_TABLES[0][((hi >> 24) & 0xff) as usize];
    }
    for &b in chunks.remainder() {
        crc = (crc >> 8) ^ CRC32_TABLES[0][((crc ^ (b as u32)) & 0xff) as usize];
    }
    !crc
}

/// Table-driven slicing-by-8 IEEE 802.3 CRC32 matching `lingtu::maps::Crc32`.
pub fn crc32(data: &[u8]) -> u32 {
    crc32_update(0, data)
}

#[inline]
fn gf2_matrix_times(mat: &[u32; 32], mut vec: u32) -> u32 {
    let mut sum = 0u32;
    let mut i = 0usize;
    while vec != 0 {
        if (vec & 1) != 0 {
            sum ^= mat[i];
        }
        vec >>= 1;
        i += 1;
    }
    sum
}

#[inline]
fn gf2_matrix_square(square: &mut [u32; 32], mat: &[u32; 32]) {
    for n in 0..32 {
        square[n] = gf2_matrix_times(mat, mat[n]);
    }
}

/// Exact GF(2) CRC32 concatenation: returns `crc32(A || B)` given `crc32(A)`, `crc32(B)`, and `B.len()`.
pub fn crc32_combine(mut crc1: u32, crc2: u32, mut len2: usize) -> u32 {
    if len2 == 0 {
        return crc1;
    }
    let mut odd = [0u32; 32];
    let mut even = [0u32; 32];
    odd[0] = 0xedb8_8320;
    let mut row = 1u32;
    for slot in odd.iter_mut().skip(1) {
        *slot = row;
        row <<= 1;
    }
    gf2_matrix_square(&mut even, &odd);
    gf2_matrix_square(&mut odd, &even);
    while len2 != 0 {
        gf2_matrix_square(&mut even, &odd);
        if (len2 & 1) != 0 {
            crc1 = gf2_matrix_times(&even, crc1);
        }
        len2 >>= 1;
        if len2 == 0 {
            break;
        }
        gf2_matrix_square(&mut odd, &even);
        if (len2 & 1) != 0 {
            crc1 = gf2_matrix_times(&odd, crc1);
        }
        len2 >>= 1;
    }
    crc1 ^ crc2
}

fn crc32_f32_slice(data: &[f32]) -> u32 {
    let mut crc = 0u32;
    let mut buf = [0u8; 4096];
    for chunk in data.chunks(1024) {
        for (i, &v) in chunk.iter().enumerate() {
            buf[i * 4..i * 4 + 4].copy_from_slice(&v.to_le_bytes());
        }
        crc = crc32_update(crc, &buf[..chunk.len() * 4]);
    }
    crc
}

fn crc32_i8_slice(data: &[i8]) -> u32 {
    let mut crc = 0u32;
    let mut buf = [0u8; 4096];
    for chunk in data.chunks(4096) {
        for (dst, &v) in buf[..chunk.len()].iter_mut().zip(chunk.iter()) {
            *dst = v as u8;
        }
        crc = crc32_update(crc, &buf[..chunk.len()]);
    }
    crc
}

/// Parallel zero-allocation CRC32 over little-endian `f32` slices via GF(2) combine.
pub fn crc32_f32_parallel(data: &[f32]) -> u32 {
    if data.len() < 131_072 {
        return crc32_f32_slice(data);
    }
    let workers = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(2)
        .clamp(2, 8);
    let chunk_len = data.len().div_ceil(workers);
    let parts: Vec<(u32, usize)> = std::thread::scope(|s| {
        let handles: Vec<_> = data
            .chunks(chunk_len)
            .map(|c| s.spawn(move || (crc32_f32_slice(c), c.len() * 4)))
            .collect();
        handles.into_iter().map(|h| h.join().unwrap()).collect()
    });
    let mut combined = 0u32;
    for (part_crc, byte_len) in parts {
        combined = crc32_combine(combined, part_crc, byte_len);
    }
    combined
}

/// Parallel zero-allocation CRC32 over `i8` slices via GF(2) combine.
pub fn crc32_i8_parallel(data: &[i8]) -> u32 {
    if data.len() < 524_288 {
        return crc32_i8_slice(data);
    }
    let workers = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(2)
        .clamp(2, 8);
    let chunk_len = data.len().div_ceil(workers);
    let parts: Vec<(u32, usize)> = std::thread::scope(|s| {
        let handles: Vec<_> = data
            .chunks(chunk_len)
            .map(|c| s.spawn(move || (crc32_i8_slice(c), c.len())))
            .collect();
        handles.into_iter().map(|h| h.join().unwrap()).collect()
    });
    let mut combined = 0u32;
    for (part_crc, byte_len) in parts {
        combined = crc32_combine(combined, part_crc, byte_len);
    }
    combined
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtMapTraversabilityParams {
    pub lethal: f32,
    pub inscribed: f32,
    pub max_slope_deg: f32,
    pub soft_slope_start_deg: f32,
    pub safe_distance: f32,
    pub proximity_cap: f32,
}

impl Default for LtMapTraversabilityParams {
    fn default() -> Self {
        Self {
            lethal: 100.0,
            inscribed: 99.0,
            max_slope_deg: 35.0,
            soft_slope_start_deg: 3.0,
            safe_distance: 1.5,
            proximity_cap: 50.0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapGridMeta {
    pub rows: i32,
    pub cols: i32,
    pub resolution: f64,
    pub origin_x: f64,
    pub origin_y: f64,
}

#[derive(Clone, Debug)]
pub struct OccupancyArtifact {
    pub meta: LtMapGridMeta,
    pub grid: Vec<i8>,
}

struct NpyArray {
    descr: String,
    shape: Vec<i32>,
    payload: Vec<u8>,
}

fn read_u16_le(bytes: &[u8], off: usize) -> MapResult<u16> {
    if off.checked_add(2).map_or(true, |end| end > bytes.len()) {
        return Err(MapError::format("unexpected EOF while reading u16"));
    }
    Ok(u16::from_le_bytes([bytes[off], bytes[off + 1]]))
}

fn read_u32_le(bytes: &[u8], off: usize) -> MapResult<u32> {
    if off.checked_add(4).map_or(true, |end| end > bytes.len()) {
        return Err(MapError::format("unexpected EOF while reading u32"));
    }
    Ok(u32::from_le_bytes([
        bytes[off],
        bytes[off + 1],
        bytes[off + 2],
        bytes[off + 3],
    ]))
}

pub fn read_stored_npz(bytes: &[u8]) -> MapResult<BTreeMap<String, Vec<u8>>> {
    let mut out = BTreeMap::new();
    let mut offset = 0usize;
    while offset + 4 <= bytes.len() {
        let sig = read_u32_le(bytes, offset)?;
        if sig == 0x0201_4b50 || sig == 0x0605_4b50 {
            break;
        }
        if sig != 0x0403_4b50 {
            return Err(MapError::format("invalid npz local header"));
        }
        let flags = read_u16_le(bytes, offset + 6)?;
        let method = read_u16_le(bytes, offset + 8)?;
        let expected_crc = read_u32_le(bytes, offset + 14)?;
        let compressed = read_u32_le(bytes, offset + 18)? as usize;
        let uncompressed = read_u32_le(bytes, offset + 22)? as usize;
        let name_len = read_u16_le(bytes, offset + 26)? as usize;
        let extra_len = read_u16_le(bytes, offset + 28)? as usize;
        if (flags & 0x8) != 0 {
            return Err(MapError::format("npz data descriptors are not supported"));
        }
        if method != ZIP_METHOD_STORED && method != ZIP_METHOD_DEFLATED {
            return Err(MapError::format(format!(
                "unsupported npz compression method: {method}"
            )));
        }
        let name_offset = offset + 30;
        let data_offset = name_offset
            .checked_add(name_len)
            .and_then(|v| v.checked_add(extra_len))
            .ok_or_else(|| MapError::format("truncated npz entry"))?;
        let data_end = data_offset
            .checked_add(compressed)
            .ok_or_else(|| MapError::format("truncated npz entry"))?;
        if data_end > bytes.len() {
            return Err(MapError::format("truncated npz entry"));
        }
        let name = String::from_utf8_lossy(&bytes[name_offset..name_offset + name_len]).into_owned();
        let entry = if method == ZIP_METHOD_STORED {
            if compressed != uncompressed {
                return Err(MapError::format("stored npz entry size mismatch"));
            }
            bytes[data_offset..data_end].to_vec()
        } else {
            if uncompressed > MAX_NPZ_ENTRY_BYTES {
                return Err(MapError::format("deflated npz entry exceeds parser limits"));
            }
            inflate_raw(&bytes[data_offset..data_end], uncompressed)?
        };
        if crc32(&entry) != expected_crc {
            return Err(MapError::format(format!("npz entry CRC mismatch: {name}")));
        }
        if out.insert(name.clone(), entry).is_some() {
            return Err(MapError::format(format!("duplicate npz entry: {name}")));
        }
        offset = data_end;
    }
    Ok(out)
}

fn make_npy_header(descr: &str, shape: &str, payload_len: usize) -> Vec<u8> {
    let mut dict = format!("{{'descr': '{descr}', 'fortran_order': False, 'shape': {shape}, }}");
    let prefix = 10usize;
    let rem = (prefix + dict.len() + 1) % 16;
    let padding = if rem == 0 { 0 } else { 16 - rem };
    for _ in 0..padding {
        dict.push(' ');
    }
    dict.push('\n');

    let mut out = Vec::with_capacity(10 + dict.len() + payload_len);
    out.push(0x93);
    out.extend_from_slice(b"NUMPY");
    out.push(1);
    out.push(0);
    out.extend_from_slice(&(dict.len() as u16).to_le_bytes());
    out.extend_from_slice(dict.as_bytes());
    out
}

fn make_npy(descr: &str, shape: &str, payload: &[u8]) -> Vec<u8> {
    let mut out = make_npy_header(descr, shape, payload.len());
    out.extend_from_slice(payload);
    out
}

fn make_scalar_f64_npy(val: f64) -> Vec<u8> {
    make_npy("<f8", "()", &val.to_le_bytes())
}

fn make_origin_npy(ox: f64, oy: f64) -> Vec<u8> {
    let mut buf = [0u8; 16];
    buf[..8].copy_from_slice(&ox.to_le_bytes());
    buf[8..].copy_from_slice(&oy.to_le_bytes());
    make_npy("<f8", "(2,)", &buf)
}

fn parse_npy(bytes: &[u8]) -> MapResult<NpyArray> {
    if bytes.len() < 10 || bytes[0] != 0x93 || &bytes[1..6] != b"NUMPY" {
        return Err(MapError::format("invalid npy payload"));
    }
    let major = bytes[6];
    let (header_len, header_offset) = match major {
        1 => (read_u16_le(bytes, 8)? as usize, 10usize),
        2 | 3 => (read_u32_le(bytes, 8)? as usize, 12usize),
        _ => return Err(MapError::format("unsupported npy version")),
    };
    let payload_offset = header_offset
        .checked_add(header_len)
        .ok_or_else(|| MapError::format("truncated npy header"))?;
    if payload_offset > bytes.len() {
        return Err(MapError::format("truncated npy header"));
    }
    let header = String::from_utf8_lossy(&bytes[header_offset..payload_offset]);
    let find_quoted = |key: &str| -> MapResult<String> {
        let marker = format!("'{key}': '");
        let start = header
            .find(&marker)
            .ok_or_else(|| MapError::format(format!("missing npy header field: {key}")))?;
        let val_start = start + marker.len();
        let rel_end = header[val_start..]
            .find('\'')
            .ok_or_else(|| MapError::format(format!("unterminated npy header field: {key}")))?;
        Ok(header[val_start..val_start + rel_end].to_string())
    };
    let descr = find_quoted("descr")?;
    let shape_key = header
        .find("'shape':")
        .ok_or_else(|| MapError::format("missing npy shape"))?;
    let open = header[shape_key..]
        .find('(')
        .map(|i| shape_key + i)
        .ok_or_else(|| MapError::format("invalid npy shape"))?;
    let close = header[open..]
        .find(')')
        .map(|i| open + i)
        .ok_or_else(|| MapError::format("invalid npy shape"))?;
    let shape_text = &header[open + 1..close];

    let mut shape = Vec::new();
    let mut cursor = 0usize;
    while cursor < shape_text.len() {
        let comma = shape_text[cursor..].find(',').map(|i| cursor + i);
        let end = comma.unwrap_or(shape_text.len());
        let token = shape_text[cursor..end].trim();
        if token.is_empty() {
            return Err(MapError::format("npy shape contains an empty dimension"));
        }
        let dim: i32 = token
            .parse()
            .map_err(|_| MapError::format("npy shape contains an invalid dimension"))?;
        if dim <= 0 {
            return Err(MapError::format("npy shape contains an invalid dimension"));
        }
        shape.push(dim);
        if shape.len() > 8 {
            return Err(MapError::format("npy shape rank exceeds parser limits"));
        }
        let Some(cpos) = comma else {
            break;
        };
        cursor = cpos + 1;
        if shape_text[cursor..].trim().is_empty() {
            if shape.len() != 1 {
                return Err(MapError::format("npy shape has an invalid trailing comma"));
            }
            break;
        }
    }

    Ok(NpyArray {
        descr,
        shape,
        payload: bytes[payload_offset..].to_vec(),
    })
}

fn checked_grid_cells(rows: i32, cols: i32, ctx: &str) -> MapResult<usize> {
    if rows <= 0 || cols <= 0 {
        return Err(MapError::format(format!("{ctx} grid is empty")));
    }
    let r = rows as usize;
    let c = cols as usize;
    if r > MAX_GRID_CELLS / c {
        return Err(MapError::format(format!(
            "{ctx} grid exceeds parser limits"
        )));
    }
    Ok(r * c)
}

fn npy_entry<'a>(entries: &'a BTreeMap<String, Vec<u8>>, name: &str) -> MapResult<&'a [u8]> {
    entries
        .get(name)
        .map(Vec::as_slice)
        .ok_or_else(|| MapError::format(format!("missing npz entry: {name}")))
}

fn scalar_f64(array: &NpyArray) -> MapResult<f64> {
    if array.descr != "<f8" || !array.shape.is_empty() || array.payload.len() != 8 {
        return Err(MapError::format("expected scalar float64 npy"));
    }
    Ok(f64::from_le_bytes(array.payload[..8].try_into().unwrap()))
}

fn origin_f64(array: &NpyArray) -> MapResult<[f64; 2]> {
    if array.descr != "<f8"
        || array.shape.len() != 1
        || array.shape[0] != 2
        || array.payload.len() != 16
    {
        return Err(MapError::format("expected origin float64[2] npy"));
    }
    Ok([
        f64::from_le_bytes(array.payload[0..8].try_into().unwrap()),
        f64::from_le_bytes(array.payload[8..16].try_into().unwrap()),
    ])
}

pub fn decode_occupancy_npz(bytes: &[u8]) -> MapResult<OccupancyArtifact> {
    let entries = read_stored_npz(bytes)?;
    let grid_arr = parse_npy(npy_entry(&entries, "grid.npy")?)?;
    if grid_arr.descr != "|i1" || grid_arr.shape.len() != 2 {
        return Err(MapError::format("occupancy grid must be int8 HxW"));
    }
    let rows = grid_arr.shape[0];
    let cols = grid_arr.shape[1];
    let cells = checked_grid_cells(rows, cols, "occupancy")?;
    if grid_arr.payload.len() != cells {
        return Err(MapError::format("npy payload size does not match shape"));
    }
    let mut grid = Vec::with_capacity(cells);
    for &b in &grid_arr.payload {
        let v = b as i8;
        if !(-1..=100).contains(&v) {
            return Err(MapError::format(
                "occupancy grid contains a value outside [-1, 100]",
            ));
        }
        grid.push(v);
    }
    let resolution = scalar_f64(&parse_npy(npy_entry(&entries, "resolution.npy")?)?)?;
    let origin = origin_f64(&parse_npy(npy_entry(&entries, "origin.npy")?)?)?;
    if !resolution.is_finite()
        || resolution <= 0.0
        || !origin[0].is_finite()
        || !origin[1].is_finite()
    {
        return Err(MapError::format("occupancy grid geometry is invalid"));
    }
    Ok(OccupancyArtifact {
        meta: LtMapGridMeta {
            rows,
            cols,
            resolution,
            origin_x: origin[0],
            origin_y: origin[1],
        },
        grid,
    })
}

pub fn encode_occupancy_npz(grid: &[i8], meta: &LtMapGridMeta) -> MapResult<Vec<u8>> {
    let cells = checked_grid_cells(meta.rows, meta.cols, "occupancy")?;
    if grid.len() != cells {
        return Err(MapError::format("occupancy grid size does not match shape"));
    }
    let mut zip = ZipStreamWriter::new(Cursor::new(Vec::new()));
    zip.write_i8_npy_entry("grid.npy", meta.rows, meta.cols, grid)?;
    zip.write_raw_entry("resolution.npy", &make_scalar_f64_npy(meta.resolution))?;
    zip.write_raw_entry("origin.npy", &make_origin_npy(meta.origin_x, meta.origin_y))?;
    Ok(zip.finish_into_inner()?.into_inner())
}

const STREAM_PACK_BYTES: usize = 1 << 20;

struct ZipEntryMeta<'a> {
    name: &'a str,
    method: u16,
    crc: u32,
    comp_len: u32,
    uncomp_len: u32,
    offset: u32,
}

struct ZipStreamWriter<'a, W: Write + Seek> {
    writer: W,
    written: u64,
    entries: Vec<ZipEntryMeta<'a>>,
    pack_buf: Vec<u8>,
    deflater: DeflateStreamEncoder,
}

impl<'a, W: Write + Seek> ZipStreamWriter<'a, W> {
    fn new(writer: W) -> Self {
        Self {
            writer,
            written: 0,
            entries: Vec::with_capacity(6),
            pack_buf: Vec::new(),
            deflater: DeflateStreamEncoder::new(),
        }
    }

    fn write_bytes(&mut self, data: &[u8]) -> MapResult<()> {
        self.writer
            .write_all(data)
            .map_err(|e| MapError::io(format!("failed to write npz stream: {e}")))?;
        self.written += data.len() as u64;
        Ok(())
    }

    fn write_local_header(
        &mut self,
        name: &'a str,
        method: u16,
        crc: u32,
        comp_len: usize,
        uncomp_len: usize,
    ) -> MapResult<usize> {
        let local_offset = u32::try_from(self.written)
            .map_err(|_| MapError::overflow("npz archive exceeds 4 GiB"))?;
        let comp_u32 = u32::try_from(comp_len)
            .map_err(|_| MapError::overflow("npz entry exceeds 4 GiB"))?;
        let uncomp_u32 = u32::try_from(uncomp_len)
            .map_err(|_| MapError::overflow("npz entry exceeds 4 GiB"))?;
        let name_len = u16::try_from(name.len())
            .map_err(|_| MapError::overflow("npz entry name too long"))?;
        let entry_idx = self.entries.len();
        self.entries.push(ZipEntryMeta {
            name,
            method,
            crc,
            comp_len: comp_u32,
            uncomp_len: uncomp_u32,
            offset: local_offset,
        });
        let mut hdr = [0u8; 30];
        hdr[0..4].copy_from_slice(&0x0403_4b50_u32.to_le_bytes());
        hdr[4..6].copy_from_slice(&20u16.to_le_bytes());
        hdr[8..10].copy_from_slice(&method.to_le_bytes());
        hdr[14..18].copy_from_slice(&crc.to_le_bytes());
        hdr[18..22].copy_from_slice(&comp_u32.to_le_bytes());
        hdr[22..26].copy_from_slice(&uncomp_u32.to_le_bytes());
        hdr[26..28].copy_from_slice(&name_len.to_le_bytes());
        self.write_bytes(&hdr)?;
        self.write_bytes(name.as_bytes())?;
        Ok(entry_idx)
    }

    fn patch_compressed_len(&mut self, entry_idx: usize, comp_bytes: u64) -> MapResult<()> {
        let comp_u32 = u32::try_from(comp_bytes)
            .map_err(|_| MapError::overflow("npz compressed entry exceeds 4 GiB"))?;
        let local_offset = self.entries[entry_idx].offset as u64;
        self.entries[entry_idx].comp_len = comp_u32;
        self.writer
            .seek(SeekFrom::Start(local_offset + 18))
            .map_err(|e| MapError::io(format!("failed to seek npz header: {e}")))?;
        self.writer
            .write_all(&comp_u32.to_le_bytes())
            .map_err(|e| MapError::io(format!("failed to patch npz compressed size: {e}")))?;
        self.writer
            .seek(SeekFrom::Start(self.written))
            .map_err(|e| MapError::io(format!("failed to restore npz cursor: {e}")))?;
        Ok(())
    }

    fn write_raw_entry(&mut self, name: &'a str, data: &[u8]) -> MapResult<()> {
        let entry_crc = crc32(data);
        self.write_local_header(name, ZIP_METHOD_STORED, entry_crc, data.len(), data.len())?;
        self.write_bytes(data)
    }

    fn write_f32_npy_entry(
        &mut self,
        name: &'a str,
        rows: i32,
        cols: i32,
        data: &[f32],
    ) -> MapResult<()> {
        let shape = format!("({rows}, {cols})");
        let npy_hdr = make_npy_header("<f4", &shape, 0);
        let payload_bytes = data.len() * 4;
        let payload_crc = crc32_f32_parallel(data);
        let entry_crc = crc32_combine(crc32(&npy_hdr), payload_crc, payload_bytes);
        let entry_idx = self.write_local_header(
            name,
            ZIP_METHOD_DEFLATED,
            entry_crc,
            0,
            npy_hdr.len() + payload_bytes,
        )?;
        self.deflater.reset();
        let mut comp_bytes = self.deflater.write_data(&npy_hdr, &mut self.writer)?;

        let chunk_elems = STREAM_PACK_BYTES / 4;
        let cap = (data.len().min(chunk_elems)) * 4;
        if self.pack_buf.capacity() < cap {
            self.pack_buf.reserve(cap - self.pack_buf.len());
        }
        for chunk in data.chunks(chunk_elems) {
            self.pack_buf.clear();
            for &v in chunk {
                self.pack_buf.extend_from_slice(&v.to_le_bytes());
            }
            comp_bytes += self.deflater.write_data(&self.pack_buf, &mut self.writer)?;
        }
        comp_bytes += self.deflater.finish(&mut self.writer)?;
        self.written += comp_bytes;
        self.patch_compressed_len(entry_idx, comp_bytes)
    }

    fn write_i8_npy_entry(
        &mut self,
        name: &'a str,
        rows: i32,
        cols: i32,
        data: &[i8],
    ) -> MapResult<()> {
        let shape = format!("({rows}, {cols})");
        let npy_hdr = make_npy_header("|i1", &shape, 0);
        let payload_crc = crc32_i8_parallel(data);
        let entry_crc = crc32_combine(crc32(&npy_hdr), payload_crc, data.len());
        let entry_idx = self.write_local_header(
            name,
            ZIP_METHOD_DEFLATED,
            entry_crc,
            0,
            npy_hdr.len() + data.len(),
        )?;
        self.deflater.reset();
        let mut comp_bytes = self.deflater.write_data(&npy_hdr, &mut self.writer)?;

        let cap = data.len().min(STREAM_PACK_BYTES);
        if self.pack_buf.capacity() < cap {
            self.pack_buf.reserve(cap - self.pack_buf.len());
        }
        for chunk in data.chunks(STREAM_PACK_BYTES) {
            self.pack_buf.clear();
            self.pack_buf.extend(chunk.iter().map(|&v| v as u8));
            comp_bytes += self.deflater.write_data(&self.pack_buf, &mut self.writer)?;
        }
        comp_bytes += self.deflater.finish(&mut self.writer)?;
        self.written += comp_bytes;
        self.patch_compressed_len(entry_idx, comp_bytes)
    }

    fn finish_into_inner(mut self) -> MapResult<W> {
        let central_start = u32::try_from(self.written)
            .map_err(|_| MapError::overflow("npz central directory exceeds 4 GiB"))?;
        let entries = std::mem::take(&mut self.entries);
        let count = entries.len() as u16;
        for e in &entries {
            let mut cdr = [0u8; 46];
            cdr[0..4].copy_from_slice(&0x0201_4b50_u32.to_le_bytes());
            cdr[4..6].copy_from_slice(&20u16.to_le_bytes());
            cdr[6..8].copy_from_slice(&20u16.to_le_bytes());
            cdr[10..12].copy_from_slice(&e.method.to_le_bytes());
            cdr[16..20].copy_from_slice(&e.crc.to_le_bytes());
            cdr[20..24].copy_from_slice(&e.comp_len.to_le_bytes());
            cdr[24..28].copy_from_slice(&e.uncomp_len.to_le_bytes());
            cdr[28..30].copy_from_slice(&(e.name.len() as u16).to_le_bytes());
            cdr[42..46].copy_from_slice(&e.offset.to_le_bytes());
            self.write_bytes(&cdr)?;
            self.write_bytes(e.name.as_bytes())?;
        }
        let central_size = (self.written as u32).wrapping_sub(central_start);
        let mut eocd = [0u8; 22];
        eocd[0..4].copy_from_slice(&0x0605_4b50_u32.to_le_bytes());
        eocd[8..10].copy_from_slice(&count.to_le_bytes());
        eocd[10..12].copy_from_slice(&count.to_le_bytes());
        eocd[12..16].copy_from_slice(&central_size.to_le_bytes());
        eocd[16..20].copy_from_slice(&central_start.to_le_bytes());
        self.write_bytes(&eocd)?;
        self.writer
            .flush()
            .map_err(|e| MapError::io(format!("failed to flush npz stream: {e}")))?;
        Ok(self.writer)
    }

    fn finish(self) -> MapResult<()> {
        let _ = self.finish_into_inner()?;
        Ok(())
    }
}

fn open_npz_buf_writer(path: &Path) -> MapResult<BufWriter<File>> {
    let file = File::create(path)
        .map_err(|e| MapError::io(format!("failed to create {}: {e}", path.display())))?;
    Ok(BufWriter::with_capacity(STREAM_PACK_BYTES, file))
}

/// Streams a deflated `occupancy.npz` directly to disk without full `.npy`/ZIP allocations.
pub fn write_occupancy_npz_file(
    path: &Path,
    grid: &[i8],
    meta: &LtMapGridMeta,
) -> MapResult<()> {
    let cells = checked_grid_cells(meta.rows, meta.cols, "occupancy")?;
    if grid.len() != cells {
        return Err(MapError::format("occupancy grid size does not match shape"));
    }
    let mut zip = ZipStreamWriter::new(open_npz_buf_writer(path)?);
    zip.write_i8_npy_entry("grid.npy", meta.rows, meta.cols, grid)?;
    zip.write_raw_entry("resolution.npy", &make_scalar_f64_npy(meta.resolution))?;
    zip.write_raw_entry("origin.npy", &make_origin_npy(meta.origin_x, meta.origin_y))?;
    zip.finish()
}

/// Streams a deflated `esdf.npz` directly to disk without full `.npy`/ZIP allocations.
pub fn write_esdf_npz_file(
    path: &Path,
    distance: &[f32],
    grad_x: &[f32],
    grad_y: &[f32],
    meta: &LtMapGridMeta,
) -> MapResult<()> {
    let cells = checked_grid_cells(meta.rows, meta.cols, "esdf")?;
    if distance.len() != cells || grad_x.len() != cells || grad_y.len() != cells {
        return Err(MapError::format("esdf payload size does not match shape"));
    }
    let mut zip = ZipStreamWriter::new(open_npz_buf_writer(path)?);
    zip.write_f32_npy_entry("distance.npy", meta.rows, meta.cols, distance)?;
    zip.write_f32_npy_entry("grad_x.npy", meta.rows, meta.cols, grad_x)?;
    zip.write_f32_npy_entry("grad_y.npy", meta.rows, meta.cols, grad_y)?;
    zip.write_raw_entry("resolution.npy", &make_scalar_f64_npy(meta.resolution))?;
    zip.write_raw_entry("origin.npy", &make_origin_npy(meta.origin_x, meta.origin_y))?;
    zip.finish()
}

/// Streams a deflated `traversability.npz` directly to disk without full `.npy`/ZIP allocations.
pub fn write_traversability_npz_file(
    path: &Path,
    cost: &[f32],
    meta: &LtMapGridMeta,
) -> MapResult<()> {
    let cells = checked_grid_cells(meta.rows, meta.cols, "traversability")?;
    if cost.len() != cells {
        return Err(MapError::format(
            "traversability payload size does not match shape",
        ));
    }
    let mut zip = ZipStreamWriter::new(open_npz_buf_writer(path)?);
    zip.write_f32_npy_entry("cost.npy", meta.rows, meta.cols, cost)?;
    zip.write_raw_entry("resolution.npy", &make_scalar_f64_npy(meta.resolution))?;
    zip.write_raw_entry("origin.npy", &make_origin_npy(meta.origin_x, meta.origin_y))?;
    zip.finish()
}

// ============================================================================
// Felzenszwalb-Huttenlocher 1D/2D EDT, Signed ESDF & Traversability Fusion
// ============================================================================

struct Edt1DIntScratch {
    v: Vec<i32>,
    fv: Vec<i32>,
    gv: Vec<i32>,
}

impl Edt1DIntScratch {
    fn with_len(n: usize) -> Self {
        Self {
            v: vec![0i32; n],
            fv: vec![0i32; n],
            gv: vec![0i32; n],
        }
    }
}

/// Division-free exact integer Meijster/Felzenszwalb 1D lower envelope over `u16`
/// vertical distances (`0` = feature, `u16::MAX` = no feature in column).
/// Valid whenever `rows <= 32_000` and `cols <= 32_000` (`d^2 + q^2 <= 2.05e9 < i32::MAX`).
fn distance_transform_1d_u16_into(row: &[u16], out: &mut [f32], scratch: &mut Edt1DIntScratch) {
    let n = row.len();
    if n == 0 {
        return;
    }
    let v = &mut scratch.v[..n];
    let fv = &mut scratch.fv[..n];
    let gv = &mut scratch.gv[..n];

    let mut has_any = false;
    let mut skipped_zero = false;
    let mut top = 0usize;
    for q in 0..n {
        let d = row[q];
        if d == u16::MAX {
            continue;
        }
        if d == 0 && q > 0 && row[q - 1] == 0 && q + 1 < n && row[q + 1] == 0 {
            skipped_zero = true;
            continue;
        }
        let qi = q as i32;
        let di = d as i32;
        let fq = di * di;
        let gq = fq + qi * qi;
        if !has_any {
            has_any = true;
            v[0] = qi;
            fv[0] = fq;
            gv[0] = gq;
            top = 0;
            continue;
        }
        while top > 0 {
            let vk = v[top];
            let gvk = gv[top];
            let vp = v[top - 1];
            let gvp = gv[top - 1];
            if (gq - gvk) as i64 * (vk - vp) as i64 <= (gvk - gvp) as i64 * (qi - vk) as i64 {
                top -= 1;
            } else {
                break;
            }
        }
        top += 1;
        v[top] = qi;
        fv[top] = fq;
        gv[top] = gq;
    }

    if !has_any {
        out[..n].fill(1e20_f32);
        return;
    }

    // Segmented branchless evaluation: compute exact integer switch index once per
    // surviving hull vertex so each contiguous span vectorizes cleanly with zero branches.
    let mut q = 0usize;
    let mut k = 0usize;
    while q < n {
        let mut seg_end = n;
        while k < top {
            let dg = (gv[k + 1] - gv[k]) as i64;
            let d2v = 2 * (v[k + 1] - v[k]) as i64;
            let sw = if dg <= 0 {
                0usize
            } else {
                ((dg + d2v - 1) / d2v).min(n as i64) as usize
            };
            if sw <= q {
                k += 1;
            } else {
                seg_end = sw;
                break;
            }
        }
        let cv = v[k];
        let cfv = fv[k];
        for (off, dst) in out[q..seg_end].iter_mut().enumerate() {
            let diff = ((q + off) as i32) - cv;
            *dst = (diff * diff + cfv) as f32;
        }
        q = seg_end;
    }

    if skipped_zero {
        for (dst, &d) in out[..n].iter_mut().zip(row.iter()) {
            if d == 0 {
                *dst = 0.0;
            }
        }
    }
}

struct Edt1DScratch {
    v: Vec<i32>,
    z: Vec<f64>,
}

fn distance_transform_1d_f64_from_int(col: &[i32], out: &mut [f32], scratch: &mut Edt1DScratch) {
    let inf = 1e20_f32;
    let n = col.len();
    if n == 0 {
        return;
    }
    if scratch.v.len() < n {
        scratch.v.resize(n, 0);
    }
    if scratch.z.len() < n + 1 {
        scratch.z.resize(n + 1, 0.0);
    }

    let mut first = true;
    let mut k = 0usize;
    for (qi, &d) in col.iter().enumerate() {
        if d == i32::MAX {
            continue;
        }
        let q = qi as i32;
        if first {
            first = false;
            scratch.v[0] = q;
            scratch.z[0] = f64::NEG_INFINITY;
            scratch.z[1] = f64::INFINITY;
            continue;
        }
        let dq = q as f64;
        let fq = (d as f64) * (d as f64);
        let mut s;
        loop {
            let vk = scratch.v[k];
            let dvk = vk as f64;
            let fd = col[vk as usize] as f64;
            let fvk = fd * fd;
            s = (fq - fvk) / (2.0 * (dq - dvk)) + 0.5 * (dq + dvk);
            if s <= scratch.z[k] && k > 0 {
                k -= 1;
            } else {
                break;
            }
        }
        k += 1;
        scratch.v[k] = q;
        scratch.z[k] = s;
        scratch.z[k + 1] = f64::INFINITY;
    }
    if first {
        out[..n].fill(inf);
        return;
    }
    k = 0;
    let mut vk = scratch.v[0];
    let mut fvk = {
        let fd = col[vk as usize] as f64;
        fd * fd
    };
    let mut next_z = scratch.z[1];
    for (q, dst) in out[..n].iter_mut().enumerate() {
        let dq = q as f64;
        while next_z < dq {
            k += 1;
            vk = scratch.v[k];
            let fd = col[vk as usize] as f64;
            fvk = fd * fd;
            next_z = scratch.z[k + 1];
        }
        let diff = (q as i32 - vk) as f64;
        *dst = (diff * diff + fvk) as f32;
    }
}

#[inline]
fn distance_transform_1d_binary_i32(feature: &[u8], out: &mut [i32]) -> bool {
    let n = feature.len();
    let mut last = -1i32;
    for col in 0..n {
        if feature[col] != 0 {
            last = col as i32;
            out[col] = 0;
        } else if last >= 0 {
            out[col] = (col as i32) - last;
        } else {
            out[col] = i32::MAX;
        }
    }
    if last < 0 {
        return false;
    }
    let mut next = -1i32;
    for col in (0..n).rev() {
        if feature[col] != 0 {
            next = col as i32;
        } else if next >= 0 {
            let dist = next - (col as i32);
            if dist < out[col] {
                out[col] = dist;
            }
        }
    }
    true
}

/// Padded L1-buffered blocked transpose: avoids 4 KiB L1D set aliasing on power-of-2
/// dimensions (512/1024/2048/4096) and writes contiguous cache-line rows to `dst`.
fn transpose_blocked_f32(
    src: &[f32],
    dst: &mut [f32],
    src_rows: usize,
    src_cols: usize,
    workers: usize,
) {
    const TILE: usize = 32;
    const TILE_STRIDE: usize = TILE + 1;
    let transpose_band = |c_start: usize, dst_chunk: &mut [f32]| {
        let c_len = dst_chunk.len() / src_rows;
        let mut buf = [0.0_f32; TILE * TILE_STRIDE];
        for r0 in (0..src_rows).step_by(TILE) {
            let r_cnt = (src_rows - r0).min(TILE);
            for lc0 in (0..c_len).step_by(TILE) {
                let c_cnt = (c_len - lc0).min(TILE);
                for dr in 0..r_cnt {
                    let srow = &src[(r0 + dr) * src_cols + c_start + lc0..][..c_cnt];
                    for dc in 0..c_cnt {
                        buf[dc * TILE_STRIDE + dr] = srow[dc];
                    }
                }
                for dc in 0..c_cnt {
                    dst_chunk[(lc0 + dc) * src_rows + r0..][..r_cnt]
                        .copy_from_slice(&buf[dc * TILE_STRIDE..dc * TILE_STRIDE + r_cnt]);
                }
            }
        }
    };
    if workers <= 1 || src_cols < TILE {
        transpose_band(0, dst);
        return;
    }
    let cols_per_worker = src_cols.div_ceil(workers);
    std::thread::scope(|s| {
        for (band, dst_chunk) in dst.chunks_mut(cols_per_worker * src_rows).enumerate() {
            let c_start = band * cols_per_worker;
            s.spawn(move || transpose_band(c_start, dst_chunk));
        }
    });
}

pub fn distance_transform_2d(feature: &[u8], rows: usize, cols: usize) -> MapResult<Vec<f32>> {
    if rows == 0 || cols == 0 || feature.len() != rows * cols {
        return Err(MapError::invalid_arg(
            "distanceTransform2D: invalid geometry",
        ));
    }
    let total = rows * cols;
    let use_u16_fast = rows <= 32_000 && cols <= 32_000;
    let workers = if total >= 262_144 {
        std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
            .clamp(1, 6)
    } else {
        1
    };

    if use_u16_fast {
        // Pass 1: vertical 1D binary distance in row-major order (pure sequential SIMD,
        // zero transpose, zero strided column misses).
        let mut col_dist = vec![u16::MAX; total];
        let mut any = false;
        {
            let f0 = &feature[..cols];
            let d0 = &mut col_dist[..cols];
            let mut row_any = 0u8;
            for c in 0..cols {
                let f = f0[c];
                row_any |= f;
                if f != 0 {
                    d0[c] = 0;
                }
            }
            if row_any != 0 {
                any = true;
            }
            for r in 1..rows {
                let f_row = &feature[r * cols..(r + 1) * cols];
                let (head, tail) = col_dist.split_at_mut(r * cols);
                let prev = &head[(r - 1) * cols..r * cols];
                let cur = &mut tail[..cols];
                let mut r_any = 0u8;
                for c in 0..cols {
                    let f = f_row[c];
                    r_any |= f;
                    cur[c] = if f != 0 {
                        0
                    } else {
                        prev[c].saturating_add(1)
                    };
                }
                if r_any != 0 {
                    any = true;
                }
            }
        }
        if !any {
            return Ok(vec![1e20_f32; total]);
        }
        for r in (0..rows - 1).rev() {
            let (head, tail) = col_dist.split_at_mut((r + 1) * cols);
            let cur = &mut head[r * cols..(r + 1) * cols];
            let next = &tail[..cols];
            for c in 0..cols {
                let cand = next[c].saturating_add(1);
                if cand < cur[c] {
                    cur[c] = cand;
                }
            }
        }

        // Pass 2: horizontal 1D exact integer envelope directly along contiguous rows into `out`
        // (zero intermediate `col_out`, zero transpose, single thread scope).
        let mut out = vec![0.0_f32; total];
        if workers <= 1 || rows < 16 {
            let mut scratch = Edt1DIntScratch::with_len(cols);
            for r in 0..rows {
                let off = r * cols;
                distance_transform_1d_u16_into(
                    &col_dist[off..off + cols],
                    &mut out[off..off + cols],
                    &mut scratch,
                );
            }
            return Ok(out);
        }

        let eff_workers = workers.min(rows / 8).max(2);
        let rows_per = rows.div_ceil(eff_workers);
        let col_ref = col_dist.as_slice();
        std::thread::scope(|s| {
            for (band_idx, out_band) in out.chunks_mut(rows_per * cols).enumerate() {
                let r_start = band_idx * rows_per;
                let band_rows = out_band.len() / cols;
                s.spawn(move || {
                    let mut scratch = Edt1DIntScratch::with_len(cols);
                    for lr in 0..band_rows {
                        let src_off = (r_start + lr) * cols;
                        let dst_off = lr * cols;
                        distance_transform_1d_u16_into(
                            &col_ref[src_off..src_off + cols],
                            &mut out_band[dst_off..dst_off + cols],
                            &mut scratch,
                        );
                    }
                });
            }
        });
        return Ok(out);
    }

    // Fallback for extreme >32k dimensions.
    let mut row_dist = vec![0i32; total];
    let mut any = false;
    for row in 0..rows {
        let off = row * cols;
        any |= distance_transform_1d_binary_i32(
            &feature[off..off + cols],
            &mut row_dist[off..off + cols],
        );
    }
    if !any {
        return Ok(vec![1e20_f32; total]);
    }
    let mut out = vec![0.0_f32; total];
    const STRIP_W: usize = 32;
    let col_stride = rows + 17;
    let max_sw = STRIP_W.min(cols);
    let mut strip_in = vec![0i32; max_sw * col_stride];
    let mut strip_out = vec![0.0_f32; max_sw * col_stride];
    let mut f64_scratch = Edt1DScratch {
        v: Vec::new(),
        z: Vec::new(),
    };
    for c0 in (0..cols).step_by(STRIP_W) {
        let sw = (cols - c0).min(STRIP_W);
        for row in 0..rows {
            let src = &row_dist[row * cols + c0..row * cols + c0 + sw];
            for lc in 0..sw {
                strip_in[lc * col_stride + row] = src[lc];
            }
        }
        for lc in 0..sw {
            distance_transform_1d_f64_from_int(
                &strip_in[lc * col_stride..lc * col_stride + rows],
                &mut strip_out[lc * col_stride..lc * col_stride + rows],
                &mut f64_scratch,
            );
        }
        for row in 0..rows {
            let dst = &mut out[row * cols + c0..row * cols + c0 + sw];
            for lc in 0..sw {
                dst[lc] = strip_out[lc * col_stride + row];
            }
        }
    }
    Ok(out)
}

pub fn occupancy_to_cost_2d(occ: &[i8]) -> Vec<f32> {
    if occ.len() < 262_144 {
        return occ
            .iter()
            .map(|&v| {
                let iv = v as i32;
                if iv < 0 {
                    100.0_f32
                } else {
                    iv.clamp(0, 100) as f32
                }
            })
            .collect();
    }
    let workers = std::thread::available_parallelism()
        .map(|w| w.get())
        .unwrap_or(2)
        .clamp(2, 8);
    let mut out = vec![0.0_f32; occ.len()];
    let chunk = occ.len().div_ceil(workers);
    std::thread::scope(|s| {
        for (ci, dst) in out.chunks_mut(chunk).enumerate() {
            let src = &occ[ci * chunk..ci * chunk + dst.len()];
            s.spawn(move || {
                for (o, &v) in dst.iter_mut().zip(src.iter()) {
                    let iv = v as i32;
                    *o = if iv < 0 { 100.0_f32 } else { iv.clamp(0, 100) as f32 };
                }
            });
        }
    });
    out
}

struct DualEdt1DScratch {
    v: Vec<i32>,
    fv: Vec<f64>,
    z: Vec<f64>,
}

impl DualEdt1DScratch {
    fn with_len(n: usize) -> Self {
        Self {
            v: vec![0i32; n],
            fv: vec![0.0f64; n],
            z: vec![0.0f64; n + 1],
        }
    }
}

fn edt_1d_half<const FOR_FREE: bool>(
    col: &[i32],
    out: &mut [f32],
    res_f32: f32,
    scratch: &mut DualEdt1DScratch,
) {
    let n = col.len();
    let mut first = true;
    let mut k = 0usize;
    for q in 0..n {
        let v = col[q];
        let is_inf = if FOR_FREE { v == i32::MAX } else { v == i32::MIN };
        if is_inf {
            continue;
        }
        let is_zero = if FOR_FREE { v < 0 } else { v > 0 };
        let fq = if is_zero {
            // Exact interior-zero skip: a zero flanked by zeros on both sides is strictly
            // dominated by its adjacent zeros at every non-zero evaluation cell.
            let prev_zero = q > 0 && if FOR_FREE { col[q - 1] < 0 } else { col[q - 1] > 0 };
            let next_zero = q + 1 < n && if FOR_FREE { col[q + 1] < 0 } else { col[q + 1] > 0 };
            if prev_zero && next_zero {
                continue;
            }
            0.0_f64
        } else {
            let d = v as f64;
            d * d
        };
        let qi = q as i32;
        if first {
            first = false;
            scratch.v[0] = qi;
            scratch.fv[0] = fq;
            scratch.z[0] = f64::NEG_INFINITY;
            scratch.z[1] = f64::INFINITY;
            continue;
        }
        let dq = qi as f64;
        let mut s;
        loop {
            let vk = scratch.v[k];
            let dvk = vk as f64;
            let fvk = scratch.fv[k];
            s = (fq - fvk) / (2.0 * (dq - dvk)) + 0.5 * (dq + dvk);
            if s <= scratch.z[k] && k > 0 {
                k -= 1;
            } else {
                break;
            }
        }
        k += 1;
        scratch.v[k] = qi;
        scratch.fv[k] = fq;
        scratch.z[k] = s;
        scratch.z[k + 1] = f64::INFINITY;
    }
    if first {
        return;
    }

    let scale = if FOR_FREE { res_f32 } else { -res_f32 };
    k = 0;
    let mut vk = scratch.v[0];
    let mut fvk = scratch.fv[0];
    let mut next_z = scratch.z[1];
    for q in 0..n {
        let want = if FOR_FREE { col[q] > 0 } else { col[q] < 0 };
        if !want {
            continue;
        }
        let dq = q as f64;
        while next_z < dq {
            k += 1;
            vk = scratch.v[k];
            fvk = scratch.fv[k];
            next_z = scratch.z[k + 1];
        }
        let diff = (q as i32 - vk) as f64;
        out[q] = ((diff * diff + fvk).sqrt() as f32) * scale;
    }
}

fn edt_1d_dual_sign(col: &[i32], out: &mut [f32], res_f32: f32, scratch: &mut DualEdt1DScratch) {
    let mut has_free = false;
    let mut has_obs = false;
    for &v in col {
        if v > 0 {
            has_free = true;
        } else {
            has_obs = true;
        }
        if has_free && has_obs {
            break;
        }
    }
    if has_free {
        edt_1d_half::<true>(col, out, res_f32, scratch);
    }
    if has_obs {
        edt_1d_half::<false>(col, out, res_f32, scratch);
    }
}

// Pass 1: encode exact signed 1D row distance per cell (`+d_obs >= 1` for free, `-d_free <= -1`
// for obstacle; `i32::MAX`/`i32::MIN` when no opposite-class cell exists in that row).
fn compute_row_signed<T: Sync>(
    src: &[T],
    rows: usize,
    cols: usize,
    is_obs: impl Fn(&T) -> bool + Sync,
) -> (Vec<i32>, bool, bool) {
    let n = rows * cols;
    let mut row_signed = vec![0i32; n];
    let process_band = |r_start: usize, out_band: &mut [i32]| -> (bool, bool) {
        let band_rows = out_band.len() / cols;
        let mut ao = false;
        let mut af = false;
        for dr in 0..band_rows {
            let src_row = &src[(r_start + dr) * cols..(r_start + dr + 1) * cols];
            let out_row = &mut out_band[dr * cols..(dr + 1) * cols];
            let mut last_obs = -1i32;
            let mut last_free = -1i32;
            for col in 0..cols {
                let ci = col as i32;
                if is_obs(&src_row[col]) {
                    last_obs = ci;
                    out_row[col] = if last_free >= 0 { last_free - ci } else { i32::MIN };
                } else {
                    last_free = ci;
                    out_row[col] = if last_obs >= 0 { ci - last_obs } else { i32::MAX };
                }
            }
            ao |= last_obs >= 0;
            af |= last_free >= 0;
            if last_obs >= 0 && last_free >= 0 {
                let mut next_obs = -1i32;
                let mut next_free = -1i32;
                for col in (0..cols).rev() {
                    let ci = col as i32;
                    let cur = out_row[col];
                    if cur < 0 {
                        next_obs = ci;
                        if next_free >= 0 {
                            let neg_d = ci - next_free;
                            if neg_d > cur {
                                out_row[col] = neg_d;
                            }
                        }
                    } else {
                        next_free = ci;
                        if next_obs >= 0 {
                            let pos_d = next_obs - ci;
                            if pos_d < cur {
                                out_row[col] = pos_d;
                            }
                        }
                    }
                }
            }
        }
        (ao, af)
    };

    if n >= 262_144 && rows >= 8 {
        let workers = std::thread::available_parallelism()
            .map(|w| w.get())
            .unwrap_or(2)
            .clamp(2, 8)
            .min(rows);
        let rows_per = rows.div_ceil(workers);
        let (any_obs, any_free) = std::thread::scope(|s| {
            let handles: Vec<_> = row_signed
                .chunks_mut(rows_per * cols)
                .enumerate()
                .map(|(bi, band)| {
                    let r_start = bi * rows_per;
                    let f = &process_band;
                    s.spawn(move || f(r_start, band))
                })
                .collect();
            let mut ao = false;
            let mut af = false;
            for h in handles {
                let (lo, lf) = h.join().unwrap();
                ao |= lo;
                af |= lf;
            }
            (ao, af)
        });
        (row_signed, any_obs, any_free)
    } else {
        let (ao, af) = process_band(0, &mut row_signed);
        (row_signed, ao, af)
    }
}

fn compute_esdf_from_row_signed(
    row_signed: Vec<i32>,
    any_obs: bool,
    any_free: bool,
    r: usize,
    c: usize,
    resolution: f64,
) -> (Vec<f32>, Vec<f32>, Vec<f32>) {
    let n = r * c;
    if !any_obs || !any_free {
        drop(row_signed);
        let val = if !any_obs {
            f32::INFINITY
        } else {
            f32::NEG_INFINITY
        };
        return (vec![val; n], vec![0.0_f32; n], vec![0.0_f32; n]);
    }

    const STRIP_W: usize = 64;
    // Odd padding prevents power-of-2 L1 cache set aliasing on 512/1024/2048/4096-row grids.
    let col_stride = r + 17;
    let res_f32 = resolution as f32;
    let workers = std::thread::available_parallelism()
        .map(|w| w.get())
        .unwrap_or(2)
        .clamp(2, 8);

    // Parallel L2-tiled Pass 2 writes column-major distances into `col_dist`, then transposes
    // once into `distance` and reuses `col_dist` as `grad_x` (12N peak memory, zero extra Vec).
    let (distance, mut grad_x, mut grad_y) = if n >= 262_144 && c >= STRIP_W {
        let mut col_dist = vec![0.0_f32; n];
        let cols_per = c.div_ceil(workers);
        let row_ref = row_signed.as_slice();
        std::thread::scope(|s| {
            for (bi, out_band) in col_dist.chunks_mut(cols_per * r).enumerate() {
                let c_start = bi * cols_per;
                let band_cols = out_band.len() / r;
                s.spawn(move || {
                    let mut strip_in = vec![0i32; STRIP_W * col_stride];
                    let mut scratch = DualEdt1DScratch::with_len(r);
                    for s0 in (0..band_cols).step_by(STRIP_W) {
                        let sw = (band_cols - s0).min(STRIP_W);
                        let abs_c0 = c_start + s0;
                        for r0 in (0..r).step_by(64) {
                            let r1 = (r0 + 64).min(r);
                            for row in r0..r1 {
                                let src = &row_ref[row * c + abs_c0..row * c + abs_c0 + sw];
                                for lc in 0..sw {
                                    strip_in[lc * col_stride + row] = src[lc];
                                }
                            }
                        }
                        for lc in 0..sw {
                            let col_in = &strip_in[lc * col_stride..lc * col_stride + r];
                            let col_out = &mut out_band[(s0 + lc) * r..(s0 + lc + 1) * r];
                            edt_1d_dual_sign(col_in, col_out, res_f32, &mut scratch);
                        }
                    }
                });
            }
        });
        drop(row_signed);
        let mut distance = vec![0.0_f32; n];
        transpose_blocked_f32(&col_dist, &mut distance, c, r, workers);
        (distance, col_dist, vec![0.0_f32; n])
    } else {
        let mut distance = vec![0.0_f32; n];
        let max_sw = STRIP_W.min(c);
        let mut strip_in = vec![0i32; max_sw * col_stride];
        let mut strip_out = vec![0.0_f32; max_sw * col_stride];
        let mut scratch = DualEdt1DScratch::with_len(r);
        for c0 in (0..c).step_by(STRIP_W) {
            let sw = (c - c0).min(STRIP_W);
            for r0 in (0..r).step_by(64) {
                let r1 = (r0 + 64).min(r);
                for row in r0..r1 {
                    let src = &row_signed[row * c + c0..row * c + c0 + sw];
                    for lc in 0..sw {
                        strip_in[lc * col_stride + row] = src[lc];
                    }
                }
            }
            for lc in 0..sw {
                let col_in = &strip_in[lc * col_stride..lc * col_stride + r];
                let col_out = &mut strip_out[lc * col_stride..lc * col_stride + r];
                edt_1d_dual_sign(col_in, col_out, res_f32, &mut scratch);
            }
            for r0 in (0..r).step_by(64) {
                let r1 = (r0 + 64).min(r);
                for row in r0..r1 {
                    let dst = &mut distance[row * c + c0..row * c + c0 + sw];
                    for lc in 0..sw {
                        dst[lc] = strip_out[lc * col_stride + row];
                    }
                }
            }
        }
        drop(row_signed);
        (distance, vec![0.0_f32; n], vec![0.0_f32; n])
    };

    let inv_res = 1.0_f32 / res_f32;
    let inv_two_res = 0.5_f32 * inv_res;
    let dist_ref = &distance;
    let compute_grad_rows = |row_start: usize, gx_slice: &mut [f32], gy_slice: &mut [f32]| {
        let safe_val = |row: usize, col: usize| -> f32 {
            let v = dist_ref[row * c + col];
            if v.is_finite() { v } else { 0.0 }
        };
        let row_cnt = gx_slice.len() / c.max(1);
        for dr in 0..row_cnt {
            let row = row_start + dr;
            let out_base = dr * c;
            for col in 0..c {
                let oi = out_base + col;
                gx_slice[oi] = if c <= 1 {
                    0.0
                } else if col == 0 {
                    (safe_val(row, 1) - safe_val(row, 0)) * inv_res
                } else if col == c - 1 {
                    (safe_val(row, col) - safe_val(row, col - 1)) * inv_res
                } else {
                    (safe_val(row, col + 1) - safe_val(row, col - 1)) * inv_two_res
                };
                gy_slice[oi] = if r <= 1 {
                    0.0
                } else if row == 0 {
                    (safe_val(1, col) - safe_val(0, col)) * inv_res
                } else if row == r - 1 {
                    (safe_val(row, col) - safe_val(row - 1, col)) * inv_res
                } else {
                    (safe_val(row + 1, col) - safe_val(row - 1, col)) * inv_two_res
                };
            }
        }
    };
    if n >= 262_144 && r >= workers && c > 0 {
        let rows_per = r.div_ceil(workers);
        let elem_per = rows_per * c;
        std::thread::scope(|s| {
            for (ci, (gx_s, gy_s)) in grad_x
                .chunks_mut(elem_per)
                .zip(grad_y.chunks_mut(elem_per))
                .enumerate()
            {
                let row_start = ci * rows_per;
                s.spawn(move || compute_grad_rows(row_start, gx_s, gy_s));
            }
        });
    } else if c > 0 {
        compute_grad_rows(0, &mut grad_x, &mut grad_y);
    }

    (distance, grad_x, grad_y)
}

pub fn compute_esdf_2d(
    occupancy_cost: &[f32],
    rows: i32,
    cols: i32,
    resolution: f64,
    obstacle_threshold: f32,
) -> MapResult<(Vec<f32>, Vec<f32>, Vec<f32>)> {
    let n = checked_grid_cells(rows, cols, "occupancy")?;
    if occupancy_cost.len() != n || !(resolution > 0.0) || !resolution.is_finite() {
        return Err(MapError::invalid_arg("computeEsdf: invalid occupancy grid"));
    }
    let r = rows as usize;
    let c = cols as usize;
    let (row_signed, any_obs, any_free) =
        compute_row_signed(occupancy_cost, r, c, |&v| v >= obstacle_threshold);
    Ok(compute_esdf_from_row_signed(
        row_signed, any_obs, any_free, r, c, resolution,
    ))
}

/// Computes signed 2D ESDF directly from an `i8` occupancy grid (`< 0` unknown or `>= threshold`
/// treated as obstacle), avoiding an intermediate `Vec<f32>` cost conversion.
pub fn compute_esdf_2d_from_occupancy(
    occ: &[i8],
    rows: i32,
    cols: i32,
    resolution: f64,
    obstacle_threshold: i8,
) -> MapResult<(Vec<f32>, Vec<f32>, Vec<f32>)> {
    let n = checked_grid_cells(rows, cols, "occupancy")?;
    if occ.len() != n || !(resolution > 0.0) || !resolution.is_finite() {
        return Err(MapError::invalid_arg("computeEsdf: invalid occupancy grid"));
    }
    let r = rows as usize;
    let c = cols as usize;
    let (row_signed, any_obs, any_free) =
        compute_row_signed(occ, r, c, |&v| v < 0 || v >= obstacle_threshold);
    Ok(compute_esdf_from_row_signed(
        row_signed, any_obs, any_free, r, c, resolution,
    ))
}

/// In-place traversability fusion matching `fuse_traversability_2d` without cloning `costmap`.
pub fn fuse_traversability_2d_in_place(
    costmap: &mut [f32],
    slope_deg: Option<&[f32]>,
    esdf_distance: Option<&[f32]>,
    terrain_risk: Option<&[f32]>,
    params: &LtMapTraversabilityParams,
) -> MapResult<()> {
    let n = costmap.len();
    if let Some(s) = slope_deg {
        if s.len() != n {
            return Err(MapError::invalid_arg(
                "slopeDeg: geometry does not match costmap",
            ));
        }
    }
    if let Some(e) = esdf_distance {
        if e.len() != n {
            return Err(MapError::invalid_arg(
                "esdfDistance: geometry does not match costmap",
            ));
        }
    }
    if let Some(t) = terrain_risk {
        if t.len() != n {
            return Err(MapError::invalid_arg(
                "terrainRisk: geometry does not match costmap",
            ));
        }
    }

    let inscribed = params.inscribed;
    let lethal = params.lethal;
    let max_slope = params.max_slope_deg.max(1.0);
    let soft_slope_start = params.soft_slope_start_deg;
    let inv_safe_dist = 1.0_f32 / params.safe_distance.max(1e-3);
    let prox_cap = params.proximity_cap.clamp(0.0, 100.0);

    let fuse_slice = |start: usize, dst: &mut [f32]| {
        let sl = slope_deg.map(|v| &v[start..start + dst.len()]);
        let es = esdf_distance.map(|v| &v[start..start + dst.len()]);
        let rk = terrain_risk.map(|v| &v[start..start + dst.len()]);
        for i in 0..dst.len() {
            let mut val = dst[i];
            if val < inscribed {
                if let Some(slopes) = sl {
                    let slope = slopes[i];
                    if slope.is_finite() {
                        if slope >= max_slope {
                            val = lethal;
                        } else if slope > soft_slope_start {
                            val = val.max((slope / max_slope).clamp(0.0, 0.97) * 100.0);
                        }
                    }
                }
            }
            if val < inscribed {
                if let Some(esdf) = es {
                    let d = esdf[i];
                    if d.is_finite() {
                        let prox = (1.0 - d * inv_safe_dist).clamp(0.0, 1.0) * prox_cap;
                        val = val.max(prox);
                    }
                }
            }
            if val < inscribed {
                if let Some(risks) = rk {
                    let risk = risks[i];
                    if risk.is_finite() {
                        val = val.max(risk.clamp(0.0, 100.0));
                    }
                }
            }
            dst[i] = val.clamp(0.0, 100.0);
        }
    };
    if n >= 262_144 {
        let workers = std::thread::available_parallelism()
            .map(|w| w.get())
            .unwrap_or(2)
            .clamp(2, 8);
        let chunk = n.div_ceil(workers);
        std::thread::scope(|s| {
            for (ci, dst) in costmap.chunks_mut(chunk).enumerate() {
                let start = ci * chunk;
                s.spawn(move || fuse_slice(start, dst));
            }
        });
    } else {
        fuse_slice(0, costmap);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn naive_esdf_2d(
        occupancy_cost: &[f32],
        rows: usize,
        cols: usize,
        resolution: f64,
        threshold: f32,
    ) -> Vec<f32> {
        let mut obs_pts = Vec::new();
        let mut free_pts = Vec::new();
        for r in 0..rows {
            for c in 0..cols {
                if occupancy_cost[r * cols + c] >= threshold {
                    obs_pts.push((r as i64, c as i64));
                } else {
                    free_pts.push((r as i64, c as i64));
                }
            }
        }
        if obs_pts.is_empty() {
            return vec![f32::INFINITY; rows * cols];
        }
        if free_pts.is_empty() {
            return vec![f32::NEG_INFINITY; rows * cols];
        }
        let res = resolution as f32;
        let mut out = vec![0.0_f32; rows * cols];
        for r in 0..rows {
            for c in 0..cols {
                let is_obs = occupancy_cost[r * cols + c] >= threshold;
                let targets = if is_obs { &free_pts } else { &obs_pts };
                let mut best = i64::MAX;
                for &(tr, tc) in targets {
                    let dr = r as i64 - tr;
                    let dc = c as i64 - tc;
                    let d2 = dr * dr + dc * dc;
                    if d2 < best {
                        best = d2;
                    }
                }
                let d = (best as f64).sqrt() as f32 * res;
                out[r * cols + c] = if is_obs { -d } else { d };
            }
        }
        out
    }

    #[test]
    fn crc32_combine_and_parallel_slices() {
        let mut data = Vec::with_capacity(65_537);
        let mut x = 0x1234_5678_u32;
        for _ in 0..65_537 {
            x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            data.push((x >> 24) as u8);
        }
        let full = crc32(&data);
        for split in [0usize, 1, 2, 3, 7, 8, 9, 15, 16, 17, 100, 1023, 1024, 4096, 32_768, 65_536, 65_537] {
            let c1 = crc32(&data[..split]);
            let c2 = crc32(&data[split..]);
            assert_eq!(crc32_combine(c1, c2, data.len() - split), full, "split={split}");
        }

        // Parallel f32 CRC32 (>= 131_072 elements) matches sequential byte CRC32.
        let floats: Vec<f32> = (0..150_000).map(|i| (i as f32) * 0.125 - 5000.0).collect();
        let mut fbytes = Vec::with_capacity(floats.len() * 4);
        for &v in &floats {
            fbytes.extend_from_slice(&v.to_le_bytes());
        }
        assert_eq!(crc32_f32_parallel(&floats), crc32(&fbytes));

        // Parallel i8 CRC32 (>= 524_288 elements) matches sequential byte CRC32.
        let i8s: Vec<i8> = (0..550_000).map(|i| ((i % 102) as i8) - 1).collect();
        let u8s: Vec<u8> = i8s.iter().map(|&v| v as u8).collect();
        assert_eq!(crc32_i8_parallel(&i8s), crc32(&u8s));
    }

    #[test]
    fn streaming_npz_writers_match_encoded_bytes() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu_grids_stream_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();

        // Cross parallel CRC32 thresholds (>= 524_288 i8 and >= 131_072 f32).
        let meta = LtMapGridMeta {
            rows: 512,
            cols: 1024,
            resolution: 0.1,
            origin_x: -12.5,
            origin_y: 3.25,
        };
        let n = (meta.rows * meta.cols) as usize;
        let grid: Vec<i8> = (0..n).map(|i| match i % 5 { 0 => 100, 1 => -1, _ => 0 }).collect();
        let dist: Vec<f32> = (0..n).map(|i| (i as f32) * 0.001 - 10.0).collect();
        let gx: Vec<f32> = (0..n).map(|i| ((i % 7) as f32) * 0.25).collect();
        let gy: Vec<f32> = (0..n).map(|i| -((i % 11) as f32) * 0.25).collect();

        let occ_path = dir.join("occ.npz");
        write_occupancy_npz_file(&occ_path, &grid, &meta).unwrap();
        let occ_disk = std::fs::read(&occ_path).unwrap();
        assert_eq!(occ_disk, encode_occupancy_npz(&grid, &meta).unwrap());
        let occ_dec = decode_occupancy_npz(&occ_disk).unwrap();
        assert_eq!(occ_dec.meta, meta);
        assert_eq!(occ_dec.grid, grid);

        let esdf_path = dir.join("esdf.npz");
        write_esdf_npz_file(&esdf_path, &dist, &gx, &gy, &meta).unwrap();
        let esdf_entries = read_stored_npz(&std::fs::read(&esdf_path).unwrap()).unwrap();
        let decode_f32_entry = |name: &str| -> Vec<f32> {
            let arr = parse_npy(&esdf_entries[name]).unwrap();
            assert_eq!(arr.descr, "<f4");
            assert_eq!(arr.shape, vec![meta.rows, meta.cols]);
            arr.payload
                .chunks_exact(4)
                .map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]]))
                .collect()
        };
        assert_eq!(decode_f32_entry("distance.npy"), dist);
        assert_eq!(decode_f32_entry("grad_x.npy"), gx);
        assert_eq!(decode_f32_entry("grad_y.npy"), gy);

        let trav_path = dir.join("trav.npz");
        write_traversability_npz_file(&trav_path, &dist, &meta).unwrap();
        let trav_entries = read_stored_npz(&std::fs::read(&trav_path).unwrap()).unwrap();
        assert!(trav_entries.contains_key("cost.npy"));

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn esdf_2d_matches_naive_reference() {
        let check = |name: &str, rows: usize, cols: usize, cost: &[f32], res: f64| {
            let expected = naive_esdf_2d(cost, rows, cols, res, 50.0);
            let (dist, gx, gy) =
                compute_esdf_2d(cost, rows as i32, cols as i32, res, 50.0).unwrap();
            assert_eq!(dist.len(), rows * cols, "{name}");
            assert_eq!(gx.len(), rows * cols, "{name}");
            assert_eq!(gy.len(), rows * cols, "{name}");
            for i in 0..dist.len() {
                if expected[i].is_infinite() {
                    assert_eq!(dist[i], expected[i], "{name} inf at {i}");
                    assert_eq!(gx[i], 0.0, "{name} gx inf at {i}");
                    assert_eq!(gy[i], 0.0, "{name} gy inf at {i}");
                } else {
                    assert!(
                        (dist[i] - expected[i]).abs() < 1e-6,
                        "{name} at {i}: got {}, expected {}",
                        dist[i],
                        expected[i]
                    );
                }
            }
        };

        // All-free and all-obstacle.
        check("all_free", 9, 11, &vec![0.0; 99], 0.1);
        check("all_obs", 9, 11, &vec![100.0; 99], 0.1);

        // 1xN and Nx1 edge shapes.
        check("row_1x9", 1, 9, &[100.0, 0.0, 0.0, 0.0, 100.0, 100.0, 0.0, 0.0, 100.0], 0.2);
        check("col_9x1", 9, 1, &[100.0, 0.0, 0.0, 0.0, 100.0, 100.0, 0.0, 0.0, 100.0], 0.2);

        // Checkerboard.
        let mut checker = vec![0.0_f32; 17 * 19];
        for r in 0..17 {
            for c in 0..19 {
                if (r + c) % 2 == 0 {
                    checker[r * 19 + c] = 100.0;
                }
            }
        }
        check("checkerboard", 17, 19, &checker, 0.05);

        // Narrow corridors + wide obstacle & free blocks (exercises interior-zero skip heavily).
        let (rows, cols) = (45, 73);
        let mut scene = vec![0.0_f32; rows * cols];
        for r in 0..rows {
            for c in 0..cols {
                let wall = (r >= 5 && r <= 20 && c >= 10 && c <= 35)
                    || (c == 50 && r != 22 && r != 23)
                    || (r == 38 && c >= 20 && c <= 65);
                if wall {
                    scene[r * cols + c] = 100.0;
                }
            }
        }
        check("corridors_and_blocks", rows, cols, &scene, 0.1);

        // Parallel L2-tiled path (>= 262_144 cells) parity against occupancy direct path
        // and analytic distances on a 512x512 grid with a central square obstacle block.
        let (pr, pc) = (512usize, 512usize);
        let mut occ = vec![0i8; pr * pc];
        for r in 200..300 {
            for c in 180..320 {
                occ[r * pc + c] = 100;
            }
        }
        let cost = occupancy_to_cost_2d(&occ);
        let (d1, gx1, gy1) = compute_esdf_2d(&cost, pr as i32, pc as i32, 0.1, 50.0).unwrap();
        let (d2, gx2, gy2) =
            compute_esdf_2d_from_occupancy(&occ, pr as i32, pc as i32, 0.1, 50).unwrap();
        assert_eq!(d1, d2);
        assert_eq!(gx1, gx2);
        assert_eq!(gy1, gy2);
        // Spot-check exact Euclidean distances across tile/strip boundaries.
        assert!((d1[100 * pc + 250] - 10.0).abs() < 1e-6); // 100 cells above block
        assert!((d1[250 * pc + 250] + 5.0).abs() < 1e-6); // 50 cells inside block
        assert!((d1[199 * pc + 179] - (2.0_f32).sqrt() * 0.1).abs() < 1e-6); // corner diag
    }

    // Deflated sparse grids shrink >10x, round-trip incompressible floats cleanly, and
    // preserve backward-compatible reading of legacy stored ZIP entries.
    #[test]
    fn deflated_npz_shrinks_sparse() {
        let meta = LtMapGridMeta {
            rows: 1024,
            cols: 1024,
            resolution: 0.1,
            origin_x: -50.0,
            origin_y: -50.0,
        };
        let n = (meta.rows * meta.cols) as usize;
        let mut grid = vec![-1i8; n];
        for r in 400..520 {
            for c in 400..520 {
                grid[r * 1024 + c] = if r == 400 || c == 400 { 100 } else { 0 };
            }
        }
        let occ_npz = encode_occupancy_npz(&grid, &meta).unwrap();
        assert!(
            occ_npz.len() * 10 < n,
            "expected >10x shrinkage on sparse occupancy: {} vs {n}",
            occ_npz.len()
        );
        let occ_dec = decode_occupancy_npz(&occ_npz).unwrap();
        assert_eq!(occ_dec.meta, meta);
        assert_eq!(occ_dec.grid, grid);

        // Incompressible pseudo-random float payload exercises stored-block fallback cleanly.
        let rmeta = LtMapGridMeta {
            rows: 200,
            cols: 200,
            resolution: 0.1,
            origin_x: 0.0,
            origin_y: 0.0,
        };
        let rn = (rmeta.rows * rmeta.cols) as usize;
        let mut state = 0x9e37_79b9_7f4a_7c15_u64;
        let mut rand_vals = Vec::with_capacity(rn);
        for _ in 0..rn {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            rand_vals.push((state as u32) as f32 * 1e-6);
        }
        let mut zip = ZipStreamWriter::new(Cursor::new(Vec::new()));
        zip.write_f32_npy_entry("rand.npy", rmeta.rows, rmeta.cols, &rand_vals)
            .unwrap();
        let rand_npz = zip.finish_into_inner().unwrap().into_inner();
        let rand_entries = read_stored_npz(&rand_npz).unwrap();
        let rand_arr = parse_npy(&rand_entries["rand.npy"]).unwrap();
        let decoded_vals: Vec<f32> = rand_arr
            .payload
            .chunks_exact(4)
            .map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]]))
            .collect();
        assert_eq!(decoded_vals, rand_vals);

        // Legacy stored (method 0) ZIP still decodes cleanly.
        let mut raw_grid_npy = make_npy_header("|i1", "(2, 2)", 4);
        raw_grid_npy.extend_from_slice(&[0u8, 100, 255, 0]);
        let mut legacy = ZipStreamWriter::new(Cursor::new(Vec::new()));
        legacy.write_raw_entry("grid.npy", &raw_grid_npy).unwrap();
        legacy
            .write_raw_entry("resolution.npy", &make_scalar_f64_npy(0.1))
            .unwrap();
        legacy
            .write_raw_entry("origin.npy", &make_origin_npy(1.0, 2.0))
            .unwrap();
        let legacy_bytes = legacy.finish_into_inner().unwrap().into_inner();
        let legacy_dec = decode_occupancy_npz(&legacy_bytes).unwrap();
        assert_eq!(legacy_dec.grid, vec![0, 100, -1, 0]);
    }
}
