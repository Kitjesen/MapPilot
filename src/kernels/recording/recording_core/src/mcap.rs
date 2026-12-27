//! Pure-Rust uncompressed MCAP v0 framing, CRC32, chunk/summary/index writer and reader.

use std::collections::{BTreeMap, BTreeSet};
use std::fs::File;
use std::io::{self, Write};
use std::path::Path;

use crate::crc32::{crc32_bytes, Crc32};

pub const MCAP_MAGIC: [u8; 8] = [0x89, b'M', b'C', b'A', b'P', b'0', 0x0d, 0x0a];

pub const OP_HEADER: u8 = 0x01;
pub const OP_FOOTER: u8 = 0x02;
pub const OP_SCHEMA: u8 = 0x03;
pub const OP_CHANNEL: u8 = 0x04;
pub const OP_MESSAGE: u8 = 0x05;
pub const OP_CHUNK: u8 = 0x06;
pub const OP_MESSAGE_INDEX: u8 = 0x07;
pub const OP_CHUNK_INDEX: u8 = 0x08;
pub const OP_ATTACHMENT: u8 = 0x09;
pub const OP_ATTACHMENT_INDEX: u8 = 0x0A;
pub const OP_STATISTICS: u8 = 0x0B;
pub const OP_METADATA: u8 = 0x0C;
pub const OP_METADATA_INDEX: u8 = 0x0D;
pub const OP_SUMMARY_OFFSET: u8 = 0x0E;
pub const OP_DATA_END: u8 = 0x0F;

const MIN_HEADER_LEN: usize = 8 + 1 + 8 + 4 + 4;
const FOOTER_RECORD_PAYLOAD_LEN: u64 = 20;
const FOOTER_TOTAL_LEN: usize = 1 + 8 + 20 + 8;

pub trait McapSink {
    fn write_all_bytes(&mut self, data: &[u8]) -> io::Result<()>;
    fn flush_durable(&mut self) -> io::Result<()>;
    fn end_durable(&mut self) -> io::Result<()>;
}

pub struct DurableFileSink {
    file: Option<File>,
}

impl DurableFileSink {
    pub fn create(path: &Path) -> io::Result<Self> {
        let file = File::create(path)?;
        Ok(Self { file: Some(file) })
    }

    pub fn close_best_effort(&mut self) {
        if let Some(mut f) = self.file.take() {
            let _ = f.flush();
        }
    }
}

impl Drop for DurableFileSink {
    fn drop(&mut self) {
        self.close_best_effort();
    }
}

impl McapSink for DurableFileSink {
    fn write_all_bytes(&mut self, data: &[u8]) -> io::Result<()> {
        let f = self
            .file
            .as_mut()
            .ok_or_else(|| io::Error::new(io::ErrorKind::BrokenPipe, "MCAP sink is closed"))?;
        f.write_all(data)
    }

    fn flush_durable(&mut self) -> io::Result<()> {
        if let Some(f) = self.file.as_mut() {
            f.flush()?;
            f.sync_data()?;
        }
        Ok(())
    }

    fn end_durable(&mut self) -> io::Result<()> {
        if let Some(mut f) = self.file.take() {
            f.flush()?;
            f.sync_data()?;
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Default)]
pub struct VecSink {
    pub bytes: Vec<u8>,
}

impl McapSink for VecSink {
    fn write_all_bytes(&mut self, data: &[u8]) -> io::Result<()> {
        self.bytes.extend_from_slice(data);
        Ok(())
    }

    fn flush_durable(&mut self) -> io::Result<()> {
        Ok(())
    }

    fn end_durable(&mut self) -> io::Result<()> {
        Ok(())
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct McapHeader {
    pub profile: String,
    pub library: String,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct McapFooter {
    pub summary_start: u64,
    pub summary_offset_start: u64,
    pub summary_crc: u32,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct McapSchema {
    pub id: u16,
    pub name: String,
    pub encoding: String,
    pub data: Vec<u8>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct McapChannel {
    pub id: u16,
    pub schema_id: u16,
    pub topic: String,
    pub message_encoding: String,
    pub metadata: BTreeMap<String, String>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct McapMessage {
    pub channel_id: u16,
    pub sequence: u32,
    pub log_time: u64,
    pub publish_time: u64,
    pub data: Vec<u8>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct McapMetadata {
    pub name: String,
    pub metadata: BTreeMap<String, String>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct McapChunkIndex {
    pub message_start_time: u64,
    pub message_end_time: u64,
    pub chunk_start_offset: u64,
    pub chunk_length: u64,
    pub message_index_offsets: BTreeMap<u16, u64>,
    pub message_index_length: u64,
    pub compression: String,
    pub compressed_size: u64,
    pub uncompressed_size: u64,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct McapStatistics {
    pub message_count: u64,
    pub schema_count: u16,
    pub channel_count: u32,
    pub attachment_count: u32,
    pub metadata_count: u32,
    pub chunk_count: u32,
    pub message_start_time: u64,
    pub message_end_time: u64,
    pub channel_message_counts: BTreeMap<u16, u64>,
}

#[derive(Clone, Debug)]
struct MetadataIndexEntry {
    offset: u64,
    length: u64,
    name: String,
}

#[derive(Clone, Debug)]
pub struct McapWriterOptions {
    pub profile: String,
    pub library: String,
    pub chunk_size: u64,
    pub enable_chunk_crc: bool,
    pub enable_data_crc: bool,
    pub enable_summary_crc: bool,
}

impl McapWriterOptions {
    pub fn new(profile: impl Into<String>, library: impl Into<String>, chunk_size: u64) -> Self {
        Self {
            profile: profile.into(),
            library: library.into(),
            chunk_size,
            enable_chunk_crc: true,
            enable_data_crc: true,
            enable_summary_crc: true,
        }
    }
}

struct CountingWriter<S: McapSink> {
    sink: S,
    size: u64,
    crc_enabled: bool,
    crc: Crc32,
}

impl<S: McapSink> CountingWriter<S> {
    fn new(sink: S, crc_enabled: bool) -> Self {
        Self {
            sink,
            size: 0,
            crc_enabled,
            crc: Crc32::new(),
        }
    }

    fn write_bytes(&mut self, data: &[u8]) -> io::Result<()> {
        if self.crc_enabled {
            self.crc.update(data);
        }
        self.sink.write_all_bytes(data)?;
        self.size += data.len() as u64;
        Ok(())
    }

    fn write_u8(&mut self, v: u8) -> io::Result<()> {
        self.write_bytes(&[v])
    }

    fn write_u16(&mut self, v: u16) -> io::Result<()> {
        self.write_bytes(&v.to_le_bytes())
    }

    fn write_u32(&mut self, v: u32) -> io::Result<()> {
        self.write_bytes(&v.to_le_bytes())
    }

    fn write_u64(&mut self, v: u64) -> io::Result<()> {
        self.write_bytes(&v.to_le_bytes())
    }

    fn write_str(&mut self, s: &str) -> io::Result<()> {
        self.write_u32(s.len() as u32)?;
        self.write_bytes(s.as_bytes())
    }

    fn write_byte_array(&mut self, b: &[u8]) -> io::Result<()> {
        self.write_u32(b.len() as u32)?;
        self.write_bytes(b)
    }

    fn write_kv_map(&mut self, map: &BTreeMap<String, String>) -> io::Result<()> {
        self.write_u32(kv_map_byte_len(map))?;
        for (k, v) in map {
            self.write_str(k)?;
            self.write_str(v)?;
        }
        Ok(())
    }

    fn crc_value(&self) -> u32 {
        if self.crc_enabled {
            self.crc.finalize()
        } else {
            0
        }
    }

    fn reset_crc(&mut self, enabled: bool) {
        self.crc_enabled = enabled;
        self.crc.reset();
    }
}

fn kv_map_byte_len(map: &BTreeMap<String, String>) -> u32 {
    let mut size: usize = 0;
    for (k, v) in map {
        size += 4 + k.len() + 4 + v.len();
    }
    size as u32
}

fn push_u16(buf: &mut Vec<u8>, v: u16) {
    buf.extend_from_slice(&v.to_le_bytes());
}

fn push_u32(buf: &mut Vec<u8>, v: u32) {
    buf.extend_from_slice(&v.to_le_bytes());
}

fn push_u64(buf: &mut Vec<u8>, v: u64) {
    buf.extend_from_slice(&v.to_le_bytes());
}

fn push_str(buf: &mut Vec<u8>, s: &str) {
    push_u32(buf, s.len() as u32);
    buf.extend_from_slice(s.as_bytes());
}

fn push_kv_map(buf: &mut Vec<u8>, map: &BTreeMap<String, String>) {
    push_u32(buf, kv_map_byte_len(map));
    for (k, v) in map {
        push_str(buf, k);
        push_str(buf, v);
    }
}

fn encode_schema_into(buf: &mut Vec<u8>, schema: &McapSchema) {
    let record_size = 2 + 4 + schema.name.len() + 4 + schema.encoding.len() + 4 + schema.data.len();
    buf.push(OP_SCHEMA);
    push_u64(buf, record_size as u64);
    push_u16(buf, schema.id);
    push_str(buf, &schema.name);
    push_str(buf, &schema.encoding);
    push_u32(buf, schema.data.len() as u32);
    buf.extend_from_slice(&schema.data);
}

fn encode_channel_into(buf: &mut Vec<u8>, ch: &McapChannel) {
    let meta_size = kv_map_byte_len(&ch.metadata) as usize;
    let record_size = 2 + 2 + 4 + ch.topic.len() + 4 + ch.message_encoding.len() + 4 + meta_size;
    buf.push(OP_CHANNEL);
    push_u64(buf, record_size as u64);
    push_u16(buf, ch.id);
    push_u16(buf, ch.schema_id);
    push_str(buf, &ch.topic);
    push_str(buf, &ch.message_encoding);
    push_kv_map(buf, &ch.metadata);
}

fn encode_message_into(
    buf: &mut Vec<u8>,
    channel_id: u16,
    sequence: u32,
    log_time: u64,
    publish_time: u64,
    data: &[u8],
) {
    let record_size = 2 + 4 + 8 + 8 + data.len();
    buf.push(OP_MESSAGE);
    push_u64(buf, record_size as u64);
    push_u16(buf, channel_id);
    push_u32(buf, sequence);
    push_u64(buf, log_time);
    push_u64(buf, publish_time);
    buf.extend_from_slice(data);
}

pub struct McapWriter<S: McapSink> {
    out: CountingWriter<S>,
    options: McapWriterOptions,
    opened: bool,
    schemas: Vec<McapSchema>,
    channels: Vec<McapChannel>,
    written_schemas: BTreeSet<u16>,
    channel_message_counts: BTreeMap<u16, u64>,
    chunk_buf: Vec<u8>,
    chunk_start_time: u64,
    chunk_end_time: u64,
    current_msg_index: BTreeMap<u16, Vec<(u64, u64)>>,
    chunk_indexes: Vec<McapChunkIndex>,
    metadata_indexes: Vec<MetadataIndexEntry>,
    message_count: u64,
    message_start_time: u64,
    message_end_time: u64,
    metadata_count: u32,
    chunk_count: u32,
}

impl<S: McapSink> McapWriter<S> {
    pub fn open(sink: S, options: McapWriterOptions) -> io::Result<Self> {
        let mut out = CountingWriter::new(sink, options.enable_data_crc);
        out.write_bytes(&MCAP_MAGIC)?;
        let header_size = (4 + options.profile.len() + 4 + options.library.len()) as u64;
        out.write_u8(OP_HEADER)?;
        out.write_u64(header_size)?;
        out.write_str(&options.profile)?;
        out.write_str(&options.library)?;

        Ok(Self {
            out,
            options,
            opened: true,
            schemas: Vec::new(),
            channels: Vec::new(),
            written_schemas: BTreeSet::new(),
            channel_message_counts: BTreeMap::new(),
            chunk_buf: Vec::new(),
            chunk_start_time: u64::MAX,
            chunk_end_time: 0,
            current_msg_index: BTreeMap::new(),
            chunk_indexes: Vec::new(),
            metadata_indexes: Vec::new(),
            message_count: 0,
            message_start_time: 0,
            message_end_time: 0,
            metadata_count: 0,
            chunk_count: 0,
        })
    }

    pub fn sink_mut(&mut self) -> &mut S {
        &mut self.out.sink
    }

    pub fn into_sink(self) -> S {
        self.out.sink
    }

    pub fn add_schema(
        &mut self,
        name: impl Into<String>,
        encoding: impl Into<String>,
        data: Vec<u8>,
    ) -> u16 {
        let id = (self.schemas.len() + 1) as u16;
        self.schemas.push(McapSchema {
            id,
            name: name.into(),
            encoding: encoding.into(),
            data,
        });
        id
    }

    pub fn add_channel(
        &mut self,
        schema_id: u16,
        topic: impl Into<String>,
        message_encoding: impl Into<String>,
        metadata: BTreeMap<String, String>,
    ) -> u16 {
        let id = (self.channels.len() + 1) as u16;
        self.channels.push(McapChannel {
            id,
            schema_id,
            topic: topic.into(),
            message_encoding: message_encoding.into(),
            metadata,
        });
        id
    }

    pub fn write_metadata(&mut self, meta: &McapMetadata) -> io::Result<()> {
        if !self.opened {
            return Err(io::Error::new(
                io::ErrorKind::NotConnected,
                "MCAP writer is not open",
            ));
        }
        if !self.chunk_buf.is_empty() {
            self.flush_chunk()?;
        }
        let file_offset = self.out.size;
        let record_size =
            (4 + meta.name.len() + 4 + kv_map_byte_len(&meta.metadata) as usize) as u64;
        self.out.write_u8(OP_METADATA)?;
        self.out.write_u64(record_size)?;
        self.out.write_str(&meta.name)?;
        self.out.write_kv_map(&meta.metadata)?;
        self.metadata_count += 1;
        self.metadata_indexes.push(MetadataIndexEntry {
            offset: file_offset,
            length: 9 + record_size,
            name: meta.name.clone(),
        });
        Ok(())
    }

    pub fn write_message(
        &mut self,
        channel_id: u16,
        sequence: u32,
        log_time: u64,
        publish_time: u64,
        data: &[u8],
    ) -> io::Result<()> {
        if !self.opened {
            return Err(io::Error::new(
                io::ErrorKind::NotConnected,
                "MCAP writer is not open",
            ));
        }
        let chunked = self.options.chunk_size > 0;

        if !self.channel_message_counts.contains_key(&channel_id) {
            if channel_id == 0 || (channel_id as usize) > self.channels.len() {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    format!("invalid channel id {channel_id}"),
                ));
            }
            let ch = self.channels[(channel_id - 1) as usize].clone();
            if ch.schema_id != 0 && !self.written_schemas.contains(&ch.schema_id) {
                if (ch.schema_id as usize) > self.schemas.len() {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidInput,
                        format!("invalid schema id {}", ch.schema_id),
                    ));
                }
                let schema = self.schemas[(ch.schema_id - 1) as usize].clone();
                if chunked {
                    encode_schema_into(&mut self.chunk_buf, &schema);
                } else {
                    self.write_schema_direct(&schema)?;
                }
                self.written_schemas.insert(ch.schema_id);
            }
            if chunked {
                encode_channel_into(&mut self.chunk_buf, &ch);
            } else {
                self.write_channel_direct(&ch)?;
            }
            self.channel_message_counts.insert(channel_id, 0);
        }

        let msg_record_size = 22u64 + data.len() as u64;
        if chunked
            && !self.chunk_buf.is_empty()
            && (9 + msg_record_size + self.chunk_buf.len() as u64) >= self.options.chunk_size
        {
            self.flush_chunk()?;
        }

        let msg_offset = self.chunk_buf.len() as u64;
        if chunked {
            encode_message_into(
                &mut self.chunk_buf,
                channel_id,
                sequence,
                log_time,
                publish_time,
                data,
            );
        } else {
            self.out.write_u8(OP_MESSAGE)?;
            self.out.write_u64(msg_record_size)?;
            self.out.write_u16(channel_id)?;
            self.out.write_u32(sequence)?;
            self.out.write_u64(log_time)?;
            self.out.write_u64(publish_time)?;
            self.out.write_bytes(data)?;
        }

        if self.message_count == 0 {
            self.message_start_time = log_time;
            self.message_end_time = log_time;
        } else {
            self.message_start_time = self.message_start_time.min(log_time);
            self.message_end_time = self.message_end_time.max(log_time);
        }
        self.message_count += 1;
        *self.channel_message_counts.entry(channel_id).or_insert(0) += 1;

        if chunked {
            self.current_msg_index
                .entry(channel_id)
                .or_default()
                .push((log_time, msg_offset));
            self.chunk_start_time = self.chunk_start_time.min(log_time);
            self.chunk_end_time = self.chunk_end_time.max(log_time);
            if self.chunk_buf.len() as u64 >= self.options.chunk_size {
                self.flush_chunk()?;
            }
        }
        Ok(())
    }

    fn write_schema_direct(&mut self, schema: &McapSchema) -> io::Result<()> {
        let record_size =
            (2 + 4 + schema.name.len() + 4 + schema.encoding.len() + 4 + schema.data.len()) as u64;
        self.out.write_u8(OP_SCHEMA)?;
        self.out.write_u64(record_size)?;
        self.out.write_u16(schema.id)?;
        self.out.write_str(&schema.name)?;
        self.out.write_str(&schema.encoding)?;
        self.out.write_byte_array(&schema.data)
    }

    fn write_channel_direct(&mut self, ch: &McapChannel) -> io::Result<()> {
        let meta_size = kv_map_byte_len(&ch.metadata) as usize;
        let record_size =
            (2 + 2 + 4 + ch.topic.len() + 4 + ch.message_encoding.len() + 4 + meta_size) as u64;
        self.out.write_u8(OP_CHANNEL)?;
        self.out.write_u64(record_size)?;
        self.out.write_u16(ch.id)?;
        self.out.write_u16(ch.schema_id)?;
        self.out.write_str(&ch.topic)?;
        self.out.write_str(&ch.message_encoding)?;
        self.out.write_kv_map(&ch.metadata)
    }

    fn flush_chunk(&mut self) -> io::Result<()> {
        if self.chunk_buf.is_empty() {
            return Ok(());
        }
        let uncompressed_size = self.chunk_buf.len() as u64;
        let uncompressed_crc = if self.options.enable_chunk_crc {
            crc32_bytes(&self.chunk_buf)
        } else {
            0
        };
        let msg_start = if self.chunk_start_time == u64::MAX {
            0
        } else {
            self.chunk_start_time
        };
        let msg_end = self.chunk_end_time;

        let chunk_start_offset = self.out.size;
        let record_size = 40 + uncompressed_size;
        self.out.write_u8(OP_CHUNK)?;
        self.out.write_u64(record_size)?;
        self.out.write_u64(msg_start)?;
        self.out.write_u64(msg_end)?;
        self.out.write_u64(uncompressed_size)?;
        self.out.write_u32(uncompressed_crc)?;
        self.out.write_str("")?;
        self.out.write_u64(uncompressed_size)?;
        self.out.write_bytes(&self.chunk_buf)?;
        self.out.sink.flush_durable()?;
        let chunk_length = self.out.size - chunk_start_offset;

        let msg_index_start = self.out.size;
        let mut msg_index_offsets = BTreeMap::new();
        for (&channel_id, records) in self.current_msg_index.iter_mut() {
            if records.is_empty() {
                continue;
            }
            msg_index_offsets.insert(channel_id, self.out.size);
            let records_bytes = (records.len() * 16) as u32;
            let idx_size = 2 + 4 + records_bytes as u64;
            self.out.write_u8(OP_MESSAGE_INDEX)?;
            self.out.write_u64(idx_size)?;
            self.out.write_u16(channel_id)?;
            self.out.write_u32(records_bytes)?;
            for &(ts, off) in records.iter() {
                self.out.write_u64(ts)?;
                self.out.write_u64(off)?;
            }
            records.clear();
        }
        let msg_index_len = self.out.size - msg_index_start;

        self.chunk_indexes.push(McapChunkIndex {
            message_start_time: msg_start,
            message_end_time: msg_end,
            chunk_start_offset,
            chunk_length,
            message_index_offsets: msg_index_offsets,
            message_index_length: msg_index_len,
            compression: String::new(),
            compressed_size: uncompressed_size,
            uncompressed_size,
        });

        self.chunk_buf.clear();
        self.chunk_start_time = u64::MAX;
        self.chunk_end_time = 0;
        self.chunk_count += 1;
        Ok(())
    }

    pub fn close(&mut self) -> io::Result<()> {
        if !self.opened {
            return Ok(());
        }
        self.opened = false;
        self.flush_chunk()?;

        let data_crc = self.out.crc_value();
        self.out.write_u8(OP_DATA_END)?;
        self.out.write_u64(4)?;
        self.out.write_u32(data_crc)?;

        self.out.reset_crc(self.options.enable_summary_crc);

        let summary_start = self.out.size;

        let schema_start = self.out.size;
        let schemas_snapshot = self.schemas.clone();
        for schema in &schemas_snapshot {
            self.write_schema_direct(schema)?;
        }

        let channel_start = self.out.size;
        let channels_snapshot = self.channels.clone();
        for channel in &channels_snapshot {
            self.write_channel_direct(channel)?;
        }

        let stats_start = self.out.size;
        {
            let counts_bytes = (self.channel_message_counts.len() * 10) as u32;
            let record_size = 8 + 2 + 4 + 4 + 4 + 4 + 8 + 8 + 4 + counts_bytes as u64;
            self.out.write_u8(OP_STATISTICS)?;
            self.out.write_u64(record_size)?;
            self.out.write_u64(self.message_count)?;
            self.out.write_u16(self.schemas.len() as u16)?;
            self.out.write_u32(self.channels.len() as u32)?;
            self.out.write_u32(0)?;
            self.out.write_u32(self.metadata_count)?;
            self.out.write_u32(self.chunk_count)?;
            self.out.write_u64(self.message_start_time)?;
            self.out.write_u64(self.message_end_time)?;
            self.out.write_u32(counts_bytes)?;
            for (&ch_id, &cnt) in &self.channel_message_counts {
                self.out.write_u16(ch_id)?;
                self.out.write_u64(cnt)?;
            }
        }

        let chunk_index_start = self.out.size;
        for ci in &self.chunk_indexes {
            let offsets_bytes = (ci.message_index_offsets.len() * 10) as u32;
            let record_size =
                8 + 8 + 8 + 8 + 4 + offsets_bytes as u64 + 8 + 4 + ci.compression.len() as u64 + 8 + 8;
            self.out.write_u8(OP_CHUNK_INDEX)?;
            self.out.write_u64(record_size)?;
            self.out.write_u64(ci.message_start_time)?;
            self.out.write_u64(ci.message_end_time)?;
            self.out.write_u64(ci.chunk_start_offset)?;
            self.out.write_u64(ci.chunk_length)?;
            self.out.write_u32(offsets_bytes)?;
            for (&ch_id, &off) in &ci.message_index_offsets {
                self.out.write_u16(ch_id)?;
                self.out.write_u64(off)?;
            }
            self.out.write_u64(ci.message_index_length)?;
            self.out.write_str(&ci.compression)?;
            self.out.write_u64(ci.compressed_size)?;
            self.out.write_u64(ci.uncompressed_size)?;
        }

        let attachment_index_start = self.out.size;
        let metadata_index_start = self.out.size;
        for mi in &self.metadata_indexes {
            let record_size = (8 + 8 + 4 + mi.name.len()) as u64;
            self.out.write_u8(OP_METADATA_INDEX)?;
            self.out.write_u64(record_size)?;
            self.out.write_u64(mi.offset)?;
            self.out.write_u64(mi.length)?;
            self.out.write_str(&mi.name)?;
        }

        let summary_offset_start = self.out.size;
        if !self.schemas.is_empty() {
            self.write_summary_offset(OP_SCHEMA, schema_start, channel_start - schema_start)?;
        }
        if !self.channels.is_empty() {
            self.write_summary_offset(OP_CHANNEL, channel_start, stats_start - channel_start)?;
        }
        self.write_summary_offset(OP_STATISTICS, stats_start, chunk_index_start - stats_start)?;
        if !self.chunk_indexes.is_empty() {
            self.write_summary_offset(
                OP_CHUNK_INDEX,
                chunk_index_start,
                attachment_index_start - chunk_index_start,
            )?;
        }
        if !self.metadata_indexes.is_empty() {
            self.write_summary_offset(
                OP_METADATA_INDEX,
                metadata_index_start,
                summary_offset_start - metadata_index_start,
            )?;
        }

        self.out.write_u8(OP_FOOTER)?;
        self.out.write_u64(FOOTER_RECORD_PAYLOAD_LEN)?;
        self.out.write_u64(summary_start)?;
        self.out.write_u64(summary_offset_start)?;
        let summary_crc = self.out.crc_value();
        self.out.write_u32(summary_crc)?;

        self.out.write_bytes(&MCAP_MAGIC)?;
        self.out.sink.end_durable()?;
        Ok(())
    }

    fn write_summary_offset(&mut self, op: u8, start: u64, length: u64) -> io::Result<()> {
        self.out.write_u8(OP_SUMMARY_OFFSET)?;
        self.out.write_u64(17)?;
        self.out.write_u8(op)?;
        self.out.write_u64(start)?;
        self.out.write_u64(length)
    }
}

#[derive(Clone, Debug)]
pub struct ParsedMcap {
    pub header: McapHeader,
    pub footer: Option<McapFooter>,
    pub schemas: BTreeMap<u16, McapSchema>,
    pub channels: BTreeMap<u16, McapChannel>,
    pub messages: Vec<McapMessage>,
    pub metadata: Vec<McapMetadata>,
    pub chunk_indexes: Vec<McapChunkIndex>,
    pub statistics: Option<McapStatistics>,
}

fn read_u16(buf: &[u8], pos: &mut usize) -> Result<u16, String> {
    if buf.len().saturating_sub(*pos) < 2 {
        return Err("unexpected EOF reading uint16".into());
    }
    let v = u16::from_le_bytes([buf[*pos], buf[*pos + 1]]);
    *pos += 2;
    Ok(v)
}

fn read_u32(buf: &[u8], pos: &mut usize) -> Result<u32, String> {
    if buf.len().saturating_sub(*pos) < 4 {
        return Err("unexpected EOF reading uint32".into());
    }
    let v = u32::from_le_bytes([buf[*pos], buf[*pos + 1], buf[*pos + 2], buf[*pos + 3]]);
    *pos += 4;
    Ok(v)
}

fn read_u64(buf: &[u8], pos: &mut usize) -> Result<u64, String> {
    if buf.len().saturating_sub(*pos) < 8 {
        return Err("unexpected EOF reading uint64".into());
    }
    let v = u64::from_le_bytes([
        buf[*pos],
        buf[*pos + 1],
        buf[*pos + 2],
        buf[*pos + 3],
        buf[*pos + 4],
        buf[*pos + 5],
        buf[*pos + 6],
        buf[*pos + 7],
    ]);
    *pos += 8;
    Ok(v)
}

fn read_bytes<'a>(buf: &'a [u8], pos: &mut usize, len: usize) -> Result<&'a [u8], String> {
    if buf.len().saturating_sub(*pos) < len {
        return Err("unexpected EOF reading byte slice".into());
    }
    let slice = &buf[*pos..*pos + len];
    *pos += len;
    Ok(slice)
}

fn read_str(buf: &[u8], pos: &mut usize) -> Result<String, String> {
    let len = read_u32(buf, pos)? as usize;
    let slice = read_bytes(buf, pos, len)?;
    String::from_utf8(slice.to_vec()).map_err(|_| "invalid UTF-8 string in MCAP record".into())
}

fn read_kv_map(buf: &[u8], pos: &mut usize) -> Result<BTreeMap<String, String>, String> {
    let byte_len = read_u32(buf, pos)? as usize;
    let slice = read_bytes(buf, pos, byte_len)?;
    let mut inner = 0usize;
    let mut map = BTreeMap::new();
    while inner < slice.len() {
        let k = read_str(slice, &mut inner)?;
        let v = read_str(slice, &mut inner)?;
        map.insert(k, v);
    }
    Ok(map)
}

fn parse_schema_record(payload: &[u8]) -> Result<McapSchema, String> {
    let mut pos = 0;
    let id = read_u16(payload, &mut pos)?;
    let name = read_str(payload, &mut pos)?;
    let encoding = read_str(payload, &mut pos)?;
    let data_len = read_u32(payload, &mut pos)? as usize;
    let data = read_bytes(payload, &mut pos, data_len)?.to_vec();
    Ok(McapSchema {
        id,
        name,
        encoding,
        data,
    })
}

fn parse_channel_record(payload: &[u8]) -> Result<McapChannel, String> {
    let mut pos = 0;
    let id = read_u16(payload, &mut pos)?;
    let schema_id = read_u16(payload, &mut pos)?;
    let topic = read_str(payload, &mut pos)?;
    let message_encoding = read_str(payload, &mut pos)?;
    let metadata = read_kv_map(payload, &mut pos)?;
    Ok(McapChannel {
        id,
        schema_id,
        topic,
        message_encoding,
        metadata,
    })
}

fn parse_message_record(payload: &[u8]) -> Result<McapMessage, String> {
    if payload.len() < 22 {
        return Err(format!("invalid Message length: {}", payload.len()));
    }
    let mut pos = 0;
    let channel_id = read_u16(payload, &mut pos)?;
    let sequence = read_u32(payload, &mut pos)?;
    let log_time = read_u64(payload, &mut pos)?;
    let publish_time = read_u64(payload, &mut pos)?;
    let data = payload[pos..].to_vec();
    Ok(McapMessage {
        channel_id,
        sequence,
        log_time,
        publish_time,
        data,
    })
}

fn parse_metadata_record(payload: &[u8]) -> Result<McapMetadata, String> {
    let mut pos = 0;
    let name = read_str(payload, &mut pos)?;
    let metadata = read_kv_map(payload, &mut pos)?;
    Ok(McapMetadata { name, metadata })
}

fn parse_chunk_index_record(payload: &[u8]) -> Result<McapChunkIndex, String> {
    let mut pos = 0;
    let message_start_time = read_u64(payload, &mut pos)?;
    let message_end_time = read_u64(payload, &mut pos)?;
    let chunk_start_offset = read_u64(payload, &mut pos)?;
    let chunk_length = read_u64(payload, &mut pos)?;
    let offsets_bytes = read_u32(payload, &mut pos)? as usize;
    if offsets_bytes % 10 != 0 {
        return Err("invalid ChunkIndex message_index_offsets length".into());
    }
    let offsets_slice = read_bytes(payload, &mut pos, offsets_bytes)?;
    let mut opos = 0;
    let mut message_index_offsets = BTreeMap::new();
    while opos < offsets_slice.len() {
        let ch_id = read_u16(offsets_slice, &mut opos)?;
        let off = read_u64(offsets_slice, &mut opos)?;
        message_index_offsets.insert(ch_id, off);
    }
    let message_index_length = read_u64(payload, &mut pos)?;
    let compression = read_str(payload, &mut pos)?;
    let compressed_size = read_u64(payload, &mut pos)?;
    let uncompressed_size = read_u64(payload, &mut pos)?;
    Ok(McapChunkIndex {
        message_start_time,
        message_end_time,
        chunk_start_offset,
        chunk_length,
        message_index_offsets,
        message_index_length,
        compression,
        compressed_size,
        uncompressed_size,
    })
}

fn parse_statistics_record(payload: &[u8]) -> Result<McapStatistics, String> {
    let mut pos = 0;
    let message_count = read_u64(payload, &mut pos)?;
    let schema_count = read_u16(payload, &mut pos)?;
    let channel_count = read_u32(payload, &mut pos)?;
    let attachment_count = read_u32(payload, &mut pos)?;
    let metadata_count = read_u32(payload, &mut pos)?;
    let chunk_count = read_u32(payload, &mut pos)?;
    let message_start_time = read_u64(payload, &mut pos)?;
    let message_end_time = read_u64(payload, &mut pos)?;
    let counts_bytes = read_u32(payload, &mut pos)? as usize;
    if counts_bytes % 10 != 0 {
        return Err("invalid Statistics channel_message_counts length".into());
    }
    let counts_slice = read_bytes(payload, &mut pos, counts_bytes)?;
    let mut cpos = 0;
    let mut channel_message_counts = BTreeMap::new();
    while cpos < counts_slice.len() {
        let ch_id = read_u16(counts_slice, &mut cpos)?;
        let count = read_u64(counts_slice, &mut cpos)?;
        channel_message_counts.insert(ch_id, count);
    }
    Ok(McapStatistics {
        message_count,
        schema_count,
        channel_count,
        attachment_count,
        metadata_count,
        chunk_count,
        message_start_time,
        message_end_time,
        channel_message_counts,
    })
}

fn read_record<'a>(buf: &'a [u8], pos: &mut usize) -> Result<(u8, &'a [u8]), String> {
    if buf.len().saturating_sub(*pos) < 9 {
        return Err(format!("truncated MCAP record at offset {}", *pos));
    }
    let op = buf[*pos];
    *pos += 1;
    let len = read_u64(buf, pos)?;
    let len_usize =
        usize::try_from(len).map_err(|_| format!("MCAP record length overflow: {len}"))?;
    let payload = read_bytes(buf, pos, len_usize)?;
    Ok((op, payload))
}

/// Parses an uncompressed MCAP v0 byte slice, validating magic bytes, header,
/// chunk CRCs, data CRC, summary records, and footer summary CRC.
pub fn read_mcap_bytes(bytes: &[u8]) -> Result<ParsedMcap, String> {
    if bytes.len() < MIN_HEADER_LEN + FOOTER_TOTAL_LEN {
        return Err("MCAP file is too small".into());
    }
    if bytes[..8] != MCAP_MAGIC {
        return Err("invalid magic bytes in MCAP header".into());
    }
    let mut pos = 8usize;
    let (op, header_payload) = read_record(bytes, &mut pos)?;
    if op != OP_HEADER {
        return Err(format!("invalid opcode, expected Header: 0x{op:02X}"));
    }
    let mut hpos = 0;
    let profile = read_str(header_payload, &mut hpos)?;
    let library = read_str(header_payload, &mut hpos)?;
    let header = McapHeader { profile, library };

    let footer_offset = bytes.len() - FOOTER_TOTAL_LEN;
    let mut footer = None;
    let mut data_limit = bytes.len();
    if bytes[bytes.len() - 8..] == MCAP_MAGIC && bytes[footer_offset] == OP_FOOTER {
        let mut fpos = footer_offset + 1;
        let flen = read_u64(bytes, &mut fpos)?;
        if flen != FOOTER_RECORD_PAYLOAD_LEN {
            return Err(format!("invalid Footer length: {flen}"));
        }
        let summary_start = read_u64(bytes, &mut fpos)?;
        let summary_offset_start = read_u64(bytes, &mut fpos)?;
        let summary_crc = read_u32(bytes, &mut fpos)?;
        if summary_start != 0 {
            let s_start = usize::try_from(summary_start)
                .map_err(|_| "summary_start overflow".to_string())?;
            if s_start > footer_offset {
                return Err("summary_start exceeds footer offset".into());
            }
            if summary_crc != 0 {
                // Summary CRC covers Summary + SummaryOffset + Footer prefix up to summary_crc.
                let crc_end = footer_offset + 1 + 8 + 8 + 8;
                if crc32_bytes(&bytes[s_start..crc_end]) != summary_crc {
                    return Err("MCAP summary CRC32 mismatch".into());
                }
            }
        }
        data_limit = footer_offset;
        footer = Some(McapFooter {
            summary_start,
            summary_offset_start,
            summary_crc,
        });
    }

    let mut schemas = BTreeMap::new();
    let mut channels = BTreeMap::new();
    let mut messages = Vec::new();
    let mut metadata = Vec::new();

    while pos < data_limit {
        let record_start = pos;
        let (op, payload) = read_record(&bytes[..data_limit], &mut pos)?;
        match op {
            OP_SCHEMA => {
                let s = parse_schema_record(payload)?;
                schemas.entry(s.id).or_insert(s);
            }
            OP_CHANNEL => {
                let c = parse_channel_record(payload)?;
                channels.entry(c.id).or_insert(c);
            }
            OP_MESSAGE => {
                messages.push(parse_message_record(payload)?);
            }
            OP_METADATA => {
                metadata.push(parse_metadata_record(payload)?);
            }
            OP_CHUNK => {
                let mut cpos = 0;
                let _start_time = read_u64(payload, &mut cpos)?;
                let _end_time = read_u64(payload, &mut cpos)?;
                let uncompressed_size = read_u64(payload, &mut cpos)?;
                let uncompressed_crc = read_u32(payload, &mut cpos)?;
                let compression = read_str(payload, &mut cpos)?;
                let compressed_size = read_u64(payload, &mut cpos)?;
                if !compression.is_empty() {
                    return Err(format!("unsupported MCAP chunk compression: {compression}"));
                }
                if compressed_size != uncompressed_size {
                    return Err("uncompressed MCAP chunk size mismatch".into());
                }
                let rec_len = usize::try_from(compressed_size)
                    .map_err(|_| "chunk record size overflow".to_string())?;
                let chunk_records = read_bytes(payload, &mut cpos, rec_len)?;
                if uncompressed_crc != 0 && crc32_bytes(chunk_records) != uncompressed_crc {
                    return Err("MCAP chunk CRC32 mismatch".into());
                }
                let mut rpos = 0;
                while rpos < chunk_records.len() {
                    let (rop, rpayload) = read_record(chunk_records, &mut rpos)?;
                    match rop {
                        OP_SCHEMA => {
                            let s = parse_schema_record(rpayload)?;
                            schemas.entry(s.id).or_insert(s);
                        }
                        OP_CHANNEL => {
                            let c = parse_channel_record(rpayload)?;
                            channels.entry(c.id).or_insert(c);
                        }
                        OP_MESSAGE => {
                            messages.push(parse_message_record(rpayload)?);
                        }
                        OP_HEADER | OP_FOOTER | OP_CHUNK | OP_MESSAGE_INDEX | OP_CHUNK_INDEX
                        | OP_ATTACHMENT | OP_ATTACHMENT_INDEX | OP_STATISTICS | OP_METADATA
                        | OP_METADATA_INDEX | OP_SUMMARY_OFFSET | OP_DATA_END => {
                            return Err(format!("record type {rop} cannot appear in Chunk"));
                        }
                        _ => {}
                    }
                }
            }
            OP_DATA_END => {
                if payload.len() < 4 {
                    return Err("invalid DataEnd length".into());
                }
                let mut dpos = 0;
                let data_crc = read_u32(payload, &mut dpos)?;
                if data_crc != 0 && crc32_bytes(&bytes[..record_start]) != data_crc {
                    return Err("MCAP data section CRC32 mismatch".into());
                }
                break;
            }
            OP_FOOTER => break,
            _ => {}
        }
    }

    let mut chunk_indexes = Vec::new();
    let mut statistics = None;
    if let Some(ref f) = footer {
        if f.summary_start != 0 {
            let mut spos = f.summary_start as usize;
            let send = if f.summary_offset_start != 0 {
                let s_off = usize::try_from(f.summary_offset_start)
                    .map_err(|_| "summary_offset_start overflow".to_string())?;
                if s_off < spos || s_off > footer_offset {
                    return Err("summary_offset_start out of bounds".into());
                }
                s_off
            } else {
                footer_offset
            };
            while spos < send {
                let (sop, spayload) = read_record(&bytes[..send], &mut spos)?;
                match sop {
                    OP_CHUNK_INDEX => chunk_indexes.push(parse_chunk_index_record(spayload)?),
                    OP_STATISTICS => statistics = Some(parse_statistics_record(spayload)?),
                    OP_SCHEMA => {
                        let s = parse_schema_record(spayload)?;
                        schemas.entry(s.id).or_insert(s);
                    }
                    OP_CHANNEL => {
                        let c = parse_channel_record(spayload)?;
                        channels.entry(c.id).or_insert(c);
                    }
                    _ => {}
                }
            }
        }
    }

    Ok(ParsedMcap {
        header,
        footer,
        schemas,
        channels,
        messages,
        metadata,
        chunk_indexes,
        statistics,
    })
}

pub fn read_mcap_file(path: &Path) -> Result<ParsedMcap, String> {
    let bytes = std::fs::read(path)
        .map_err(|e| format!("failed to open \"{}\": {e}", path.display()))?;
    read_mcap_bytes(&bytes)
}
