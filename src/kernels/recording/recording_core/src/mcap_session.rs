//! Atomic MCAP DDS session writer built directly on the pure-Rust MCAP v0 writer.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs;
use std::path::{Path, PathBuf};

use crate::mcap::{DurableFileSink, McapMetadata, McapWriter, McapWriterOptions};
use crate::path_util::{replace_file_durable, RecError, RecResult};
use crate::recording_core::RecordedMessage;

pub const MCAP_PROFILE: &str = "lingtu.dds.v1";

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ChannelDefinition {
    pub canonical_topic: String,
    pub wire_topic: String,
    pub idl_type: String,
    pub qos_profile: String,
}

pub struct McapSessionWriter {
    final_path: PathBuf,
    temporary_path: PathBuf,
    writer: Option<McapWriter<DurableFileSink>>,
    channel_ids: HashMap<String, u16>,
    committed: bool,
}

impl McapSessionWriter {
    pub fn open(
        final_path: PathBuf,
        idl_schema: String,
        channels: Vec<ChannelDefinition>,
        chunk_size_bytes: u64,
    ) -> RecResult<Self> {
        if idl_schema.is_empty() {
            return Err(RecError::invalid_arg("IDL schema must not be empty"));
        }
        if channels.is_empty() {
            return Err(RecError::invalid_arg(
                "at least one recording channel is required",
            ));
        }
        if chunk_size_bytes == 0 {
            return Err(RecError::invalid_arg("MCAP chunk size must be positive"));
        }

        let mut unique_topics = HashSet::new();
        for def in &channels {
            if def.canonical_topic.is_empty()
                || def.wire_topic.is_empty()
                || def.idl_type.is_empty()
            {
                return Err(RecError::invalid_arg(
                    "recording channel fields must not be empty",
                ));
            }
            if !unique_topics.insert(def.wire_topic.clone()) {
                return Err(RecError::invalid_arg(format!(
                    "duplicate recording channel: {}",
                    def.wire_topic
                )));
            }
        }

        if final_path.as_os_str().is_empty() {
            return Err(RecError::invalid_arg("MCAP output path must not be empty"));
        }
        let mut temp_os = final_path.as_os_str().to_os_string();
        temp_os.push(".tmp");
        let temporary_path = PathBuf::from(temp_os);

        if final_path.exists() || temporary_path.exists() {
            return Err(RecError::runtime(format!(
                "MCAP output or temporary path already exists: {}",
                final_path.display()
            )));
        }
        if let Some(parent) = final_path.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent).map_err(|e| {
                    RecError::runtime(format!(
                        "failed to create MCAP output directory {}: {e}",
                        parent.display()
                    ))
                })?;
            }
        }

        let sink = DurableFileSink::create(&temporary_path).map_err(|e| {
            RecError::runtime(format!(
                "failed to open MCAP temporary file: {}: {e}",
                temporary_path.display()
            ))
        })?;
        let options = McapWriterOptions::new(
            MCAP_PROFILE,
            "lingtu-native-recorder/0.1",
            chunk_size_bytes,
        );
        let mut writer = McapWriter::open(sink, options).map_err(|e| {
            RecError::runtime(format!("failed to initialize MCAP writer: {e}"))
        })?;

        let mut schemas: HashMap<String, u16> = HashMap::new();
        let mut channel_ids: HashMap<String, u16> = HashMap::new();
        for def in channels {
            let schema_id = if let Some(&id) = schemas.get(&def.idl_type) {
                id
            } else {
                let id = writer.add_schema(
                    def.idl_type.clone(),
                    "omgidl",
                    idl_schema.as_bytes().to_vec(),
                );
                schemas.insert(def.idl_type.clone(), id);
                id
            };
            let mut metadata = BTreeMap::new();
            metadata.insert("lingtu.canonical_topic".to_string(), def.canonical_topic);
            metadata.insert("lingtu.idl_type".to_string(), def.idl_type);
            metadata.insert("lingtu.qos_profile".to_string(), def.qos_profile);
            metadata.insert("lingtu.format_version".to_string(), "1".to_string());
            let chan_id = writer.add_channel(schema_id, def.wire_topic.clone(), "cdr", metadata);
            channel_ids.insert(def.wire_topic, chan_id);
        }

        let mut session_meta = BTreeMap::new();
        session_meta.insert("format".to_string(), "native-dds-cdr".to_string());
        session_meta.insert("profile".to_string(), MCAP_PROFILE.to_string());
        writer
            .write_metadata(&McapMetadata {
                name: "lingtu.session".to_string(),
                metadata: session_meta,
            })
            .map_err(|e| RecError::runtime(format!("failed to write MCAP session metadata: {e}")))?;

        Ok(Self {
            final_path,
            temporary_path,
            writer: Some(writer),
            channel_ids,
            committed: false,
        })
    }

    pub fn write(&mut self, message: &RecordedMessage) -> RecResult<()> {
        if self.committed {
            return Err(RecError::logic("cannot write to a committed MCAP session"));
        }
        let Some(&channel_id) = self.channel_ids.get(&message.wire_topic) else {
            return Err(RecError::invalid_arg(format!(
                "message uses an unregistered channel: {}",
                message.wire_topic
            )));
        };
        let Some(writer) = self.writer.as_mut() else {
            return Err(RecError::logic("MCAP writer is already closed"));
        };
        let publish_time = if message.publish_time_ns == 0 {
            message.log_time_ns
        } else {
            message.publish_time_ns
        };
        writer
            .write_message(
                channel_id,
                message.sequence,
                message.log_time_ns,
                publish_time,
                &message.payload,
            )
            .map_err(|e| RecError::runtime(format!("failed to write MCAP message: {e}")))
    }

    pub fn commit(&mut self) -> RecResult<()> {
        if self.committed {
            return Err(RecError::logic("MCAP session was already committed"));
        }
        if let Some(mut writer) = self.writer.take() {
            writer
                .close()
                .map_err(|e| RecError::runtime(format!("failed to close MCAP session: {e}")))?;
        }
        replace_file_durable(&self.temporary_path, &self.final_path).map_err(|e| {
            RecError::runtime(format!("failed to promote MCAP output file: {e}"))
        })?;
        self.committed = true;
        Ok(())
    }

    pub fn final_path(&self) -> &Path {
        &self.final_path
    }

    pub fn temporary_path(&self) -> &Path {
        &self.temporary_path
    }
}

impl Drop for McapSessionWriter {
    fn drop(&mut self) {
        if !self.committed {
            // Retain already-captured facts in `.tmp` as a valid readable MCAP container
            // without promoting it to `final_path`.
            if let Some(mut writer) = self.writer.take() {
                if writer.close().is_err() {
                    writer.sink_mut().close_best_effort();
                }
            }
        }
    }
}

pub fn read_text_file(path: &Path) -> RecResult<String> {
    let bytes = fs::read(path)
        .map_err(|_| RecError::runtime(format!("failed to open text file: {}", path.display())))?;
    String::from_utf8(bytes)
        .map_err(|e| RecError::runtime(format!("text file is not valid UTF-8: {e}")))
}
