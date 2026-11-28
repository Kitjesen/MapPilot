#![forbid(unsafe_code)]

//! Single-writer exclusivity gate for `/nav/cmd_vel`.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum WriterReason {
    Missing = 0,
    Single = 1,
    Ambiguous = 2,
}

impl WriterReason {
    pub fn name(self) -> &'static str {
        match self {
            Self::Single => "single_cmd_vel_writer",
            Self::Missing => "missing_cmd_vel_writer",
            Self::Ambiguous => "ambiguous_cmd_vel_writers",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CmdVelWriterDecision {
    pub ready: bool,
    pub requires_stop: bool,
    pub matched_writers: u32,
    pub reason: WriterReason,
}

impl Default for CmdVelWriterDecision {
    fn default() -> Self {
        Self {
            ready: false,
            requires_stop: false,
            matched_writers: 0,
            reason: WriterReason::Missing,
        }
    }
}

pub fn cmd_vel_writer_reason(matched_writers: u32) -> WriterReason {
    match matched_writers {
        1 => WriterReason::Single,
        0 => WriterReason::Missing,
        _ => WriterReason::Ambiguous,
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct CmdVelWriterGate {
    ready: bool,
}

impl CmdVelWriterGate {
    pub fn new() -> Self {
        Self { ready: false }
    }

    pub fn from_ready(ready: bool) -> Self {
        Self { ready }
    }

    pub fn update(&mut self, matched_writers: u32) -> CmdVelWriterDecision {
        // Missing input is handled by the command timeout, not a second stop path.
        let ready = matched_writers <= 1;
        let requires_stop = self.ready && !ready;
        self.ready = ready;
        CmdVelWriterDecision {
            ready,
            requires_stop,
            matched_writers,
            reason: cmd_vel_writer_reason(matched_writers),
        }
    }

    pub fn reset(&mut self) {
        self.ready = false;
    }

    pub fn ready(&self) -> bool {
        self.ready
    }
}
