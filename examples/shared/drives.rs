//! Pairs of saved drives, for the examples that read logs.

use std::ffi::OsStr;
use std::fs::File;
use std::io::Read;

use unitlap::{
    Control, DriveRecording, DriveReplayError, Recording, ReplayError, Run, Sample, Track, replay,
    replay_drive,
};

/// The size of the longest log of either kind, which `DriveRecording::to_log` documents.
pub const MAX_LOG_BYTES: u64 = 24_016;

/// A drive at constant speed or one that can change it.
pub enum Drive {
    Constant(Recording),
    Paced(DriveRecording),
}

impl Drive {
    pub fn track(&self) -> Track {
        match self {
            Self::Constant(recording) => recording.track(),
            Self::Paced(recording) => recording.track(),
        }
    }

    pub fn run(&self) -> Run {
        match self {
            Self::Constant(recording) => recording.run(),
            Self::Paced(recording) => recording.run(),
        }
    }

    pub fn samples(&self) -> &[Sample] {
        match self {
            Self::Constant(recording) => recording.samples(),
            Self::Paced(recording) => recording.samples(),
        }
    }

    pub fn controls(&self) -> &[Control] {
        match self {
            Self::Constant(recording) => recording.controls(),
            Self::Paced(recording) => recording.controls(),
        }
    }

    pub fn checkpoint_times_ms(&self) -> &[usize] {
        match self {
            Self::Constant(recording) => recording.checkpoint_times_ms(),
            Self::Paced(recording) => recording.checkpoint_times_ms(),
        }
    }

    /// The speed in m/s at every sample.
    pub fn speeds(&self) -> Vec<f64> {
        match self {
            Self::Constant(recording) => vec![recording.speed(); recording.samples().len()],
            Self::Paced(recording) => recording.speeds().to_vec(),
        }
    }
}

/// The drives in two log files.
pub fn open([a, b]: [&OsStr; 2]) -> Result<[Drive; 2], String> {
    let read = |name: &str, path: &OsStr| {
        let file = File::open(path).map_err(|error| error.to_string());
        file.and_then(read_log)
            .map_err(|error| format!("cannot use {path:?} as {name}: {error}"))
    };
    Ok([read("run A", a)?, read("run B", b)?])
}

/// Reads no more than one byte past the longest log, however much there is.
pub fn read_log(source: impl Read) -> Result<Drive, String> {
    let mut log = Vec::new();
    let mut source = source.take(MAX_LOG_BYTES + 1);
    source
        .read_to_end(&mut log)
        .map_err(|error| error.to_string())?;
    if log.len() as u64 > MAX_LOG_BYTES {
        return Err(format!(
            "too large for a log, which has at most {MAX_LOG_BYTES} bytes"
        ));
    }
    let version = match replay(&log) {
        Ok(recording) => return Ok(Drive::Constant(recording)),
        Err(ReplayError::UnsupportedVersion { version }) => version,
        Err(error) => return Err(error.to_string()),
    };
    replay_drive(&log)
        .map(Drive::Paced)
        .map_err(|error| match error {
            DriveReplayError::UnsupportedVersion { .. } => {
                format!("unsupported log version {version}: expected 1, 2, 3, 4, 5 or 6")
            }
            error => error.to_string(),
        })
}

/// The track of both drives, which has to be the same.
pub fn common_track(drives: &[Drive; 2]) -> Result<Track, String> {
    let [track, other] = [drives[0].track(), drives[1].track()];
    if track != other {
        return Err(format!(
            "the logs are from different tracks: run A is on the {track} and run B on the {other}"
        ));
    }
    Ok(track)
}
