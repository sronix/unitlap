//! The bytes of a saved drive. [`Recording::to_log`](crate::Recording::to_log)
//! documents the layout.

use std::error::Error;
use std::fmt;

use crate::sim::{MAX_CONTROLS, RunError, SUPPORTED_SPEEDS};
use crate::track::Track;

const MAGIC: &[u8; 8] = b"unitlap\0";

/// The format version of a drive on `track`.
///
/// It covers the layout and what a log leaves out: the track, the start, the
/// timing and the vehicle model. Saved logs depend on these numbers, so none may
/// get another meaning. A new track, or a change to anything they stand for, needs
/// a new number.
fn version(track: Track) -> u16 {
    match track {
        Track::LeftCorner => 1,
        Track::RightCorner => 2,
        Track::SBend => 3,
        Track::Oval => 4,
    }
}

/// Why a log cannot be replayed.
#[derive(Clone, Copy, Debug)]
pub enum ReplayError {
    /// The bytes do not begin like a log.
    NotALog,
    /// The log has a format version that this crate does not read.
    UnsupportedVersion {
        /// The version in the log.
        version: u16,
    },
    /// The log ends before all its content.
    Truncated,
    /// The log continues after its last request.
    TrailingBytes {
        /// How many bytes follow.
        count: usize,
    },
    /// The speed is not one of 11 and 9.5 m/s.
    UnsupportedSpeed {
        /// The rejected speed in m/s.
        speed: f64,
    },
    /// The header declares more requests than the longest run of 15 s can use.
    /// The log itself may hold fewer.
    TooManyRequests {
        /// The declared number of requests.
        count: usize,
    },
    /// The requests ran out before the drive ended.
    MissingRequests,
    /// The drive ended before it used all requests.
    UnusedRequests {
        /// How many requests are left over.
        count: usize,
    },
    /// The steering delay is not supported or a request is not a finite number.
    InvalidRun(RunError),
}

impl From<RunError> for ReplayError {
    fn from(error: RunError) -> Self {
        Self::InvalidRun(error)
    }
}

impl fmt::Display for ReplayError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotALog => f.write_str("not a unitlap log"),
            Self::UnsupportedVersion { version } => {
                write!(
                    f,
                    "unsupported log version {version}: expected 1, 2, 3 or 4"
                )
            }
            Self::Truncated => f.write_str("the log is incomplete"),
            Self::TrailingBytes { count } => {
                write!(f, "unexpected data after the log: {count} bytes")
            }
            Self::UnsupportedSpeed { speed } => {
                let [reference, rival] = SUPPORTED_SPEEDS;
                write!(
                    f,
                    "unsupported speed of {speed} m/s: expected {reference} or {rival}"
                )
            }
            Self::TooManyRequests { count } => write!(
                f,
                "the log header declares {count} requests: expected at most {MAX_CONTROLS}"
            ),
            Self::MissingRequests => {
                f.write_str("the log has too few requests: the drive has not ended")
            }
            Self::UnusedRequests { count } => write!(
                f,
                "the log has too many requests: the drive ended with {count} unused"
            ),
            Self::InvalidRun(RunError::InvalidCommand { curvature, seconds }) => write!(
                f,
                "the log requests a curvature of {curvature} at {seconds:.2} s: \
                 expected a finite number"
            ),
            Self::InvalidRun(error @ RunError::UnsupportedDelay { .. }) => error.fmt(f),
        }
    }
}

impl Error for ReplayError {}

/// A log whose size, version and speed have been checked. The delay and the
/// requests are checked by the simulation.
pub struct Log<'a> {
    pub track: Track,
    pub speed: f64,
    pub delay_ms: usize,
    requests: &'a [[u8; 8]],
}

impl Log<'_> {
    pub fn requests(&self) -> impl Iterator<Item = f64> {
        self.requests.iter().copied().map(f64::from_le_bytes)
    }
}

pub fn encode(
    track: Track,
    speed: f64,
    delay_ms: usize,
    requests: impl ExactSizeIterator<Item = f64>,
) -> Vec<u8> {
    // Recordings have at most MAX_DELAY_MS and MAX_CONTROLS, so both fit.
    let (delay_ms, count) = (delay_ms as u16, requests.len() as u16);
    let mut log = Vec::from(MAGIC);
    log.extend(version(track).to_le_bytes());
    log.extend(delay_ms.to_le_bytes());
    log.extend(speed.to_le_bytes());
    log.extend(count.to_le_bytes());
    log.extend(requests.flat_map(f64::to_le_bytes));
    log
}

pub fn decode(bytes: &[u8]) -> Result<Log<'_>, ReplayError> {
    let mut rest = bytes.strip_prefix(MAGIC).ok_or(ReplayError::NotALog)?;
    let saved = u16::from_le_bytes(take(&mut rest)?);
    let track = Track::ALL.iter().find(|&&track| version(track) == saved);
    let &track = track.ok_or(ReplayError::UnsupportedVersion { version: saved })?;
    let delay_ms = u16::from_le_bytes(take(&mut rest)?).into();
    let speed = f64::from_le_bytes(take(&mut rest)?);
    if !SUPPORTED_SPEEDS.contains(&speed) {
        return Err(ReplayError::UnsupportedSpeed { speed });
    }
    let count = u16::from_le_bytes(take(&mut rest)?).into();
    if count > MAX_CONTROLS {
        return Err(ReplayError::TooManyRequests { count });
    }
    let (available, _) = rest.as_chunks();
    let requests = available.get(..count).ok_or(ReplayError::Truncated)?;
    match rest.len() - size_of_val(requests) {
        0 => Ok(Log {
            track,
            speed,
            delay_ms,
            requests,
        }),
        count => Err(ReplayError::TrailingBytes { count }),
    }
}

/// Splits the next `N` bytes off the front.
fn take<const N: usize>(rest: &mut &[u8]) -> Result<[u8; N], ReplayError> {
    let (head, tail) = rest.split_first_chunk().ok_or(ReplayError::Truncated)?;
    *rest = tail;
    Ok(*head)
}
