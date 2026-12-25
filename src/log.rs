//! The bytes of saved drives. [`Recording::to_log`](crate::Recording::to_log) and
//! [`DriveRecording::to_log`](crate::DriveRecording::to_log) document the two layouts.

use std::error::Error;
use std::fmt;

use crate::drive::{DriveCommand, DriveError};
use crate::sim::{MAX_CONTROLS, RunError, SUPPORTED_SPEEDS};
use crate::track::Track;

const MAGIC: &[u8; 8] = b"unitlap\0";

/// The format version of every drive with changing speed. Its header names the track.
const DRIVE_VERSION: u16 = 5;

/// The format version of a drive at constant speed on `track`.
///
/// It covers the layout and what a log leaves out: the track, the start, the
/// timing and the vehicle model. Saved logs depend on these numbers, so none may
/// get another meaning. A new track, or a change to anything they stand for, needs
/// a new number, which must also differ from [`DRIVE_VERSION`].
fn version(track: Track) -> u16 {
    match track {
        Track::LeftCorner => 1,
        Track::RightCorner => 2,
        Track::SBend => 3,
        Track::Oval => 4,
        // 5 is `DRIVE_VERSION`.
        Track::Chicane => 6,
    }
}

/// The number of `track` in a log of [`DRIVE_VERSION`]. A new track needs a new one.
fn track_number(track: Track) -> u16 {
    match track {
        Track::LeftCorner => 1,
        Track::RightCorner => 2,
        Track::SBend => 3,
        Track::Oval => 4,
        Track::Chicane => 5,
    }
}

/// Why [`replay`](crate::replay) rejects a log.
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
                    "unsupported log version {version}: expected 1, 2, 3, 4 or 6"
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

/// Why [`replay_drive`](crate::replay_drive) rejects a log.
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub enum DriveReplayError {
    /// The bytes do not begin like a log.
    NotALog,
    /// The log has another format version than 5. Versions 1 to 4 and 6 are drives at
    /// constant speed, which [`replay`](crate::replay) reads.
    UnsupportedVersion {
        /// The version in the log.
        version: u16,
    },
    /// The log names a track that this crate does not have.
    UnsupportedTrack {
        /// The track number in the log.
        number: u16,
    },
    /// The log ends before all its content.
    Truncated,
    /// The log continues after its last request.
    TrailingBytes {
        /// How many bytes follow.
        count: usize,
    },
    /// The header declares more requests than the longest drive of 15 s can use.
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
    InvalidDrive(DriveError),
}

impl From<DriveError> for DriveReplayError {
    fn from(error: DriveError) -> Self {
        Self::InvalidDrive(error)
    }
}

impl fmt::Display for DriveReplayError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (request, value, seconds) = match *self {
            Self::NotALog => return ReplayError::NotALog.fmt(f),
            Self::UnsupportedVersion { version } => {
                write!(f, "unsupported log version {version}: expected 5")?;
                if Track::ALL
                    .iter()
                    .any(|&track| self::version(track) == version)
                {
                    f.write_str(", and this is a drive at constant speed")?;
                }
                return Ok(());
            }
            Self::UnsupportedTrack { number } => {
                return write!(f, "unknown track {number}: expected 1, 2, 3, 4 or 5");
            }
            Self::Truncated => return ReplayError::Truncated.fmt(f),
            Self::TrailingBytes { count } => return ReplayError::TrailingBytes { count }.fmt(f),
            Self::TooManyRequests { count } => {
                return ReplayError::TooManyRequests { count }.fmt(f);
            }
            Self::MissingRequests => return ReplayError::MissingRequests.fmt(f),
            Self::UnusedRequests { count } => return ReplayError::UnusedRequests { count }.fmt(f),
            Self::InvalidDrive(error @ DriveError::UnsupportedDelay { .. }) => return error.fmt(f),
            Self::InvalidDrive(DriveError::InvalidCurvature { curvature, seconds }) => {
                ("a curvature", curvature, seconds)
            }
            Self::InvalidDrive(DriveError::InvalidAcceleration {
                acceleration,
                seconds,
            }) => ("an acceleration", acceleration, seconds),
        };
        write!(
            f,
            "the log requests {request} of {value} at {seconds:.2} s: expected a finite number"
        )
    }
}

impl Error for DriveReplayError {}

/// A log of either layout with the wrong size or beginning.
pub enum Malformed {
    NotALog,
    Truncated,
    TrailingBytes { count: usize },
    TooManyRequests { count: usize },
}

impl From<Malformed> for ReplayError {
    fn from(error: Malformed) -> Self {
        match error {
            Malformed::NotALog => Self::NotALog,
            Malformed::Truncated => Self::Truncated,
            Malformed::TrailingBytes { count } => Self::TrailingBytes { count },
            Malformed::TooManyRequests { count } => Self::TooManyRequests { count },
        }
    }
}

impl From<Malformed> for DriveReplayError {
    fn from(error: Malformed) -> Self {
        match error {
            Malformed::NotALog => Self::NotALog,
            Malformed::Truncated => Self::Truncated,
            Malformed::TrailingBytes { count } => Self::TrailingBytes { count },
            Malformed::TooManyRequests { count } => Self::TooManyRequests { count },
        }
    }
}

/// A log at constant speed whose size, version and speed have been checked. The delay
/// and the requests are checked by the simulation.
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
    let (saved, mut rest) = begin(bytes)?;
    let track = Track::ALL.iter().find(|&&track| version(track) == saved);
    let &track = track.ok_or(ReplayError::UnsupportedVersion { version: saved })?;
    let delay_ms = u16::from_le_bytes(take(&mut rest)?).into();
    let speed = f64::from_le_bytes(take(&mut rest)?);
    if !SUPPORTED_SPEEDS.contains(&speed) {
        return Err(ReplayError::UnsupportedSpeed { speed });
    }
    Ok(Log {
        track,
        speed,
        delay_ms,
        requests: entries(rest)?,
    })
}

/// The same for a log at changing speed.
pub struct DriveLog<'a> {
    pub track: Track,
    pub delay_ms: usize,
    requests: &'a [[u8; 16]],
}

impl DriveLog<'_> {
    pub fn requests(&self) -> impl Iterator<Item = DriveCommand> {
        self.requests.iter().map(|request| {
            let (numbers, _) = request.as_chunks();
            let [curvature, acceleration] = [0, 1].map(|part| f64::from_le_bytes(numbers[part]));
            DriveCommand::new(curvature, acceleration)
        })
    }
}

pub fn encode_drive(
    track: Track,
    delay_ms: usize,
    requests: impl ExactSizeIterator<Item = DriveCommand>,
) -> Vec<u8> {
    // Both fit, as in `encode`.
    let header = [
        DRIVE_VERSION,
        track_number(track),
        delay_ms as u16,
        requests.len() as u16,
    ];
    let mut log = Vec::from(MAGIC);
    log.extend(header.into_iter().flat_map(u16::to_le_bytes));
    for request in requests {
        log.extend(request.curvature.to_le_bytes());
        log.extend(request.acceleration.to_le_bytes());
    }
    log
}

pub fn decode_drive(bytes: &[u8]) -> Result<DriveLog<'_>, DriveReplayError> {
    let (version, mut rest) = begin(bytes)?;
    if version != DRIVE_VERSION {
        return Err(DriveReplayError::UnsupportedVersion { version });
    }
    let number = u16::from_le_bytes(take(&mut rest)?);
    let mut tracks = Track::ALL.iter();
    let track = tracks.find(|&&track| track_number(track) == number);
    let &track = track.ok_or(DriveReplayError::UnsupportedTrack { number })?;
    Ok(DriveLog {
        track,
        delay_ms: u16::from_le_bytes(take(&mut rest)?).into(),
        requests: entries(rest)?,
    })
}

/// The version of a log and what follows it.
fn begin(bytes: &[u8]) -> Result<(u16, &[u8]), Malformed> {
    let mut rest = bytes.strip_prefix(MAGIC).ok_or(Malformed::NotALog)?;
    let version = u16::from_le_bytes(take(&mut rest)?);
    Ok((version, rest))
}

/// Reads the number of requests and exactly that many of `N` bytes each.
fn entries<const N: usize>(mut rest: &[u8]) -> Result<&[[u8; N]], Malformed> {
    let count = u16::from_le_bytes(take(&mut rest)?).into();
    if count > MAX_CONTROLS {
        return Err(Malformed::TooManyRequests { count });
    }
    let (available, _) = rest.as_chunks();
    let requests = available.get(..count).ok_or(Malformed::Truncated)?;
    match rest.len() - size_of_val(requests) {
        0 => Ok(requests),
        count => Err(Malformed::TrailingBytes { count }),
    }
}

/// Splits the next `N` bytes off the front.
fn take<const N: usize>(rest: &mut &[u8]) -> Result<[u8; N], Malformed> {
    let (head, tail) = rest.split_first_chunk().ok_or(Malformed::Truncated)?;
    *rest = tail;
    Ok(*head)
}
