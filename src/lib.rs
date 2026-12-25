//! Tests steering controllers on simulated tracks.
//!
//! Implement [`Controller`] and pass it to [`simulate`] with a steering delay to
//! find out whether it finishes the course, how long it takes and how close it
//! comes to the road edge. [`PurePursuit`] is the reference controller, and
//! [`study`] holds the experiment that the `unitlap` command prints.
//!
//! [`record`] does the same and keeps every state and steering value. A
//! [`Recording`] can be saved as a small log, and [`replay`] drives it again
//! without the controller.
//!
//! [`compare`] drives two controllers at every supported delay and lists the
//! finishes that one of them loses or gains.
//!
//! The free functions [`simulate`], [`compare`] and [`record`] drive on the left
//! corner, [`Track::LeftCorner`]: a 25 m straight, a 90° left turn with a 15 m
//! centerline radius and a 35 m straight, on a road 4 m wide. To drive on any
//! built-in track, among them a tighter right turn, an S-bend and two closed circuits,
//! use the methods [`Track::simulate`], [`Track::compare`] and [`Track::record`].
//! [`replay`] takes the track from the log, so it has no such method.
//!
//! On the circuits, [`Track::Oval`] and [`Track::Chicane`], a drive finishes after one lap
//! through three checkpoints in order. [`Recording::checkpoint_times_ms`] has their times.
//!
//! The vehicle is a disk with a 0.9 m radius that starts on the centerline. In all of
//! the above its speed is constant. [`simulate`], [`compare`] and [`record`] drive at
//! 11 m/s, [`replay`] uses the speed in the log, 11 or 9.5 m/s, and one controller of the
//! [`study`] drives at 9.5 m/s.
//!
//! [`Track::drive`] starts at 11 m/s and lets the controller accelerate and brake as
//! well, so that it can earn a better time. [`Track::record_drive`] also keeps every
//! speed and request in a [`DriveRecording`], which has its own log and
//! [`replay_drive`]. [`compare`] does not take such controllers.
//! [`Track::compare_drives`] does, and [`Comparison`] also lists the finishes that are
//! slower or closer to the road edge than the baseline's.

#![warn(missing_docs)]

/// Compiles the README's Rust code.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct Readme;

mod comparison;
mod controller;
mod drive;
mod drive_recording;
mod log;
mod recording;
mod sim;
pub mod study;
mod track;

pub use comparison::{CompareDrivesError, CompareError, Comparison, Pair, Side, compare};
pub use controller::{Command, Controller, InvalidLookahead, Observation, PurePursuit};
pub use drive::{DriveCommand, DriveError};
pub use drive_recording::{DriveRecording, replay_drive};
pub use log::{DriveReplayError, ReplayError};
pub use recording::{Control, Recording, Sample, record, replay};
pub use sim::{CONTROL_PERIOD_MS, MAX_DELAY_MS, Outcome, Run, RunError, simulate};
pub use track::{Pose, Track};
