//! Tests steering controllers in one simulated corner.
//!
//! Implement [`Controller`] and pass it to [`simulate`] with a steering delay to
//! find out whether it finishes the corner, how long it takes and how close it
//! comes to the road edge. [`PurePursuit`] is the reference controller, and
//! [`study`] holds the experiment that the `unitlap` command prints.
//!
//! The course is a 25 m straight, a 90° left turn with a 15 m centerline radius
//! and a 35 m straight, on a road 4 m wide. The vehicle is a disk with a 0.9 m
//! radius that starts on the centerline and moves at constant speed.

#![warn(missing_docs)]

mod controller;
mod corner;
mod sim;
pub mod study;

pub use controller::{Command, Controller, InvalidLookahead, Observation, PurePursuit};
pub use corner::Pose;
pub use sim::{CONTROL_PERIOD_MS, MAX_DELAY_MS, Outcome, Run, RunError, simulate};
