//! Simulates steering controllers driving one corner.

mod corner;
mod sim;
pub mod study;

pub use corner::Pose;
pub use sim::{Controller, Outcome, Run};
