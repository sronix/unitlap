//! One simulated drive through the corner.
//!
//! The vehicle is a disk moving at constant speed along circular arcs, so the
//! only thing a controller chooses is path curvature. All lengths are in metres,
//! times in seconds and curvatures in 1/metres.

use std::collections::VecDeque;
use std::fmt;

use crate::corner::{self, Pose};

/// Bounds the curvature a controller may request at a given speed, in m/s².
const MAX_LATERAL_ACCELERATION: f64 = 10.0;

const CONTROLS_PER_SECOND: usize = 100;
const TIMEOUT_SECONDS: usize = 15;

/// Time between steering updates, and the unit in which delay is counted.
pub const CONTROL_PERIOD_MS: usize = 1000 / CONTROLS_PER_SECOND;
/// Clearance and finish checks per steering update: one every millisecond.
pub const SAMPLES_PER_CONTROL: usize = 10;

/// Aims at the centerline point `lookahead` metres past its own position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Controller {
    pub speed: f64,
    pub lookahead: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    Finish,
    Exit,
    Timeout,
}

impl fmt::Display for Outcome {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Finish => "finish",
            Self::Exit => "exit",
            Self::Timeout => "timeout",
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Run {
    pub delay_ms: usize,
    pub outcome: Outcome,
    /// Time at which the outcome was observed.
    pub seconds: f64,
    /// Smallest sampled distance from the disk to the road edge. Negative once
    /// the disk has crossed it.
    pub min_clearance: f64,
}

/// Drives the corner once, applying each steering request `delay_controls`
/// control periods after it was made. The steering is straight until the first
/// request arrives.
pub fn simulate(controller: Controller, delay_controls: usize, samples_per_control: usize) -> Run {
    let samples_per_second = CONTROLS_PER_SECOND * samples_per_control;
    let step = controller.speed / samples_per_second as f64;

    let mut pose = corner::START;
    let mut pending = VecDeque::from(vec![0.0; delay_controls]);
    let mut curvature = 0.0;
    let mut min_clearance = corner::CENTERED_CLEARANCE;

    let result = |outcome, seconds, min_clearance| Run {
        delay_ms: delay_controls * CONTROL_PERIOD_MS,
        outcome,
        seconds,
        min_clearance,
    };

    for sample in 0..TIMEOUT_SECONDS * samples_per_second {
        if sample % samples_per_control == 0 {
            pending.push_back(controller.steer(pose));
            curvature = pending.pop_front().unwrap_or_default();
        }
        pose = pose.advance(step, curvature);

        let seconds = (sample + 1) as f64 / samples_per_second as f64;
        let clearance = corner::clearance(pose.x, pose.y);
        min_clearance = min_clearance.min(clearance);
        if clearance < 0.0 {
            return result(Outcome::Exit, seconds, min_clearance);
        }
        if corner::is_finished(pose.y) {
            return result(Outcome::Finish, seconds, min_clearance);
        }
    }
    result(Outcome::Timeout, TIMEOUT_SECONDS as f64, min_clearance)
}

impl Controller {
    /// Curvature of the arc that leaves along the current heading and passes
    /// through the aim point, limited to what the speed allows.
    fn steer(self, pose: Pose) -> f64 {
        let (aim_x, aim_y) = corner::target(pose.x, pose.y, self.lookahead);
        let (dx, dy) = (aim_x - pose.x, aim_y - pose.y);
        let lateral = dy * pose.heading.cos() - dx * pose.heading.sin();
        let limit = MAX_LATERAL_ACCELERATION / self.speed.powi(2);
        (2.0 * lateral / (dx * dx + dy * dy)).clamp(-limit, limit)
    }
}

impl Pose {
    /// Moves `distance` along an arc of constant curvature.
    fn advance(self, distance: f64, curvature: f64) -> Self {
        let turned = distance * curvature;
        let half = turned / 2.0;
        // Below this angle the chord and the arc agree to double precision.
        let chord = if half.abs() < 1e-10 {
            distance
        } else {
            distance * half.sin() / half
        };
        Self {
            x: self.x + chord * (self.heading + half).cos(),
            y: self.y + chord * (self.heading + half).sin(),
            heading: self.heading + turned,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn assert_close(actual: f64, expected: f64) {
        assert!(
            (actual - expected).abs() < 1e-9,
            "{actual} is not {expected}"
        );
    }

    #[test]
    fn constant_curvature_follows_the_turn() {
        let mut pose = Pose {
            x: 0.0,
            y: 0.0,
            heading: 0.0,
        };
        for _ in 0..100 {
            pose = pose.advance(15.0 * FRAC_PI_2 / 100.0, 1.0 / 15.0);
        }
        assert_close(pose.x, 15.0);
        assert_close(pose.y, 15.0);
        assert_close(pose.heading, FRAC_PI_2);
    }

    #[test]
    fn steering_is_limited_in_both_directions() {
        let controller = Controller {
            speed: 10.0,
            lookahead: 2.0,
        };
        let steer_at = |y| {
            controller.steer(Pose {
                x: -10.0,
                y,
                heading: 0.0,
            })
        };
        assert_close(steer_at(0.0), 0.0);
        assert_close(steer_at(-1.0), 0.1);
        assert_close(steer_at(1.0), -0.1);
    }

    #[test]
    fn a_slow_controller_times_out() {
        let controller = Controller {
            speed: 1.0,
            lookahead: 2.0,
        };
        let run = simulate(controller, 0, SAMPLES_PER_CONTROL);
        assert_eq!(run.outcome, Outcome::Timeout);
        assert_close(run.seconds, 15.0);
    }

    #[test]
    fn a_late_first_request_leaves_the_road_at_the_end_of_the_approach() {
        let controller = Controller {
            speed: 10.0,
            lookahead: 4.0,
        };
        // No request arrives within ten seconds, so the disk drives straight
        // on until x² + 15² = (15 + 1.1)².
        let run = simulate(controller, 1000, SAMPLES_PER_CONTROL);
        let expected = (25.0 + (16.1_f64.powi(2) - 15.0_f64.powi(2)).sqrt()) / 10.0;
        assert_eq!(run.delay_ms, 10_000);
        assert_eq!(run.outcome, Outcome::Exit);
        assert!(run.seconds >= expected && run.seconds < expected + 0.001);
    }
}
