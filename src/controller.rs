//! What a steering strategy sees and returns, and the reference strategy.

use std::error::Error;
use std::fmt;

use crate::corner::{self, Pose};

/// A steering strategy.
///
/// The simulation calls [`step`](Self::step) once per control tick, every
/// [`CONTROL_PERIOD_MS`](crate::CONTROL_PERIOD_MS), beginning at the start of
/// the run. A controller may keep state between calls. Use a fresh one for each
/// run unless it should remember the previous run.
///
/// ```
/// use unitlap::{Command, Controller, Observation};
///
/// /// Steers in proportion to the angle between the heading and the target.
/// struct Proportional;
///
/// impl Controller for Proportional {
///     fn step(&mut self, observation: &Observation) -> Command {
///         let pose = observation.pose;
///         let (x, y) = observation.target(4.0);
///         let error = (y - pose.y).atan2(x - pose.x) - pose.heading;
///         Command { curvature: 0.5 * error }
///     }
/// }
///
/// let run = unitlap::simulate(&mut Proportional, 0)?;
/// assert_eq!(run.outcome, unitlap::Outcome::Finish);
/// # Ok::<(), unitlap::RunError>(())
/// ```
pub trait Controller {
    /// Chooses the steering for one control tick.
    fn step(&mut self, observation: &Observation) -> Command;
}

/// What a controller knows at one control tick.
///
/// It does not include the steering delay or the requests still waiting.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Observation {
    /// Current position and heading.
    pub pose: Pose,
    /// Speed in m/s, constant during a run.
    pub speed: f64,
}

impl Observation {
    /// The `(x, y)` centerline point `lookahead` metres past the one nearest to
    /// the vehicle.
    ///
    /// Zero gives the nearest point itself and negative values give points
    /// behind it. If several points are equally near, the one that comes first
    /// along the course counts. The straights continue without end in both
    /// directions.
    pub fn target(&self, lookahead: f64) -> (f64, f64) {
        corner::target(self.pose.x, self.pose.y, lookahead)
    }
}

/// A steering request.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Command {
    /// Path curvature in 1/m, positive to the left.
    ///
    /// The simulation limits it to 10 m/s² of lateral acceleration, which is
    /// `10.0 / speed²` in either direction. A value that is not finite ends the
    /// run with [`RunError::InvalidCommand`](crate::RunError::InvalidCommand).
    pub curvature: f64,
}

/// The reference strategy: steers along the arc through the centerline point
/// one lookahead distance ahead.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PurePursuit {
    lookahead: f64,
}

impl PurePursuit {
    /// Creates a controller that aims `lookahead` metres past the centerline
    /// point nearest to the vehicle.
    ///
    /// ```
    /// use unitlap::PurePursuit;
    ///
    /// assert!(PurePursuit::new(4.0).is_ok());
    /// assert!(PurePursuit::new(-4.0).is_err());
    /// ```
    ///
    /// # Errors
    ///
    /// Returns an error if `lookahead` is not a finite number greater than zero.
    pub fn new(lookahead: f64) -> Result<Self, InvalidLookahead> {
        if lookahead.is_finite() && lookahead > 0.0 {
            Ok(Self { lookahead })
        } else {
            Err(InvalidLookahead { lookahead })
        }
    }
}

/// The lookahead given to [`PurePursuit::new`] is not a finite number greater
/// than zero.
#[derive(Clone, Copy, Debug)]
pub struct InvalidLookahead {
    /// The rejected lookahead in metres.
    pub lookahead: f64,
}

impl fmt::Display for InvalidLookahead {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "invalid lookahead of {} m: expected a finite number greater than 0",
            self.lookahead
        )
    }
}

impl Error for InvalidLookahead {}

impl Controller for PurePursuit {
    /// Curvature of the arc that leaves along the current heading and passes
    /// through the target.
    fn step(&mut self, observation: &Observation) -> Command {
        let pose = observation.pose;
        let (target_x, target_y) = observation.target(self.lookahead);
        let (dx, dy) = (target_x - pose.x, target_y - pose.y);
        let lateral = dy * pose.heading.cos() - dx * pose.heading.sin();
        Command {
            curvature: 2.0 * lateral / (dx * dx + dy * dy),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pure_pursuit_steers_along_the_arc_through_the_target() {
        let curvature_at = |y| {
            let observation = Observation {
                pose: Pose {
                    x: -10.0,
                    y,
                    heading: 0.0,
                },
                speed: 10.0,
            };
            let mut controller = PurePursuit::new(2.0).expect("valid lookahead");
            controller.step(&observation).curvature
        };
        for (y, expected) in [(0.0, 0.0), (-1.0, 0.4), (1.0, -0.4)] {
            assert!((curvature_at(y) - expected).abs() < 1e-9, "at y = {y}");
        }
    }
}
