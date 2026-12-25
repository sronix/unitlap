//! What a steering strategy sees and returns, and the reference strategy.

use std::error::Error;
use std::fmt;

use crate::track::{Pose, Track};

/// A steering strategy.
///
/// The simulation calls [`step`](Self::step) once per control tick, every
/// [`CONTROL_PERIOD_MS`](crate::CONTROL_PERIOD_MS), beginning at the start of
/// the run. A controller may keep state between calls. Use a fresh one for each
/// run unless it should remember the previous run.
///
/// ```
/// use std::f64::consts::TAU;
///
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
///         // The heading keeps counting past half a turn and atan2 does not.
///         let error = error - TAU * (error / TAU).round();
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
///
/// The simulation makes these. To call a controller by hand, use [`new`](Self::new)
/// for the reference track or [`Track::observation`] for any track:
///
/// ```
/// use unitlap::{Controller, Observation, Pose, PurePursuit, Track};
///
/// let pose = Pose { x: 0.0, y: 0.0, heading: 0.0 };
/// let mut controller = PurePursuit::new(4.0)?;
///
/// // This was `Observation { pose, speed: 11.0 }` before there were several tracks.
/// let left = controller.step(&Observation::new(pose, 11.0));
/// assert!(left.curvature > 0.0);
///
/// let right = controller.step(&Track::RightCorner.observation(pose, 11.0));
/// assert!(right.curvature < 0.0);
/// # Ok::<(), unitlap::InvalidLookahead>(())
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Observation {
    /// Current position and heading.
    pub pose: Pose,
    /// Current speed in m/s. It changes only in [`Track::drive`],
    /// [`Track::record_drive`] and [`Track::compare_drives`] and is constant in every
    /// other run.
    pub speed: f64,
    /// The track that [`target`](Self::target) follows.
    track: Track,
}

impl Observation {
    /// An observation on [`Track::LeftCorner`], the reference track.
    pub fn new(pose: Pose, speed: f64) -> Self {
        Track::LeftCorner.observation(pose, speed)
    }

    /// The `(x, y)` centerline point `lookahead` metres past the one nearest to
    /// the vehicle, on the track of this observation.
    ///
    /// Zero gives the nearest point itself and negative values give points
    /// behind it. If several points are equally near, the one that comes first
    /// along the course from the start counts.
    ///
    /// On the open tracks the straights continue without end in both directions.
    /// [`Track::Oval`] and [`Track::Chicane`] are closed, so there the distance goes on
    /// around the lap, any number of times and in either direction.
    pub fn target(&self, lookahead: f64) -> (f64, f64) {
        self.track.target(self.pose.x, self.pose.y, lookahead)
    }
}

impl Track {
    /// What a controller on this track sees at `pose` and `speed` in m/s.
    pub fn observation(self, pose: Pose, speed: f64) -> Observation {
        Observation {
            pose,
            speed,
            track: self,
        }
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
    ///
    /// [`Track::drive`] takes a [`DriveCommand`](crate::DriveCommand) instead. Passed on
    /// in one, this curvature also gets the limit of 0.25 1/m, and a value that is not
    /// finite ends the drive with
    /// [`DriveError::InvalidCurvature`](crate::DriveError::InvalidCurvature).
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
    /// On a closed circuit a lookahead of whole laps leads back to that nearest point,
    /// where the vehicle itself may be. If the target coincides exactly with the
    /// vehicle, no arc leads there and the curvature is not a number. That ends the run
    /// with [`RunError::InvalidCommand`](crate::RunError::InvalidCommand), or with
    /// [`DriveError::InvalidCurvature`](crate::DriveError::InvalidCurvature) if it is
    /// passed on in [`Track::drive`]. A lookahead of one lap, on [`Track::Oval`]
    /// `40.0 + 30.0 * PI`, does that at the start. A multiple of it can be rounded, so that the target is a tiny
    /// distance away instead. The controller then steers by the direction of that
    /// rounding error, and the run can have any outcome.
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
            let pose = Pose {
                x: -10.0,
                y,
                heading: 0.0,
            };
            let observation = Observation::new(pose, 10.0);
            let mut controller = PurePursuit::new(2.0).expect("valid lookahead");
            controller.step(&observation).curvature
        };
        for (y, expected) in [(0.0, 0.0), (-1.0, 0.4), (1.0, -0.4)] {
            assert!((curvature_at(y) - expected).abs() < 1e-9, "at y = {y}");
        }
    }
}
