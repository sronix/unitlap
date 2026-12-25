//! Drives in which the controller also chooses the acceleration.
//!
//! Constant-speed drives use the same vehicle with an acceleration of 0.

use std::error::Error;
use std::fmt;

use crate::controller::Observation;
use crate::sim::{
    self, CONTROLS_PER_SECOND, Observer, REFERENCE_SPEED, Run, RunError, SAMPLES_PER_CONTROL,
};
use crate::track::Track;

// The limits of the vehicle. The table at `Track::drive` lists them for users.

/// Highest speed in m/s. The lowest is 0.
const MAX_SPEED: f64 = 20.0;
/// Highest acceleration in m/s².
const MAX_ACCELERATION: f64 = 4.0;
/// Hardest braking in m/s².
const MAX_BRAKING: f64 = 8.0;
/// Highest curvature at any speed in 1/m, a radius of 4 m.
const MAX_CURVATURE: f64 = 0.25;
/// Highest curvature times speed squared in m/s².
const MAX_LATERAL_ACCELERATION: f64 = 10.0;

/// What a controller asks for at one tick of [`Track::drive`] or
/// [`Track::record_drive`].
///
/// ```
/// use unitlap::DriveCommand;
///
/// // Brake with 3 m/s² in a left turn with a radius of 20 m.
/// let command = DriveCommand::new(0.05, -3.0);
/// assert_eq!((command.curvature, command.acceleration), (0.05, -3.0));
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct DriveCommand {
    /// Path curvature in 1/m, positive to the left. It takes effect after the
    /// steering delay.
    pub curvature: f64,
    /// Change of speed in m/s², negative to brake. It takes effect immediately.
    pub acceleration: f64,
}

impl DriveCommand {
    /// A request for a curvature in 1/m and an acceleration in m/s².
    ///
    /// Any values are accepted here. [`Track::drive`] limits finite ones and returns
    /// an error for the others.
    pub fn new(curvature: f64, acceleration: f64) -> Self {
        Self {
            curvature,
            acceleration,
        }
    }
}

/// Why [`Track::drive`] or [`Track::record_drive`] has no result.
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub enum DriveError {
    /// The delay is not a multiple of [`CONTROL_PERIOD_MS`](crate::CONTROL_PERIOD_MS)
    /// from 0 to [`MAX_DELAY_MS`](crate::MAX_DELAY_MS).
    UnsupportedDelay {
        /// The rejected delay in milliseconds.
        delay_ms: usize,
    },
    /// The controller requested a curvature that is not a finite number.
    InvalidCurvature {
        /// The rejected curvature.
        curvature: f64,
        /// Simulated time of the request in seconds.
        seconds: f64,
    },
    /// The controller requested an acceleration that is not a finite number.
    InvalidAcceleration {
        /// The rejected acceleration.
        acceleration: f64,
        /// Simulated time of the request in seconds.
        seconds: f64,
    },
}

impl fmt::Display for DriveError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (request, value, seconds) = match self {
            Self::UnsupportedDelay { delay_ms } => {
                return RunError::UnsupportedDelay {
                    delay_ms: *delay_ms,
                }
                .fmt(f);
            }
            Self::InvalidCurvature { curvature, seconds } => ("a curvature", curvature, seconds),
            Self::InvalidAcceleration {
                acceleration,
                seconds,
            } => ("an acceleration", acceleration, seconds),
        };
        write!(
            f,
            "controller requested {request} of {value} at {seconds:.2} s: \
             expected a finite number"
        )
    }
}

impl Error for DriveError {}

impl Track {
    /// Drives this track once with a controller that chooses steering and
    /// acceleration.
    ///
    /// The start, the clock, the steering delay and the outcomes are those of
    /// [`simulate`](Self::simulate), but 11 m/s is only the speed at the start. The
    /// controller is called every [`CONTROL_PERIOD_MS`](crate::CONTROL_PERIOD_MS), also
    /// at a standstill, and sees the current speed in [`Observation::speed`]. A closure
    /// can keep state between calls.
    ///
    /// Finite requests are limited, not rejected. These are the limits:
    ///
    /// | Quantity | Limit |
    /// | --- | --- |
    /// | Speed | 0 to 20 m/s, so there is no reverse |
    /// | Acceleration | 4 m/s² |
    /// | Braking | 8 m/s² |
    /// | Curvature | 0.25 1/m to either side, a radius of 4 m |
    /// | Lateral acceleration, curvature times speed squared | 10 m/s² to either side |
    ///
    /// - **Acceleration** applies at once and until the next tick. The speed changes
    ///   evenly until it reaches 0 or 20 m/s and then stays there. The vehicle can
    ///   move off again from a standstill and brake again from 20 m/s.
    /// - **Curvature** waits for the steering delay, and the vehicle goes straight
    ///   until the first request arrives. A request is limited when it takes effect,
    ///   by the highest speed of that tick, and then applies for the whole tick.
    /// - **Together** the limits on acceleration and curvature are independent. There is
    ///   no tire model in which they share the grip. The speed still matters: above
    ///   about 6.3 m/s, the faster the vehicle, the less it can turn.
    ///
    /// A vehicle that stands still does not turn either. If it never finishes, the
    /// drive times out after 15 s.
    ///
    /// ```
    /// use unitlap::{Controller, DriveCommand, Outcome, PurePursuit, Track};
    ///
    /// let mut steering = PurePursuit::new(4.0)?;
    /// let mut top_speed = 0.0_f64;
    /// let run = Track::LeftCorner.drive(
    ///     |observation| {
    ///         top_speed = top_speed.max(observation.speed);
    ///         // Slow down to 9 m/s for the turn and speed up after it.
    ///         let speed = if observation.pose.y < 15.0 { 9.0 } else { 15.0 };
    ///         let curvature = steering.step(observation).curvature;
    ///         DriveCommand::new(curvature, 5.0 * (speed - observation.speed))
    ///     },
    ///     100,
    /// )?;
    /// assert_eq!(run.outcome, Outcome::Finish);
    /// assert!(top_speed > 14.0);
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    ///
    /// The result is a [`Run`] and nothing else. [`record_drive`](Self::record_drive)
    /// also keeps the history, and [`compare_drives`](Self::compare_drives) drives two
    /// such controllers at every delay.
    ///
    /// # Errors
    ///
    /// Returns an error if the delay is not supported, without calling the
    /// controller, or as soon as either part of a request is not finite, even if the
    /// steering would never take effect. If both are not finite, the error names the
    /// curvature.
    pub fn drive(
        self,
        mut controller: impl FnMut(&Observation) -> DriveCommand,
        delay_ms: usize,
    ) -> Result<Run, DriveError> {
        drive_observed(
            |observation| Ok(controller(observation)),
            self,
            delay_ms,
            &mut (),
        )
    }
}

/// Drives like [`Track::drive`], but takes its requests from any source, which may
/// fail, and reports every state and control tick to `observer`.
pub(crate) fn drive_observed<E: From<DriveError>>(
    mut request: impl FnMut(&Observation) -> Result<DriveCommand, E>,
    track: Track,
    delay_ms: usize,
    observer: &mut impl Observer,
) -> Result<Run, E> {
    let delay_controls = delay_in_controls(delay_ms)?;
    sim::run(
        |observation, seconds| Ok(finite(request(observation)?, seconds)?),
        track,
        REFERENCE_SPEED,
        delay_controls,
        SAMPLES_PER_CONTROL,
        observer,
    )
}

/// Makes the checks of [`Track::drive`] on requests that are all known already.
pub(crate) fn check(
    delay_ms: usize,
    requests: impl Iterator<Item = DriveCommand>,
) -> Result<(), DriveError> {
    delay_in_controls(delay_ms)?;
    for (tick, request) in requests.enumerate() {
        finite(request, tick as f64 / CONTROLS_PER_SECOND as f64)?;
    }
    Ok(())
}

fn delay_in_controls(delay_ms: usize) -> Result<usize, DriveError> {
    sim::delay_in_controls(delay_ms).map_err(|_| DriveError::UnsupportedDelay { delay_ms })
}

/// Passes on a request made at `seconds` if both of its parts are finite.
fn finite(command: DriveCommand, seconds: f64) -> Result<DriveCommand, DriveError> {
    let DriveCommand {
        curvature,
        acceleration,
    } = command;
    if !curvature.is_finite() {
        Err(DriveError::InvalidCurvature { curvature, seconds })
    } else if !acceleration.is_finite() {
        Err(DriveError::InvalidAcceleration {
            acceleration,
            seconds,
        })
    } else {
        Ok(command)
    }
}

/// The speed during one control tick: it changes evenly until it reaches a limit and
/// stays there.
///
/// Every value is worked out from the start of the tick, so nothing adds up from one
/// position check to the next.
///
/// The stepping loop is generic and compiled in the crate that calls it. `#[inline]` on
/// everything that a tick at constant speed needs, [`limited`] included, lets the
/// compiler see there that the speed does not change.
pub(crate) struct Ramp {
    start: f64,
    end: f64,
    acceleration: f64,
    samples_per_second: f64,
    /// The distance between any two position checks if the speed stays the same.
    steady_step: Option<f64>,
}

impl Ramp {
    /// Begins a tick at the speed `start` with a finite request.
    #[inline]
    pub fn new(start: f64, acceleration: f64, samples_per_second: usize) -> Self {
        let acceleration = acceleration.clamp(-MAX_BRAKING, MAX_ACCELERATION);
        let end = if acceleration == 0.0 {
            start
        } else {
            limited(start + acceleration * (1.0 / CONTROLS_PER_SECOND as f64))
        };
        let samples_per_second = samples_per_second as f64;
        let is_steady = acceleration == 0.0 || start == end;
        Self {
            start,
            end,
            acceleration,
            samples_per_second,
            steady_step: is_steady.then_some(start / samples_per_second),
        }
    }

    /// The speed at the end of the tick.
    #[inline]
    pub fn end(&self) -> f64 {
        self.end
    }

    /// The speed at the position check `sample` of the tick. Check 0 is its start.
    #[inline]
    pub fn speed(&self, sample: usize) -> f64 {
        if self.steady_step.is_some() {
            self.start
        } else {
            limited(self.unlimited(sample as f64 / self.samples_per_second))
        }
    }

    /// The highest curvature that stays within the limits for the whole tick.
    #[inline]
    pub fn max_curvature(&self) -> f64 {
        let highest = self.start.max(self.end);
        MAX_CURVATURE.min(MAX_LATERAL_ACCELERATION / highest.powi(2))
    }

    /// The distance covered between the position checks `sample` and `sample + 1` of
    /// the tick.
    #[inline]
    pub fn distance(&self, sample: usize) -> f64 {
        self.steady_step
            .unwrap_or_else(|| self.changing_step(sample))
    }

    /// The same for a tick in which the speed changes.
    fn changing_step(&self, sample: usize) -> f64 {
        let samples_per_second = self.samples_per_second;
        let unlimited = |sample| self.unlimited(sample as f64 / samples_per_second);
        let from = limited(unlimited(sample));
        let end = unlimited(sample + 1);
        let to = limited(end);
        if from == to {
            return to / samples_per_second;
        }
        let average = (from + to) / 2.0;
        if to == end {
            return average / samples_per_second;
        }
        // The speed reaches a limit on the way. The acceleration cannot be 0 here.
        let changing = (to - from) / self.acceleration;
        average * changing + to * (1.0 / samples_per_second - changing)
    }

    /// The speed `seconds` into the tick if there were no lowest or highest speed.
    fn unlimited(&self, seconds: f64) -> f64 {
        self.start + self.acceleration * seconds
    }
}

#[inline]
fn limited(speed: f64) -> f64 {
    speed.clamp(0.0, MAX_SPEED)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::controller::{Controller, PurePursuit};
    use crate::sim::{MAX_DELAY_MS, Outcome};
    use crate::track::Pose;

    /// The strategies of `examples/pace.rs`, which uses this crate by its name.
    #[expect(dead_code, reason = "only the strategies are used here")]
    mod pace {
        extern crate self as unitlap;
        include!("../examples/pace.rs");

        pub fn strategies() -> [(&'static str, Pace); 3] {
            STRATEGIES
        }
    }

    /// Keeps the indices of the samples at which checkpoints were passed.
    #[derive(Default)]
    struct Checkpoints(Vec<usize>);

    impl Observer for Checkpoints {
        fn sample(&mut self, _: usize, _: Pose, _: f64, _: f64) {}
        fn control(&mut self, _: usize, _: DriveCommand, _: f64) {}
        fn checkpoint(&mut self, index: usize) {
            self.0.push(index);
        }
    }

    #[test]
    fn halving_the_sampling_interval_changes_no_paced_outcome() {
        let mut outcomes = Vec::new();
        let towards_12: fn(&Observation) -> f64 = |observation| 4.0 * (12.0 - observation.speed);
        let stop = [("stop", towards_12)];
        for (name, pace) in pace::strategies().into_iter().chain(stop) {
            for &track in Track::ALL {
                for delay in 0..=MAX_DELAY_MS / sim::CONTROL_PERIOD_MS {
                    let [(coarse, checkpoints), (fine, fine_checkpoints)] = [1, 2].map(|factor| {
                        let mut steering = PurePursuit::new(4.0).expect("valid lookahead");
                        let mut checkpoints = Checkpoints::default();
                        let run = sim::run(
                            |observation, seconds| {
                                let curvature = steering.step(observation).curvature;
                                // Comes to a stop between two checks and waits.
                                let stops = name == "stop" && (1.0..2.7).contains(&seconds);
                                let acceleration = if stops { -7.3 } else { pace(observation) };
                                finite(DriveCommand::new(curvature, acceleration), seconds)
                            },
                            track,
                            REFERENCE_SPEED,
                            delay,
                            factor * SAMPLES_PER_CONTROL,
                            &mut checkpoints,
                        )
                        .expect("valid commands");
                        (run, checkpoints.0)
                    });
                    outcomes.push(coarse.outcome);
                    let case = format!("{name} on {track} at {} ms", coarse.delay_ms);
                    assert_eq!(coarse.outcome, fine.outcome, "{case}");
                    // A finer check sees the same at the same time or half a
                    // millisecond earlier.
                    let earlier = coarse.seconds - fine.seconds;
                    assert!((-1e-9..0.0005 + 1e-9).contains(&earlier), "{case}");
                    assert_eq!(checkpoints.len(), fine_checkpoints.len(), "{case}");
                    for (coarse, fine) in checkpoints.iter().zip(&fine_checkpoints) {
                        assert!((2 * coarse - 1..=2 * coarse).contains(fine), "{case}");
                    }
                    let is_circuit = matches!(track, Track::Oval | Track::Chicane);
                    if is_circuit && coarse.outcome == Outcome::Finish {
                        assert_eq!(checkpoints.len(), 3, "{case}");
                    }
                }
            }
        }
        for outcome in [Outcome::Finish, Outcome::Exit] {
            assert!(outcomes.contains(&outcome), "no {outcome}");
        }
    }
}
