//! One simulated drive on a track.
//!
//! The vehicle is a disk moving along circular arcs. A [`Controller`] chooses only
//! the path curvature and the speed stays constant. [`Track::drive`] uses the same
//! loop and also changes the speed. All lengths are in metres, times in seconds and
//! curvatures in 1/metres.

use std::collections::VecDeque;
use std::error::Error;
use std::fmt;

use crate::controller::{Command, Controller, Observation};
use crate::drive::{DriveCommand, Ramp};
use crate::track::{self, Passed, Pose, Progress, Track};

/// Speed of every run made through [`simulate`], and at the start of
/// [`Track::drive`] and [`Track::record_drive`], in m/s.
pub const REFERENCE_SPEED: f64 = 11.0;
/// Speed of the rival controller in the study, in m/s.
pub const RIVAL_SPEED: f64 = 9.5;
/// Speeds at which a drive can be replayed.
pub const SUPPORTED_SPEEDS: [f64; 2] = [REFERENCE_SPEED, RIVAL_SPEED];

pub const CONTROLS_PER_SECOND: usize = 100;
const TIMEOUT_SECONDS: usize = 15;
/// Control ticks in the longest run.
pub const MAX_CONTROLS: usize = TIMEOUT_SECONDS * CONTROLS_PER_SECOND;

/// Milliseconds between control ticks. Steering delays are multiples of it.
pub const CONTROL_PERIOD_MS: usize = 1000 / CONTROLS_PER_SECOND;
/// Longest supported steering delay in milliseconds.
pub const MAX_DELAY_MS: usize = 200;
/// Clearance and finish checks per control tick: one every millisecond.
pub const SAMPLES_PER_CONTROL: usize = 10;

/// How a run ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// The center of the disk reached the end of the course. On [`Track::Oval`] and
    /// [`Track::Chicane`] that takes a whole lap through every checkpoint.
    Finish,
    /// The disk crossed the road edge.
    Exit,
    /// Neither happened within 15 seconds.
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

/// The result of one run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Run {
    /// Steering delay in milliseconds.
    pub delay_ms: usize,
    /// How the run ended.
    pub outcome: Outcome,
    /// Simulated time in seconds at which the outcome was observed.
    pub seconds: f64,
    /// Smallest sampled distance in metres from the disk to the road edge.
    /// Negative once the disk has crossed it.
    pub min_clearance: f64,
}

/// Why a run has no result.
#[derive(Clone, Copy, Debug)]
pub enum RunError {
    /// The delay is not a multiple of [`CONTROL_PERIOD_MS`] from 0 to
    /// [`MAX_DELAY_MS`].
    UnsupportedDelay {
        /// The rejected delay in milliseconds.
        delay_ms: usize,
    },
    /// The controller requested a curvature that is not a finite number.
    InvalidCommand {
        /// The rejected curvature.
        curvature: f64,
        /// Simulated time of the request in seconds.
        seconds: f64,
    },
}

impl fmt::Display for RunError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnsupportedDelay { delay_ms } => write!(
                f,
                "unsupported steering delay of {delay_ms} ms: \
                 expected a multiple of {CONTROL_PERIOD_MS} from 0 to {MAX_DELAY_MS}"
            ),
            Self::InvalidCommand { curvature, seconds } => write!(
                f,
                "controller requested a curvature of {curvature} at {seconds:.2} s: \
                 expected a finite number"
            ),
        }
    }
}

impl Error for RunError {}

/// Drives the reference track, [`Track::LeftCorner`], once at 11 m/s. See
/// [`Track::simulate`] for the others.
///
/// The controller is asked for a [`Command`](crate::Command) every
/// [`CONTROL_PERIOD_MS`]. Each command takes effect `delay_ms` after it was
/// requested, immediately if that is 0, and the vehicle goes straight until the
/// first one does. `delay_ms` must be a multiple of [`CONTROL_PERIOD_MS`] from 0
/// to [`MAX_DELAY_MS`].
///
/// Leaving the road and running out of time are results, not errors.
///
/// ```
/// use unitlap::{Outcome, PurePursuit, simulate};
///
/// let run = simulate(&mut PurePursuit::new(2.0)?, 160)?;
/// assert_eq!(run.outcome, Outcome::Exit);
///
/// let run = simulate(&mut PurePursuit::new(4.0)?, 160)?;
/// assert_eq!(run.outcome, Outcome::Finish);
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
///
/// # Errors
///
/// Returns an error if the delay is not supported, without calling the
/// controller, or as soon as the controller requests a curvature that is not
/// finite.
pub fn simulate(
    controller: &mut (impl Controller + ?Sized),
    delay_ms: usize,
) -> Result<Run, RunError> {
    Track::LeftCorner.simulate(controller, delay_ms)
}

impl Track {
    /// Drives this track once at 11 m/s. Everything but the track is as in
    /// [`simulate`].
    ///
    /// ```
    /// use unitlap::{Outcome, PurePursuit, Track};
    ///
    /// let run = Track::SBend.simulate(&mut PurePursuit::new(4.0)?, 100)?;
    /// assert_eq!(run.outcome, Outcome::Finish);
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    ///
    /// # Errors
    ///
    /// Returns the same errors as [`simulate`].
    pub fn simulate(
        self,
        controller: &mut (impl Controller + ?Sized),
        delay_ms: usize,
    ) -> Result<Run, RunError> {
        drive(
            controller,
            self,
            REFERENCE_SPEED,
            delay_in_controls(delay_ms)?,
            SAMPLES_PER_CONTROL,
        )
    }
}

/// Converts a supported steering delay to control periods.
pub(crate) fn delay_in_controls(delay_ms: usize) -> Result<usize, RunError> {
    if delay_ms > MAX_DELAY_MS || !delay_ms.is_multiple_of(CONTROL_PERIOD_MS) {
        return Err(RunError::UnsupportedDelay { delay_ms });
    }
    Ok(delay_ms / CONTROL_PERIOD_MS)
}

/// Follows a drive as it happens. The unit type ignores it.
pub(crate) trait Observer {
    /// The state after `index` steps, beginning with the initial one.
    fn sample(&mut self, index: usize, pose: Pose, clearance: f64, speed: f64);
    /// The request made at a control tick and the curvature that applies from
    /// that tick to the next.
    fn control(&mut self, tick: usize, requested: DriveCommand, applied: f64);
    /// The state after `index` steps is the first one at or past a checkpoint.
    fn checkpoint(&mut self, index: usize);
}

impl Observer for () {
    fn sample(&mut self, _: usize, _: Pose, _: f64, _: f64) {}
    fn control(&mut self, _: usize, _: DriveCommand, _: f64) {}
    fn checkpoint(&mut self, _: usize) {}
}

/// Drives `track` once, applying each steering request `delay_controls`
/// control periods after it was made. The steering is straight until the first
/// request arrives. The numbers are not checked, so this stays inside the crate.
///
/// It stays a function of its own because the study took 1.7 times as long in a release
/// build when the compiler merged the loop into its caller.
#[inline(never)]
pub(crate) fn drive(
    controller: &mut (impl Controller + ?Sized),
    track: Track,
    speed: f64,
    delay_controls: usize,
    samples_per_control: usize,
) -> Result<Run, RunError> {
    drive_observed(
        |observation| Ok(controller.step(observation)),
        track,
        speed,
        delay_controls,
        samples_per_control,
        &mut (),
    )
}

/// Like [`drive`], but takes its requests from any source, which may fail, and
/// reports every state and control tick to `observer`.
pub(crate) fn drive_observed<E: From<RunError>>(
    mut request: impl FnMut(&Observation) -> Result<Command, E>,
    track: Track,
    speed: f64,
    delay_controls: usize,
    samples_per_control: usize,
    observer: &mut impl Observer,
) -> Result<Run, E> {
    run(
        |observation, seconds| {
            let curvature = request(observation)?.curvature;
            if !curvature.is_finite() {
                return Err(RunError::InvalidCommand { curvature, seconds }.into());
            }
            Ok(DriveCommand::new(curvature, 0.0))
        },
        track,
        speed,
        delay_controls,
        samples_per_control,
        observer,
    )
}

/// The one stepping loop, which begins at `speed`. `request` also gets the time in
/// seconds and has to fail for a request that is not finite.
pub(crate) fn run<E>(
    mut request: impl FnMut(&Observation, f64) -> Result<DriveCommand, E>,
    track: Track,
    mut speed: f64,
    delay_controls: usize,
    samples_per_control: usize,
    observer: &mut impl Observer,
) -> Result<Run, E> {
    let samples_per_second = CONTROLS_PER_SECOND * samples_per_control;

    let mut pose = track::START;
    let mut progress = Progress::new(track);
    let mut pending = VecDeque::from(vec![0.0; delay_controls]);
    let mut curvature = 0.0;
    let mut ramp = Ramp::new(speed, 0.0, samples_per_second);
    let mut min_clearance = track.clearance(pose.x, pose.y);
    observer.sample(0, pose, min_clearance, speed);

    let result = |outcome, seconds, min_clearance| {
        Ok(Run {
            delay_ms: delay_controls * CONTROL_PERIOD_MS,
            outcome,
            seconds,
            min_clearance,
        })
    };

    for sample in 0..TIMEOUT_SECONDS * samples_per_second {
        let sample_in_tick = sample % samples_per_control;
        if sample_in_tick == 0 {
            let seconds = sample as f64 / samples_per_second as f64;
            let requested = request(&track.observation(pose, speed), seconds)?;
            ramp = Ramp::new(speed, requested.acceleration, samples_per_second);
            speed = ramp.end();
            // The limit depends on the speed when the steering takes effect.
            pending.push_back(requested.curvature);
            let max_curvature = ramp.max_curvature();
            curvature = pending
                .pop_front()
                .unwrap_or_default()
                .clamp(-max_curvature, max_curvature);
            let tick = sample / samples_per_control;
            observer.control(tick, requested, curvature);
        }
        pose = pose.advance(ramp.distance(sample_in_tick), curvature);

        let seconds = (sample + 1) as f64 / samples_per_second as f64;
        let clearance = track.clearance(pose.x, pose.y);
        min_clearance = min_clearance.min(clearance);
        observer.sample(sample + 1, pose, clearance, ramp.speed(sample_in_tick + 1));
        if clearance < 0.0 {
            return result(Outcome::Exit, seconds, min_clearance);
        }
        match progress.advance(pose.x, pose.y) {
            Some(Passed::Checkpoint) => observer.checkpoint(sample + 1),
            Some(Passed::Finish) => return result(Outcome::Finish, seconds, min_clearance),
            None => {}
        }
    }
    result(Outcome::Timeout, TIMEOUT_SECONDS as f64, min_clearance)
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
    use crate::controller::PurePursuit;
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

    /// Always requests the same curvature and records its headings.
    struct Constant {
        curvature: f64,
        headings: Vec<f64>,
    }

    impl Controller for Constant {
        fn step(&mut self, observation: &Observation) -> Command {
            self.headings.push(observation.pose.heading);
            Command {
                curvature: self.curvature,
            }
        }
    }

    #[test]
    fn the_curvature_limit_follows_the_speed_in_both_directions() {
        // 10 m/s² at 10 m/s is a curvature of 0.1, and a tick covers 0.1 m.
        for (curvature, limited) in [(1.0, 0.1), (-1.0, -0.1)] {
            let mut controller = Constant {
                curvature,
                headings: Vec::new(),
            };
            drive(
                &mut controller,
                Track::LeftCorner,
                10.0,
                0,
                SAMPLES_PER_CONTROL,
            )
            .expect("valid commands");
            assert!(controller.headings.len() > 10);
            for pair in controller.headings.windows(2) {
                assert_close(pair[1] - pair[0], limited * 0.1);
            }
        }
    }

    #[test]
    fn a_slow_controller_times_out() {
        let mut controller = PurePursuit::new(2.0).expect("valid lookahead");
        let run = drive(
            &mut controller,
            Track::LeftCorner,
            1.0,
            0,
            SAMPLES_PER_CONTROL,
        )
        .expect("valid commands");
        assert_eq!(run.outcome, Outcome::Timeout);
        assert_close(run.seconds, 15.0);
    }

    #[test]
    fn a_late_first_request_leaves_the_road_at_the_end_of_the_approach() {
        let mut controller = PurePursuit::new(4.0).expect("valid lookahead");
        // No request arrives within ten seconds, so the disk drives straight
        // on until x² + 15² = (15 + 1.1)².
        let run = drive(
            &mut controller,
            Track::LeftCorner,
            10.0,
            1000,
            SAMPLES_PER_CONTROL,
        )
        .expect("valid commands");
        let expected = (25.0 + (16.1_f64.powi(2) - 15.0_f64.powi(2)).sqrt()) / 10.0;
        assert_eq!(run.delay_ms, 10_000);
        assert_eq!(run.outcome, Outcome::Exit);
        assert!(run.seconds >= expected && run.seconds < expected + 0.001);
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
    fn halving_the_sampling_interval_changes_no_outcome_on_any_track() {
        for &track in Track::ALL {
            for lookahead in [2.0, 4.0] {
                for delay in 0..=MAX_DELAY_MS / CONTROL_PERIOD_MS {
                    let [coarse, fine] = [1, 2].map(|factor| {
                        let mut controller = PurePursuit::new(lookahead).expect("valid lookahead");
                        let mut checkpoints = Checkpoints::default();
                        let run = drive_observed::<RunError>(
                            |observation| Ok(controller.step(observation)),
                            track,
                            REFERENCE_SPEED,
                            delay,
                            factor * SAMPLES_PER_CONTROL,
                            &mut checkpoints,
                        )
                        .expect("valid commands");
                        (run, checkpoints.0)
                    });
                    let ((coarse, checkpoints), (fine, fine_checkpoints)) = (coarse, fine);
                    let case = format!("{track}, {lookahead} m, {} ms", coarse.delay_ms);
                    assert_eq!(coarse.outcome, fine.outcome, "{case}");
                    assert!((coarse.seconds - fine.seconds).abs() < 0.001, "{case}");

                    // The finer check sees each checkpoint at the same sample or at
                    // the one halfway before it.
                    assert_eq!(checkpoints.len(), fine_checkpoints.len(), "{case}");
                    for (coarse, fine) in checkpoints.iter().zip(&fine_checkpoints) {
                        assert!((2 * coarse - 1..=2 * coarse).contains(fine), "{case}");
                    }
                }
            }
        }
    }
}
