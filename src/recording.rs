//! Drives at constant speed with their full history, recorded from a controller or
//! replayed from a log.

use crate::controller::{Command, Controller, Observation};
use crate::drive::DriveCommand;
use crate::log::{self, ReplayError};
use crate::sim::{self, CONTROL_PERIOD_MS, Observer, Run, RunError, SAMPLES_PER_CONTROL};
use crate::track::{Pose, Track};

/// The vehicle at one position check.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    /// Simulated time in milliseconds since the start.
    pub time_ms: usize,
    /// Position and heading.
    pub pose: Pose,
    /// Distance in metres from the disk to the road edge at this moment.
    /// Negative once the disk has crossed it.
    pub clearance: f64,
}

/// The steering at one control tick.
///
/// The request is based on the state at the same `time_ms`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Control {
    /// Simulated time in milliseconds since the start.
    pub time_ms: usize,
    /// Curvature in 1/m that was requested, before the limit.
    pub requested: f64,
    /// Curvature in 1/m that the vehicle follows from this tick to the next.
    /// It is the limited request from one steering delay earlier, or 0 if there
    /// was none yet.
    pub applied: f64,
}

/// A drive with every state and steering value.
///
/// Made by [`record`], [`Track::record`] and [`replay`]. The speed is constant. For
/// drives that change it there is [`DriveRecording`](crate::DriveRecording).
#[derive(Clone, Debug, PartialEq)]
pub struct Recording {
    track: Track,
    run: Run,
    speed: f64,
    samples: Vec<Sample>,
    controls: Vec<Control>,
    checkpoint_times_ms: Vec<usize>,
}

impl Recording {
    /// The track that the drive took place on.
    pub fn track(&self) -> Track {
        self.track
    }

    /// The result at the recorded [`speed`](Self::speed). At 11 m/s it equals
    /// what [`Track::simulate`] returns for the same track.
    pub fn run(&self) -> Run {
        self.run
    }

    /// Constant speed in m/s: 11, or 9.5 when replaying a log at the speed of
    /// the study's rival.
    pub fn speed(&self) -> f64 {
        self.speed
    }

    /// The state at every millisecond, from the start through the check that
    /// ended the run. The index of a sample is its `time_ms`.
    pub fn samples(&self) -> &[Sample] {
        &self.samples
    }

    /// The steering at every control tick, one per
    /// [`CONTROL_PERIOD_MS`]. It includes requests that were still waiting when
    /// the run ended, and there is no tick at the moment it ended.
    pub fn controls(&self) -> &[Control] {
        &self.controls
    }

    /// When the drive passed each checkpoint of [`Track::Oval`] or
    /// [`Track::Chicane`], in milliseconds since the start and in the order of the lap.
    ///
    /// Each is the time of the first sample at or past the checkpoint. There are three
    /// after a full lap, and only those that were reached if the drive ended early.
    /// The finish is not among them, because its time is [`Run::seconds`]. The other
    /// tracks have no checkpoints, so there the slice is empty.
    ///
    /// ```
    /// use unitlap::{Outcome, PurePursuit, Track};
    ///
    /// let lap = Track::Oval.record(&mut PurePursuit::new(4.0)?, 100)?;
    /// assert_eq!(lap.run().outcome, Outcome::Finish);
    /// for &time_ms in lap.checkpoint_times_ms() {
    ///     println!("{time_ms} ms at {:?}", lap.samples()[time_ms].pose);
    /// }
    /// assert_eq!(lap.checkpoint_times_ms().len(), 3);
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    pub fn checkpoint_times_ms(&self) -> &[usize] {
        &self.checkpoint_times_ms
    }

    /// Encodes the drive as a log for [`replay`].
    ///
    /// The log holds the speed, the steering delay and every request exactly as
    /// the controller made it. It leaves out the samples, the applied curvatures,
    /// the checkpoint times and the result, because a replay computes them again.
    /// It is 22 bytes plus 8 per control tick, so at most 12,022 bytes:
    ///
    /// | Bytes | Content |
    /// | --- | --- |
    /// | 0..8 | `unitlap` and a zero byte |
    /// | 8..10 | Format version, which names the track |
    /// | 10..12 | Steering delay in ms |
    /// | 12..20 | Speed in m/s, 11 or 9.5 |
    /// | 20..22 | Number of requests |
    /// | 22.. | Requested curvatures in 1/m, one per control tick |
    ///
    /// Integers are unsigned 16-bit and the other numbers are IEEE 754 doubles,
    /// all little-endian. The version also stands for everything that the log
    /// does not store: the track, the start, the timing and the vehicle model. The
    /// layout is the same in all of these versions, and the numbers keep their meaning:
    ///
    /// | Version | Track |
    /// | --- | --- |
    /// | 1 | [`Track::LeftCorner`] |
    /// | 2 | [`Track::RightCorner`] |
    /// | 3 | [`Track::SBend`] |
    /// | 4 | [`Track::Oval`] |
    /// | 6 | [`Track::Chicane`] |
    ///
    /// Version 5 is another layout, for
    /// [drives at changing speed](crate::DriveRecording::to_log).
    pub fn to_log(&self) -> Vec<u8> {
        let requests = self.controls.iter().map(|control| control.requested);
        log::encode(self.track, self.speed, self.run.delay_ms, requests)
    }
}

/// Drives the reference track like [`simulate`](crate::simulate) and keeps the
/// history. See [`Track::record`] for the other tracks.
///
/// The controller sees the same observations at the same ticks, and the result
/// and the errors are the same.
///
/// ```
/// use unitlap::{Outcome, PurePursuit, record};
///
/// let recording = record(&mut PurePursuit::new(2.0)?, 160)?;
/// assert_eq!(recording.run().outcome, Outcome::Exit);
///
/// let last = recording.samples().last().expect("a run has samples");
/// assert_eq!(last.time_ms, 4329);
/// assert!(last.clearance < 0.0);
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
///
/// # Errors
///
/// Returns the same errors as [`simulate`](crate::simulate), and no partial
/// recording.
pub fn record(
    controller: &mut (impl Controller + ?Sized),
    delay_ms: usize,
) -> Result<Recording, RunError> {
    Track::LeftCorner.record(controller, delay_ms)
}

impl Track {
    /// Drives this track like [`simulate`](Self::simulate) and keeps the history.
    ///
    /// ```
    /// use unitlap::{PurePursuit, Track, replay};
    ///
    /// let recording = Track::SBend.record(&mut PurePursuit::new(2.0)?, 160)?;
    /// // The log says which track it belongs to.
    /// assert_eq!(replay(&recording.to_log())?.track(), Track::SBend);
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    ///
    /// # Errors
    ///
    /// Returns the same errors as [`simulate`](Self::simulate), and no partial
    /// recording.
    pub fn record(
        self,
        controller: &mut (impl Controller + ?Sized),
        delay_ms: usize,
    ) -> Result<Recording, RunError> {
        record_at(controller, self, sim::REFERENCE_SPEED, delay_ms)
    }
}

/// Drives the recorded track again from a log made by [`Recording::to_log`].
///
/// This repeats the simulation with the logged requests in place of a
/// controller. With the same build of this crate on the same target, the new
/// recording equals the original exactly. Another compiler, target or version of
/// the standard library may round trigonometric functions differently. That can
/// change the last digits or the time at which the run ends, and then the number
/// of requests may no longer match and the log is rejected.
///
/// The checks cover the structure, the settings, and that the requests are finite
/// and exactly as many as the drive uses. There is no checksum, so a log with
/// changed values that passes these checks describes a different drive.
///
/// ```
/// use unitlap::{PurePursuit, record, replay};
///
/// let recording = record(&mut PurePursuit::new(2.0)?, 160)?;
/// let log = recording.to_log();
/// assert_eq!(replay(&log)?, recording);
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
///
/// # Errors
///
/// Returns an error if the bytes are not a complete log in a supported
/// version, if the settings or a request are not valid, or if the number of
/// requests is not exactly what the drive uses. The size is checked before
/// anything is allocated or simulated.
pub fn replay(log: &[u8]) -> Result<Recording, ReplayError> {
    let log = log::decode(log)?;
    let mut requests = log.requests();
    let recording = capture(
        |_| {
            let command = requests.next().map(|curvature| Command { curvature });
            command.ok_or(ReplayError::MissingRequests)
        },
        log.track,
        log.speed,
        log.delay_ms,
    )?;
    match requests.count() {
        0 => Ok(recording),
        count => Err(ReplayError::UnusedRequests { count }),
    }
}

fn record_at(
    controller: &mut (impl Controller + ?Sized),
    track: Track,
    speed: f64,
    delay_ms: usize,
) -> Result<Recording, RunError> {
    capture(
        |observation| Ok(controller.step(observation)),
        track,
        speed,
        delay_ms,
    )
}

fn capture<E: From<RunError>>(
    request: impl FnMut(&Observation) -> Result<Command, E>,
    track: Track,
    speed: f64,
    delay_ms: usize,
) -> Result<Recording, E> {
    let delay_controls = sim::delay_in_controls(delay_ms)?;
    let mut history = History::default();
    let run = sim::drive_observed(
        request,
        track,
        speed,
        delay_controls,
        SAMPLES_PER_CONTROL,
        &mut history,
    )?;
    Ok(Recording {
        track,
        run,
        speed,
        samples: history.samples,
        controls: history.controls,
        checkpoint_times_ms: history.checkpoint_times_ms,
    })
}

/// Keeps what recordings at constant and at changing speed have in common.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct History {
    pub samples: Vec<Sample>,
    pub controls: Vec<Control>,
    pub checkpoint_times_ms: Vec<usize>,
}

// Sample indices are used as milliseconds.
const _: () = assert!(SAMPLES_PER_CONTROL == CONTROL_PERIOD_MS);

impl Observer for History {
    fn sample(&mut self, index: usize, pose: Pose, clearance: f64, _: f64) {
        self.samples.push(Sample {
            time_ms: index,
            pose,
            clearance,
        });
    }

    fn control(&mut self, tick: usize, requested: DriveCommand, applied: f64) {
        self.controls.push(Control {
            time_ms: tick * CONTROL_PERIOD_MS,
            requested: requested.curvature,
            applied,
        });
    }

    fn checkpoint(&mut self, index: usize) {
        self.checkpoint_times_ms.push(index);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::controller::PurePursuit;
    use crate::sim::Outcome;
    use crate::study::Study;

    #[test]
    fn all_63_study_runs_replay_exactly() {
        let mut replayed = 0;
        for sweep in Study::run().sweeps() {
            let driver = &sweep.driver;
            for run in &sweep.runs {
                let case = format!("{} at {} ms", driver.name, run.delay_ms);
                let mut controller = PurePursuit::new(driver.lookahead).expect("valid lookahead");
                let recording = record_at(
                    &mut controller,
                    Track::LeftCorner,
                    driver.speed,
                    run.delay_ms,
                )
                .expect("valid run");
                assert_eq!(recording.run(), *run, "{case}");
                assert_eq!(recording.speed(), driver.speed, "{case}");
                let min_clearance = recording
                    .samples()
                    .iter()
                    .map(|sample| sample.clearance)
                    .fold(f64::INFINITY, f64::min);
                assert_eq!(min_clearance, run.min_clearance, "{case}");

                let log = recording.to_log();
                let replay = replay(&log).expect("valid log");
                assert!(replay == recording, "{case}");
                assert_eq!(replay.to_log(), log, "{case}");
                replayed += 1;
            }
        }
        assert_eq!(replayed, 63);
    }

    /// The longest possible run. No supported speed is slow enough for it on this
    /// track, so its log is refused.
    #[test]
    fn a_timeout_is_recorded_to_the_last_check() {
        let mut controller = PurePursuit::new(2.0).expect("valid lookahead");
        let recording = record_at(&mut controller, Track::LeftCorner, 1.0, 0).expect("valid run");
        assert_eq!(recording.run().outcome, Outcome::Timeout);
        assert_eq!(recording.samples().len(), 15_001);
        assert_eq!(recording.samples()[15_000].time_ms, 15_000);
        assert_eq!(recording.controls().len(), 1500);
        assert_eq!(recording.controls()[1499].time_ms, 14_990);

        let log = recording.to_log();
        assert_eq!(log.len(), 12_022);
        assert!(matches!(
            replay(&log),
            Err(ReplayError::UnsupportedSpeed { speed: 1.0 })
        ));
    }
}
