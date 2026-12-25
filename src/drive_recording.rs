//! Drives at changing speed with their full history, recorded from a controller or
//! replayed from a log.

use crate::controller::Observation;
use crate::drive::{self, DriveCommand, DriveError};
use crate::log::{self, DriveReplayError};
use crate::recording::{Control, History, Sample};
use crate::sim::{Observer, Run};
use crate::track::{Pose, Track};

/// A drive at changing speed with every state and request.
///
/// Made by [`Track::record_drive`] and [`replay_drive`]. There is a state every
/// millisecond and a request every 10 ms:
///
/// | At `time_ms` | Values |
/// | --- | --- |
/// | every 1 ms | [`samples()`](Self::samples)`[time_ms]` and [`speeds()`](Self::speeds)`[time_ms]` |
/// | every 10 ms | [`controls()`](Self::controls)`[time_ms / 10]` and [`requested_accelerations()`](Self::requested_accelerations)`[time_ms / 10]` |
#[derive(Clone, Debug, PartialEq)]
pub struct DriveRecording {
    track: Track,
    run: Run,
    history: DriveHistory,
}

impl DriveRecording {
    /// The track that the drive took place on.
    pub fn track(&self) -> Track {
        self.track
    }

    /// The result. It equals what [`Track::drive`] returns for the same controller.
    pub fn run(&self) -> Run {
        self.run
    }

    /// Pose and clearance at every millisecond, from the start through the check that
    /// ended the drive. The index of a sample is its `time_ms`.
    pub fn samples(&self) -> &[Sample] {
        &self.history.common.samples
    }

    /// The actual speed in m/s at the moment of each of the [`samples`](Self::samples),
    /// so the last one is the speed at which the drive ended.
    ///
    /// Every value is from 0 to 20. At a control tick it is the speed that the
    /// controller saw. The request made there acts from that moment on, so the next
    /// value is the first that it can change.
    ///
    /// The change from one value to the next is what the vehicle really did. It is less
    /// than the request where a limit applies: at most 4 m/s² of acceleration and
    /// 8 m/s² of braking, and nothing beyond 0 or 20 m/s. The vehicle can reach these
    /// two speeds between two samples. Then it changes speed for only a part of that
    /// millisecond and stays at the limit from there on.
    ///
    /// ```
    /// use unitlap::{DriveCommand, Track};
    ///
    /// // Brakes with 7 m/s² from 11 m/s and stops after 1571.4 ms.
    /// let stop = Track::LeftCorner.record_drive(|_| DriveCommand::new(0.0, -7.0), 0)?;
    /// let acceleration = |ms: usize| (stop.speeds()[ms + 1] - stop.speeds()[ms]) / 0.001;
    /// assert!((acceleration(1570) + 7.0).abs() < 1e-9);
    /// assert!((acceleration(1571) + 3.0).abs() < 1e-9);
    /// assert_eq!(acceleration(1572), 0.0);
    /// // The request stays the same.
    /// assert_eq!(stop.requested_accelerations()[158], -7.0);
    /// # Ok::<(), unitlap::DriveError>(())
    /// ```
    pub fn speeds(&self) -> &[f64] {
        &self.history.speeds
    }

    /// The steering at every control tick, as in
    /// [`Recording::controls`](crate::Recording::controls): the curvature that the
    /// controller requested, and the one that the vehicle follows until the next tick.
    /// That is the request from one steering delay earlier within the limits of
    /// [`Track::drive`].
    pub fn controls(&self) -> &[Control] {
        &self.history.common.controls
    }

    /// The acceleration in m/s² that the controller requested at each of the
    /// [`controls`](Self::controls), before any limit.
    ///
    /// It acts at once and until the next tick or the end of the drive. For what the
    /// vehicle did, see [`speeds`](Self::speeds).
    pub fn requested_accelerations(&self) -> &[f64] {
        &self.history.requested_accelerations
    }

    /// When the drive passed each checkpoint of a circuit, as in
    /// [`Recording::checkpoint_times_ms`](crate::Recording::checkpoint_times_ms).
    pub fn checkpoint_times_ms(&self) -> &[usize] {
        &self.history.common.checkpoint_times_ms
    }

    /// Encodes the drive as a log for [`replay_drive`].
    ///
    /// The log holds the track, the steering delay and both parts of every request
    /// exactly as the controller made it. A replay computes everything else again. It is
    /// 16 bytes plus 16 per control tick, so at most 24,016 bytes:
    ///
    /// | Bytes | Content |
    /// | --- | --- |
    /// | 0..8 | `unitlap` and a zero byte |
    /// | 8..10 | Format version, 5 |
    /// | 10..12 | Track |
    /// | 12..14 | Steering delay in ms |
    /// | 14..16 | Number of requests |
    /// | 16.. | Requests, one per control tick: curvature in 1/m, then acceleration in m/s² |
    ///
    /// Integers are unsigned 16-bit and the other numbers are IEEE 754 doubles, all
    /// little-endian. The tracks are 1 for [`Track::LeftCorner`], 2 for
    /// [`Track::RightCorner`], 3 for [`Track::SBend`], 4 for [`Track::Oval`] and 5 for
    /// [`Track::Chicane`]. These numbers keep their meaning. The version also stands for
    /// the start, the timing and the vehicle model, with its limits.
    ///
    /// [`Recording::to_log`](crate::Recording::to_log) writes versions 1 to 4 and 6, which
    /// only [`replay`](crate::replay) reads. It does not read this one.
    pub fn to_log(&self) -> Vec<u8> {
        let steering = self.controls().iter().map(|control| control.requested);
        let requests = steering.zip(self.requested_accelerations());
        let requests =
            requests.map(|(curvature, &acceleration)| DriveCommand::new(curvature, acceleration));
        log::encode_drive(self.track, self.run.delay_ms, requests)
    }
}

impl Track {
    /// Drives this track like [`drive`](Self::drive) and keeps the history.
    ///
    /// The controller sees the same observations at the same ticks, and the result is
    /// the same.
    ///
    /// ```
    /// use unitlap::{Controller, DriveCommand, PurePursuit, Track, replay_drive};
    ///
    /// let mut steering = PurePursuit::new(4.0)?;
    /// let recording = Track::LeftCorner.record_drive(
    ///     |observation| {
    ///         // Slow down to 9 m/s for the turn and speed up after it.
    ///         let speed = if observation.pose.y < 15.0 { 9.0 } else { 15.0 };
    ///         let curvature = steering.step(observation).curvature;
    ///         DriveCommand::new(curvature, 5.0 * (speed - observation.speed))
    ///     },
    ///     100,
    /// )?;
    /// for (sample, speed) in recording.samples().iter().zip(recording.speeds()).step_by(500) {
    ///     println!("{} ms: {speed:.1} m/s, {:.2} m clear", sample.time_ms, sample.clearance);
    /// }
    ///
    /// // The same drive without the controller.
    /// assert_eq!(replay_drive(&recording.to_log())?, recording);
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    ///
    /// # Errors
    ///
    /// Returns the same errors as [`drive`](Self::drive), and no partial recording.
    pub fn record_drive(
        self,
        mut controller: impl FnMut(&Observation) -> DriveCommand,
        delay_ms: usize,
    ) -> Result<DriveRecording, DriveError> {
        capture(|observation| Ok(controller(observation)), self, delay_ms)
    }
}

/// Drives again from a log made by [`DriveRecording::to_log`].
///
/// This repeats the simulation with the logged requests in place of a controller. What
/// [`replay`](crate::replay) says about exactness and checks also applies here: with the
/// same build on the same target the new recording equals the original exactly and has the
/// same log. Another compiler or target may round differently. There is no checksum.
///
/// See [`Track::record_drive`] for an example.
///
/// # Errors
///
/// Returns an error if the bytes are not a complete log in version 5, if the track, the
/// delay or either part of a request is not valid, or if the number of requests is not
/// exactly what the drive uses. Everything but that last point is checked before anything
/// is allocated or simulated, so a request that is not finite is reported even if the
/// drive would end before it.
pub fn replay_drive(log: &[u8]) -> Result<DriveRecording, DriveReplayError> {
    let log = log::decode_drive(log)?;
    drive::check(log.delay_ms, log.requests())?;
    let mut requests = log.requests();
    let recording = capture(
        |_| requests.next().ok_or(DriveReplayError::MissingRequests),
        log.track,
        log.delay_ms,
    )?;
    match requests.count() {
        0 => Ok(recording),
        count => Err(DriveReplayError::UnusedRequests { count }),
    }
}

fn capture<E: From<DriveError>>(
    request: impl FnMut(&Observation) -> Result<DriveCommand, E>,
    track: Track,
    delay_ms: usize,
) -> Result<DriveRecording, E> {
    let mut history = DriveHistory::default();
    let run = drive::drive_observed(request, track, delay_ms, &mut history)?;
    Ok(DriveRecording {
        track,
        run,
        history,
    })
}

#[derive(Clone, Debug, Default, PartialEq)]
struct DriveHistory {
    common: History,
    speeds: Vec<f64>,
    requested_accelerations: Vec<f64>,
}

impl Observer for DriveHistory {
    fn sample(&mut self, index: usize, pose: Pose, clearance: f64, speed: f64) {
        self.common.sample(index, pose, clearance, speed);
        self.speeds.push(speed);
    }

    fn control(&mut self, tick: usize, requested: DriveCommand, applied: f64) {
        self.common.control(tick, requested, applied);
        self.requested_accelerations.push(requested.acceleration);
    }

    fn checkpoint(&mut self, index: usize) {
        self.common.checkpoint(index);
    }
}
