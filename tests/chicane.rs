//! Drives, records and replays laps of the chicane circuit as another crate would.

use std::f64::consts::PI;

use unitlap::{
    Command, Controller, DriveCommand, Observation, Outcome, Pose, PurePursuit, Recording,
    ReplayError, RunError, Sample, Track, replay, replay_drive,
};

/// Length of a lap in metres.
fn lap_length() -> f64 {
    27.0 + 30.0 * PI + 30.0 * 0.75_f64.atan()
}

/// Distances from the start to the three checkpoints and the finish.
fn gates() -> [f64; 4] {
    let bend = 0.75_f64.atan();
    [
        10.0 + 10.0 * PI,
        14.0 + 16.5 * PI + 15.0 * bend,
        18.0 + 23.25 * PI + 30.0 * bend,
        lap_length(),
    ]
}

fn pure_pursuit(lookahead: f64) -> PurePursuit {
    PurePursuit::new(lookahead).expect("valid lookahead")
}

fn record(controller: &mut impl Controller, delay_ms: usize) -> Recording {
    Track::Chicane
        .record(controller, delay_ms)
        .expect("valid commands")
}

fn target(position: (f64, f64), lookahead: f64) -> (f64, f64) {
    let (x, y) = position;
    let pose = Pose { x, y, heading: 0.0 };
    Track::Chicane.observation(pose, 11.0).target(lookahead)
}

fn assert_near(actual: (f64, f64), expected: (f64, f64), case: &str) {
    let distance = (actual.0 - expected.0).hypot(actual.1 - expected.1);
    assert!(distance < 1e-9, "{case}: {actual:?} is not {expected:?}");
}

/// Times in ms at which the center crosses a checkpoint on the road, and the finish
/// line on the lower straight, read from the samples alone.
fn crossings(samples: &[Sample]) -> (Vec<usize>, Vec<usize>) {
    // Falls along the road at the second checkpoint, where 4 x + 3 y is 6.
    let ahead = |pose: Pose| 4.0 * pose.x + 3.0 * pose.y - 6.0;
    let (mut checkpoints, mut finishes) = (Vec::new(), Vec::new());
    for pair in samples.windows(2) {
        let (from, to) = (pair[0].pose, pair[1].pose);
        let first = to.x > 0.0 && from.y < 20.0 && to.y >= 20.0;
        let second = to.y > 25.0 && to.x < -15.0 && ahead(from) > 0.0 && ahead(to) <= 0.0;
        let third = to.x < -40.0 && from.y > 13.5 && to.y <= 13.5;
        if first || second || third {
            checkpoints.push(pair[1].time_ms);
        }
        if to.y < 5.0 && from.x < -25.0 && to.x >= -25.0 {
            finishes.push(pair[1].time_ms);
        }
    }
    (checkpoints, finishes)
}

#[test]
fn targets_wrap_around_the_lap_in_both_directions() {
    let lap = lap_length();
    let [first, second, third, _] = gates();
    for (position, lookahead, expected) in [
        ((-25.0, 0.0), 0.0, (-25.0, 0.0)),
        ((-25.0, -0.0), -0.0, (-25.0, 0.0)),
        ((-25.0, 0.0), 1e-12, (-25.0, 0.0)),
        ((-25.0, 0.0), -1e-12, (-25.0, 0.0)),
        ((-25.0, 0.0), -1e-300, (-25.0, 0.0)),
        // Over the start line from either side of it and from beside it.
        ((-27.0, 0.0), 4.0, (-23.0, 0.0)),
        ((-23.0, 0.0), -4.0, (-27.0, 0.0)),
        ((-27.0, 1.0), 2.0, (-25.0, 0.0)),
        ((-23.0, -1.0), -2.0, (-25.0, 0.0)),
        // To the checkpoints, ahead and back.
        ((-20.0, 1.0), first - 5.0, (5.0, 20.0)),
        ((-25.0, 0.0), second, (-21.0, 30.0)),
        ((-25.0, 0.0), second - lap, (-21.0, 30.0)),
        ((-25.0, 0.0), third - lap, (-47.5, 13.5)),
        ((6.0, 20.0), second - first, (-21.0, 30.0)),
        ((-49.0, 13.5), first - third, (5.0, 20.0)),
        // From beside the oblique checkpoint, 1 m to each side of its center.
        ((-20.4, 29.2), 0.0, (-21.0, 30.0)),
        ((-21.6, 30.8), third - second, (-47.5, 13.5)),
        // Far outside, where no straight or arc goes on.
        ((-20.0, -100.0), 0.0, (-20.0, 0.0)),
        ((1000.0, 20.0), 0.0, (5.0, 20.0)),
        ((-1000.0, 13.5), 0.0, (-47.5, 13.5)),
        // The center of the wide turn is nearer to the chicane than to that turn.
        ((-15.0, 20.0), 0.0, {
            let scale = 15.0 / 15.0_f64.hypot(22.0);
            (-30.0 + 15.0 * scale, 42.0 - 22.0 * scale)
        }),
        // At the other centers the beginning of the arc counts.
        ((-8.0, 20.0), 0.0, (5.0, 20.0)),
        ((-12.0, 18.0), 0.0, (-12.0, 33.0)),
        ((-30.0, 42.0), 0.0, (-21.0, 30.0)),
        ((-34.0, 13.5), 0.0, (-34.0, 27.0)),
    ] {
        for laps in [0.0, 1.0, -1.0, 7.0, -7.0] {
            let case = format!("{position:?} + {lookahead} m and {laps} laps");
            assert_near(target(position, lookahead + laps * lap), expected, &case);
        }
        // Scaling by a power of two is exact. Without the whole laps, distances this
        // long would leave no room for the position.
        for exponent in [10, 52, 900] {
            let laps = lap * 2.0_f64.powi(exponent);
            let nearest = target(position, 0.0);
            assert_near(target(position, laps), nearest, "many laps ahead");
            assert_near(target(position, -laps), nearest, "many laps back");
        }
    }
    // Both zeros are the same place.
    for y in [-0.0, 0.0, 13.5, 20.0] {
        assert_eq!(target((-0.0, y), 1.0), target((0.0, y), 1.0));
        assert_eq!(target((y, -0.0), 1.0), target((y, 0.0), 1.0));
    }
}

/// No point of the road is the nearest to such a position.
#[test]
fn a_position_that_is_not_finite_has_no_target() {
    let (inf, nan) = (f64::INFINITY, f64::NAN);
    let mut positions = vec![(-32.0, -inf), (0.0, -inf), (-40.0, inf)];
    for wrong in [inf, -inf, nan] {
        for other in [0.0, 20.0, -32.0, f64::MAX, inf, -inf, nan] {
            positions.extend([(wrong, other), (other, wrong)]);
        }
    }
    for position in positions {
        for lookahead in [0.0, 4.0, -1e300] {
            let (x, y) = target(position, lookahead);
            assert!(x.is_nan() && y.is_nan(), "{position:?}: ({x}, {y})");
        }
    }
    // The largest finite numbers still have one.
    let max = f64::MAX;
    for position in [(max, max), (max, -max), (-max, max), (-max, -max)] {
        let (x, y) = target(position, 0.0);
        assert!(x.is_finite() && y.is_finite(), "{position:?}: ({x}, {y})");
    }
}

#[test]
fn every_lap_passes_the_gates_where_its_samples_cross_them() {
    // How many checkpoints each lookahead reaches where it does not finish.
    let reached = |lookahead, delay_ms| match (lookahead, delay_ms) {
        (2.0, 100) | (4.0, 160..) => Some(2),
        (2.0, 110..170) => Some(1),
        (2.0, 170..) => Some(0),
        _ => None,
    };
    for lookahead in [2.0, 4.0] {
        for delay_ms in (0..=200).step_by(10) {
            let case = format!("{lookahead} m at {delay_ms} ms");
            let recording = record(&mut pure_pursuit(lookahead), delay_ms);
            let (run, samples) = (recording.run(), recording.samples());
            let end = samples.len() - 1;
            assert_eq!(run.seconds, end as f64 / 1000.0, "{case}");

            let (checkpoints, finishes) = crossings(samples);
            assert_eq!(recording.checkpoint_times_ms(), checkpoints, "{case}");
            assert!(samples[..end].iter().all(|s| s.clearance >= 0.0), "{case}");
            assert_eq!(samples[end].clearance < 0.0, run.outcome == Outcome::Exit);
            if let Some(reached) = reached(lookahead, delay_ms) {
                assert_eq!(run.outcome, Outcome::Exit, "{case}");
                assert_eq!((checkpoints.len(), finishes.len()), (reached, 0), "{case}");
            } else {
                assert_eq!(run.outcome, Outcome::Finish, "{case}");
                assert_eq!((checkpoints.len(), finishes), (3, vec![end]), "{case}");
                // The disk stays on the road, so its path is about as long as the
                // centerline.
                assert!((11.0 * run.seconds - lap_length()).abs() < 3.0, "{case}");
            }
        }
    }
}

/// Follows the course for a number of ticks and then keeps one curvature.
struct LetGo {
    pursuit: PurePursuit,
    ticks: usize,
    curvature: f64,
}

impl Controller for LetGo {
    fn step(&mut self, observation: &Observation) -> Command {
        if self.ticks == 0 {
            return Command {
                curvature: self.curvature,
            };
        }
        self.ticks -= 1;
        self.pursuit.step(observation)
    }
}

/// Narrows down a drive that leaves the road at the very sample that also crosses the
/// oblique checkpoint, by searching between a curvature that passes it and one that
/// leaves the road before it.
#[test]
fn leaving_the_road_at_a_gate_does_not_count_as_passing_it() {
    let drive = |curvature| {
        let pursuit = pure_pursuit(4.0);
        let ticks = 610;
        record(
            &mut LetGo {
                pursuit,
                ticks,
                curvature,
            },
            0,
        )
    };
    let has_passed = |recording: &Recording| recording.checkpoint_times_ms().len() >= 2;
    let (mut passing, mut leaving) = (0.06, -0.08);
    assert!(has_passed(&drive(passing)) && !has_passed(&drive(leaving)));
    for _ in 0..60 {
        let middle = f64::midpoint(passing, leaving);
        if has_passed(&drive(middle)) {
            passing = middle;
        } else {
            leaving = middle;
        }
    }

    let recording = drive(leaving);
    let end = recording.samples().len() - 1;
    let (crossed, _) = crossings(recording.samples());
    assert_eq!(crossed.len(), 2);
    assert_eq!(crossed[1], end, "the exit is not at the gate");
    assert_eq!(recording.run().outcome, Outcome::Exit);
    assert_eq!(recording.checkpoint_times_ms(), &crossed[..1]);
    assert_eq!(replay(&recording.to_log()).expect("valid log"), recording);
}

#[test]
fn nothing_carries_over_from_one_drive_to_the_next() {
    let mut controller = pure_pursuit(4.0);
    let lap = record(&mut controller, 150);
    assert_eq!(lap.run().outcome, Outcome::Finish);
    // Two checkpoints and then an exit, before the same controller drives again.
    let failed = record(&mut controller, 160);
    assert_eq!(failed.run().outcome, Outcome::Exit);
    assert_eq!(failed.checkpoint_times_ms().len(), 2);

    assert_eq!(record(&mut controller, 150), lap);
    assert_eq!(record(&mut controller, 160), failed);
    let run = Track::Chicane.simulate(&mut controller, 150);
    assert_eq!(run.expect("valid commands"), lap.run());
}

/// Drives towards a constant speed. A lap at less than about 9.4 m/s takes longer than
/// the 15 s that there are.
#[test]
fn a_slow_lap_finishes_just_before_the_timeout_or_not_at_all() {
    let drive = |speed: f64| {
        let mut steering = pure_pursuit(4.0);
        let recording = Track::Chicane.record_drive(
            |observation| {
                let curvature = steering.step(observation).curvature;
                DriveCommand::new(curvature, 5.0 * (speed - observation.speed))
            },
            100,
        );
        recording.expect("valid commands")
    };
    let finish = drive(9.4);
    assert_eq!(finish.run().outcome, Outcome::Finish);
    assert!((14.8..15.0).contains(&finish.run().seconds));

    let timeout = drive(9.3);
    let run = timeout.run();
    assert_eq!((run.outcome, run.seconds), (Outcome::Timeout, 15.0));
    // Every checkpoint is behind it, and the finish line is less than 2 m away.
    let (checkpoints, finishes) = crossings(timeout.samples());
    assert_eq!(timeout.checkpoint_times_ms(), checkpoints);
    assert_eq!((checkpoints.len(), finishes.len()), (3, 0));
    let last = timeout.samples()[15_000].pose;
    assert!((-27.0..-25.0).contains(&last.x), "{last:?}");

    for recording in [finish, timeout] {
        let log = recording.to_log();
        assert_eq!(log[8..12], [5, 0, 5, 0]);
        assert_eq!(replay_drive(&log).expect("valid log"), recording);
    }
}

/// Writes a log at constant speed by hand, without the library.
fn log(speed: f64, delay_ms: u16, requests: &[f64]) -> Vec<u8> {
    let mut log = b"unitlap\0\x06\x00".to_vec();
    log.extend(delay_ms.to_le_bytes());
    log.extend(speed.to_le_bytes());
    log.extend((requests.len() as u16).to_le_bytes());
    log.extend(requests.iter().flat_map(|request| request.to_le_bytes()));
    log
}

/// The curvature at every tick of a lap by dead reckoning, and some more to pass the
/// finish. Each arc turns by exactly its angle in whole ticks.
fn dead_reckoning(speed: f64) -> Vec<f64> {
    let bend = 0.75_f64.atan();
    let ticks = |metres: f64| (metres * 100.0 / speed).round() as usize;
    let mut requests = Vec::new();
    for (length, angle) in [
        (10.0, 0.0),
        (10.0 * PI, PI / 2.0),
        (6.5 * PI, PI / 2.0),
        (4.0, 0.0),
        (15.0 * bend, bend),
        (15.0 * bend, -bend),
        (4.0, 0.0),
        (13.5 * PI, PI),
        (9.0, 0.0),
    ] {
        let count = ticks(length);
        let curvature = angle / (count as f64 * speed / 100.0);
        requests.extend(vec![curvature; count]);
    }
    requests.extend([0.0; 10]);
    requests
}

fn assert_passes_the_gates(speed: f64, checkpoints_ms: &[usize], seconds: f64) {
    let times = checkpoints_ms.iter().map(|&ms| ms as f64 / 1e3);
    let measured: Vec<f64> = times.chain([seconds]).collect();
    assert_eq!(measured.len(), 4);
    for (seconds, distance) in measured.into_iter().zip(gates()) {
        // Rounding to whole ticks shifts the path by up to a few tenths of a metre.
        let error = seconds * speed - distance;
        assert!(error.abs() < 0.3, "{speed} m/s, {distance} m: {error} m");
    }
}

/// Fixes version 6 of the format. If this has to change, so does the version.
///
/// The requests follow the course by dead reckoning, so the times follow from its
/// measurements and the speed. At 9.5 m/s the lap ends shortly before the timeout.
#[test]
fn a_version_6_log_written_by_hand_is_one_lap() {
    for speed in [11.0, 9.5] {
        let requests = dead_reckoning(speed);
        // Too many requests, so that the drive tells how many it uses.
        let Err(ReplayError::UnusedRequests { count }) = replay(&log(speed, 0, &requests)) else {
            panic!("the last requests are past the finish");
        };
        let saved = log(speed, 0, &requests[..requests.len() - count]);
        let lap = replay(&saved).expect("valid log");
        assert_eq!((lap.track(), lap.speed()), (Track::Chicane, speed));
        assert_eq!(lap.run().outcome, Outcome::Finish);
        assert_eq!(lap.to_log(), saved);
        assert_passes_the_gates(speed, lap.checkpoint_times_ms(), lap.run().seconds);
    }
}

/// The same lap in version 5, whose header names the track with another number.
#[test]
fn a_version_5_log_of_track_5_written_by_hand_is_one_lap() {
    let requests = dead_reckoning(11.0);
    let log = |count: usize| {
        let mut log = b"unitlap\0\x05\x00\x05\x00\x00\x00".to_vec();
        log.extend((count as u16).to_le_bytes());
        for request in &requests[..count] {
            log.extend(request.to_le_bytes());
            log.extend(0.0_f64.to_le_bytes());
        }
        log
    };
    let (saved, lap) = (1200..=requests.len())
        .find_map(|count| Some((log(count), replay_drive(&log(count)).ok()?)))
        .expect("one of these logs has the right length");
    assert_eq!(lap.track(), Track::Chicane);
    assert_eq!(lap.run().outcome, Outcome::Finish);
    assert_eq!(lap.to_log(), saved);
    assert_passes_the_gates(11.0, lap.checkpoint_times_ms(), lap.run().seconds);
}

#[test]
fn a_changed_or_damaged_version_6_log_is_checked() {
    let recording = record(&mut pure_pursuit(4.0), 150);
    let saved = recording.to_log();
    let requests: Vec<f64> = recording.controls().iter().map(|c| c.requested).collect();
    assert_eq!(saved, log(11.0, 150, &requests));
    let rejection = |log: &[u8]| replay(log).expect_err("the log should be rejected");

    assert!(matches!(
        rejection(&saved[..saved.len() - 1]),
        ReplayError::Truncated
    ));
    assert!(matches!(
        rejection(&[&saved[..], &[0]].concat()),
        ReplayError::TrailingBytes { count: 1 }
    ));
    assert!(matches!(
        rejection(&log(10.0, 150, &requests)),
        ReplayError::UnsupportedSpeed { speed: 10.0 }
    ));
    assert!(matches!(
        rejection(&log(11.0, 155, &requests)),
        ReplayError::InvalidRun(RunError::UnsupportedDelay { delay_ms: 155 })
    ));
    assert!(matches!(
        rejection(&log(11.0, 150, &requests[..requests.len() - 1])),
        ReplayError::MissingRequests
    ));
    // After the second checkpoint.
    let mut invalid = requests;
    invalid[700] = f64::NAN;
    assert!(matches!(
        rejection(&log(11.0, 150, &invalid)),
        ReplayError::InvalidRun(RunError::InvalidCommand { curvature, seconds: 7.0 })
            if curvature.is_nan()
    ));
}

#[test]
fn a_lookahead_of_a_whole_lap_aims_at_the_vehicle_itself() {
    let error = Track::Chicane
        .simulate(&mut pure_pursuit(lap_length()), 0)
        .expect_err("no arc leads there");
    assert!(matches!(
        error,
        RunError::InvalidCommand { curvature, seconds: 0.0 } if curvature.is_nan()
    ));
}

/// The output of the program in the README.
#[test]
fn the_readme_shows_the_last_finish_and_the_first_exit() {
    let mut text = String::new();
    for delay_ms in [150, 160] {
        let drive = record(&mut pure_pursuit(4.0), delay_ms);
        let run = drive.run();
        text += &format!(
            "{delay_ms} ms: {} at {:.3} s, minimum clearance {:.3} m, checkpoints at {:?} ms\n",
            run.outcome,
            run.seconds,
            run.min_clearance,
            drive.checkpoint_times_ms()
        );
    }
    let readme = include_str!("../README.md");
    assert!(readme.contains(&format!("```text\n{text}```\n")), "{text}");
}
