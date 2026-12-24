//! Drives, records and replays laps of the oval as another crate would.

use std::f64::consts::PI;

use unitlap::{
    Command, Controller, Observation, Outcome, Pose, PurePursuit, Recording, ReplayError, RunError,
    Track, replay,
};

/// Length of a lap in metres.
const LAP: f64 = 40.0 + 30.0 * PI;

fn pure_pursuit(lookahead: f64) -> PurePursuit {
    PurePursuit::new(lookahead).expect("valid lookahead")
}

fn record(controller: &mut impl Controller, delay_ms: usize) -> Recording {
    Track::Oval
        .record(controller, delay_ms)
        .expect("valid commands")
}

fn delays() -> impl Iterator<Item = usize> {
    (0..=200).step_by(10)
}

fn target(position: (f64, f64), lookahead: f64) -> (f64, f64) {
    let (x, y) = position;
    let pose = Pose { x, y, heading: 0.0 };
    Track::Oval.observation(pose, 11.0).target(lookahead)
}

fn assert_near(actual: (f64, f64), expected: (f64, f64), case: &str) {
    let distance = (actual.0 - expected.0).hypot(actual.1 - expected.1);
    assert!(distance < 1e-9, "{case}: {actual:?} is not {expected:?}");
}

/// Times in ms at which the center crosses a checkpoint on the road, and the finish
/// line on the lower straight, read from the samples alone.
fn crossings(recording: &Recording) -> (Vec<usize>, Vec<usize>) {
    let (mut checkpoints, mut finishes) = (Vec::new(), Vec::new());
    for pair in recording.samples().windows(2) {
        let (from, to) = (pair[0].pose, pair[1].pose);
        let first = to.x > -5.0 && from.y < 15.0 && to.y >= 15.0;
        let second = to.y > 25.0 && from.x > -25.0 && to.x <= -25.0;
        let third = to.x < -45.0 && from.y > 15.0 && to.y <= 15.0;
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
    for (position, lookahead, expected) in [
        ((-25.0, 0.0), 0.0, (-25.0, 0.0)),
        ((-25.0, 0.0), -0.0, (-25.0, 0.0)),
        ((-25.0, -0.0), 1e-12, (-25.0, 0.0)),
        ((-25.0, 0.0), -1e-12, (-25.0, 0.0)),
        ((-25.0, 0.0), -1e-300, (-25.0, 0.0)),
        // Over the start line from either side of it and from beside it.
        ((-27.0, 0.0), 4.0, (-23.0, 0.0)),
        ((-23.0, 0.0), -4.0, (-27.0, 0.0)),
        ((-27.0, 1.0), 2.0, (-25.0, 0.0)),
        ((-23.0, -1.0), -2.0, (-25.0, 0.0)),
        // Both turns, ahead and back. There is no straight on past them.
        ((-16.0, 0.0), 1.0 + 7.5 * PI, (0.0, 15.0)),
        ((-16.0, 0.0), 3.0 + 15.0 * PI, (-17.0, 30.0)),
        ((-25.0, 0.0), -10.0 - 7.5 * PI, (-50.0, 15.0)),
        ((-25.0, 0.0), -11.0 - 15.0 * PI, (-34.0, 30.0)),
        // Beside and beyond the turns.
        ((10.0, 15.0), 0.0, (0.0, 15.0)),
        ((-60.0, 15.0), 10.0 + 7.5 * PI, (-25.0, 0.0)),
        ((-25.0, 100.0), 0.0, (-25.0, 30.0)),
        ((-25.0, -100.0), LAP / 2.0, (-25.0, 30.0)),
        // From the center of each turn the turn's beginning counts.
        ((-15.0, 15.0), 0.0, (-15.0, 0.0)),
        ((-35.0, 15.0), 0.0, (-35.0, 30.0)),
    ] {
        for laps in [0.0, 1.0, -1.0, 7.0, -7.0] {
            let case = format!("{position:?} + {lookahead} m and {laps} laps");
            let found = target(position, lookahead + laps * LAP);
            assert_near(found, expected, &case);
        }
    }
    // Both zeros are the same place beside the first turn.
    for y in [-0.0, 0.0, 15.0] {
        assert_eq!(target((-0.0, y), 1.0), target((0.0, y), 1.0));
        assert_eq!(target((y, -0.0), 1.0), target((y, 0.0), 1.0));
    }
}

/// A distance this long has no room for the position, so whole laps have to go before
/// the position is added.
#[test]
fn many_whole_laps_lead_back_to_the_same_point() {
    for (position, nearest) in [
        ((-20.0, 0.0), (-20.0, 0.0)),
        ((-22.5, 0.0), (-22.5, 0.0)),
        ((-30.0, 1.0), (-30.0, 0.0)),
        ((1.0, 15.0), (0.0, 15.0)),
        ((-30.0, 31.0), (-30.0, 30.0)),
        ((-51.0, 15.0), (-50.0, 15.0)),
    ] {
        for exponent in [0, 10, 50, 52, 900] {
            // Scaling by a power of two is exact.
            let laps = LAP * 2.0_f64.powi(exponent);
            for lookahead in [laps, -laps] {
                let case = format!("{position:?} + {lookahead} m");
                assert_near(target(position, lookahead), nearest, &case);
            }
        }
    }
}

#[test]
fn every_lap_passes_the_gates_where_its_samples_cross_them() {
    // How many checkpoints each lookahead reaches where it does not finish.
    let short_exits = [
        (120, 2),
        (130, 2),
        (140, 1),
        (150, 1),
        (160, 0),
        (170, 0),
        (180, 0),
        (190, 0),
        (200, 0),
    ];
    for (lookahead, exits) in [(2.0, &short_exits[..]), (4.0, &[(200, 2)])] {
        for delay_ms in delays() {
            let case = format!("{lookahead} m at {delay_ms} ms");
            let recording = record(&mut pure_pursuit(lookahead), delay_ms);
            let run = recording.run();
            let samples = recording.samples();
            let end = samples.len() - 1;
            assert_eq!(run.seconds, end as f64 / 1000.0, "{case}");

            let (checkpoints, finishes) = crossings(&recording);
            assert_eq!(recording.checkpoint_times_ms(), checkpoints, "{case}");
            assert!(samples[..end].iter().all(|s| s.clearance >= 0.0), "{case}");
            if let Some((_, reached)) = exits.iter().find(|(delay, _)| *delay == delay_ms) {
                assert_eq!(run.outcome, Outcome::Exit, "{case}");
                assert!(samples[end].clearance < 0.0, "{case}");
                assert_eq!(checkpoints.len(), *reached, "{case}");
                assert_eq!(finishes, [], "{case}");
            } else {
                assert_eq!(run.outcome, Outcome::Finish, "{case}");
                assert!(samples[end].clearance >= 0.0, "{case}");
                assert_eq!(checkpoints.len(), 3, "{case}");
                assert_eq!(finishes, [end], "{case}");
                // The disk stays on the road, so its path is about as long as the
                // centerline.
                assert!((11.0 * run.seconds - LAP).abs() < 3.0, "{case}");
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

/// Narrows down a drive that leaves the road at the very sample that also crosses a
/// gate, by searching between a curvature that passes the gate and one that leaves
/// the road before it.
#[test]
fn leaving_the_road_at_a_gate_does_not_count_as_passing_it() {
    // Letting go a few metres before the first checkpoint, and before the finish.
    for (ticks, passing, leaving, gates) in [(260, 0.06, -0.08, 1), (1160, 0.0, 0.08, 4)] {
        let drive = |curvature| {
            record(
                &mut LetGo {
                    pursuit: pure_pursuit(4.0),
                    ticks,
                    curvature,
                },
                0,
            )
        };
        let has_passed = |recording: &Recording| {
            let finished = recording.run().outcome == Outcome::Finish;
            recording.checkpoint_times_ms().len() + usize::from(finished) >= gates
        };
        let (mut passing, mut leaving) = (passing, leaving);
        assert!(has_passed(&drive(passing)) && !has_passed(&drive(leaving)));
        for _ in 0..60 {
            let middle = (passing + leaving) / 2.0;
            if has_passed(&drive(middle)) {
                passing = middle;
            } else {
                leaving = middle;
            }
        }

        let recording = drive(leaving);
        let end = recording.samples().len() - 1;
        let (mut crossed, finishes) = crossings(&recording);
        crossed.extend(finishes);
        assert_eq!(crossed.len(), gates);
        assert_eq!(crossed[gates - 1], end, "the exit is not at the gate");
        assert_eq!(recording.run().outcome, Outcome::Exit);
        assert_eq!(recording.checkpoint_times_ms(), &crossed[..gates - 1]);
        assert_eq!(replay(&recording.to_log()).expect("valid log"), recording);
    }
}

#[test]
fn nothing_carries_over_from_one_drive_to_the_next() {
    let mut controller = pure_pursuit(2.0);
    let lap = record(&mut controller, 0);
    assert_eq!(lap.run().outcome, Outcome::Finish);

    // Two checkpoints and then an exit, before the same controller drives again.
    let failed = record(&mut controller, 120);
    assert_eq!(failed.run().outcome, Outcome::Exit);
    assert_eq!(failed.checkpoint_times_ms().len(), 2);

    assert_eq!(record(&mut controller, 0), lap);
    assert_eq!(record(&mut controller, 120), failed);
    let run = Track::Oval.simulate(&mut controller, 0);
    assert_eq!(run.expect("valid commands"), lap.run());
}

/// Writes a log by hand, without the library.
fn log(speed: f64, delay_ms: u16, requests: &[f64]) -> Vec<u8> {
    let mut log = b"unitlap\0\x04\x00".to_vec();
    log.extend(delay_ms.to_le_bytes());
    log.extend(speed.to_le_bytes());
    log.extend((requests.len() as u16).to_le_bytes());
    log.extend(requests.iter().flat_map(|request| request.to_le_bytes()));
    log
}

/// Fixes version 4 of the format. If this has to change, so does the version.
///
/// The requests follow the course by dead reckoning, so the times follow from its
/// measurements and the speed.
#[test]
fn a_version_4_log_written_by_hand_is_one_lap() {
    for speed in [11.0, 9.5] {
        let ticks = |metres: f64| (metres * 100.0 / speed).round() as usize;
        let turn = ticks(15.0 * PI);
        // Turns by exactly 180° in whole ticks.
        let curvature = PI / (turn as f64 * speed / 100.0);
        let requests: Vec<f64> = [
            (0.0, ticks(10.0)),
            (curvature, turn),
            (0.0, ticks(20.0)),
            (curvature, turn),
            (0.0, ticks(10.0) + 20),
        ]
        .into_iter()
        .flat_map(|(curvature, ticks)| vec![curvature; ticks])
        .collect();

        // Too many requests, so that the drive tells how many it uses.
        let Err(ReplayError::UnusedRequests { count }) = replay(&log(speed, 0, &requests)) else {
            panic!("the last requests are past the finish");
        };
        let saved = log(speed, 0, &requests[..requests.len() - count]);
        let lap = replay(&saved).expect("valid log");
        assert_eq!((lap.track(), lap.speed()), (Track::Oval, speed));
        assert_eq!(lap.run().outcome, Outcome::Finish);
        assert_eq!(lap.to_log(), saved);

        let times = lap.checkpoint_times_ms().iter().map(|&ms| ms as f64 / 1e3);
        let gates = [
            10.0 + 7.5 * PI,
            20.0 + 15.0 * PI,
            30.0 + 22.5 * PI,
            40.0 + 30.0 * PI,
        ];
        let measured: Vec<f64> = times.chain([lap.run().seconds]).collect();
        assert_eq!(measured.len(), gates.len());
        for (seconds, distance) in measured.into_iter().zip(gates) {
            // Rounding to whole ticks shifts the path by up to a tenth of a metre.
            let error = seconds * speed - distance;
            assert!(error.abs() < 0.2, "{speed} m/s, {distance} m: {error} m");
        }
    }
}

#[test]
fn a_changed_or_damaged_version_4_log_is_checked() {
    let recording = record(&mut pure_pursuit(4.0), 160);
    let saved = recording.to_log();
    let requests: Vec<f64> = recording.controls().iter().map(|c| c.requested).collect();
    assert_eq!(saved, log(11.0, 160, &requests));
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
        rejection(&log(10.0, 160, &requests)),
        ReplayError::UnsupportedSpeed { speed: 10.0 }
    ));
    assert!(matches!(
        rejection(&log(11.0, 165, &requests)),
        ReplayError::InvalidRun(RunError::UnsupportedDelay { delay_ms: 165 })
    ));
    assert!(matches!(
        rejection(&log(11.0, 160, &requests[..requests.len() - 1])),
        ReplayError::MissingRequests
    ));
    assert!(matches!(
        rejection(&log(11.0, 160, &[&requests[..], &[0.0]].concat())),
        ReplayError::UnusedRequests { count: 1 }
    ));
    // After the second checkpoint.
    let mut invalid = requests.clone();
    invalid[700] = f64::NAN;
    assert!(matches!(
        rejection(&log(11.0, 160, &invalid)),
        ReplayError::InvalidRun(RunError::InvalidCommand { curvature, seconds: 7.0 })
            if curvature.is_nan()
    ));

    // Going straight on after the first checkpoint is a valid log of another drive.
    let mut straight = requests[..310].to_vec();
    straight.extend([0.0; 200]);
    let Err(ReplayError::UnusedRequests { count }) = replay(&log(11.0, 160, &straight)) else {
        panic!("the drive should leave the road");
    };
    let changed = replay(&log(11.0, 160, &straight[..straight.len() - count])).expect("valid log");
    assert_eq!(changed.run().outcome, Outcome::Exit);
    assert_eq!(
        changed.checkpoint_times_ms(),
        &recording.checkpoint_times_ms()[..1]
    );
}

#[test]
fn a_lookahead_of_a_whole_lap_aims_at_the_vehicle_itself() {
    let error = Track::Oval
        .simulate(&mut pure_pursuit(LAP), 0)
        .expect_err("no arc leads there");
    assert!(matches!(
        error,
        RunError::InvalidCommand { curvature, seconds: 0.0 } if curvature.is_nan()
    ));
}

#[test]
fn the_readme_shows_the_measured_lap() {
    let lap = record(&mut pure_pursuit(4.0), 160);
    let mut text = String::new();
    for (index, &time_ms) in lap.checkpoint_times_ms().iter().enumerate() {
        let seconds = time_ms as f64 / 1000.0;
        text += &format!("checkpoint {} at {seconds:.3} s\n", index + 1);
    }
    let run = lap.run();
    text += &format!(
        "{} at {:.3} s, minimum clearance {:.3} m\n\nReplayed exactly from {} bytes\n",
        run.outcome,
        run.seconds,
        run.min_clearance,
        lap.to_log().len()
    );
    let readme = include_str!("../README.md");
    assert!(readme.contains(&format!("```text\n{text}```\n")), "{text}");
}
