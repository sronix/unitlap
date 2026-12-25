//! Drives, compares, records and replays on every built-in track as another crate
//! would.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

use unitlap::{
    Command, CompareError, Controller, Observation, Outcome, Pair, Pose, PurePursuit, ReplayError,
    Run, RunError, Side, Track, compare, record, replay, simulate,
};

/// Curvature limit in 1/m at 11 m/s.
const LIMIT: f64 = 10.0 / (11.0 * 11.0);

/// Every track with its log version and every sampled delay in ms at which a 2 m and
/// a 4 m lookahead leave the road. They finish at all others.
const TRACKS: [(Track, u8, &[usize], &[usize]); 5] = [
    (Track::LeftCorner, 1, &[160, 170, 180, 190, 200], &[]),
    (Track::RightCorner, 2, &[170, 180, 190, 200], &[]),
    (Track::SBend, 3, &[160, 170, 180, 190, 200], &[]),
    (
        Track::Oval,
        4,
        &[120, 130, 140, 150, 160, 170, 180, 190, 200],
        &[200],
    ),
    (
        Track::Chicane,
        6,
        &[100, 110, 120, 130, 140, 150, 160, 170, 180, 190, 200],
        &[160, 170, 180, 190, 200],
    ),
];

fn expected_outcome(delay_ms: usize, exits: &[usize]) -> Outcome {
    if exits.contains(&delay_ms) {
        Outcome::Exit
    } else {
        Outcome::Finish
    }
}

/// The other tracks have no checkpoints.
fn is_circuit(track: Track) -> bool {
    matches!(track, Track::Oval | Track::Chicane)
}

fn pure_pursuit(lookahead: f64) -> PurePursuit {
    PurePursuit::new(lookahead).expect("valid lookahead")
}

fn delays() -> impl Iterator<Item = usize> {
    (0..=200).step_by(10)
}

fn at(x: f64, y: f64) -> Pose {
    Pose { x, y, heading: 0.0 }
}

fn assert_near(actual: (f64, f64), expected: (f64, f64), case: &str) {
    let distance = (actual.0 - expected.0).hypot(actual.1 - expected.1);
    assert!(distance < 1e-9, "{case}: {actual:?} is not {expected:?}");
}

/// Pure pursuit that keeps what it sees and asks for.
struct Watched {
    pursuit: PurePursuit,
    seen: Vec<(Observation, f64)>,
}

impl Watched {
    fn new(lookahead: f64) -> Self {
        Self {
            pursuit: pure_pursuit(lookahead),
            seen: Vec::new(),
        }
    }
}

impl Controller for Watched {
    fn step(&mut self, observation: &Observation) -> Command {
        let command = self.pursuit.step(observation);
        self.seen.push((*observation, command.curvature));
        command
    }
}

/// Goes straight until its last step, which requests a curvature that is not a
/// number.
struct FailsAt(usize);

impl Controller for FailsAt {
    fn step(&mut self, _: &Observation) -> Command {
        self.0 -= 1;
        Command {
            curvature: if self.0 == 0 { f64::NAN } else { 0.0 },
        }
    }
}

struct Unreachable;

impl Controller for Unreachable {
    fn step(&mut self, _: &Observation) -> Command {
        panic!("the controller should not be called");
    }
}

#[test]
fn the_table_covers_every_track() {
    assert_eq!(Track::ALL, TRACKS.map(|(track, ..)| track));
    let names: Vec<_> = Track::ALL.iter().map(Track::to_string).collect();
    let expected = ["left corner", "right corner", "S-bend", "oval", "chicane"];
    assert_eq!(names, expected);
}

#[test]
fn targets_follow_the_track_of_the_observation() {
    let half = 0.5_f64.sqrt();
    // The arcs of the S-bend meet here, and its second straight starts at twice
    // these coordinates.
    let (middle_x, middle_y) = (15.0 * half, 15.0 * (1.0 - half));
    let (left, right) = (15.0 * FRAC_PI_2, 13.0 * FRAC_PI_2);
    let s_bend = 30.0 * FRAC_PI_4;

    for (track, position, lookahead, expected) in [
        // From the start of the turn, or 1 m before it and 1 m to one side.
        (Track::LeftCorner, (0.0, 0.0), 0.0, (0.0, 0.0)),
        (Track::LeftCorner, (0.0, 0.0), left, (15.0, 15.0)),
        (Track::LeftCorner, (-1.0, 1.0), left + 3.0, (15.0, 17.0)),
        (Track::RightCorner, (0.0, 0.0), 0.0, (0.0, 0.0)),
        (Track::RightCorner, (0.0, 0.0), right, (13.0, -13.0)),
        (Track::RightCorner, (-1.0, 1.0), right + 3.0, (13.0, -15.0)),
        (Track::RightCorner, (-1.0, 1.0), -100.0, (-101.0, 0.0)),
        // Halfway around the right turn.
        (
            Track::RightCorner,
            (0.0, 0.0),
            right / 2.0,
            (13.0 * half, -13.0 * (1.0 - half)),
        ),
        // Outside the right turn, back from its second straight, and past the end.
        (Track::RightCorner, (16.0, -14.0), 0.0, (13.0, -14.0)),
        (Track::RightCorner, (16.0, -14.0), -right - 1.0, (0.0, 0.0)),
        (Track::RightCorner, (13.0, -48.0), 60.0, (13.0, -108.0)),
        (Track::SBend, (0.0, 0.0), s_bend / 2.0, (middle_x, middle_y)),
        (
            Track::SBend,
            (0.0, 0.0),
            s_bend,
            (2.0 * middle_x, 2.0 * middle_y),
        ),
        (
            Track::SBend,
            (-1.0, 1.0),
            s_bend + 3.0,
            (2.0 * middle_x + 2.0, 2.0 * middle_y),
        ),
        // Across the join, once from each side of it.
        (
            Track::SBend,
            (middle_x, middle_y),
            -s_bend / 2.0 - 4.0,
            (-4.0, 0.0),
        ),
        (
            Track::SBend,
            (middle_x, middle_y),
            s_bend / 2.0 + 100.0,
            (2.0 * middle_x + 100.0, 2.0 * middle_y),
        ),
        (
            Track::SBend,
            (60.0, 12.0),
            -100.0 - (60.0 - 2.0 * middle_x) - s_bend,
            (-100.0, 0.0),
        ),
    ] {
        let observation = track.observation(at(position.0, position.1), 11.0);
        let case = format!("{track} from {position:?} + {lookahead} m");
        assert_near(observation.target(lookahead), expected, &case);
    }

    let pose = at(16.0, 12.0);
    assert_eq!(
        Observation::new(pose, 11.0),
        Track::LeftCorner.observation(pose, 11.0)
    );
    assert_ne!(
        Observation::new(pose, 11.0),
        Track::SBend.observation(pose, 11.0)
    );
}

/// Positions where rounding, or the sign of a zero, could move the nearest point.
#[test]
fn nearest_points_of_the_s_bend_do_not_depend_on_rounding() {
    let nearest = |x, y| Track::SBend.observation(at(x, y), 11.0).target(0.0);
    let half = 0.5_f64.sqrt();
    let join = (15.0 * half, 15.0 - 15.0 * half);
    // The second arc ends here, 15 m above its center.
    let end = 30.0 * std::f64::consts::FRAC_1_SQRT_2;

    // Both zeros are the same place, on the road and above the first arc's center.
    for y in [-20.0, -1.0, 0.0, 1.0, 14.0, 15.0, 16.0, 20.0, 50.0] {
        assert_near(nearest(-0.0, y), nearest(0.0, y), &format!("zero at {y}"));
    }
    // From (0, 20) the second arc is nearest, on the line to its center.
    let below = 20.0 - (15.0 - end);
    let scale = 15.0 / end.hypot(below);
    let expected = (end - scale * end, 15.0 - end + scale * below);
    assert_near(nearest(-0.0, 20.0), expected, "above the first center");

    // At a center the start of its arc counts. Just above it the second arc's end
    // is nearer, and just below the first arc's center the start is.
    assert_near(nearest(0.0, 15.0), (0.0, 0.0), "first center");
    assert_near(nearest(-1e-12, 15.0), (0.0, 0.0), "behind the first center");
    assert_near(nearest(0.0, 15.0 - 1e-12), (0.0, 0.0), "below it");
    assert_near(nearest(0.0, 15.0 + 1e-12), join, "above it");
    assert_near(nearest(end, 15.0 - end), join, "second center");
    assert_near(nearest(end, 15.0 - end - 1e-12), join, "below it");
    let above = nearest(end, 15.0 - end + 1e-12);
    assert_near(above, (end, 30.0 - end), "above it");

    // Beside the join, on both sides of the road and of the join.
    for along in [-1e-3, -1e-6, -1e-9, 0.0, 1e-9, 1e-6, 1e-3] {
        let heading = FRAC_PI_4 - f64::abs(along) / 15.0;
        let distance = 15.0 * FRAC_PI_4 + along;
        let point = Track::SBend
            .observation(at(0.0, 0.0), 11.0)
            .target(distance);
        for side in [-1.0, 1.0] {
            let x = point.0 - side * heading.sin();
            let y = point.1 + side * heading.cos();
            let found = nearest(x, y);
            let error = (found.0 - point.0).hypot(found.1 - point.1);
            assert!(error < 1e-12, "{along} m past the join, {side} m: {error}");
        }
    }
}

#[test]
fn every_track_steers_the_controller_through_the_same_simulation() {
    for (track, ..) in TRACKS {
        for delay_ms in delays() {
            let case = format!("{track} at {delay_ms} ms");
            let mut controller = Watched::new(4.0);
            let recording = track
                .record(&mut controller, delay_ms)
                .expect("valid commands");
            assert_eq!(controller.seen.len(), recording.controls().len(), "{case}");

            for (tick, (observation, requested)) in controller.seen.iter().enumerate() {
                // The controller sees the state on this track and nothing about
                // the delay, even in a copy that outlives the drive.
                let control = recording.controls()[tick];
                let pose = recording.samples()[control.time_ms].pose;
                assert_eq!(*observation, track.observation(pose, 11.0), "{case}");
                assert_eq!(control.requested, *requested, "{case}");
                let applied = tick.checked_sub(delay_ms / 10).map_or(0.0, |earlier| {
                    controller.seen[earlier].1.clamp(-LIMIT, LIMIT)
                });
                assert_eq!(control.applied, applied, "{case}");
            }
            for sample in recording.samples() {
                let pose = sample.pose;
                let nearest = track.observation(pose, 11.0).target(0.0);
                let offset = (pose.x - nearest.0).hypot(pose.y - nearest.1);
                assert!((sample.clearance - (1.1 - offset)).abs() < 1e-9, "{case}");
            }
        }
    }
}

#[test]
fn the_steering_goes_the_way_each_track_turns() {
    for (track, left, right) in [
        (Track::LeftCorner, true, false),
        (Track::RightCorner, false, true),
        (Track::SBend, true, true),
        (Track::Oval, true, false),
        (Track::Chicane, true, true),
    ] {
        let recording = track
            .record(&mut pure_pursuit(4.0), 0)
            .expect("valid commands");
        let steers = |way: f64| recording.controls().iter().any(|c| c.applied * way > 0.05);
        assert_eq!((steers(1.0), steers(-1.0)), (left, right), "{track}");
    }
}

#[test]
fn a_longer_lookahead_gains_finishes_on_every_track_and_loses_none() {
    for (track, _, short_exits, long_exits) in TRACKS {
        let comparison = track
            .compare(|| pure_pursuit(2.0), || pure_pursuit(4.0))
            .expect("valid commands");
        let expected: Vec<_> = delays()
            .map(|delay_ms| Pair {
                baseline: track
                    .simulate(&mut pure_pursuit(2.0), delay_ms)
                    .expect("valid commands"),
                candidate: track
                    .simulate(&mut pure_pursuit(4.0), delay_ms)
                    .expect("valid commands"),
            })
            .collect();
        assert_eq!(comparison.pairs(), expected);
        assert_eq!(expected.len(), 21);

        for pair in comparison.pairs() {
            let short = expected_outcome(pair.delay_ms(), short_exits);
            let long = expected_outcome(pair.delay_ms(), long_exits);
            assert_eq!(pair.baseline.outcome, short, "{track}: {pair}");
            assert_eq!(pair.candidate.outcome, long, "{track}: {pair}");
        }
        let failing: Vec<_> = delays()
            .filter(|delay| short_exits.contains(delay) && !long_exits.contains(delay))
            .collect();
        let gained: Vec<_> = comparison.gained_finishes().map(Pair::delay_ms).collect();
        assert_eq!(gained, failing, "{track}");
        assert_eq!(comparison.lost_finishes().count(), 0, "{track}");

        let swapped = track
            .compare(|| pure_pursuit(4.0), || pure_pursuit(2.0))
            .expect("valid commands");
        let lost: Vec<_> = swapped.lost_finishes().map(Pair::delay_ms).collect();
        assert_eq!(lost, failing, "{track}");
        assert_eq!(swapped.gained_finishes().count(), 0, "{track}");
    }
}

#[test]
fn the_tracks_differ_at_160_ms() {
    let measured = TRACKS.map(|(track, ..)| {
        let comparison = track
            .compare(|| pure_pursuit(2.0), || pure_pursuit(4.0))
            .expect("valid commands");
        comparison.pairs()[16].to_string()
    });
    assert_eq!(
        measured,
        [
            "160 ms: baseline exit at 4.329 s, candidate finish at 7.600 s",
            "160 ms: baseline finish at 7.438 s, candidate finish at 7.326 s",
            "160 ms: baseline exit at 4.074 s, candidate finish at 7.608 s",
            "160 ms: baseline exit at 2.966 s, candidate finish at 12.211 s",
            "160 ms: baseline exit at 4.043 s, candidate exit at 8.772 s",
        ]
    );
}

#[test]
fn every_drive_of_a_comparison_starts_with_a_fresh_controller() {
    /// Steers for a number of steps that is enough for one drive only and then goes
    /// straight.
    struct OneDrive(PurePursuit, usize);

    impl Controller for OneDrive {
        fn step(&mut self, observation: &Observation) -> Command {
            let Some(left) = self.1.checked_sub(1) else {
                return Command { curvature: 0.0 };
            };
            self.1 = left;
            self.0.step(observation)
        }
    }

    for (track, _, _, exits) in TRACKS {
        // A lap of a circuit takes more than 12 s, the other courses less than 8 s.
        let steps = if is_circuit(track) { 1300 } else { 1000 };
        let fresh = || OneDrive(pure_pursuit(4.0), steps);
        let comparison = track
            .compare(fresh, || pure_pursuit(4.0))
            .expect("valid commands");
        for pair in comparison.pairs() {
            assert_eq!(pair.baseline, pair.candidate, "{track}");
            let expected = expected_outcome(pair.delay_ms(), exits);
            assert_eq!(pair.baseline.outcome, expected, "{track}");
        }
    }
}

#[test]
fn logs_name_their_track_and_replay_exactly() {
    for (track, version, ..) in TRACKS {
        for lookahead in [2.0, 4.0] {
            for delay_ms in delays() {
                let case = format!("{track}, {lookahead} m, {delay_ms} ms");
                let mut controller = pure_pursuit(lookahead);
                let recording = track
                    .record(&mut controller, delay_ms)
                    .expect("valid commands");
                assert_eq!(recording.track(), track, "{case}");
                assert_eq!(
                    recording.run(),
                    track
                        .simulate(&mut controller, delay_ms)
                        .expect("valid commands"),
                    "{case}"
                );

                let log = recording.to_log();
                assert_eq!(log[8..10], [version, 0], "{case}");
                let replayed = replay(&log).expect("valid log");
                assert_eq!(replayed.track(), track, "{case}");
                assert_eq!(replayed.samples(), recording.samples(), "{case}");
                assert_eq!(replayed.controls(), recording.controls(), "{case}");
                assert_eq!(
                    replayed.checkpoint_times_ms(),
                    recording.checkpoint_times_ms(),
                    "{case}"
                );
                if !is_circuit(track) {
                    assert_eq!(recording.checkpoint_times_ms(), [0; 0], "{case}");
                }
                assert!(replayed == recording, "{case}");
                assert_eq!(replayed.to_log(), log, "{case}");
            }
        }
    }
}

/// The same bytes mean another drive under another version, so the version alone
/// must choose the track. Turning hard left leaves all five roads.
#[test]
fn the_version_alone_selects_the_track() {
    let log = |version: u16, requests: &[f64]| {
        let mut log = b"unitlap\0".to_vec();
        log.extend(version.to_le_bytes());
        log.extend(20_u16.to_le_bytes());
        log.extend(11.0_f64.to_le_bytes());
        log.extend((requests.len() as u16).to_le_bytes());
        log.extend(requests.iter().flat_map(|request| request.to_le_bytes()));
        log
    };
    // All of them leave the first straight after 50 ticks, before the first turn.
    let logs = [1, 2, 3, 4, 6].map(|version| replay(&log(version, &[2.5; 50])).expect("valid log"));
    assert_eq!(
        logs.each_ref().map(|recording| recording.track()),
        [
            Track::LeftCorner,
            Track::RightCorner,
            Track::SBend,
            Track::Oval,
            Track::Chicane
        ]
    );
    for other in &logs[1..] {
        assert_eq!(logs[0].samples(), other.samples());
        assert!(logs[0] != *other);
    }

    for rejected in [0, 5, 7, 256, 512, 768, 1024, 1536, u16::MAX] {
        let error = replay(&log(rejected, &[2.5; 50])).expect_err("unknown version");
        assert!(matches!(
            error,
            ReplayError::UnsupportedVersion { version } if version == rejected
        ));
        assert_eq!(
            error.to_string(),
            format!("unsupported log version {rejected}: expected 1, 2, 3, 4 or 6")
        );
    }

    // A drive to the finish does not fit another track.
    let mut saved = Track::RightCorner
        .record(&mut pure_pursuit(4.0), 0)
        .expect("valid commands")
        .to_log();
    for other in [1, 3, 4, 6] {
        saved[8] = other;
        assert!(matches!(
            replay(&saved),
            Err(ReplayError::UnusedRequests { .. })
        ));
    }
}

#[test]
fn errors_are_the_same_on_every_track() {
    for (track, ..) in TRACKS {
        for rejected in [1, 155, 201, 210, usize::MAX] {
            for result in [
                track.simulate(&mut Unreachable, rejected),
                track
                    .record(&mut Unreachable, rejected)
                    .map(|recording| recording.run()),
            ] {
                assert!(matches!(
                    result,
                    Err(RunError::UnsupportedDelay { delay_ms }) if delay_ms == rejected
                ));
            }
        }
        for error in [
            track.simulate(&mut FailsAt(3), 200).err(),
            track.record(&mut FailsAt(3), 200).err(),
        ] {
            assert!(matches!(
                error,
                Some(RunError::InvalidCommand { curvature, seconds: 0.02 }) if curvature.is_nan()
            ));
        }
        let error = track
            .compare(|| pure_pursuit(4.0), || FailsAt(3))
            .expect_err("invalid command");
        assert!(matches!(
            error,
            CompareError {
                side: Side::Candidate,
                delay_ms: 0,
                source: RunError::InvalidCommand { .. },
            }
        ));
    }
}

#[test]
fn the_free_functions_drive_on_the_left_corner() {
    let track = Track::LeftCorner;
    for delay_ms in delays() {
        assert_eq!(
            simulate(&mut pure_pursuit(2.0), delay_ms).expect("valid commands"),
            track
                .simulate(&mut pure_pursuit(2.0), delay_ms)
                .expect("valid commands")
        );
    }
    let recording = record(&mut pure_pursuit(2.0), 160).expect("valid commands");
    assert_eq!(recording.track(), track);
    assert!(
        recording
            == track
                .record(&mut pure_pursuit(2.0), 160)
                .expect("valid commands")
    );
    let (short, long) = (|| pure_pursuit(2.0), || pure_pursuit(4.0));
    assert_eq!(
        compare(short, long).expect("valid commands"),
        track.compare(short, long).expect("valid commands")
    );
}

#[test]
fn the_readme_shows_the_measured_results() {
    let readme = include_str!("../README.md");
    for (track, ..) in TRACKS {
        let comparison = track
            .compare(|| pure_pursuit(2.0), || pure_pursuit(4.0))
            .expect("valid commands");
        let finishes = |run: fn(&Pair) -> Run| {
            let runs = comparison.pairs().iter().map(run);
            runs.filter(|run| run.outcome == Outcome::Finish).count()
        };
        let at_160 = comparison.pairs()[16];
        let row = format!(
            "| {track} | {}/21 | {}/21 | {} at {:.3} s | {} at {:.3} s |\n",
            finishes(|pair| pair.baseline),
            finishes(|pair| pair.candidate),
            at_160.baseline.outcome,
            at_160.baseline.seconds,
            at_160.candidate.outcome,
            at_160.candidate.seconds
        );
        assert!(readme.contains(&row), "{row}");
    }
}
