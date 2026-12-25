//! Records, saves and replays drives with changing speed as another crate would.

use std::error::Error;

use unitlap::{
    Controller, DriveCommand, DriveError, DriveRecording, DriveReplayError, Observation, Outcome,
    PurePursuit, ReplayError, Track, record, replay, replay_drive,
};

// Offsets in a log.
const VERSION: usize = 8;
const TRACK: usize = 10;
const DELAY: usize = 12;
const COUNT: usize = 14;
const REQUESTS: usize = 16;

fn supported_delays() -> impl Iterator<Item = usize> {
    (0..=200).step_by(10)
}

/// Records a controller, and checks everything that has to hold for any drive: the
/// controller sees and gets what is recorded, `drive` has the same result, every speed
/// and distance follows from the requests, and a replay is the same to the last bit.
fn record_checked(
    track: Track,
    delay_ms: usize,
    mut controller: impl FnMut(usize, &Observation) -> DriveCommand,
) -> DriveRecording {
    let case = format!("{track} at {delay_ms} ms");
    let mut seen = Vec::new();
    let recording = track
        .record_drive(
            |observation| {
                let command = controller(seen.len(), observation);
                seen.push((*observation, command));
                command
            },
            delay_ms,
        )
        .expect("valid commands");

    let mut requests = seen.iter().map(|(_, command)| *command);
    let run = track
        .drive(|_| requests.next().expect("as many calls"), delay_ms)
        .expect("valid commands");
    assert_eq!(requests.count(), 0, "{case}");
    assert_eq!(recording.run(), run, "{case}");
    assert_eq!(recording.track(), track);

    check_ticks(&recording, &seen, &case);
    check_motion(&recording, &case);

    let log = recording.to_log();
    assert_eq!(log.len(), 16 + 16 * seen.len());
    let replayed = replay_drive(&log).unwrap_or_else(|error| panic!("{case}: {error}"));
    assert_eq!(replayed, recording, "{case}");
    assert!(bits(&replayed) == bits(&recording), "{case}");
    assert_eq!(replayed.to_log(), log, "{case}");
    recording
}

/// Every number of a recording, so that a comparison also sees the sign of a zero.
fn bits(recording: &DriveRecording) -> Vec<u64> {
    let run = recording.run();
    let mut numbers = vec![run.seconds, run.min_clearance];
    for sample in recording.samples() {
        let pose = sample.pose;
        numbers.extend([pose.x, pose.y, pose.heading, sample.clearance]);
    }
    for control in recording.controls() {
        numbers.extend([control.requested, control.applied]);
    }
    numbers.extend(recording.speeds());
    numbers.extend(recording.requested_accelerations());
    numbers.into_iter().map(f64::to_bits).collect()
}

/// One entry per call of the controller, with its requests as they were made.
fn check_ticks(recording: &DriveRecording, seen: &[(Observation, DriveCommand)], case: &str) {
    let (controls, accelerations) = (recording.controls(), recording.requested_accelerations());
    assert_eq!(controls.len(), seen.len(), "{case}");
    assert_eq!(accelerations.len(), seen.len(), "{case}");
    for (tick, (observation, command)) in seen.iter().enumerate() {
        let control = controls[tick];
        assert_eq!(control.time_ms, 10 * tick);
        assert_eq!(control.requested.to_bits(), command.curvature.to_bits());
        assert_eq!(
            accelerations[tick].to_bits(),
            command.acceleration.to_bits()
        );
        let sample = recording.samples()[control.time_ms];
        assert_eq!(sample.pose, observation.pose, "{case}, tick {tick}");
        let speed = recording.speeds()[control.time_ms];
        assert_eq!(
            speed.to_bits(),
            observation.speed.to_bits(),
            "{case}, {tick}"
        );
    }
}

/// Speed and distance after `seconds` with the acceleration within its limits, from
/// `v = v₀ + a t` and `v² = v₀² + 2 a s`.
fn motion(speed: f64, acceleration: f64, seconds: f64) -> (f64, f64) {
    let free = speed + acceleration * seconds;
    let end = free.clamp(0.0, 20.0);
    if end == free {
        return (end, (speed + end) / 2.0 * seconds);
    }
    let changing = (end - speed) / acceleration;
    let before = (end * end - speed * speed) / (2.0 * acceleration);
    (end, before + end * (seconds - changing))
}

/// Works out every millisecond again from the state at its control tick, up to the end
/// of the drive, which is usually within a tick.
fn check_motion(recording: &DriveRecording, case: &str) {
    let (samples, speeds) = (recording.samples(), recording.speeds());
    let (run, controls) = (recording.run(), recording.controls());
    let end = samples.len() - 1;
    assert_eq!(speeds.len(), samples.len(), "{case}");
    assert_eq!(end as f64 / 1000.0, run.seconds, "{case}");
    assert_eq!(controls.len(), end.div_ceil(10), "{case}");
    assert_eq!(speeds[0], 11.0);

    let mut lowest = samples[0].clearance;
    for time_ms in 1..=end {
        let tick = (time_ms - 1) / 10;
        let case = format!("{case}, {time_ms} ms");
        let start = speeds[10 * tick];
        let acceleration = recording.requested_accelerations()[tick].clamp(-8.0, 4.0);
        let part = (time_ms - 10 * tick) as f64 / 1000.0;
        let (speed, distance) = motion(start, acceleration, part);
        assert!((0.0..=20.0).contains(&speeds[time_ms]), "{case}");
        assert!((speeds[time_ms] - speed).abs() < 1e-12, "{case}");

        // The heading turns by the applied curvature times the distance.
        let requested = tick
            .checked_sub(run.delay_ms / 10)
            .map_or(0.0, |earlier| controls[earlier].requested);
        let highest = start.max(motion(start, acceleration, 0.01).0);
        let limit = f64::min(0.25, 10.0 / (highest * highest));
        let applied = controls[tick].applied;
        assert!(
            (applied - requested.clamp(-limit, limit)).abs() < 1e-12,
            "{case}"
        );
        let (from, to) = (samples[10 * tick].pose, samples[time_ms].pose);
        assert!(
            (to.heading - from.heading - applied * distance).abs() < 1e-12,
            "{case}"
        );
        let half = (to.heading - from.heading) / 2.0;
        let bend = if half == 0.0 { 1.0 } else { half.sin() / half };
        let chord = (to.x - from.x).hypot(to.y - from.y);
        assert!((chord - distance * bend).abs() < 1e-12, "{case}");

        assert_eq!(samples[time_ms].time_ms, time_ms);
        lowest = lowest.min(samples[time_ms].clearance);
        let is_exit = time_ms == end && run.outcome == Outcome::Exit;
        assert_eq!(samples[time_ms].clearance < 0.0, is_exit, "{case}");
    }
    assert_eq!(lowest, run.min_clearance, "{case}");
}

/// Steers with the reference controller and approaches a speed.
fn towards(speed: impl Fn(&Observation) -> f64) -> impl FnMut(usize, &Observation) -> DriveCommand {
    let mut steering = PurePursuit::new(4.0).expect("valid lookahead");
    move |_, observation| {
        let curvature = steering.step(observation).curvature;
        DriveCommand::new(curvature, 4.0 * (speed(observation) - observation.speed))
    }
}

#[test]
fn driven_laps_and_corners_are_recorded_and_replayed_exactly() {
    let mut outcomes = Vec::new();
    for &track in Track::ALL {
        for delay_ms in supported_delays() {
            // Slower in the turns, too fast for them, and hardly moving.
            let turns = |observation: &Observation| {
                let is_straight = observation.pose.heading.sin().abs() < 0.01;
                if is_straight { 13.0 } else { 9.0 }
            };
            for recording in [
                record_checked(track, delay_ms, towards(turns)),
                record_checked(track, delay_ms, towards(|_| 20.0)),
                record_checked(track, delay_ms, towards(|_| 1.0)),
            ] {
                outcomes.push(recording.run().outcome);
                let passed = recording.checkpoint_times_ms();
                assert!(passed.is_sorted());
                if !matches!(track, Track::Oval | Track::Chicane) {
                    assert!(passed.is_empty());
                }
            }
        }
    }
    for outcome in [Outcome::Finish, Outcome::Exit, Outcome::Timeout] {
        assert!(outcomes.contains(&outcome), "no {outcome}");
    }
}

#[test]
fn varied_and_extreme_requests_are_recorded_and_replayed_exactly() {
    let accelerations = [
        f64::MIN,
        -7.7,
        3.3,
        0.0,
        -1e-300,
        f64::MIN_POSITIVE,
        -9.0,
        1e-9,
        -0.0,
        f64::MAX,
        -8.0,
        f64::from_bits(1),
        -6.1,
    ];
    let curvatures = [
        f64::MAX,
        -0.02,
        f64::MIN,
        0.3,
        -0.3,
        1e-300,
        0.24,
        -0.09,
        -0.0,
    ];
    let mut restarts = 0;
    for &track in Track::ALL {
        for delay_ms in supported_delays() {
            for held in [1, 3] {
                let recording = record_checked(track, delay_ms, |tick, _| {
                    DriveCommand::new(
                        curvatures[tick % curvatures.len()],
                        accelerations[(tick / held) % accelerations.len()],
                    )
                });
                let moves_off = |pair: &&[f64]| pair[0] == 0.0 && pair[1] > 0.0;
                restarts += recording.speeds().windows(2).filter(moves_off).count();
            }
        }
    }
    assert!(restarts > 0);
}

#[test]
fn a_vehicle_stops_between_two_samples_and_moves_off_again() {
    let recording = record_checked(Track::LeftCorner, 0, |tick, _| {
        DriveCommand::new(0.0, if tick < 200 { -7.0 } else { 1e6 })
    });
    let speeds = recording.speeds();
    // 11 / 7 s is 1571.4 ms.
    assert!((speeds[1571] - 0.003).abs() < 1e-12);
    assert!(speeds[1572..=2000].iter().all(|&speed| speed == 0.0));
    assert_eq!(recording.requested_accelerations()[199], -7.0);
    let waiting = &recording.samples()[1572..=2000];
    assert!(waiting.iter().all(|sample| sample.pose == waiting[0].pose));
    // Moves off with 4 m/s² from the tick at 2 s on.
    assert!((speeds[2001] - 0.004).abs() < 1e-12);
    assert_eq!(recording.requested_accelerations()[200], 1e6);
    assert_eq!(recording.run().outcome, Outcome::Exit);
}

#[test]
fn the_highest_speed_is_held_until_the_drive_ends_within_a_tick() {
    // On the left corner the last straight is long enough to get from 12.11 to 20 m/s.
    let mut steering = PurePursuit::new(4.0).expect("valid lookahead");
    let recording = record_checked(Track::LeftCorner, 0, |_, observation| {
        let acceleration = if observation.pose.y < 14.5 {
            (12.11 - observation.speed) / 0.01
        } else {
            f64::MAX
        };
        DriveCommand::new(steering.step(observation).curvature, acceleration)
    });
    let speeds = recording.speeds();
    let reached = speeds.iter().position(|&speed| speed == 20.0);
    let reached = reached.expect("reaches the highest speed");
    // Only a part of this millisecond was left to accelerate in.
    let last_change = speeds[reached] - speeds[reached - 1];
    assert!(
        last_change > 1e-6 && last_change < 0.004 - 1e-6,
        "{last_change}"
    );
    assert!(speeds[reached..].iter().all(|&speed| speed == 20.0));
    assert_eq!(recording.requested_accelerations().last(), Some(&f64::MAX));
    assert_eq!(recording.run().outcome, Outcome::Finish);
    assert_ne!((speeds.len() - 1) % 10, 0, "ends within a tick");
}

#[test]
fn the_longest_drive_has_the_longest_log() {
    let recording = record_checked(Track::SBend, 200, |_, _| DriveCommand::new(0.0, -8.0));
    let run = recording.run();
    assert_eq!((run.outcome, run.seconds), (Outcome::Timeout, 15.0));
    assert_eq!(recording.samples().len(), 15_001);
    assert_eq!(recording.speeds().last(), Some(&0.0));
    assert_eq!(recording.controls()[1499].time_ms, 14_990);
    assert_eq!(recording.to_log().len(), 24_016);
}

#[test]
fn no_acceleration_is_recorded_like_a_drive_at_constant_speed() {
    for &track in Track::ALL {
        for delay_ms in supported_delays() {
            let mut steering = PurePursuit::new(2.0).expect("valid lookahead");
            let constant = track.record(&mut steering, delay_ms).expect("valid run");
            let recording = record_checked(track, delay_ms, |_, observation| {
                DriveCommand::new(steering.step(observation).curvature, 0.0)
            });
            assert_eq!(recording.run(), constant.run());
            assert_eq!(recording.samples(), constant.samples());
            assert_eq!(recording.controls(), constant.controls());
            let passed = recording.checkpoint_times_ms();
            assert_eq!(passed, constant.checkpoint_times_ms());
            assert!(recording.speeds().iter().all(|&speed| speed == 11.0));
        }
    }
}

/// The gates of the oval in order, each at the first sample at or past its line.
#[test]
fn a_paced_lap_has_the_times_of_its_gates() {
    let recording = record_checked(
        Track::Oval,
        100,
        towards(|observation| {
            let is_straight = observation.pose.heading.sin().abs() < 0.01;
            if is_straight { 13.0 } else { 10.0 }
        }),
    );
    assert_eq!(recording.run().outcome, Outcome::Finish);
    let [first, second, third] = *recording.checkpoint_times_ms() else {
        panic!("a lap passes three checkpoints");
    };
    let end = recording.samples().len() - 1;
    let pose = |time_ms: usize| recording.samples()[time_ms].pose;
    assert!(first < second && second < third && third < end);
    assert!(pose(first - 1).y < 15.0 && pose(first).y >= 15.0 && pose(first).x > -1.2);
    assert!(pose(second - 1).x > -25.0 && pose(second).x <= -25.0 && pose(second).y > 28.0);
    assert!(pose(third - 1).y > 15.0 && pose(third).y <= 15.0 && pose(third).x < -48.0);
    assert!(pose(end - 1).x < -25.0 && pose(end).x >= -25.0 && pose(end).y < 2.0);
}

#[test]
fn invalid_input_gives_the_same_errors_as_drive() {
    for rejected in [1, 155, 201, 210, usize::MAX] {
        let error = Track::Oval
            .record_drive(|_| panic!("the controller should not be called"), rejected)
            .expect_err("unsupported delay");
        assert!(matches!(error, DriveError::UnsupportedDelay { delay_ms } if delay_ms == rejected));
    }
    for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for command in [(value, 0.0), (0.0, value), (value, f64::NAN)] {
            let controller = || {
                let mut calls = 0;
                move |_: &Observation| {
                    calls += 1;
                    let (curvature, acceleration) = if calls == 4 { command } else { (0.0, 0.0) };
                    DriveCommand::new(curvature, acceleration)
                }
            };
            let recorded = Track::SBend.record_drive(controller(), 200);
            let driven = Track::SBend.drive(controller(), 200);
            let (recorded, driven) = (recorded.expect_err("invalid"), driven.expect_err("invalid"));
            assert_eq!(recorded.to_string(), driven.to_string());
            assert!(recorded.to_string().contains("at 0.03 s"));
        }
    }
}

/// Writes a log by hand, without the library.
fn log(track: u16, delay_ms: u16, requests: &[(f64, f64)]) -> Vec<u8> {
    let mut log = b"unitlap\0\x05\x00".to_vec();
    for number in [track, delay_ms, requests.len() as u16] {
        log.extend(number.to_le_bytes());
    }
    for (curvature, acceleration) in requests {
        log.extend(curvature.to_le_bytes());
        log.extend(acceleration.to_le_bytes());
    }
    log
}

fn with(log: &[u8], offset: usize, bytes: &[u8]) -> Vec<u8> {
    let mut changed = log.to_vec();
    changed[offset..offset + bytes.len()].copy_from_slice(bytes);
    changed
}

fn rejection(log: &[u8]) -> DriveReplayError {
    replay_drive(log).expect_err("the log should be rejected")
}

/// Turns left beyond the limit and accelerates, which leaves the road early.
fn saved() -> Vec<u8> {
    Track::LeftCorner
        .record_drive(|_| DriveCommand::new(2.5, 2.0), 20)
        .expect("valid commands")
        .to_log()
}

/// Fixes version 5 of the format. If this has to change, so does the version.
#[test]
fn a_version_5_log_keeps_its_bytes_and_its_meaning() {
    let mut expected = vec![
        b'u', b'n', b'i', b't', b'l', b'a', b'p', 0, // format
        5, 0, // version
        1, 0, // track
        20, 0, // delay
        49, 0, // number of requests
    ];
    for _ in 0..49 {
        expected.extend([0, 0, 0, 0, 0, 0, 0x04, 0x40]); // 2.5 1/m
        expected.extend([0, 0, 0, 0, 0, 0, 0x00, 0x40]); // 2 m/s²
    }
    assert_eq!(saved(), expected);

    let recording = replay_drive(&expected).expect("valid log");
    assert_eq!(recording.track(), Track::LeftCorner);
    assert_eq!(recording.run().delay_ms, 20);
    assert_eq!(recording.run().outcome, Outcome::Exit);
    assert!((recording.speeds()[480] - 11.96).abs() < 1e-9);
    assert_eq!(recording.controls()[1].applied, 0.0);
    let highest = 11.0 + 2.0 * 0.03;
    assert!((recording.controls()[2].applied - 10.0 / (highest * highest)).abs() < 1e-12);

    for (number, track) in [
        (1, Track::LeftCorner),
        (2, Track::RightCorner),
        (3, Track::SBend),
        (4, Track::Oval),
        (5, Track::Chicane),
    ] {
        let recording = track.record_drive(|_| DriveCommand::new(0.0, 0.0), 0);
        let log = recording.expect("valid commands").to_log();
        assert_eq!(log[TRACK..DELAY], [number, 0]);
        assert_eq!(replay_drive(&log).expect("valid log").track(), track);
    }
}

#[test]
fn neither_kind_of_log_is_taken_for_the_other() {
    let error = replay(&saved()).expect_err("another version");
    assert!(matches!(
        error,
        ReplayError::UnsupportedVersion { version: 5 }
    ));
    // Version 5 lies between those of the constant speed.
    let versions = [1, 2, 3, 4, 6];
    assert_eq!(versions.len(), Track::ALL.len());
    for (version, &track) in versions.into_iter().zip(Track::ALL) {
        let mut steering = PurePursuit::new(4.0).expect("valid lookahead");
        let constant = track.record(&mut steering, 100).expect("valid run");
        let error = rejection(&constant.to_log());
        assert!(
            matches!(error, DriveReplayError::UnsupportedVersion { version: v } if v == version)
        );
        assert_eq!(
            error.to_string(),
            format!(
                "unsupported log version {version}: expected 5, \
                 and this is a drive at constant speed"
            )
        );
    }
}

#[test]
fn every_incomplete_or_extended_log_is_rejected() {
    let saved = saved();
    for length in 0..saved.len() {
        let error = rejection(&saved[..length]);
        if length < VERSION {
            assert!(matches!(error, DriveReplayError::NotALog), "{length}");
        } else {
            assert!(matches!(error, DriveReplayError::Truncated), "{length}");
        }
    }
    for extra in [1, 8, 16, 100_000] {
        let mut extended = saved.clone();
        extended.resize(saved.len() + extra, 0);
        let error = rejection(&extended);
        assert!(matches!(error, DriveReplayError::TrailingBytes { count } if count == extra));
    }
}

#[test]
fn a_replay_uses_exactly_the_requests_in_the_log() {
    for (count, unused) in [(50, 1), (1500, 1451)] {
        let error = rejection(&log(1, 20, &vec![(2.5, 2.0); count]));
        assert!(matches!(error, DriveReplayError::UnusedRequests { count } if count == unused));
    }
    for count in [0, 1, 48] {
        let error = rejection(&log(1, 20, &vec![(2.5, 2.0); count]));
        assert!(matches!(error, DriveReplayError::MissingRequests));
    }
    // The last curvature never applies, but both parts of it are kept.
    let end = saved().len();
    for value in [-0.0, f64::MAX, f64::MIN_POSITIVE] {
        let log = with(&saved(), end - 16, &value.to_le_bytes());
        let changed = replay_drive(&log).expect("valid log");
        let last = changed.controls().last().expect("a drive has controls");
        assert_eq!(last.requested.to_bits(), value.to_bits());
        assert_eq!(changed.to_log(), log);
    }
}

/// The drive would end after 49 requests, so a simulation alone never gets to these.
#[test]
fn every_request_is_checked_before_the_drive() {
    let is_tick = |seconds: f64, tick: usize| seconds == tick as f64 / 100.0;
    for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for tick in [48, 49, 60, 1499] {
            let mut requests = vec![(2.5, 2.0); 1500];
            requests[tick].1 = value;
            assert!(matches!(
                rejection(&log(1, 20, &requests)),
                DriveReplayError::InvalidDrive(DriveError::InvalidAcceleration { acceleration, seconds })
                    if acceleration.to_bits() == value.to_bits() && is_tick(seconds, tick)
            ));
            // The curvature comes first if both are invalid.
            requests[tick].0 = value;
            assert!(matches!(
                rejection(&log(1, 20, &requests)),
                DriveReplayError::InvalidDrive(DriveError::InvalidCurvature { curvature, seconds })
                    if curvature.to_bits() == value.to_bits() && is_tick(seconds, tick)
            ));
            // The delay comes before both.
            assert!(matches!(
                rejection(&log(1, 25, &requests)),
                DriveReplayError::InvalidDrive(DriveError::UnsupportedDelay { delay_ms: 25 })
            ));
        }
    }
}

#[test]
fn replay_errors_say_what_is_wrong() {
    let saved = saved();
    let constant = record(&mut PurePursuit::new(4.0).expect("valid lookahead"), 0);
    let constant = constant.expect("valid run").to_log();
    let number = |value: f64| value.to_le_bytes();
    for (log, message) in [
        (Vec::new(), "not a unitlap log"),
        (with(&saved, 0, b"U"), "not a unitlap log"),
        (
            with(&saved, VERSION, &[7]),
            "unsupported log version 7: expected 5",
        ),
        (
            with(&saved, VERSION, &[0, 5]),
            "unsupported log version 1280: expected 5",
        ),
        (
            constant,
            "unsupported log version 1: expected 5, and this is a drive at constant speed",
        ),
        (
            with(&saved, TRACK, &[0]),
            "unknown track 0: expected 1, 2, 3, 4 or 5",
        ),
        (
            with(&saved, TRACK, &[6]),
            "unknown track 6: expected 1, 2, 3, 4 or 5",
        ),
        (
            with(&saved, TRACK, &[1, 1]),
            "unknown track 257: expected 1, 2, 3, 4 or 5",
        ),
        (
            with(&saved, DELAY, &[25]),
            "unsupported steering delay of 25 ms: expected a multiple of 10 from 0 to 200",
        ),
        (
            with(&saved, DELAY, &[210]),
            "unsupported steering delay of 210 ms: expected a multiple of 10 from 0 to 200",
        ),
        (saved[..100].to_vec(), "the log is incomplete"),
        (
            [&saved[..], b"more"].concat(),
            "unexpected data after the log: 4 bytes",
        ),
        (
            log(1, 0, &[(0.0, 0.0); 1501]),
            "the log header declares 1501 requests: expected at most 1500",
        ),
        (
            // The header declares far more than follow.
            with(&saved, COUNT, &[255, 255]),
            "the log header declares 65535 requests: expected at most 1500",
        ),
        (
            log(1, 0, &[]),
            "the log has too few requests: the drive has not ended",
        ),
        (
            log(1, 20, &[(2.5, 2.0); 52]),
            "the log has too many requests: the drive ended with 3 unused",
        ),
        (
            with(&saved, REQUESTS + 3 * 16, &number(f64::NAN)),
            "the log requests a curvature of NaN at 0.03 s: expected a finite number",
        ),
        (
            with(&saved, REQUESTS + 8, &number(f64::NEG_INFINITY)),
            "the log requests an acceleration of -inf at 0.00 s: expected a finite number",
        ),
        (
            // Would never have applied.
            with(&saved, saved.len() - 16, &number(f64::INFINITY)),
            "the log requests a curvature of inf at 0.48 s: expected a finite number",
        ),
        (
            with(&saved, saved.len() - 8, &number(f64::NAN)),
            "the log requests an acceleration of NaN at 0.48 s: expected a finite number",
        ),
    ] {
        let error: Box<dyn Error> = rejection(&log).into();
        assert_eq!(error.to_string(), message);
    }
}
