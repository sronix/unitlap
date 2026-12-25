//! Records, saves and replays drives as another crate would.

use std::cell::Cell;

use unitlap::{
    CONTROL_PERIOD_MS, Command, Controller, MAX_DELAY_MS, Observation, Outcome, PurePursuit,
    Recording, ReplayError, RunError, record, replay, simulate,
};

/// Curvature limit in 1/m at 11 m/s.
const LIMIT: f64 = 10.0 / (11.0 * 11.0);

// Offsets in a log.
const VERSION: usize = 8;
const DELAY: usize = 10;
const SPEED: usize = 12;
const COUNT: usize = 20;
const REQUESTS: usize = 22;

/// Remembers its previous error and counts its calls where the test can see
/// them.
struct Damped<'a> {
    previous_error: Option<f64>,
    calls: &'a Cell<usize>,
}

impl<'a> Damped<'a> {
    fn new(calls: &'a Cell<usize>) -> Self {
        Self {
            previous_error: None,
            calls,
        }
    }
}

impl Controller for Damped<'_> {
    fn step(&mut self, observation: &Observation) -> Command {
        let pose = observation.pose;
        let (x, y) = observation.target(2.0);
        let error = (y - pose.y).atan2(x - pose.x) - pose.heading;
        let change = error - self.previous_error.unwrap_or(error);
        self.previous_error = Some(error);
        self.calls.set(self.calls.get() + 1);
        Command {
            curvature: error + 10.0 * change,
        }
    }
}

/// Swings past the curvature limit in both directions and keeps what it sees.
#[derive(Default)]
struct Swing {
    requests: Vec<f64>,
    observations: Vec<Observation>,
}

impl Controller for Swing {
    fn step(&mut self, observation: &Observation) -> Command {
        let curvature = 0.03 * ((self.requests.len() % 11) as f64 - 5.0);
        self.requests.push(curvature);
        self.observations.push(*observation);
        Command { curvature }
    }
}

/// Always requests the same curvature.
struct Constant(f64);

impl Controller for Constant {
    fn step(&mut self, _: &Observation) -> Command {
        Command { curvature: self.0 }
    }
}

struct Unreachable;

impl Controller for Unreachable {
    fn step(&mut self, _: &Observation) -> Command {
        panic!("the controller should not be called");
    }
}

fn pure_pursuit(lookahead: f64) -> PurePursuit {
    PurePursuit::new(lookahead).expect("valid lookahead")
}

fn supported_delays() -> impl Iterator<Item = usize> {
    (0..=MAX_DELAY_MS).step_by(CONTROL_PERIOD_MS)
}

/// Every number of a recording, so that a comparison also sees the sign of a
/// zero.
fn bits(recording: &Recording) -> Vec<u64> {
    let run = recording.run();
    let mut bits = vec![
        run.delay_ms as u64,
        run.outcome as u64,
        run.seconds.to_bits(),
        run.min_clearance.to_bits(),
        recording.speed().to_bits(),
    ];
    for sample in recording.samples() {
        let pose = sample.pose;
        bits.push(sample.time_ms as u64);
        bits.extend([pose.x, pose.y, pose.heading, sample.clearance].map(f64::to_bits));
    }
    for control in recording.controls() {
        bits.push(control.time_ms as u64);
        bits.extend([control.requested, control.applied].map(f64::to_bits));
    }
    bits.extend(recording.checkpoint_times_ms().iter().map(|&ms| ms as u64));
    bits
}

/// Writes a log by hand, without the library.
fn log(speed: f64, delay_ms: u16, requests: &[f64]) -> Vec<u8> {
    let mut log = b"unitlap\0\x01\x00".to_vec();
    log.extend(delay_ms.to_le_bytes());
    log.extend(speed.to_le_bytes());
    log.extend((requests.len() as u16).to_le_bytes());
    log.extend(requests.iter().flat_map(|request| request.to_le_bytes()));
    log
}

fn with(log: &[u8], offset: usize, bytes: &[u8]) -> Vec<u8> {
    let mut changed = log.to_vec();
    changed[offset..offset + bytes.len()].copy_from_slice(bytes);
    changed
}

fn rejection(log: &[u8]) -> ReplayError {
    replay(log).expect_err("the log should be rejected")
}

#[test]
fn a_stateful_controller_is_called_once_per_tick_and_never_by_a_replay() {
    for delay_ms in supported_delays() {
        let calls = Cell::new(0);
        let recording = record(&mut Damped::new(&calls), delay_ms).expect("valid run");
        let recorded_calls = calls.replace(0);
        assert_eq!(recorded_calls, recording.controls().len());

        let run = simulate(&mut Damped::new(&calls), delay_ms).expect("valid run");
        assert_eq!(recording.run(), run);
        assert_eq!(calls.replace(0), recorded_calls);

        let mut log = recording.to_log();
        for _ in 0..3 {
            let replayed = replay(&log).expect("valid log");
            assert!(bits(&replayed) == bits(&recording), "{delay_ms} ms");
            assert_eq!(replayed, recording);
            let saved_again = replayed.to_log();
            assert_eq!(saved_again, log);
            log = saved_again;
        }
        assert_eq!(calls.get(), 0);
    }
}

#[test]
fn the_failing_drive_is_sampled_from_the_start_through_the_exit() {
    let recording = record(&mut pure_pursuit(2.0), 160).expect("valid run");
    let run = recording.run();
    assert_eq!((run.delay_ms, run.outcome), (160, Outcome::Exit));
    assert_eq!(run.seconds, 4.329);
    assert_eq!(recording.speed(), 11.0);

    let samples = recording.samples();
    assert_eq!(samples.len(), 4330);
    for (time_ms, sample) in samples.iter().enumerate() {
        assert_eq!(sample.time_ms, time_ms);
        assert_eq!(sample.clearance < 0.0, time_ms == 4329, "{sample:?}");

        // The clearance belongs to this position, not to the run so far.
        let pose = sample.pose;
        let nearest = Observation::new(pose, 11.0).target(0.0);
        let offset = (pose.x - nearest.0).hypot(pose.y - nearest.1);
        assert!((sample.clearance - (1.1 - offset)).abs() < 1e-9);
    }
    let first = samples[0];
    assert_eq!(
        (first.pose.x, first.pose.y, first.pose.heading),
        (-25.0, 0.0, 0.0)
    );
    assert_eq!(first.clearance, 1.1);
    assert_eq!(samples[4329].clearance, run.min_clearance);

    // The last tick is at 4.32 s. Its request and the 15 before it never apply.
    let controls = recording.controls();
    assert_eq!(controls.len(), 433);
    assert_eq!(controls[432].time_ms, 4320);
    assert_eq!(
        controls[432].applied,
        controls[416].requested.clamp(-LIMIT, LIMIT)
    );
}

#[test]
fn a_finish_on_a_tick_boundary_has_no_extra_request() {
    let recording = record(&mut pure_pursuit(4.0), 160).expect("valid run");
    assert_eq!(recording.run().outcome, Outcome::Finish);
    assert_eq!(recording.run().seconds, 7.6);

    let [.., before, last] = recording.samples() else {
        panic!("a run has samples");
    };
    assert_eq!((before.time_ms, last.time_ms), (7599, 7600));
    assert!(before.pose.y < 50.0 && last.pose.y >= 50.0);
    assert!(last.clearance > 1.0);
    assert_eq!(recording.controls().len(), 760);
    assert_eq!(recording.controls()[759].time_ms, 7590);
}

#[test]
fn controls_line_up_with_the_samples_they_act_on() {
    for delay_ms in supported_delays() {
        let mut swing = Swing::default();
        let recording = record(&mut swing, delay_ms).expect("valid run");
        let (samples, controls) = (recording.samples(), recording.controls());
        assert_eq!(controls.len(), swing.requests.len());

        for (tick, control) in controls.iter().enumerate() {
            assert_eq!(control.time_ms, tick * CONTROL_PERIOD_MS);
            assert_eq!(control.requested, swing.requests[tick]);
            assert_eq!(samples[control.time_ms].pose, swing.observations[tick].pose);
            let applied = tick
                .checked_sub(delay_ms / CONTROL_PERIOD_MS)
                .map_or(0.0, |earlier| swing.requests[earlier].clamp(-LIMIT, LIMIT));
            assert_eq!(control.applied, applied, "tick {tick} at {delay_ms} ms");

            for step in samples[control.time_ms..]
                .windows(2)
                .take(CONTROL_PERIOD_MS)
            {
                let turned = step[1].pose.heading - step[0].pose.heading;
                assert!((turned - applied * 0.011).abs() < 1e-12);
            }
        }
        for limit in [LIMIT, -LIMIT] {
            assert!(controls.iter().any(|control| control.applied == limit));
        }

        let min_clearance = samples.iter().map(|sample| sample.clearance);
        assert_eq!(
            min_clearance.fold(f64::INFINITY, f64::min),
            recording.run().min_clearance
        );
        let replayed = replay(&recording.to_log()).expect("valid log");
        assert!(bits(&replayed) == bits(&recording), "{delay_ms} ms");
    }
}

#[test]
fn invalid_input_gives_the_same_errors_as_simulate() {
    for rejected in [1, 155, 201, 210, usize::MAX] {
        match record(&mut Unreachable, rejected) {
            Err(RunError::UnsupportedDelay { delay_ms }) => assert_eq!(delay_ms, rejected),
            other => panic!("{rejected} ms: {other:?}"),
        }
    }
    for rejected in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for delay_ms in [0, 200] {
            let recorded = record(&mut Constant(rejected), delay_ms).expect_err("invalid command");
            let simulated =
                simulate(&mut Constant(rejected), delay_ms).expect_err("invalid command");
            assert!(matches!(
                recorded,
                RunError::InvalidCommand { curvature, seconds: 0.0 }
                    if curvature.to_bits() == rejected.to_bits()
            ));
            assert_eq!(recorded.to_string(), simulated.to_string());
        }
    }
}

/// Fixes version 1 of the format. If this has to change, so does the version.
#[test]
fn a_version_1_log_keeps_its_bytes_and_its_meaning() {
    // A left turn far beyond the limit at 11 m/s with a delay of 20 ms.
    let mut saved = vec![
        b'u', b'n', b'i', b't', b'l', b'a', b'p', 0, // format
        1, 0, // version
        20, 0, // delay
        0, 0, 0, 0, 0, 0, 0x26, 0x40, // speed
        50, 0, // number of requests
    ];
    for _ in 0..50 {
        saved.extend([0, 0, 0, 0, 0, 0, 0x04, 0x40]); // 2.5
    }

    let recording = replay(&saved).expect("valid log");
    let run = recording.run();
    assert_eq!((run.delay_ms, run.outcome), (20, Outcome::Exit));
    assert_eq!(recording.speed(), 11.0);
    // The exit is where a circle with a 12.1 m radius has risen 1.1 m.
    let expected = 0.02 + 12.1 * (11.0_f64 / 12.1).acos() / 11.0;
    assert!(run.seconds >= expected && run.seconds < expected + 0.001);
    assert_eq!(recording.controls().len(), 50);
    for (tick, control) in recording.controls().iter().enumerate() {
        assert_eq!(control.requested, 2.5);
        assert_eq!(control.applied, if tick < 2 { 0.0 } else { LIMIT });
    }

    assert_eq!(recording.to_log(), saved);
    let recorded = record(&mut Constant(2.5), 20).expect("valid run");
    assert_eq!(recorded.to_log(), saved);
}

#[test]
fn a_replay_follows_the_requests_and_settings_in_the_log() {
    let recording = record(&mut pure_pursuit(2.0), 160).expect("valid run");
    let saved = recording.to_log();

    // A changed first request acts from 160 ms on.
    let changed = replay(&with(&saved, REQUESTS, &1e-6_f64.to_le_bytes())).expect("valid log");
    assert_eq!(changed.controls()[0].requested, 1e-6);
    assert_eq!(changed.controls()[16].applied, 1e-6);
    assert_eq!(changed.samples()[..=160], recording.samples()[..=160]);
    for (a, b) in changed.samples().iter().zip(recording.samples()).skip(161) {
        assert_ne!(a.pose, b.pose, "at {} ms", a.time_ms);
    }

    // The last request is still waiting when the run ends, and a negative zero
    // or a value far beyond the limit is kept as it is.
    let last = saved.len() - 8;
    for request in [-0.0, f64::MAX, f64::MIN_POSITIVE] {
        let log = with(&saved, last, &request.to_le_bytes());
        let changed = replay(&log).expect("valid log");
        assert_eq!(changed.samples(), recording.samples());
        let requested = changed.controls()[432].requested;
        assert_eq!(requested.to_bits(), request.to_bits());
        assert_eq!(changed.to_log(), log);
    }

    // Straight on, the disk leaves the road at x² + 15² = 16.1², and the lower
    // speed of the study's rival takes longer to get there.
    let distance = 25.0 + (16.1_f64.powi(2) - 15.0_f64.powi(2)).sqrt();
    for (speed, ticks) in [(11.0, 281), (9.5, 325)] {
        let straight = replay(&log(speed, 0, &vec![0.0; ticks])).expect("valid log");
        assert_eq!(straight.speed(), speed);
        let expected = distance / speed;
        let seconds = straight.run().seconds;
        assert!(seconds >= expected && seconds < expected + 0.001);
    }
}

#[test]
fn every_incomplete_or_extended_log_is_rejected() {
    let saved = record(&mut Constant(2.5), 20).expect("valid run").to_log();
    for length in 0..saved.len() {
        let error = rejection(&saved[..length]);
        if length < VERSION {
            assert!(matches!(error, ReplayError::NotALog), "{length}: {error:?}");
        } else {
            assert!(
                matches!(error, ReplayError::Truncated),
                "{length}: {error:?}"
            );
        }
    }
    for extra in [1, 7, 8, 9, 100_000] {
        let mut extended = saved.clone();
        extended.resize(saved.len() + extra, 0);
        let error = rejection(&extended);
        assert!(
            matches!(error, ReplayError::TrailingBytes { count } if count == extra),
            "{error:?}"
        );
    }
}

#[test]
fn unsupported_settings_and_counts_in_a_log_are_rejected() {
    let saved = record(&mut Constant(2.5), 20).expect("valid run").to_log();

    assert!(matches!(
        rejection(&with(&saved, 0, b"U")),
        ReplayError::NotALog
    ));
    for rejected in [0, 5, 7, 256, 512, 768, 1024, 1536, u16::MAX] {
        assert!(matches!(
            rejection(&with(&saved, VERSION, &rejected.to_le_bytes())),
            ReplayError::UnsupportedVersion { version } if version == rejected
        ));
    }
    for rejected in [1, 25, 210, u16::MAX] {
        assert!(matches!(
            rejection(&with(&saved, DELAY, &rejected.to_le_bytes())),
            ReplayError::InvalidRun(RunError::UnsupportedDelay { delay_ms })
                if delay_ms == usize::from(rejected)
        ));
    }
    for rejected in [0.0, -11.0, 10.0, 11.000001, f64::NAN, f64::INFINITY] {
        assert!(matches!(
            rejection(&with(&saved, SPEED, &rejected.to_le_bytes())),
            ReplayError::UnsupportedSpeed { speed } if speed.to_bits() == rejected.to_bits()
        ));
    }
    // The count is refused whether or not the requests are there.
    for rejected in [1501, u16::MAX] {
        for log in [
            with(&saved, COUNT, &rejected.to_le_bytes()),
            log(11.0, 0, &vec![0.0; rejected.into()]),
        ] {
            assert!(matches!(
                rejection(&log),
                ReplayError::TooManyRequests { count } if count == usize::from(rejected)
            ));
        }
    }
}

#[test]
fn requests_must_be_finite_and_last_exactly_until_the_end() {
    for (count, unused) in [(51, 1), (1500, 1450)] {
        assert!(matches!(
            rejection(&log(11.0, 20, &vec![2.5; count])),
            ReplayError::UnusedRequests { count } if count == unused
        ));
    }
    for count in [0, 1, 49] {
        assert!(matches!(
            rejection(&log(11.0, 20, &vec![2.5; count])),
            ReplayError::MissingRequests
        ));
    }
    for rejected in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        // The last one would never have applied.
        for (tick, time) in [(0, 0.0), (3, 0.03), (49, 0.49)] {
            let mut requests = [2.5; 50];
            requests[tick] = rejected;
            assert!(matches!(
                rejection(&log(11.0, 20, &requests)),
                ReplayError::InvalidRun(RunError::InvalidCommand { curvature, seconds })
                    if curvature.to_bits() == rejected.to_bits() && seconds == time
            ));
        }
    }
}

#[test]
fn replay_errors_say_what_is_wrong() {
    let saved = record(&mut Constant(2.5), 20).expect("valid run").to_log();
    for (log, message) in [
        (Vec::new(), "not a unitlap log"),
        (
            with(&saved, VERSION, &[5]),
            "unsupported log version 5: expected 1, 2, 3, 4 or 6",
        ),
        (saved[..100].to_vec(), "the log is incomplete"),
        (
            [&saved[..], b"more"].concat(),
            "unexpected data after the log: 4 bytes",
        ),
        (
            log(10.0, 0, &[]),
            "unsupported speed of 10 m/s: expected 11 or 9.5",
        ),
        (
            log(11.0, 0, &[0.0; 1501]),
            "the log header declares 1501 requests: expected at most 1500",
        ),
        (
            // The header declares far more than the 50 requests that follow.
            with(&saved, COUNT, &u16::MAX.to_le_bytes()),
            "the log header declares 65535 requests: expected at most 1500",
        ),
        (
            with(&saved, REQUESTS + 3 * 8, &f64::NAN.to_le_bytes()),
            "the log requests a curvature of NaN at 0.03 s: expected a finite number",
        ),
        (
            with(&saved, REQUESTS, &f64::NEG_INFINITY.to_le_bytes()),
            "the log requests a curvature of -inf at 0.00 s: expected a finite number",
        ),
        (
            log(11.0, 0, &[]),
            "the log has too few requests: the drive has not ended",
        ),
        (
            log(11.0, 20, &[2.5; 53]),
            "the log has too many requests: the drive ended with 3 unused",
        ),
        (
            log(11.0, 155, &[]),
            "unsupported steering delay of 155 ms: expected a multiple of 10 from 0 to 200",
        ),
    ] {
        assert_eq!(rejection(&log).to_string(), message);
    }
}
