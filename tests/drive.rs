//! Drives with changing speed as another crate would.
//!
//! The expected motion is worked out here from the limits in the documentation, with
//! `v = v₀ + a t`, `s = v₀ t + a t² / 2` and `v² = v₀² + 2 a s`.

use std::cell::Cell;
use std::error::Error;

use unitlap::{
    Controller, DriveCommand, DriveError, Observation, Outcome, PurePursuit, Run, Track,
};

/// Seconds between two calls of the controller.
const TICK: f64 = 0.01;
const DELAYS: std::ops::RangeInclusive<usize> = 0..=20;

fn pure_pursuit(lookahead: f64) -> PurePursuit {
    PurePursuit::new(lookahead).expect("valid lookahead")
}

/// Drives with requests that depend on the tick, and keeps what the controller sees
/// and asks for.
fn watch(
    track: Track,
    delay_ms: usize,
    mut request: impl FnMut(usize, &Observation) -> DriveCommand,
) -> (Run, Vec<(Observation, DriveCommand)>) {
    let mut seen = Vec::new();
    let run = track
        .drive(
            |observation| {
                let command = request(seen.len(), observation);
                seen.push((*observation, command));
                command
            },
            delay_ms,
        )
        .expect("valid commands");
    // One call at the beginning of every tick, whatever the speed.
    assert_eq!(seen.len(), (run.seconds / TICK - 1e-6).ceil() as usize);
    (run, seen)
}

/// Length of the arc between two observations, from the positions and the headings.
fn travelled(from: &Observation, to: &Observation) -> f64 {
    let (from, to) = (from.pose, to.pose);
    let chord = (to.x - from.x).hypot(to.y - from.y);
    let half = (to.heading - from.heading) / 2.0;
    if half == 0.0 {
        chord
    } else {
        chord * half / half.sin()
    }
}

/// Speed at the end of a tick, distance in it, and the time in ms at which the speed
/// reaches 0 or 20 m/s if that is during the tick.
fn motion(speed: f64, requested: f64) -> (f64, f64, Option<f64>) {
    let acceleration = requested.clamp(-8.0, 4.0);
    let bound = if acceleration < 0.0 { 0.0 } else { 20.0 };
    let until_bound = (bound - speed) / acceleration;
    if acceleration != 0.0 && until_bound < TICK {
        let before = (bound * bound - speed * speed) / (2.0 * acceleration);
        let distance = before + bound * (TICK - until_bound);
        (bound, distance, Some(until_bound * 1000.0))
    } else {
        let distance = speed * TICK + acceleration * TICK * TICK / 2.0;
        (speed + acceleration * TICK, distance, None)
    }
}

/// Checks every tick against [`motion`] and the steering limits, and returns the
/// moments within a tick, in ms, at which the speed reached a bound while changing.
fn check_motion(delay_ms: usize, seen: &[(Observation, DriveCommand)], case: &str) -> Vec<f64> {
    let mut reached = Vec::new();
    for (tick, pair) in seen.windows(2).enumerate() {
        let case = format!("{case}, tick {tick}");
        let ((from, command), (to, _)) = (&pair[0], &pair[1]);
        let (speed, distance, bound) = motion(from.speed, command.acceleration);
        assert!((0.0..=20.0).contains(&to.speed), "{case}: {}", to.speed);
        assert!((to.speed - speed).abs() < 1e-12, "{case}: {}", to.speed);
        let error = travelled(from, to) - distance;
        assert!(error.abs() < 1e-12, "{case}: {error} m");
        reached.extend(bound.filter(|&after| after > 1e-6));

        let requested = tick
            .checked_sub(delay_ms / 10)
            .map_or(0.0, |earlier| seen[earlier].1.curvature);
        let highest = from.speed.max(speed);
        let limit = f64::min(0.25, 10.0 / (highest * highest));
        let turned = to.pose.heading - from.pose.heading;
        let expected = requested.clamp(-limit, limit) * distance;
        assert!((turned - expected).abs() < 1e-12, "{case}: {turned} rad");
    }
    reached
}

/// Whether a time in ms is well between two of the checks made every millisecond.
fn is_between_checks(ms: f64) -> bool {
    (0.05..0.95).contains(&ms.fract())
}

#[test]
fn a_stop_between_two_checks_takes_the_braking_distance() {
    let (run, seen) = watch(Track::LeftCorner, 0, |_, _| DriveCommand::new(0.0, -7.0));
    // The speed is 0 after 11/7 s, which is 1.4 ms into the tick at 1.57 s.
    assert!((seen[157].0.speed - 0.01).abs() < 1e-12);
    assert!((seen[157].0.pose.x - (-25.0 + 11.0 * 1.57 - 3.5 * 1.57 * 1.57)).abs() < 1e-9);
    let stopped = seen[158].0;
    assert_eq!(stopped.speed, 0.0);
    assert!((stopped.pose.x - (-25.0 + 11.0 * 11.0 / 14.0)).abs() < 1e-9);

    // The controller is still called and the vehicle waits where it is.
    assert!(seen[158..].iter().all(|(later, _)| *later == stopped));
    assert_eq!(seen.len(), 1500);
    assert_eq!((run.outcome, run.seconds), (Outcome::Timeout, 15.0));
}

#[test]
fn a_vehicle_at_rest_does_not_turn_and_can_move_off_again() {
    for delay_ms in [0, 200] {
        for side in [1.0, -1.0] {
            // Brake with full steering, wait for 5 s and turn away slowly.
            let (_, seen) = watch(Track::LeftCorner, delay_ms, |tick, _| {
                let acceleration = if tick < 700 { f64::MIN } else { 0.5 };
                DriveCommand::new(if tick < 150 { 0.0 } else { side }, acceleration)
            });
            let case = format!("{delay_ms} ms, side {side}");
            check_motion(delay_ms, &seen, &case);
            let (stopped, _) = seen[150];
            assert_eq!(stopped.speed, 0.0, "{case}");
            for (later, _) in &seen[150..=700] {
                assert_eq!(*later, stopped, "{case}");
            }
            // After 1 s at 0.5 m/s² on a radius of 4 m.
            let (moving, _) = seen[800];
            assert!((moving.speed - 0.5).abs() < 1e-9, "{case}");
            let heading = side * 0.25 * 0.25;
            assert!((moving.pose.heading - heading).abs() < 1e-9, "{case}");
        }
    }
}

/// Slows down for the corner and accelerates as hard as possible after it, which
/// reaches the highest speed just before the finish.
#[test]
fn the_highest_speed_is_reached_between_two_checks_and_held() {
    let mut steering = pure_pursuit(4.0);
    let mut ticks_at_cap = 0;
    let (run, seen) = watch(Track::LeftCorner, 0, |_, observation| {
        let speed = observation.speed;
        ticks_at_cap += usize::from(speed == 20.0);
        let acceleration = if observation.pose.y < 14.5 {
            (12.13 - speed) / TICK
        } else if ticks_at_cap < 6 {
            // Goes on asking for more at the highest speed.
            f64::MAX
        } else {
            -1.0
        };
        DriveCommand::new(steering.step(observation).curvature, acceleration)
    });
    assert_eq!(run.outcome, Outcome::Finish);
    let reached = check_motion(0, &seen, "left corner");
    assert!(reached.iter().any(|&ms| is_between_checks(ms)));

    let first = seen
        .iter()
        .position(|(observation, _)| observation.speed == 20.0)
        .expect("reaches the highest speed");
    // Coasts at exactly 20 m/s, and can brake again right after that.
    assert!((travelled(&seen[first].0, &seen[first + 5].0) - 1.0).abs() < 1e-6);
    assert_eq!(seen[first + 5].0.speed, 20.0);
    assert!((seen[first + 6].0.speed - 19.99).abs() < 1e-12);
}

#[test]
fn every_tick_follows_the_limits_at_every_delay() {
    // Extreme, tiny and ordinary requests. Together they brake more than they
    // accelerate, so the vehicle stops, waits and moves off several times.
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
        0.0,
    ];
    let mut reached = Vec::new();
    for &track in Track::ALL {
        for delay in DELAYS {
            let delay_ms = 10 * delay;
            let (_, seen) = watch(track, delay_ms, |tick, _| {
                DriveCommand::new(
                    curvatures[tick % curvatures.len()],
                    accelerations[(tick / 3) % accelerations.len()],
                )
            });
            assert!(seen.len() > 100);
            reached.extend(check_motion(delay_ms, &seen, &format!("{track}, {delay}")));
        }
    }
    // Among them are stops between two checks.
    assert!(reached.iter().any(|&ms| is_between_checks(ms)));
}

/// The limit on the curvature follows the speed at which a request takes effect, not
/// the one at which it was made.
#[test]
fn delayed_steering_is_limited_by_the_speed_when_it_applies() {
    for (acceleration, highest) in [
        // From 0.2 to 0.21 s. The highest speed is at the start when braking and at the
        // end when accelerating.
        (-8.0, 11.0 - 8.0 * 0.2),
        (4.0, 11.0 + 4.0 * 0.21),
        (0.0, 11.0),
    ] {
        for side in [1.0, -1.0] {
            let (_, seen) = watch(Track::LeftCorner, 200, |tick, _| {
                let curvature = if tick == 0 { side } else { 0.0 };
                DriveCommand::new(curvature, acceleration)
            });
            let heading = |tick: usize| seen[tick].0.pose.heading;
            assert_eq!(heading(20), 0.0);
            let distance = (11.0 + acceleration * 0.205) * TICK;
            let expected = side * 10.0 / (highest * highest) * distance;
            assert!((heading(21) - expected).abs() < 1e-12, "{acceleration}");
            assert_eq!(heading(22), heading(21));
        }
    }
}

#[test]
fn no_acceleration_drives_exactly_like_simulate() {
    for &track in Track::ALL {
        for delay in DELAYS {
            for lookahead in [2.0, 4.0] {
                let delay_ms = 10 * delay;
                let recording = track
                    .record(&mut pure_pursuit(lookahead), delay_ms)
                    .expect("valid commands");
                // The last two are too small to change the speed.
                for acceleration in [0.0, -0.0, f64::MIN_POSITIVE, -1e-300] {
                    let case = format!("{track}, {lookahead} m, {delay_ms} ms, {acceleration}");
                    let mut steering = pure_pursuit(lookahead);
                    let (run, seen) = watch(track, delay_ms, |_, observation| {
                        let curvature = steering.step(observation).curvature;
                        DriveCommand::new(curvature, acceleration)
                    });
                    assert_eq!(run, recording.run(), "{case}");
                    assert_eq!(seen.len(), recording.controls().len(), "{case}");
                    for ((observation, _), control) in seen.iter().zip(recording.controls()) {
                        let pose = recording.samples()[control.time_ms].pose;
                        assert_eq!(*observation, track.observation(pose, 11.0), "{case}");
                    }
                }
            }
        }
    }
}

/// Without steering the disk crosses the edge of the left corner at
/// `x² + 15² = (15 + 1.1)²`.
#[test]
fn an_exit_is_timed_by_the_distance_covered() {
    let distance = 25.0 + (16.1_f64.powi(2) - 15.0_f64.powi(2)).sqrt();
    for acceleration in [4.0, 1.7, -0.9, -1.9] {
        let run = Track::LeftCorner
            .drive(|_| DriveCommand::new(0.0, acceleration), 0)
            .expect("valid commands");
        let end_speed = f64::sqrt(121.0 + 2.0 * acceleration * distance);
        let expected = (end_speed - 11.0) / acceleration;
        assert_eq!(run.outcome, Outcome::Exit, "{acceleration}");
        assert!(run.min_clearance < 0.0, "{acceleration}");
        let late = run.seconds - expected;
        assert!((0.0..0.001).contains(&late), "{acceleration}: {late} s");
    }
}

/// A lap that waits on the way, checked against the gates in the documentation.
#[test]
fn a_lap_with_a_stop_passes_every_gate_before_it_finishes() {
    for delay_ms in [0, 100] {
        let mut steering = pure_pursuit(4.0);
        let (run, seen) = watch(Track::Oval, delay_ms, |tick, observation| {
            let acceleration = if (300..500).contains(&tick) {
                -7.3
            } else {
                (12.0 - observation.speed) / TICK
            };
            DriveCommand::new(steering.step(observation).curvature, acceleration)
        });
        assert_eq!(run.outcome, Outcome::Finish, "{run:?}");
        check_motion(delay_ms, &seen, "lap");
        assert!(seen.iter().any(|(observation, _)| observation.speed == 0.0));

        let first = |is_past: fn(f64, f64) -> bool| {
            seen.iter()
                .position(|(observation, _)| is_past(observation.pose.x, observation.pose.y))
                .expect("the gate is passed")
        };
        let gates = [
            first(|x, y| x > -5.0 && y >= 15.0),
            first(|x, y| y > 25.0 && x <= -25.0),
            first(|x, y| x < -45.0 && y <= 15.0),
        ];
        assert!(gates.is_sorted(), "{gates:?}");

        // From the last observation it is less than one tick to the finish line.
        let (last, _) = seen[seen.len() - 1];
        assert!(last.pose.x < -25.0 && last.pose.y.abs() < 1.1);
        let since = run.seconds - TICK * (seen.len() - 1) as f64;
        let past = last.pose.x + last.speed * since * last.pose.heading.cos() + 25.0;
        assert!((-1e-6..0.001 * last.speed + 1e-6).contains(&past), "{past}");
    }
}

#[test]
fn a_request_that_is_not_finite_ends_the_drive_at_once() {
    for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for delay_ms in [0, 200] {
            // At the start, on the way and at a standstill.
            for last in [0, 2, 300] {
                for (curvature, acceleration) in [(value, -8.0), (0.0, value), (value, f64::NAN)] {
                    let mut calls = 0;
                    let error = Track::LeftCorner
                        .drive(
                            |_| {
                                calls += 1;
                                if calls == last + 1 {
                                    DriveCommand::new(curvature, acceleration)
                                } else {
                                    DriveCommand::new(0.0, -8.0)
                                }
                            },
                            delay_ms,
                        )
                        .expect_err("invalid command");
                    assert_eq!(calls, last + 1);
                    let (name, rejected, seconds) = match error {
                        DriveError::InvalidCurvature { curvature, seconds } => {
                            ("a curvature", curvature, seconds)
                        }
                        DriveError::InvalidAcceleration {
                            acceleration,
                            seconds,
                        } => ("an acceleration", acceleration, seconds),
                        other => panic!("unexpected error {other:?}"),
                    };
                    // The curvature comes first if both are invalid.
                    assert_eq!(name == "a curvature", !curvature.is_finite());
                    assert_eq!(rejected.to_bits(), value.to_bits());
                    assert!((seconds - last as f64 * TICK).abs() < 1e-9);
                    let expected = format!(
                        "controller requested {name} of {value} at {seconds:.2} s: \
                         expected a finite number"
                    );
                    assert_eq!(error.to_string(), expected);
                }
            }
        }
    }
}

/// The last request of a drive never reaches the steering if there is a delay.
#[test]
fn steering_that_would_never_apply_has_to_be_finite_too() {
    let requests = Cell::new(0);
    let straight = |last: Option<usize>| {
        requests.set(0);
        let request = |_: &Observation| {
            requests.set(requests.get() + 1);
            let is_last = last == Some(requests.get());
            DriveCommand::new(if is_last { f64::NAN } else { 0.0 }, 1.0)
        };
        Track::LeftCorner.drive(request, 200)
    };
    let run = straight(None).expect("valid commands");
    assert_eq!(run.outcome, Outcome::Exit);
    let count = requests.get();
    let error = straight(Some(count)).expect_err("invalid command");
    assert!(matches!(error, DriveError::InvalidCurvature { .. }));
    assert_eq!(requests.get(), count);
}

#[test]
fn unsupported_delays_are_rejected_before_the_drive_starts() {
    for rejected in [1, 5, 155, 201, 210, usize::MAX - 5, usize::MAX] {
        let error = Track::Oval
            .drive(|_| panic!("the controller should not be called"), rejected)
            .expect_err("unsupported delay");
        assert!(matches!(error, DriveError::UnsupportedDelay { delay_ms } if delay_ms == rejected));
        let error: Box<dyn Error> = error.into();
        assert_eq!(
            error.to_string(),
            format!(
                "unsupported steering delay of {rejected} ms: \
                 expected a multiple of 10 from 0 to 200"
            )
        );
    }
}
