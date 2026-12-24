//! Compares controllers that also choose the acceleration, as another crate would.

use std::cell::{Cell, RefCell};
use std::error::Error;

use unitlap::{
    Comparison, Controller, DriveCommand, DriveError, Observation, Outcome, Pair, PurePursuit,
    Side, Track,
};

/// `examples/compare_drives.rs` itself.
#[expect(dead_code, reason = "main is not called")]
mod example {
    include!("../examples/compare_drives.rs");

    pub fn right_corner() -> Result<String, Box<dyn Error>> {
        let (baseline, candidate) = (PurePursuit::new(4.0)?, PurePursuit::new(3.0)?);
        let track = Track::RightCorner;
        let comparison = track.compare_drives(|| driver(baseline), || driver(candidate))?;
        Ok(report(track, &comparison))
    }
}

const DELAYS: usize = 21;

fn pure_pursuit(lookahead: f64) -> PurePursuit {
    PurePursuit::new(lookahead).expect("valid lookahead")
}

/// Speeds up or slows down to `speed` and holds it.
fn towards(lookahead: f64, speed: f64) -> impl FnMut(&Observation) -> DriveCommand {
    let mut steering = pure_pursuit(lookahead);
    move |observation| {
        let curvature = steering.step(observation).curvature;
        DriveCommand::new(curvature, 5.0 * (speed - observation.speed))
    }
}

/// Alternates between 9 and 13 m/s, by a list of the speeds seen since the start of the
/// drive. With a list from an earlier drive it would begin at another point.
fn alternating() -> Box<dyn FnMut(&Observation) -> DriveCommand> {
    let mut steering = pure_pursuit(4.0);
    let mut seen = Vec::new();
    Box::new(move |observation| {
        seen.push(observation.speed);
        let speed = if seen.len() % 200 < 120 { 13.0 } else { 9.0 };
        let previous = seen[seen.len().saturating_sub(2)];
        let acceleration = 5.0 * (speed - (observation.speed + previous) / 2.0);
        DriveCommand::new(steering.step(observation).curvature, acceleration)
    })
}

/// Brakes to a stop after 1 s and moves off again at the tick `restart`.
fn stopping(restart: usize) -> impl FnMut(&Observation) -> DriveCommand {
    let mut onwards = towards(4.0, 11.0);
    let mut tick = 0;
    move |observation| {
        tick += 1;
        let mut command = onwards(observation);
        if (100..restart).contains(&tick) {
            command.acceleration = -8.0;
        }
        command
    }
}

fn delays<'a>(pairs: impl Iterator<Item = &'a Pair>) -> Vec<usize> {
    pairs.map(Pair::delay_ms).collect()
}

/// Checks that only the given number of finishes are lost and gained, and that no pair
/// counts as slower or closer.
fn assert_only(comparison: &Comparison, lost: usize, gained: usize) {
    assert_eq!(comparison.lost_finishes().count(), lost);
    assert_eq!(comparison.gained_finishes().count(), gained);
    assert_eq!(comparison.slower_finishes().count(), 0);
    assert_eq!(comparison.reduced_clearance().count(), 0);
}

#[test]
fn every_pair_holds_both_drives_at_its_delay() {
    let (slowest, fastest) = (Cell::new(f64::INFINITY), Cell::new(0.0_f64));
    let mut pairs = 0;
    for &track in Track::ALL {
        let comparison = track
            .compare_drives(
                || {
                    let mut controller = alternating();
                    let (slowest, fastest) = (&slowest, &fastest);
                    move |observation: &Observation| {
                        slowest.set(slowest.get().min(observation.speed));
                        fastest.set(fastest.get().max(observation.speed));
                        controller(observation)
                    }
                },
                || towards(3.0, 11.5),
            )
            .expect("valid commands");
        let expected: Vec<_> = (0..=200)
            .step_by(10)
            .map(|delay_ms| Pair {
                baseline: track.drive(alternating(), delay_ms).expect("valid"),
                candidate: track.drive(towards(3.0, 11.5), delay_ms).expect("valid"),
            })
            .collect();
        assert_eq!(comparison.pairs(), expected, "{track}");
        pairs += expected.len();
    }
    assert_eq!(pairs, 84);
    assert!(slowest.get() < 9.5 && fastest.get() > 12.5);
}

/// Both controllers keep exclusive access to the same log while they exist, so none may
/// be created before the previous one is gone.
#[test]
fn the_baseline_drives_first_and_every_controller_drives_once() {
    let track = Track::SBend;
    let log = RefCell::new(Vec::new());
    let logged = |side, lookahead| {
        let mut log = log.borrow_mut();
        log.push((side, 0));
        let mut controller = towards(lookahead, 11.5);
        move |observation: &Observation| {
            log.last_mut().expect("this drive").1 += 1;
            controller(observation)
        }
    };
    track
        .compare_drives(
            || logged(Side::Baseline, 4.0),
            || logged(Side::Candidate, 3.0),
        )
        .expect("valid commands");

    let mut expected = Vec::new();
    for delay_ms in (0..=200).step_by(10) {
        for (side, lookahead) in [(Side::Baseline, 4.0), (Side::Candidate, 3.0)] {
            let mut calls = 0;
            let mut controller = towards(lookahead, 11.5);
            let counted = |observation: &Observation| {
                calls += 1;
                controller(observation)
            };
            track.drive(counted, delay_ms).expect("valid commands");
            expected.push((side, calls));
        }
    }
    assert_eq!(*log.borrow(), expected);
}

#[test]
fn no_acceleration_compares_exactly_like_constant_speed() {
    let steady = |lookahead| {
        let mut steering = pure_pursuit(lookahead);
        move |observation: &Observation| {
            DriveCommand::new(steering.step(observation).curvature, 0.0)
        }
    };
    for &track in Track::ALL {
        for (baseline, candidate) in [(2.0, 4.0), (4.0, 2.0)] {
            let drives = track
                .compare_drives(|| steady(baseline), || steady(candidate))
                .expect("valid commands");
            let runs = track
                .compare(|| pure_pursuit(baseline), || pure_pursuit(candidate))
                .expect("valid commands");
            assert_eq!(drives, runs, "{track}");
        }
    }
}

#[test]
fn losses_become_gains_and_slower_becomes_faster_when_the_controllers_swap() {
    let compare = |baseline, candidate| {
        Track::Oval
            .compare_drives(|| towards(baseline, 11.5), || towards(candidate, 11.5))
            .expect("valid commands")
    };
    let worse = compare(4.0, 3.0);
    assert_eq!(delays(worse.lost_finishes()), [160, 170, 180]);
    assert_eq!(worse.gained_finishes().count(), 0);
    // From 100 ms on, a pair is in both lists.
    let slower: Vec<_> = (0..=150).step_by(10).collect();
    assert_eq!(delays(worse.slower_finishes()), slower);
    assert_eq!(delays(worse.reduced_clearance()), slower[10..]);

    let better = compare(3.0, 4.0);
    assert_eq!(better.lost_finishes().count(), 0);
    assert_eq!(delays(better.gained_finishes()), [160, 170, 180]);
    assert_eq!(better.slower_finishes().count(), 0);
    assert_eq!(delays(better.reduced_clearance()), slower[..10]);

    // Every measure is tied, also where both leave the road at 190 and 200 ms.
    assert_only(&compare(4.0, 4.0), 0, 0);
}

#[test]
fn exits_and_timeouts_are_results_without_a_time_or_clearance_to_compare() {
    let finishes = || towards(5.0, 11.0);
    let stops = || stopping(usize::MAX);
    let exits = || |_: &Observation| DriveCommand::new(0.0, 0.0);
    for &track in Track::ALL {
        let lost = track.compare_drives(finishes, stops).expect("valid");
        assert_eq!(lost.pairs().len(), DELAYS);
        for Pair { candidate, .. } in lost.pairs() {
            let result = (candidate.outcome, candidate.seconds);
            assert_eq!(result, (Outcome::Timeout, 15.0), "{track}");
        }
        assert_only(&lost, DELAYS, 0);
        let gained = track.compare_drives(stops, finishes).expect("valid");
        assert_only(&gained, 0, DELAYS);
        let lost = track.compare_drives(finishes, exits).expect("valid");
        assert_only(&lost, DELAYS, 0);

        // Neither finishes, and the candidate has the later end or the lower clearance.
        let later = track.compare_drives(exits, stops).expect("valid");
        assert!(later.pairs()[0].candidate.seconds > later.pairs()[0].baseline.seconds);
        assert_only(&later, 0, 0);
        let closer = track.compare_drives(stops, exits).expect("valid");
        assert!(
            closer.pairs()[0].candidate.min_clearance < closer.pairs()[0].baseline.min_clearance
        );
        assert_only(&closer, 0, 0);
    }
}

#[test]
fn a_finish_after_a_stop_is_slower_and_not_lost() {
    let stood_still = Cell::new(0);
    let comparison = Track::LeftCorner
        .compare_drives(
            || towards(4.0, 11.0),
            || {
                let mut controller = stopping(300);
                let stood_still = &stood_still;
                let mut has_stopped = false;
                move |observation: &Observation| {
                    if observation.speed == 0.0 && !has_stopped {
                        has_stopped = true;
                        stood_still.set(stood_still.get() + 1);
                    }
                    controller(observation)
                }
            },
        )
        .expect("valid commands");
    assert_eq!(stood_still.get(), DELAYS);
    assert_eq!(comparison.lost_finishes().count(), 0);
    assert_eq!(comparison.slower_finishes().count(), DELAYS);
    // The candidate stands still for more than half a second and has to speed up again.
    for pair in comparison.slower_finishes() {
        assert!(pair.candidate.seconds > pair.baseline.seconds + 1.0);
    }
}

#[test]
fn a_request_that_is_not_finite_stops_the_comparison() {
    // Every valid drive here leaves the road after 1.19 s or later, which must not
    // stop it.
    for (side, failing_drive, delay_ms) in [
        (Side::Baseline, 1, 0),
        (Side::Candidate, 2, 0),
        (Side::Baseline, 5, 20),
        (Side::Candidate, 6, 20),
        (Side::Baseline, 41, 200),
        (Side::Candidate, 42, 200),
    ] {
        for (tick, seconds) in [(1, "0.00"), (101, "1.00")] {
            for (command, request) in [
                (DriveCommand::new(f64::NAN, 0.0), "a curvature of NaN"),
                (
                    DriveCommand::new(0.0, f64::INFINITY),
                    "an acceleration of inf",
                ),
            ] {
                let drives = RefCell::new(Vec::new());
                let calls = Cell::new(0);
                let next = |side| {
                    drives.borrow_mut().push(side);
                    let fails = drives.borrow().len() == failing_drive;
                    calls.set(0);
                    let calls = &calls;
                    move |_: &Observation| {
                        calls.set(calls.get() + 1);
                        if fails && calls.get() == tick {
                            command
                        } else {
                            DriveCommand::new(0.0, 0.0)
                        }
                    }
                };
                let error = Track::Oval
                    .compare_drives(|| next(Side::Baseline), || next(Side::Candidate))
                    .expect_err("one drive is invalid");

                let case = format!(
                    "{side} at {delay_ms} ms: controller requested {request} at {seconds} s: \
                     expected a finite number"
                );
                assert_eq!(error.to_string(), case);
                assert_eq!((error.side, error.delay_ms), (side, delay_ms));
                let cause = error
                    .source()
                    .and_then(|source| source.downcast_ref::<DriveError>())
                    .expect("the error of the drive");
                for cause in [cause, &error.source] {
                    match *cause {
                        DriveError::InvalidCurvature { curvature, .. } => {
                            assert!(curvature.is_nan() && command.curvature.is_nan(), "{case}");
                        }
                        DriveError::InvalidAcceleration { acceleration, .. } => {
                            assert_eq!(acceleration, command.acceleration, "{case}");
                        }
                        other => panic!("unexpected error {other:?}"),
                    }
                }

                // The drive ended there and no other one was prepared.
                assert_eq!(calls.get(), tick, "{case}");
                let expected: Vec<_> = [Side::Baseline, Side::Candidate]
                    .into_iter()
                    .cycle()
                    .take(failing_drive)
                    .collect();
                assert_eq!(*drives.borrow(), expected, "{case}");
            }
        }
    }
}

#[test]
fn the_readme_shows_the_regression_test_and_the_measured_report() -> Result<(), Box<dyn Error>> {
    let readme = include_str!("../README.md");
    let test = include_str!("drive_regression.rs");
    assert!(readme.contains(&format!("```rust test_harness\n{test}```\n")));
    let report = example::right_corner()?;
    assert!(
        readme.contains(&format!("```text\n{report}```\n")),
        "{report}"
    );
    Ok(())
}
