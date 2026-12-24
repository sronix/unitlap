//! Compares controllers as another crate would.

use std::cell::RefCell;
use std::error::Error;

use unitlap::{
    Command, Comparison, Controller, Observation, Outcome, Pair, PurePursuit, RunError, Side,
    compare, simulate,
};

const DELAYS_THAT_FAIL_AT_2_M: [usize; 5] = [160, 170, 180, 190, 200];

/// Pure pursuit for one drive of up to ten seconds. After that it goes straight,
/// so an instance that is used again leaves the road.
struct GoodForOneDrive {
    pursuit: PurePursuit,
    steps: usize,
}

impl Controller for GoodForOneDrive {
    fn step(&mut self, observation: &Observation) -> Command {
        self.steps += 1;
        if self.steps > 1000 {
            return Command { curvature: 0.0 };
        }
        self.pursuit.step(observation)
    }
}

/// Always requests the same curvature.
struct Constant(f64);

impl Controller for Constant {
    fn step(&mut self, _: &Observation) -> Command {
        Command { curvature: self.0 }
    }
}

fn pure_pursuit(lookahead: f64) -> PurePursuit {
    PurePursuit::new(lookahead).expect("valid lookahead")
}

fn compare_lookaheads(baseline: f64, candidate: f64) -> Comparison {
    compare(|| pure_pursuit(baseline), || pure_pursuit(candidate)).expect("valid commands")
}

fn delays<'a>(pairs: impl Iterator<Item = &'a Pair>) -> Vec<usize> {
    pairs.map(Pair::delay_ms).collect()
}

#[test]
fn every_pair_holds_both_runs_at_its_delay() {
    let comparison = compare_lookaheads(4.0, 2.0);
    let expected: Vec<_> = (0..=200)
        .step_by(10)
        .map(|delay_ms| Pair {
            baseline: simulate(&mut pure_pursuit(4.0), delay_ms).expect("valid run"),
            candidate: simulate(&mut pure_pursuit(2.0), delay_ms).expect("valid run"),
        })
        .collect();
    assert_eq!(expected.len(), 21);
    assert_eq!(comparison.pairs(), expected);
}

#[test]
fn losses_become_gains_when_the_controllers_swap() {
    let worse = compare_lookaheads(4.0, 2.0);
    assert_eq!(delays(worse.lost_finishes()), DELAYS_THAT_FAIL_AT_2_M);
    assert_eq!(worse.gained_finishes().count(), 0);

    let better = compare_lookaheads(2.0, 4.0);
    assert_eq!(better.lost_finishes().count(), 0);
    assert_eq!(delays(better.gained_finishes()), DELAYS_THAT_FAIL_AT_2_M);

    // Both finish at 150 ms. The slower time is not a loss.
    let at_150 = worse.pairs()[15];
    assert_eq!(at_150.baseline.outcome, Outcome::Finish);
    assert_eq!(at_150.candidate.outcome, Outcome::Finish);
    assert!(at_150.candidate.seconds > at_150.baseline.seconds);
}

#[test]
fn failures_that_both_share_are_neither_lost_nor_gained() {
    let comparison = compare_lookaheads(2.0, 2.0);
    let exits = comparison
        .pairs()
        .iter()
        .filter(|pair| pair.baseline.outcome == Outcome::Exit);
    assert_eq!(delays(exits), DELAYS_THAT_FAIL_AT_2_M);
    assert!(
        comparison
            .pairs()
            .iter()
            .all(|pair| pair.baseline == pair.candidate)
    );
    assert_eq!(comparison.lost_finishes().count(), 0);
    assert_eq!(comparison.gained_finishes().count(), 0);
}

#[test]
fn controllers_of_different_types_start_every_drive_fresh() {
    let stateful = || GoodForOneDrive {
        pursuit: pure_pursuit(4.0),
        steps: 0,
    };
    let stateless = || pure_pursuit(4.0);

    // Within one drive the two types steer alike, so every run must match.
    let expected = compare_lookaheads(4.0, 4.0);
    assert_eq!(compare(stateful, stateless).expect("valid"), expected);
    assert_eq!(compare(stateless, stateful).expect("valid"), expected);
}

#[test]
fn an_invalid_command_stops_the_comparison() {
    // Every valid drive here leaves the road, which must not stop it.
    for (side, failing_drive, delay_ms) in [
        (Side::Baseline, 1, 0),
        (Side::Candidate, 2, 0),
        (Side::Baseline, 5, 20),
        (Side::Candidate, 6, 20),
        (Side::Candidate, 42, 200),
    ] {
        let drives = RefCell::new(Vec::new());
        let next = |side| {
            let mut drives = drives.borrow_mut();
            drives.push(side);
            Constant(if drives.len() == failing_drive {
                f64::NAN
            } else {
                0.0
            })
        };
        let error = compare(|| next(Side::Baseline), || next(Side::Candidate))
            .expect_err("one drive is invalid");

        assert_eq!((error.side, error.delay_ms), (side, delay_ms));
        let cause = error
            .source()
            .and_then(|source| source.downcast_ref::<RunError>());
        assert!(matches!(
            cause,
            Some(RunError::InvalidCommand { curvature, .. }) if curvature.is_nan()
        ));
        assert_eq!(
            error.to_string(),
            format!(
                "{side} at {delay_ms} ms: controller requested a curvature of NaN at 0.00 s: \
                 expected a finite number"
            )
        );

        let expected: Vec<_> = [Side::Baseline, Side::Candidate]
            .into_iter()
            .cycle()
            .take(failing_drive)
            .collect();
        assert_eq!(*drives.borrow(), expected);
    }
}

#[test]
fn the_readme_shows_the_regression_test_and_the_measured_losses() {
    let readme = include_str!("../README.md");
    let test = include_str!("regression.rs");
    assert!(readme.contains(&format!("```rust\n{test}```\n")));

    let lost: String = compare_lookaheads(4.0, 2.0)
        .lost_finishes()
        .map(|pair| format!("{pair}\n"))
        .collect();
    assert!(
        readme.contains(&format!("lost finishes:\n{lost}")),
        "{lost}"
    );
}
