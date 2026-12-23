//! Uses the library as another crate would.

use unitlap::{
    CONTROL_PERIOD_MS, Command, Controller, MAX_DELAY_MS, Observation, Outcome, Pose, PurePursuit,
    Run, RunError, simulate,
};

/// Steers towards a target like pure pursuit, but also reacts to how fast the
/// error changes, which takes memory.
#[derive(Default)]
struct Damped {
    previous_error: Option<f64>,
    steps: usize,
}

impl Controller for Damped {
    fn step(&mut self, observation: &Observation) -> Command {
        let pose = observation.pose;
        let (x, y) = observation.target(2.0);
        let error = (y - pose.y).atan2(x - pose.x) - pose.heading;
        let change = error - self.previous_error.unwrap_or(error);
        self.previous_error = Some(error);
        self.steps += 1;
        Command {
            curvature: error + 10.0 * change,
        }
    }
}

/// Requests a repeating pattern that goes past the limit in both directions, and
/// records what it observes.
#[derive(Default)]
struct Probe {
    requests: Vec<f64>,
    observations: Vec<Observation>,
}

impl Controller for Probe {
    fn step(&mut self, observation: &Observation) -> Command {
        let curvature = 0.03 * ((self.requests.len() % 11) as f64 - 5.0);
        self.requests.push(curvature);
        self.observations.push(*observation);
        Command { curvature }
    }
}

/// Drives straight until its last step, which requests `last`.
struct FailsAt {
    steps_left: usize,
    last: f64,
}

impl Controller for FailsAt {
    fn step(&mut self, _: &Observation) -> Command {
        self.steps_left -= 1;
        Command {
            curvature: if self.steps_left == 0 { self.last } else { 0.0 },
        }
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

/// Control ticks that begin before the run ends.
fn control_ticks(run: &Run) -> usize {
    ((run.seconds * 1000.0).round() as usize).div_ceil(CONTROL_PERIOD_MS)
}

#[test]
fn a_stateful_controller_finishes_where_the_reference_exits() {
    let reference = simulate(&mut pure_pursuit(2.0), 160).expect("valid run");
    assert_eq!(reference.outcome, Outcome::Exit);
    assert!((reference.seconds - 4.329).abs() < 1e-9);

    let mut controller = Damped::default();
    let run = simulate(&mut controller, 160).expect("valid run");
    assert_eq!((run.delay_ms, run.outcome), (160, Outcome::Finish));
    assert!((run.seconds - 7.610).abs() < 0.002, "{run:?}");
    assert!((run.min_clearance - 0.997).abs() < 0.002, "{run:?}");
    assert_eq!(controller.steps, control_ticks(&run));
}

#[test]
fn every_controller_gets_the_same_delay_and_curvature_limit() {
    let limit = 10.0 / 11.0_f64.powi(2);
    let metres_per_tick = 0.11;

    for delay_ms in supported_delays() {
        let mut probe = Probe::default();
        let run = simulate(&mut probe, delay_ms).expect("valid run");
        assert_eq!(probe.observations.len(), control_ticks(&run));

        let first = probe.observations[0];
        assert_eq!((first.pose.x, first.pose.y), (-25.0, 0.0));
        assert_eq!((first.pose.heading, first.speed), (0.0, 11.0));

        for (tick, pair) in probe.observations.windows(2).enumerate() {
            let turned = pair[1].pose.heading - pair[0].pose.heading;
            let applied = tick
                .checked_sub(delay_ms / CONTROL_PERIOD_MS)
                .map_or(0.0, |requested| probe.requests[requested]);
            let expected = applied.clamp(-limit, limit) * metres_per_tick;
            assert!(
                (turned - expected).abs() < 1e-12,
                "tick {tick} at {delay_ms} ms: turned {turned}, expected {expected}"
            );
        }
    }
}

#[test]
fn a_command_that_is_not_finite_ends_the_run_with_an_error() {
    for last in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for delay_ms in [0, 200] {
            let mut controller = FailsAt {
                steps_left: 3,
                last,
            };
            // The third step, at 0.02 s, is rejected before it would apply.
            let error = simulate(&mut controller, delay_ms).expect_err("invalid command");
            let RunError::InvalidCommand { curvature, seconds } = error else {
                panic!("unexpected error {error:?}");
            };
            assert_eq!(curvature.to_bits(), last.to_bits());
            assert!((seconds - 0.02).abs() < 1e-9);
            assert_eq!(controller.steps_left, 0);
        }
    }
}

#[test]
fn a_lookahead_that_is_not_finite_and_positive_is_rejected() {
    for rejected in [
        -0.01,
        -4.0,
        f64::MIN,
        0.0,
        -0.0,
        f64::NAN,
        f64::INFINITY,
        f64::NEG_INFINITY,
    ] {
        let error = PurePursuit::new(rejected).expect_err("invalid lookahead");
        assert_eq!(error.lookahead.to_bits(), rejected.to_bits());
        assert_eq!(
            error.to_string(),
            format!("invalid lookahead of {rejected} m: expected a finite number greater than 0")
        );
    }
}

#[test]
fn a_positive_lookahead_drives_the_reference_controller() {
    for (lookahead, outcome) in [
        (0.5, Outcome::Exit),
        (2.0, Outcome::Exit),
        (4.0, Outcome::Finish),
    ] {
        let run = simulate(&mut pure_pursuit(lookahead), 160).expect("valid run");
        assert_eq!(run.outcome, outcome, "{lookahead} m");
    }
}

#[test]
fn targets_start_from_the_nearest_centerline_point() {
    for (x, y, lookahead, expected) in [
        (-1.0, 50.0, 0.0, (15.0, 50.0)),
        (-0.1, 16.0, 0.0, (15.0, 16.0)),
        (-20.0, 16.0, 0.0, (-20.0, 0.0)),
        (-10.0, 1.0, 4.0, (-6.0, 0.0)),
        (-10.0, 1.0, -4.0, (-14.0, 0.0)),
    ] {
        let observation = Observation {
            pose: Pose { x, y, heading: 0.0 },
            speed: 11.0,
        };
        let target = observation.target(lookahead);
        let distance = (target.0 - expected.0).hypot(target.1 - expected.1);
        assert!(distance < 1e-9, "({x}, {y}) + {lookahead}: {target:?}");
    }
}

#[test]
fn unsupported_delays_are_rejected_before_the_run_starts() {
    for rejected in [1, 5, 155, 201, 210, usize::MAX - 5, usize::MAX] {
        match simulate(&mut Unreachable, rejected) {
            Err(error @ RunError::UnsupportedDelay { delay_ms }) => {
                assert_eq!(delay_ms, rejected);
                assert_eq!(
                    error.to_string(),
                    format!(
                        "unsupported steering delay of {rejected} ms: \
                         expected a multiple of 10 from 0 to 200"
                    )
                );
            }
            other => panic!("{rejected} ms: {other:?}"),
        }
    }
}

#[test]
fn fresh_controllers_repeat_their_runs_exactly() {
    for delay_ms in supported_delays() {
        let controllers: [fn() -> Box<dyn Controller>; 2] = [
            || Box::new(Damped::default()),
            || Box::new(pure_pursuit(2.0)),
        ];
        for fresh in controllers {
            let first = simulate(fresh().as_mut(), delay_ms).expect("valid run");
            let second = simulate(fresh().as_mut(), delay_ms).expect("valid run");
            assert_eq!(first, second);
        }
    }
}

#[test]
fn the_readme_shows_the_example_as_it_is() {
    let readme = include_str!("../README.md");
    let example = include_str!("../examples/damped.rs");
    assert!(readme.contains(&format!("```rust\n{example}```\n")));
}
