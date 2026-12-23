//! The fixed experiment: three controllers, each at 21 steering delays.

use crate::sim::{self, Controller, Outcome, Run};

/// Delays run from zero to this many control periods, inclusive.
const MAX_DELAY_CONTROLS: usize = 20;

#[derive(Debug, PartialEq)]
pub struct Driver {
    pub name: &'static str,
    pub description: &'static str,
    pub controller: Controller,
}

const SHORT: Driver = Driver {
    name: "short",
    description: "original",
    controller: Controller {
        speed: 11.0,
        lookahead: 2.0,
    },
};

const LONG: Driver = Driver {
    name: "long",
    description: "rival",
    controller: Controller {
        speed: 9.5,
        lookahead: 4.0,
    },
};

pub const REVISED: Driver = Driver {
    name: "revised",
    description: "original with longer lookahead",
    controller: Controller {
        speed: 11.0,
        lookahead: 4.0,
    },
};

/// One driver's runs in order of increasing delay.
pub struct Sweep {
    pub driver: Driver,
    pub runs: Vec<Run>,
}

/// The earliest sampled run that did not finish. Only sampled delays are known,
/// and a later sample may finish again.
#[derive(Debug, PartialEq)]
pub struct FirstFailure<'a> {
    pub run: &'a Run,
    /// The finishing sample just before it, unless the first sample failed.
    pub preceding: Option<&'a Run>,
}

impl Sweep {
    pub fn finishes(&self) -> usize {
        self.runs
            .iter()
            .filter(|run| run.outcome == Outcome::Finish)
            .count()
    }

    pub fn first_failure(&self) -> Option<FirstFailure<'_>> {
        let index = self
            .runs
            .iter()
            .position(|run| run.outcome != Outcome::Finish)?;
        Some(FirstFailure {
            run: &self.runs[index],
            preceding: index.checked_sub(1).map(|before| &self.runs[before]),
        })
    }

    pub fn at_delay(&self, delay_ms: usize) -> Option<&Run> {
        self.runs.iter().find(|run| run.delay_ms == delay_ms)
    }
}

pub fn run() -> Vec<Sweep> {
    run_sampled(sim::SAMPLES_PER_CONTROL)
}

fn run_sampled(samples_per_control: usize) -> Vec<Sweep> {
    [SHORT, LONG, REVISED]
        .into_iter()
        .map(|driver| Sweep {
            runs: (0..=MAX_DELAY_CONTROLS)
                .map(|delay| sim::simulate(driver.controller, delay, samples_per_control))
                .collect(),
            driver,
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use Outcome::{Exit, Finish, Timeout};

    fn sweep(outcomes: &[Outcome]) -> Sweep {
        Sweep {
            driver: SHORT,
            runs: outcomes
                .iter()
                .enumerate()
                .map(|(index, &outcome)| Run {
                    delay_ms: index * 10,
                    outcome,
                    seconds: 1.0,
                    min_clearance: 0.5,
                })
                .collect(),
        }
    }

    fn failure_delays(sweep: &Sweep) -> Option<(usize, Option<usize>)> {
        sweep
            .first_failure()
            .map(|first| (first.run.delay_ms, first.preceding.map(|run| run.delay_ms)))
    }

    #[test]
    fn first_failure_without_a_preceding_sample() {
        assert_eq!(
            failure_delays(&sweep(&[Exit, Finish, Exit])),
            Some((0, None))
        );
    }

    #[test]
    fn no_first_failure_when_every_sample_finishes() {
        assert_eq!(failure_delays(&sweep(&[Finish, Finish, Finish])), None);
    }

    #[test]
    fn first_failure_stands_when_a_later_sample_recovers() {
        let recovering = sweep(&[Finish, Finish, Exit, Finish, Exit]);
        assert_eq!(failure_delays(&recovering), Some((20, Some(10))));
        assert_eq!(recovering.finishes(), 3);
    }

    #[test]
    fn a_timeout_is_a_failure() {
        assert_eq!(
            failure_delays(&sweep(&[Finish, Timeout, Exit])),
            Some((10, Some(0)))
        );
    }

    #[test]
    fn all_63_outcomes_hold() {
        let study = run();
        let names: Vec<_> = study.iter().map(|sweep| sweep.driver.name).collect();
        assert_eq!(names, ["short", "long", "revised"]);

        for sweep in &study {
            let delays: Vec<_> = sweep.runs.iter().map(|run| run.delay_ms).collect();
            assert_eq!(delays, (0..=200).step_by(10).collect::<Vec<_>>());
            for run in &sweep.runs {
                let expected = if sweep.driver.name == "short" && run.delay_ms >= 160 {
                    Exit
                } else {
                    Finish
                };
                assert_eq!(
                    run.outcome, expected,
                    "{} at {} ms",
                    sweep.driver.name, run.delay_ms
                );
                assert_eq!(run.min_clearance < 0.0, expected == Exit);
            }
        }
        let finishes: Vec<_> = study.iter().map(Sweep::finishes).collect();
        assert_eq!(finishes, [16, 21, 21]);
    }

    #[test]
    fn longer_lookahead_finishes_where_the_original_first_fails() {
        let study = run();
        let [short, long, revised] = study.as_slice() else {
            panic!("expected three sweeps");
        };

        let first = short.first_failure().expect("short should fail");
        let preceding = first.preceding.expect("short should finish first");
        assert_eq!((preceding.delay_ms, preceding.outcome), (150, Finish));
        assert!((preceding.seconds - 7.735).abs() < 1e-9);
        assert!((preceding.min_clearance - 0.1106).abs() < 1e-4);
        assert_eq!((first.run.delay_ms, first.run.outcome), (160, Exit));
        assert!((first.run.seconds - 4.329).abs() < 1e-9);

        assert_eq!(long.first_failure(), None);
        assert_eq!(revised.first_failure(), None);
        let same_delay = revised.at_delay(160).expect("160 ms is sampled");
        assert_eq!(same_delay.outcome, Finish);
        assert!((same_delay.seconds - 7.600).abs() < 1e-9);
    }

    #[test]
    fn halving_the_sampling_interval_changes_no_conclusion() {
        let coarse = run();
        let fine = run_sampled(2 * sim::SAMPLES_PER_CONTROL);
        for (coarse, fine) in coarse.iter().zip(&fine) {
            for (a, b) in coarse.runs.iter().zip(&fine.runs) {
                let case = format!("{} at {} ms", coarse.driver.name, a.delay_ms);
                assert_eq!(a.delay_ms, b.delay_ms);
                assert_eq!(a.outcome, b.outcome, "{case}");
                assert!((a.seconds - b.seconds).abs() < 0.001, "{case}");
            }
        }
    }
}
