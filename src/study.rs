//! The fixed experiment on the reference track: three controllers, each at 21
//! steering delays, and the comparison of two of them with the third.

use crate::controller::PurePursuit;
use crate::sim::{self, Outcome, Run};
use crate::track::Track;

/// Delays run from zero to this many control periods, inclusive.
const MAX_DELAY_CONTROLS: usize = sim::MAX_DELAY_MS / sim::CONTROL_PERIOD_MS;

/// One pure pursuit controller's settings and the names it is reported under.
#[derive(Debug)]
pub struct Driver {
    /// Short name, as in the CSV output.
    pub name: &'static str,
    /// How the driver relates to the others.
    pub description: &'static str,
    /// Constant speed in m/s.
    pub speed: f64,
    /// Lookahead distance in metres.
    pub lookahead: f64,
}

const SHORT: Driver = Driver {
    name: "short",
    description: "original",
    speed: sim::REFERENCE_SPEED,
    lookahead: 2.0,
};

const LONG: Driver = Driver {
    name: "long",
    description: "rival",
    speed: sim::RIVAL_SPEED,
    lookahead: 4.0,
};

const REVISED: Driver = Driver {
    name: "revised",
    description: "original with longer lookahead",
    speed: sim::REFERENCE_SPEED,
    lookahead: 4.0,
};

/// All runs of the experiment.
#[derive(Debug)]
pub struct Study {
    /// The original controller and its rival, each compared with `revised`.
    pub compared: [Sweep; 2],
    /// The original controller with a longer lookahead.
    pub revised: Sweep,
}

/// One driver's runs in order of increasing delay.
#[derive(Debug)]
pub struct Sweep {
    /// The driver that made the runs.
    pub driver: Driver,
    /// One run per sampled delay.
    pub runs: Vec<Run>,
}

/// The earliest sampled run that did not finish. Only sampled delays are known,
/// and a later sample may finish again.
#[derive(Debug, PartialEq)]
pub struct FirstFailure<'a> {
    /// The run that did not finish.
    pub run: &'a Run,
    /// The finishing sample just before it, unless the first sample failed.
    pub preceding: Option<&'a Run>,
}

impl Study {
    /// Runs every driver at every delay.
    pub fn run() -> Self {
        Self::run_sampled(sim::SAMPLES_PER_CONTROL)
    }

    fn run_sampled(samples_per_control: usize) -> Self {
        let sweep = |driver| Sweep::run(driver, samples_per_control);
        Self {
            compared: [sweep(SHORT), sweep(LONG)],
            revised: sweep(REVISED),
        }
    }

    /// Every sweep in reporting order, the revised controller last.
    pub fn sweeps(&self) -> impl Iterator<Item = &Sweep> {
        self.compared.iter().chain([&self.revised])
    }

    /// The revised controller's run at the same delay as `failure`.
    pub fn revised_run(&self, failure: &FirstFailure<'_>) -> Option<&Run> {
        self.revised
            .runs
            .iter()
            .find(|run| run.delay_ms == failure.run.delay_ms)
    }
}

impl Sweep {
    fn run(driver: Driver, samples_per_control: usize) -> Self {
        let run = |delay| {
            let mut controller =
                PurePursuit::new(driver.lookahead).expect("the study's lookaheads are positive");
            sim::drive(
                &mut controller,
                Track::LeftCorner,
                driver.speed,
                delay,
                samples_per_control,
            )
            .expect("the study's lookaheads give finite commands")
        };
        Self {
            runs: (0..=MAX_DELAY_CONTROLS).map(run).collect(),
            driver,
        }
    }

    /// How many runs reached the end of the course.
    pub fn finishes(&self) -> usize {
        self.runs
            .iter()
            .filter(|run| run.outcome == Outcome::Finish)
            .count()
    }

    /// The run at the lowest sampled delay that did not finish.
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
        let study = Study::run();
        let names: Vec<_> = study.sweeps().map(|sweep| sweep.driver.name).collect();
        assert_eq!(names, ["short", "long", "revised"]);

        for sweep in study.sweeps() {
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
        let finishes: Vec<_> = study.sweeps().map(Sweep::finishes).collect();
        assert_eq!(finishes, [16, 21, 21]);
    }

    #[test]
    fn longer_lookahead_finishes_where_the_original_first_fails() {
        let study = Study::run();
        let [short, long] = &study.compared;

        let first = short.first_failure().expect("short should fail");
        let preceding = first.preceding.expect("short should finish first");
        assert_eq!((preceding.delay_ms, preceding.outcome), (150, Finish));
        assert!((preceding.seconds - 7.735).abs() < 1e-9);
        assert!((preceding.min_clearance - 0.1106).abs() < 1e-4);
        assert_eq!((first.run.delay_ms, first.run.outcome), (160, Exit));
        assert!((first.run.seconds - 4.329).abs() < 1e-9);

        assert_eq!(long.first_failure(), None);
        assert_eq!(study.revised.first_failure(), None);
        let same_delay = study.revised_run(&first).expect("160 ms is sampled");
        assert_eq!(same_delay.outcome, Finish);
        assert!((same_delay.seconds - 7.600).abs() < 1e-9);
    }

    /// This run crosses the finish line less than a millimetre before a sample,
    /// so making the course a millimetre longer changes its time.
    #[test]
    fn a_run_that_finishes_just_before_a_sample_keeps_its_time() {
        let study = Study::run();
        let run = &study.compared[0].runs[11];
        assert_eq!((run.delay_ms, run.outcome), (110, Finish));
        assert!((run.seconds - 7.618).abs() < 1e-9, "{}", run.seconds);
        assert!((run.min_clearance - 0.92345).abs() < 1e-5);
    }

    #[test]
    fn halving_the_sampling_interval_changes_no_conclusion() {
        let coarse = Study::run();
        let fine = Study::run_sampled(2 * sim::SAMPLES_PER_CONTROL);
        for (coarse, fine) in coarse.sweeps().zip(fine.sweeps()) {
            for (a, b) in coarse.runs.iter().zip(&fine.runs) {
                let case = format!("{} at {} ms", coarse.driver.name, a.delay_ms);
                assert_eq!(a.delay_ms, b.delay_ms);
                assert_eq!(a.outcome, b.outcome, "{case}");
                assert!((a.seconds - b.seconds).abs() < 0.001, "{case}");
            }
        }
    }
}
