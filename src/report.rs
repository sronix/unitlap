//! Text and CSV renderings of a finished study.

use std::io::{self, Write};

use unitlap::study::{Study, Sweep};
use unitlap::{Outcome, Run};

pub fn write_summary(out: &mut impl Write, study: &Study) -> io::Result<()> {
    writeln!(
        out,
        "UnitLap: one simulated 90-degree corner under increasing steering delay"
    )?;
    let runs = &study.revised.runs;
    if let [first, .., last] = runs.as_slice() {
        writeln!(
            out,
            "Each controller runs at {} delays from {} to {} ms",
            runs.len(),
            first.delay_ms,
            last.delay_ms
        )?;
    }

    for sweep in &study.compared {
        write_sweep(out, sweep)?;
        if let Some(run) = sweep
            .first_failure()
            .and_then(|first| study.revised_run(&first))
        {
            writeln!(out, "  revised at the same delay: {}", describe(run))?;
        }
    }
    write_sweep(out, &study.revised)?;

    writeln!(
        out,
        "\nFirst failures apply to the sampled delays only. This is a simplified simulation."
    )
}

fn write_sweep(out: &mut impl Write, sweep: &Sweep) -> io::Result<()> {
    let driver = &sweep.driver;
    writeln!(
        out,
        "\n{} ({}): {} m/s, {} m lookahead",
        driver.name, driver.description, driver.controller.speed, driver.controller.lookahead
    )?;
    writeln!(out, "  finishes: {}/{}", sweep.finishes(), sweep.runs.len())?;

    let Some(first) = sweep.first_failure() else {
        return writeln!(out, "  first sampled failure: none");
    };
    writeln!(out, "  first sampled failure: {}", describe(first.run))?;
    match first.preceding {
        Some(run) => writeln!(out, "  preceding sample: {}", describe(run)),
        None => writeln!(out, "  preceding sample: none"),
    }
}

fn describe(run: &Run) -> String {
    let result = format!(
        "{} ms, {} at {:.3} s",
        run.delay_ms, run.outcome, run.seconds
    );
    match run.outcome {
        Outcome::Finish => format!("{result}, minimum clearance {:.3} m", run.min_clearance),
        Outcome::Exit | Outcome::Timeout => result,
    }
}

pub fn write_csv(out: &mut impl Write, study: &Study) -> io::Result<()> {
    writeln!(
        out,
        "driver,speed,lookahead,delay_ms,outcome,seconds,min_margin"
    )?;
    for sweep in study.sweeps() {
        let driver = &sweep.driver;
        for run in &sweep.runs {
            writeln!(
                out,
                "{},{},{},{},{},{:.5},{:.6}",
                driver.name,
                driver.controller.speed,
                driver.controller.lookahead,
                run.delay_ms,
                run.outcome,
                run.seconds,
                run.min_clearance
            )?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn summary(study: &Study) -> String {
        let mut out = Vec::new();
        write_summary(&mut out, study).expect("writing to memory succeeds");
        String::from_utf8(out).expect("the summary is UTF-8")
    }

    #[test]
    fn summary_follows_the_measured_runs() {
        let mut study = Study::run();
        for run in &mut study.compared[0].runs {
            run.outcome = Outcome::Finish;
        }
        study.compared[1].runs[0].outcome = Outcome::Timeout;
        study.revised.runs[0].outcome = Outcome::Exit;
        let text = summary(&study);

        assert!(text.contains("finishes: 21/21\n  first sampled failure: none\n"));
        assert!(text.contains(
            "  finishes: 20/21\n  first sampled failure: 0 ms, timeout at 8.793 s\n  \
             preceding sample: none\n  revised at the same delay: 0 ms, exit at 7.594 s\n"
        ));
        assert_eq!(text.matches("revised at the same delay").count(), 1);
    }
}
