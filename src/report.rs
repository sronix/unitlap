//! Text and CSV renderings of a finished study.

use std::io::{self, Write};

use crate::sim::{Outcome, Run};
use crate::study::{REVISED, Sweep};

pub fn write_summary(out: &mut impl Write, study: &[Sweep]) -> io::Result<()> {
    writeln!(
        out,
        "UnitLap: one simulated 90-degree corner under increasing steering delay"
    )?;
    if let Some(runs) = study.first().map(|sweep| &sweep.runs)
        && let [first, .., last] = runs.as_slice()
    {
        writeln!(
            out,
            "Each controller runs at {} delays from {} to {} ms",
            runs.len(),
            first.delay_ms,
            last.delay_ms
        )?;
    }

    let revised = study.iter().find(|sweep| sweep.driver == REVISED);
    for sweep in study {
        let driver = &sweep.driver;
        writeln!(
            out,
            "\n{} ({}): {} m/s, {} m lookahead",
            driver.name, driver.description, driver.controller.speed, driver.controller.lookahead
        )?;
        writeln!(out, "  finishes: {}/{}", sweep.finishes(), sweep.runs.len())?;

        let Some(first) = sweep.first_failure() else {
            writeln!(out, "  first sampled failure: none")?;
            continue;
        };
        writeln!(out, "  first sampled failure: {}", describe(first.run))?;
        match first.preceding {
            Some(run) => writeln!(out, "  preceding sample: {}", describe(run))?,
            None => writeln!(out, "  preceding sample: none")?,
        }
        if *driver != REVISED
            && let Some(run) = revised.and_then(|sweep| sweep.at_delay(first.run.delay_ms))
        {
            writeln!(out, "  revised at the same delay: {}", describe(run))?;
        }
    }

    writeln!(
        out,
        "\nFirst failures apply to the sampled delays only. This is a simplified simulation."
    )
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

pub fn write_csv(out: &mut impl Write, study: &[Sweep]) -> io::Result<()> {
    writeln!(
        out,
        "driver,speed,lookahead,delay_ms,outcome,seconds,min_margin"
    )?;
    for sweep in study {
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
    use crate::study;

    fn summary(study: &[Sweep]) -> String {
        let mut out = Vec::new();
        write_summary(&mut out, study).expect("writing to memory succeeds");
        String::from_utf8(out).expect("the summary is UTF-8")
    }

    #[test]
    fn summary_follows_the_measured_runs() {
        let mut study = study::run();
        for run in &mut study[0].runs {
            run.outcome = Outcome::Finish;
        }
        study[1].runs[0].outcome = Outcome::Timeout;
        study[2].runs[0].outcome = Outcome::Exit;
        let text = summary(&study);

        assert!(text.contains("finishes: 21/21\n  first sampled failure: none\n"));
        assert!(text.contains(
            "  finishes: 20/21\n  first sampled failure: 0 ms, timeout at 8.793 s\n  \
             preceding sample: none\n  revised at the same delay: 0 ms, exit at 7.594 s\n"
        ));
        assert_eq!(text.matches("revised at the same delay").count(), 1);
    }
}
