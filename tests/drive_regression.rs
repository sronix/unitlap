use std::error::Error;

use unitlap::{Controller, DriveCommand, Observation, PurePursuit, Track};

/// How much worse a finish may be. No finish may be lost.
const MAX_EXTRA_SECONDS: f64 = 0.05;
const MAX_LOST_CLEARANCE: f64 = 0.10; // metres

/// Speeds up to 11.5 m/s and holds it.
fn driver(mut steering: PurePursuit) -> impl FnMut(&Observation) -> DriveCommand {
    move |observation| {
        let curvature = steering.step(observation).curvature;
        DriveCommand::new(curvature, 5.0 * (11.5 - observation.speed))
    }
}

#[test]
fn the_candidate_is_not_worse_on_any_track() -> Result<(), Box<dyn Error>> {
    let baseline = PurePursuit::new(3.0)?;
    let candidate = PurePursuit::new(4.0)?;
    let mut worse = Vec::new();
    for &track in Track::ALL {
        let comparison = track.compare_drives(|| driver(baseline), || driver(candidate))?;
        for pair in comparison.lost_finishes() {
            worse.push(format!("{track}, {pair}"));
        }
        for pair in comparison.slower_finishes() {
            let (before, after) = (pair.baseline.seconds, pair.candidate.seconds);
            if after - before > MAX_EXTRA_SECONDS {
                let delay_ms = pair.delay_ms();
                worse.push(format!(
                    "{track}, {delay_ms} ms: finish at {after:.3} s, baseline {before:.3} s"
                ));
            }
        }
        for pair in comparison.reduced_clearance() {
            let (before, after) = (pair.baseline.min_clearance, pair.candidate.min_clearance);
            if before - after > MAX_LOST_CLEARANCE {
                let delay_ms = pair.delay_ms();
                worse.push(format!(
                    "{track}, {delay_ms} ms: {after:.3} m clear, baseline {before:.3} m"
                ));
            }
        }
    }
    assert!(worse.is_empty(), "regressions:\n{}", worse.join("\n"));
    Ok(())
}
