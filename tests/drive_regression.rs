use std::error::Error;

use unitlap::{Controller, DriveCommand, Observation, PurePursuit, Track};

/// How much worse a finish may be. These are examples, so choose your own. No finish may
/// be lost.
const MAX_EXTRA_MS: i64 = 50;
const MAX_LOST_CLEARANCE: f64 = 0.10; // metres

/// Speeds up to 11.5 m/s and holds it.
fn driver(mut steering: PurePursuit) -> impl FnMut(&Observation) -> DriveCommand {
    move |observation| {
        let curvature = steering.step(observation).curvature;
        DriveCommand::new(curvature, 5.0 * (11.5 - observation.speed))
    }
}

/// The added time in ms. Every run ends on a whole millisecond, so rounding removes only
/// the error of the subtraction.
fn extra_ms(before: f64, after: f64) -> i64 {
    ((after - before) * 1000.0).round() as i64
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
            if extra_ms(before, after) > MAX_EXTRA_MS {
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

#[test]
fn added_time_is_exact_to_the_millisecond() {
    // As f64, 7.323 - 7.273 is slightly more than 0.05.
    let added = [7.322, 7.323, 7.324].map(|after| extra_ms(7.273, after));
    assert_eq!(added, [49, 50, 51]);
}
