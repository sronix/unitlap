use std::error::Error;

use unitlap::{Comparison, Controller, DriveCommand, Observation, Pair, PurePursuit, Track};

/// Lookahead of the two controllers in m, which is all that differs between them.
const BASELINE: f64 = 4.0;
const CANDIDATE: f64 = 3.0;
/// Speed in m/s that both of them reach and hold.
const SPEED: f64 = 11.5;

/// Speeds up to [`SPEED`] and holds it.
fn driver(mut steering: PurePursuit) -> impl FnMut(&Observation) -> DriveCommand {
    move |observation| {
        let curvature = steering.step(observation).curvature;
        DriveCommand::new(curvature, 5.0 * (SPEED - observation.speed))
    }
}

/// Lists every lost finish, but only the largest change in time and in clearance.
fn report(track: Track, comparison: &Comparison) -> String {
    let slower_by = |pair: &Pair| pair.candidate.seconds - pair.baseline.seconds;
    let closer_by = |pair: &Pair| pair.baseline.min_clearance - pair.candidate.min_clearance;
    let largest = |a: f64, b: f64| a.total_cmp(&b);

    let mut text = format!(
        "{track}: {} lost, {} slower, {} closer to the edge, at {} delays\n",
        comparison.lost_finishes().count(),
        comparison.slower_finishes().count(),
        comparison.reduced_clearance().count(),
        comparison.pairs().len()
    );
    for pair in comparison.lost_finishes() {
        text += &format!("  lost at {pair}\n");
    }
    let slowest = comparison
        .slower_finishes()
        .max_by(|a, b| largest(slower_by(a), slower_by(b)));
    if let Some(pair) = slowest {
        text += &format!(
            "  time at {} ms: baseline {:.3} s, candidate {:.3} s\n",
            pair.delay_ms(),
            pair.baseline.seconds,
            pair.candidate.seconds
        );
    }
    let closest = comparison
        .reduced_clearance()
        .max_by(|a, b| largest(closer_by(a), closer_by(b)));
    if let Some(pair) = closest {
        text += &format!(
            "  minimum clearance at {} ms: baseline {:.3} m, candidate {:.3} m\n",
            pair.delay_ms(),
            pair.baseline.min_clearance,
            pair.candidate.min_clearance
        );
    }
    text
}

fn main() -> Result<(), Box<dyn Error>> {
    let baseline = PurePursuit::new(BASELINE)?;
    let candidate = PurePursuit::new(CANDIDATE)?;
    for &track in Track::ALL {
        let comparison = track.compare_drives(|| driver(baseline), || driver(candidate))?;
        print!("{}", report(track, &comparison));
    }
    Ok(())
}
