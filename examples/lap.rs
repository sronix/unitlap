use std::error::Error;

use unitlap::{PurePursuit, Track, replay};

fn main() -> Result<(), Box<dyn Error>> {
    let lap = Track::Oval.record(&mut PurePursuit::new(4.0)?, 160)?;

    // Drive it again from the log alone. The checkpoint times are not in the log, so
    // the replay finds them again.
    let log = lap.to_log();
    let replayed = replay(&log)?;
    assert_eq!(replayed, lap);

    for (index, &time_ms) in replayed.checkpoint_times_ms().iter().enumerate() {
        println!(
            "checkpoint {} at {:.3} s",
            index + 1,
            time_ms as f64 / 1000.0
        );
    }
    let run = replayed.run();
    println!(
        "{} at {:.3} s, minimum clearance {:.3} m",
        run.outcome, run.seconds, run.min_clearance
    );
    println!("\nReplayed exactly from {} bytes", log.len());
    Ok(())
}
