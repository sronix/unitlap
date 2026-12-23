use std::error::Error;

use unitlap::{PurePursuit, record, replay};

fn main() -> Result<(), Box<dyn Error>> {
    let recording = record(&mut PurePursuit::new(2.0)?, 160)?;

    // Save the drive, load it and drive it again without the controller.
    let path = std::env::temp_dir().join(format!("unitlap-{}.log", std::process::id()));
    std::fs::write(&path, recording.to_log())?;
    let log = std::fs::read(&path)?;
    std::fs::remove_file(&path)?;
    let replayed = replay(&log)?;
    assert_eq!(replayed, recording);

    println!(
        "Replayed exactly from {} bytes. The last second:\n",
        log.len()
    );
    println!("time (ms)  clearance (m)  requested (1/m)  applied (1/m)");
    for control in replayed.controls().iter().skip(330).step_by(10) {
        let sample = replayed.samples()[control.time_ms];
        println!(
            "{:9}  {:13.3}  {:15.3}  {:13.3}",
            control.time_ms, sample.clearance, control.requested, control.applied
        );
    }

    let run = replayed.run();
    println!(
        "\n{} at {:.3} s with a clearance of {:.3} m",
        run.outcome, run.seconds, run.min_clearance
    );
    Ok(())
}
