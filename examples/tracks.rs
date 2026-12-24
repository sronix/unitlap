use std::error::Error;

use unitlap::{Outcome, PurePursuit, Track};

fn main() -> Result<(), Box<dyn Error>> {
    let baseline = PurePursuit::new(2.0)?;
    let candidate = PurePursuit::new(4.0)?;
    println!("Pure pursuit at 11 m/s, baseline with 2 m of lookahead, candidate with 4 m");

    for &track in Track::ALL {
        let comparison = track.compare(|| baseline, || candidate)?;
        let pairs = comparison.pairs();
        let finishes = |outcomes: Vec<Outcome>| {
            let finished = outcomes.iter().filter(|&&o| o == Outcome::Finish);
            format!("{} of {} delays", finished.count(), outcomes.len())
        };

        println!("\n{track}");
        println!(
            "  baseline finishes at {}",
            finishes(pairs.iter().map(|pair| pair.baseline.outcome).collect())
        );
        println!(
            "  candidate finishes at {}",
            finishes(pairs.iter().map(|pair| pair.candidate.outcome).collect())
        );
        println!(
            "  finishes gained: {}, lost: {}",
            comparison.gained_finishes().count(),
            comparison.lost_finishes().count()
        );
        for pair in pairs.iter().filter(|pair| pair.delay_ms() == 160) {
            println!("  {pair}");
        }
    }
    Ok(())
}
