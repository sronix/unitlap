use std::error::Error;

use unitlap::{PurePursuit, compare};

fn main() -> Result<(), Box<dyn Error>> {
    let baseline = PurePursuit::new(4.0)?;
    let candidate = PurePursuit::new(2.0)?;
    let comparison = compare(|| baseline, || candidate)?;

    println!("Compared at {} steering delays", comparison.pairs().len());
    println!("\nLost finishes: {}", comparison.lost_finishes().count());
    for pair in comparison.lost_finishes() {
        println!("  {pair}");
    }
    println!(
        "\nGained finishes: {}",
        comparison.gained_finishes().count()
    );
    for pair in comparison.gained_finishes() {
        println!("  {pair}");
    }
    Ok(())
}
