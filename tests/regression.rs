use std::error::Error;

use unitlap::{PurePursuit, compare};

#[test]
fn the_candidate_loses_no_finish() -> Result<(), Box<dyn Error>> {
    let baseline = PurePursuit::new(2.0)?;
    let candidate = PurePursuit::new(4.0)?;
    let comparison = compare(|| baseline, || candidate)?;

    let lost: Vec<_> = comparison
        .lost_finishes()
        .map(|pair| pair.to_string())
        .collect();
    assert!(lost.is_empty(), "lost finishes:\n{}", lost.join("\n"));
    Ok(())
}
