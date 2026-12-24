//! Tests the strategies in `examples/pace.rs` by including the file itself.

include!("../examples/pace.rs");

#[test]
fn the_readme_shows_the_strategies_as_measured() -> Result<(), Box<dyn Error>> {
    let mut text = String::new();
    for (name, pace) in STRATEGIES {
        text += &drive(name, pace)?;
        text += "\n";
    }
    let readme = include_str!("../README.md");
    assert!(readme.contains(&format!("```text\n{text}```\n")), "{text}");
    Ok(())
}

#[test]
fn braking_for_the_turns_beats_a_constant_speed_and_never_braking_fails() {
    let [hold, brake, never] = STRATEGIES.map(|(name, pace)| {
        let mut steering = PurePursuit::new(4.0).expect("valid lookahead");
        Track::Oval
            .drive(
                |observation| {
                    let curvature = steering.step(observation).curvature;
                    DriveCommand::new(curvature, pace(observation))
                },
                100,
            )
            .unwrap_or_else(|error| panic!("{name}: {error}"))
    });
    assert_eq!(hold.outcome, unitlap::Outcome::Finish);
    assert_eq!(brake.outcome, unitlap::Outcome::Finish);
    assert!(brake.seconds < hold.seconds - 0.4, "{brake:?}, {hold:?}");
    assert_eq!(never.outcome, unitlap::Outcome::Exit);
}

/// The strategy that gains 0.47 s with 100 ms of delay is not safe at every other one.
#[test]
fn a_faster_lap_does_not_hide_a_lost_finish() -> Result<(), Box<dyn Error>> {
    let [(_, hold), (_, brake), _] = STRATEGIES;
    let fresh = |pace| controller(pace).expect("valid lookahead");
    let comparison = Track::Oval.compare_drives(|| fresh(hold), || fresh(brake))?;

    let at_100 = comparison.pairs()[10];
    assert!(at_100.candidate.seconds < at_100.baseline.seconds - 0.4);
    let lost: Vec<_> = comparison
        .lost_finishes()
        .map(|pair| pair.delay_ms())
        .collect();
    assert_eq!(lost, [190]);
    assert_eq!(comparison.slower_finishes().count(), 0);
    Ok(())
}
