//! Tests the controller in `examples/damped.rs` by including the file itself.

use std::f64::consts::PI;

use unitlap::{Outcome, Pose, Track};

include!("../examples/damped.rs");

fn damped() -> Damped {
    Damped {
        previous_error: None,
    }
}

/// Halfway along the upper straight of the oval, which leads towards -x, where the
/// direction to the target is close to both π and -π.
#[test]
fn a_target_almost_straight_ahead_needs_a_small_correction() {
    for heading in [PI, -PI, 3.0 * PI] {
        for offset in [0.1_f64, -0.1] {
            let mut controller = damped();
            let mut request = |offset| {
                let (x, y) = (-25.0, 30.0 + offset);
                let observation = Track::Oval.observation(Pose { x, y, heading }, 11.0);
                controller.step(&observation).curvature
            };
            // To the right of the centerline the target is to the left, and the other
            // way around.
            let error = offset.atan2(2.0);
            let first = request(offset);
            assert!((first - error).abs() < 1e-9, "{heading}, {offset}: {first}");

            // Now the target is as far to the other side.
            let second = request(-offset);
            let expected = -error + 10.0 * (-2.0 * error);
            assert!(
                (second - expected).abs() < 1e-9,
                "{heading}, {offset}: {second}"
            );
        }
    }
}

/// The vehicle turns by 0.2 rad through the heading that points straight away from
/// the target, so the error itself jumps between π and -π.
#[test]
fn the_change_of_the_error_goes_the_short_way_around() {
    for side in [1.0, -1.0] {
        let mut controller = damped();
        let mut request = |heading| {
            let (x, y) = (-20.0, 0.0);
            let observation = Track::Oval.observation(Pose { x, y, heading }, 11.0);
            controller.step(&observation).curvature
        };
        let first = request(side * (0.1 - PI));
        assert!((first - side * (PI - 0.1)).abs() < 1e-9, "{side}: {first}");

        let second = request(side * (-0.1 - PI));
        let expected = side * (0.1 - PI + 10.0 * 0.2);
        assert!((second - expected).abs() < 1e-9, "{side}: {second}");
    }
}

#[test]
fn the_oval_without_delay_is_finished() -> Result<(), RunError> {
    let run = Track::Oval.simulate(&mut damped(), 0)?;
    assert_eq!(run.outcome, Outcome::Finish, "{run:?}");
    assert!((run.seconds - 12.205).abs() < 0.002, "{run:?}");
    Ok(())
}

#[test]
fn only_the_drives_in_the_readme_do_not_finish() -> Result<(), RunError> {
    let mut lost = String::new();
    for track in Track::ALL {
        for delay_ms in (0..=200).step_by(10) {
            let run = track.simulate(&mut damped(), delay_ms)?;
            if run.outcome != Outcome::Finish {
                lost += &format!(
                    "{track}, {delay_ms} ms: {} at {:.3} s\n",
                    run.outcome, run.seconds
                );
            }
        }
    }
    let readme = include_str!("../README.md");
    assert!(
        readme.contains(&format!("```text\n{lost}```\n")),
        "lost finishes:\n{lost}"
    );
    Ok(())
}
