use std::f64::consts::TAU;

use unitlap::{Command, Controller, Observation, RunError, simulate};

/// Aims as close as the failing controller but damps its corrections.
struct Damped {
    previous_error: Option<f64>,
}

impl Controller for Damped {
    fn step(&mut self, observation: &Observation) -> Command {
        let pose = observation.pose;
        let (x, y) = observation.target(2.0);
        let error = wrap((y - pose.y).atan2(x - pose.x) - pose.heading);
        let change = wrap(error - self.previous_error.unwrap_or(error));
        self.previous_error = Some(error);
        Command {
            curvature: error + 10.0 * change,
        }
    }
}

/// The same direction as an angle of at most half a turn to either side.
fn wrap(angle: f64) -> f64 {
    angle - TAU * (angle / TAU).round()
}

fn main() -> Result<(), RunError> {
    for delay_ms in [0, 150, 160, 200] {
        let mut controller = Damped {
            previous_error: None,
        };
        let run = simulate(&mut controller, delay_ms)?;
        println!(
            "{delay_ms} ms: {} at {:.3} s, minimum clearance {:.3} m",
            run.outcome, run.seconds, run.min_clearance
        );
    }
    Ok(())
}
