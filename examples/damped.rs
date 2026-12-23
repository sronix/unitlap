use unitlap::{Command, Controller, Observation, RunError, simulate};

/// Aims as close as the failing controller but damps its corrections.
struct Damped {
    previous_error: Option<f64>,
}

impl Controller for Damped {
    fn step(&mut self, observation: &Observation) -> Command {
        let pose = observation.pose;
        let (x, y) = observation.target(2.0);
        let error = (y - pose.y).atan2(x - pose.x) - pose.heading;
        let change = error - self.previous_error.unwrap_or(error);
        self.previous_error = Some(error);
        Command {
            curvature: error + 10.0 * change,
        }
    }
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
