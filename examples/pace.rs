use std::error::Error;

use unitlap::{Controller, DriveCommand, InvalidLookahead, Observation, PurePursuit, Track};

/// Speed for the turns in m/s, the same as at the start. Above about 12.2 m/s the limit
/// of 10 m/s² of lateral acceleration does not allow their 15 m radius.
const TURN_SPEED: f64 = 11.0;
/// Braking that the plan counts on in m/s², less than the 8 m/s² that are possible.
const PLANNED_BRAKING: f64 = 7.0;

/// Steering delay of every drive in ms.
const DELAY_MS: usize = 100;

/// Chooses an acceleration in m/s².
type Pace = fn(&Observation) -> f64;

const STRATEGIES: [(&str, Pace); 3] = [
    ("hold 11 m/s", |_| 0.0),
    ("brake for turns", brake_for_turns),
    ("never brake", |_| 4.0),
];

/// Goes as fast as still allows slowing down to the turn speed before the next turn.
fn brake_for_turns(observation: &Observation) -> f64 {
    let braking_distance = distance_to_turn(observation);
    let speed = (TURN_SPEED.powi(2) + 2.0 * PLANNED_BRAKING * braking_distance).sqrt();
    // Reach that speed within one tick of 10 ms, or as soon as the limits allow.
    (speed - observation.speed) / 0.01
}

/// Metres to the end of the current straight of the oval, or 0 in a turn.
fn distance_to_turn(observation: &Observation) -> f64 {
    let pose = observation.pose;
    // The lower straight leads to x = -15 and the upper one back to x = -35.
    if !(-35.0..=-15.0).contains(&pose.x) {
        0.0
    } else if pose.y < 15.0 {
        -15.0 - pose.x
    } else {
        pose.x + 35.0
    }
}

/// Steers the same with every strategy.
fn controller(pace: Pace) -> Result<impl FnMut(&Observation) -> DriveCommand, InvalidLookahead> {
    let mut steering = PurePursuit::new(4.0)?;
    Ok(move |observation: &Observation| {
        let curvature = steering.step(observation).curvature;
        DriveCommand::new(curvature, pace(observation))
    })
}

/// Drives one lap and describes it.
fn drive(name: &str, pace: Pace) -> Result<String, Box<dyn Error>> {
    let mut controller = controller(pace)?;
    let (mut slowest, mut fastest) = (f64::INFINITY, 0.0_f64);
    let mut into_turn = None;
    let run = Track::Oval.drive(
        |observation| {
            slowest = slowest.min(observation.speed);
            fastest = fastest.max(observation.speed);
            if distance_to_turn(observation) == 0.0 {
                into_turn.get_or_insert(observation.speed);
            }
            controller(observation)
        },
        DELAY_MS,
    )?;
    Ok(format!(
        "{name}: {} at {:.3} s, minimum clearance {:.3} m\n  \
         {slowest:.1} to {fastest:.1} m/s, {:.1} m/s into the first turn",
        run.outcome,
        run.seconds,
        run.min_clearance,
        into_turn.ok_or("the drive ended before the first turn")?
    ))
}

fn main() -> Result<(), Box<dyn Error>> {
    for (name, pace) in STRATEGIES {
        println!("{}", drive(name, pace)?);
    }
    Ok(())
}
