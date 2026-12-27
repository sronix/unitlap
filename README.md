# UnitLap

UnitLap tests autonomous racing controllers in simulation. Here a controller
finishes a corner with 150 ms of steering delay. Another 10 ms of delay sends it
off the road.

![Animated plan of a left turn beside a plot of clearance to the road edge over time, for two simulated drives at 11 m/s with 160 ms of steering delay. With a 2 m lookahead the clearance dips, recovers and then falls to zero, and the vehicle leaves the road at 4.329 s. At that moment the vehicle with a 4 m lookahead is 1.08 m clear of the edge. It finishes at 7.600 s.](docs/corner-replay.svg)

| Controller | Lookahead | Steering delay | Result |
| --- | ---: | ---: | --- |
| Original | 2 m | 150 ms | finishes at 7.735 s |
| Original | 2 m | 160 ms | leaves the road at 4.329 s |
| Revised | 4 m | 160 ms | finishes at 7.600 s |

All three drive at 11 m/s. The replay shows the two drives with 160 ms of delay,
in real time and drawn from the simulation's own samples. The plot shows the
distance from the vehicle to the road edge at each moment. Delays were tested in
10 ms steps, so these results do not give the exact delay at which the original
starts to fail. The simulation is [simplified](#reading-the-results) and says
nothing about real vehicles.

## Quickstart

You need Git and a current stable Rust toolchain. There are no other
dependencies.

```sh
git clone https://github.com/sronix/unitlap.git
cd unitlap
cargo run --locked                    # compare the controllers
cargo run --locked --example replay   # the last second before the exit
cargo run --locked --example tracks   # the same comparison on every track
cargo run --locked --example lap      # one timed lap of a closed circuit
cargo run --locked --example pace     # laps that also accelerate and brake
cargo run --locked --example compare_drives   # two such drivers on every track
```

To step through the drives yourself, write the [comparison page](#compare-two-drives-in-a-browser)
and open it in a browser:

```sh
cargo run --locked --example viewer > viewer.html
```

Then try a correction. This controller aims 2 m ahead like the original and damps
its steering. It finishes with 160 ms of delay. Copy and run it from a Unix shell.

```sh
cp -n examples/damped.rs examples/mine.rs
cargo run --locked --example mine
```

`cp -n` leaves an existing `mine.rs` alone, so you can repeat these commands
without losing your edits.

In `examples/mine.rs`, change the damping from `10.0` to `0.0` and run it again.
It now leaves the road with 160 ms of delay. With a damping of `5.0` it finishes
with 160 ms of delay and leaves the road with 200 ms.

## What to look for

Both controllers steer from where the vehicle is now, but each request takes
effect 160 ms later, when the vehicle is almost 1.8 m farther on. The original
aims only 2 m ahead. It runs slightly wide at the start of the turn, steers back
across the centerline, and its next request to turn left arrives too late. The
revised controller aims 4 m ahead, starts turning earlier and stays within 10 cm
of the centerline.

On the plan the two lines are hard to tell apart until the end of the turn. The
plot shows the difference earlier. The original's clearance first drops to 0.83 m
and recovers, then falls to zero in about 0.6 s. When it reaches the edge, the
revised controller is still 1.08 m clear. A drive ends as soon as the disk crosses
the road edge, so the original stops right there.

## Write a controller

A controller is any type that implements `Controller`. This is
`examples/damped.rs` from the quickstart. It remembers its previous error and
reacts to the change.

```rust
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
```

It finishes at all four delays. `wrap` makes both differences go the short way around.
`atan2` returns an angle from -π to π, but the heading keeps counting past π, so the
two can be a whole turn apart while the target is straight ahead. The left corner
never gets that far. [The oval does](#drive-on-other-tracks).

You can also write a controller in another package that depends on a local copy of
this repository.

```toml
[dependencies]
unitlap = { path = "../unitlap" }
```

`simulate` drives the left corner once at 11 m/s and calls `step` every 10 ms:

- **It receives** the position, heading and speed, and can ask for the centerline
  point any distance ahead with `target`. It is not told the steering delay.
- **It returns** a path curvature in 1/m, positive to the left. The simulation
  applies the same limit and delay to every controller.
- **Errors:** the delay must be a multiple of 10 ms from 0 to 200 ms. A curvature
  that is not a finite number ends the run. `simulate` returns an error for both.
  Leaving the road is a result.

`PurePursuit` is the controller used in the experiment below.
`PurePursuit::new(2.0)` aims 2 m ahead and returns an error for a distance that is
not finite and greater than zero. For the full interface, run
`cargo doc --locked --no-deps --open`.

## Catch a lost finish in a test

`compare` drives two controllers at all 21 steering delays from 0 to 200 ms, each
at 11 m/s. A finish is lost when the baseline finishes and the candidate leaves
the road or times out. This is `tests/regression.rs`, which `cargo test` runs:

```rust test_harness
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
```

To see it fail, swap `2.0` and `4.0` in `tests/regression.rs` and run
`cargo test --locked --test regression`. The message names each delay and what
both controllers did there:

```text
lost finishes:
160 ms: baseline finish at 7.600 s, candidate exit at 4.329 s
170 ms: baseline finish at 7.602 s, candidate exit at 4.243 s
180 ms: baseline finish at 7.606 s, candidate exit at 4.248 s
190 ms: baseline finish at 7.619 s, candidate exit at 4.304 s
200 ms: baseline finish at 7.638 s, candidate exit at 4.373 s
```

To test your own controller, keep the version you trust as the baseline. The two
can be different types. `compare` calls the closure again for every drive. Build
fresh state inside each closure, as in `|| Damped { previous_error: None }`. State
that a closure shares between drives carries over.

- **`lost_finishes()`** has the delays at which only the baseline finished, and
  **`gained_finishes()`** those at which only the candidate did, each with both
  results. Gains and faster times do not make up for a loss.
- **`slower_finishes()`** and **`reduced_clearance()`** have the delays at which both
  finished and the candidate took longer or came closer to the road edge. They are
  explained [below](#catch-a-regression-with-changing-speed).
- **`pairs()`** has both results at all 21 delays.
- **Errors:** a curvature that is not a finite number stops the comparison. The
  error names the controller, the delay and the cause.

`cargo run --locked --example compare` prints what is lost and gained when
the lookahead changes from 4 m to 2 m. A passing test covers the left corner at the
sampled delays. It says nothing about other courses or the delays in between.

## Drive on other tracks

There are five built-in tracks. The first three are open courses with a 25 m
straight before the turns and a 35 m straight after them. The last two are closed
circuits, the [oval](#drive-a-timed-lap) and the more demanding
[chicane](#take-on-the-chicane). The road is 4 m wide, and the vehicle, the starting
speed of 11 m/s and the other rules are the same on all five.

| Track | Turns (centerline radius) |
| --- | --- |
| `Track::LeftCorner` | 90° left (15 m) |
| `Track::RightCorner` | 90° right (13 m) |
| `Track::SBend` | 45° left, then 45° right (15 m each) |
| `Track::Oval` | 180° left, twice (15 m each) |
| `Track::Chicane` | 90° left (20 m), 90° left (13 m), 37° left, 37° right (15 m each), 180° left (13.5 m) |

`simulate`, `compare` and `record` drive on the left corner. `Track` has methods
with the same names for any track, so one test can cover all of them:

```rust
use unitlap::{PurePursuit, Track};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let baseline = PurePursuit::new(2.0)?;
    let candidate = PurePursuit::new(4.0)?;
    for &track in Track::ALL {
        let comparison = track.compare(|| baseline, || candidate)?;
        for pair in comparison.lost_finishes() {
            println!("{track}, {pair}");
        }
        assert_eq!(comparison.lost_finishes().count(), 0, "{track}");
    }
    Ok(())
}
```

`cargo run --locked --example tracks` compares these two at all 21 delays:

| Track | 2 m finishes | 4 m finishes | 2 m at 160 ms | 4 m at 160 ms |
| --- | ---: | ---: | --- | --- |
| left corner | 16/21 | 21/21 | exit at 4.329 s | finish at 7.600 s |
| right corner | 17/21 | 21/21 | finish at 7.438 s | finish at 7.326 s |
| S-bend | 16/21 | 21/21 | exit at 4.074 s | finish at 7.608 s |
| oval | 12/21 | 20/21 | exit at 2.966 s | finish at 12.211 s |
| chicane | 10/21 | 16/21 | exit at 4.043 s | exit at 8.772 s |

With 160 ms of delay, the 2 m lookahead leaves the road everywhere but on the tighter
right corner, where it first fails at 170 ms. On the oval it fails at every sampled delay
from 120 ms, on the chicane from 100 ms. The 4 m lookahead fails on the oval at 200 ms and
on the chicane from 160 ms. These are results on five tracks at the sampled delays. They
do not show that 4 m is better on every track.

A change of controller can keep every finish on one track and lose them on another. The
2 m `PurePursuit` above and the damped controller in `examples/damped.rs` are two
separate controllers. An older version of the damped one had no `wrap`. Compared with the
2 m `PurePursuit`, it kept every finish on the left corner and lost all 12 on the oval.

On the oval with 0 ms of delay, the direction to the target jumped from π to -π at
5.140 s, near the end of the first turn. A left correction of 0.06 rad then looked like
almost a full turn to the right. Damping amplified the jump, and the vehicle left the
road at 5.553 s. With `wrap` that drive finishes at 12.205 s, and no drive on the three
open tracks changed. `PurePursuit` uses the sine and cosine of the heading, so it never
had this problem.

`cargo test --locked --test damped` drives the example on every track at all 21 delays.
With `wrap` it finishes the oval at 19 of them and the chicane at 16. These eight drives
still leave the road, because `wrap` does not make up for long delays:

```text
S-bend, 190 ms: exit at 4.279 s
oval, 190 ms: exit at 10.718 s
oval, 200 ms: exit at 4.387 s
chicane, 160 ms: exit at 7.678 s
chicane, 170 ms: exit at 7.598 s
chicane, 180 ms: exit at 4.859 s
chicane, 190 ms: exit at 4.558 s
chicane, 200 ms: exit at 5.076 s
```

To see the test fail with the old behavior, replace the body of `wrap` in
`examples/damped.rs` with `angle`.

The simulation tells each `Observation` its track, so a controller needs no change.
Code that builds an `Observation` by hand, for example to test a controller, now
uses a constructor. Struct update syntax and patterns without `..` no longer
compile outside the crate either.

```rust
use unitlap::{Observation, Pose, Track};

let pose = Pose { x: -10.0, y: 0.5, heading: 0.0 };
// Before: Observation { pose, speed: 11.0 }
let on_left_corner = Observation::new(pose, 11.0);
let on_s_bend = Track::SBend.observation(pose, 11.0);
```

## Drive a timed lap

`Track::Oval` is a closed circuit, driven counterclockwise: two 20 m straights joined
by two half circles with a 15 m centerline radius. A lap is about 134 m long. The
drive starts halfway along the lower straight, and it finishes when the vehicle has
passed three checkpoints in order and then crosses the start line again. Positions
are in metres; the vehicle starts along +x, and +y is to its left.

| Gate | Where | Center | Direction |
| --- | --- | --- | --- |
| Checkpoint 1 | halfway around the first turn | (0, 15) | +y |
| Checkpoint 2 | halfway along the upper straight | (-25, 30) | -x |
| Checkpoint 3 | halfway around the second turn | (-50, 15) | -y |
| Finish | the start line | (-25, 0) | +x |

`cargo run --locked --example lap` records a lap with the 4 m lookahead and 160 ms of
steering delay, the delay at which the 2 m lookahead leaves the left corner. It
replays the lap from its log, checks that both are equal and prints the times:

```text
checkpoint 1 at 3.054 s
checkpoint 2 at 6.106 s
checkpoint 3 at 9.159 s
finish at 12.211 s, minimum clearance 1.003 m

Replayed exactly from 9798 bytes
```

- **Gates:** each one runs across the road from edge to edge and counts only in the
  driving direction and in its turn. Crossing it backwards, again or too early
  changes nothing, and leaving the start is not a crossing.
- **Times:** a gate counts at the first position check on the line or past it, and
  there is a check every millisecond. The lap time is `run().seconds`, and
  `checkpoint_times_ms()` on a recording has the three times before it.
- **Exits:** a drive that leaves the road ends there without a lap time. Its recording
  keeps the times of the checkpoints it reached. A gate does not count if the same
  check finds the vehicle off the road.

A drive is one lap by one vehicle from a flying start. With `simulate`, `compare` and
`record` it is at 11 m/s from the first moment and the speed never changes. Those lap
times therefore differ only by the path taken, which makes them a poor measure of a
controller. Whether it stays on the road, and with how much clearance, says more. To
let a controller earn its time, let it [choose the speed](#choose-the-speed-too).

### Take on the chicane

`Track::Chicane` is a harder circuit with the same start, also driven counterclockwise.
Its hairpin tightens halfway, and after it the road changes direction twice. `S` is the
start and the numbers are the checkpoints:

```text
                   ............
                ..2.          ....
     ............                ..
  ....                            ..
 ..                                1
..                                 .
3                                 ..
.                                ..
..                              ..
 ..                           ...
  ....                     ....
     ..........S............
```

From the start the sections are a 10 m straight, the hairpin with 90° at a 20 m and 90° at
a 13 m centerline radius, 4 m straight, the chicane with about 37° to the left and the same
to the right, both at 15 m, another 4 m straight, a half circle at 13.5 m and 9 m back to the
line. A lap is about 141 m long.

| Gate | Where | Center | Direction |
| --- | --- | --- | --- |
| Checkpoint 1 | where the hairpin tightens | (5, 20) | +y |
| Checkpoint 2 | between the arcs of the chicane | (-21, 30) | (-0.8, -0.6) |
| Checkpoint 3 | halfway around the last turn | (-47.5, 13.5) | -y |
| Finish | the start line | (-25, 0) | +x |

The gates follow the rules above. With 150 ms of delay the 4 m lookahead still finishes this
lap, and with 160 ms it does not:

```rust
use unitlap::{PurePursuit, Track};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    for delay_ms in [150, 160] {
        let drive = Track::Chicane.record(&mut PurePursuit::new(4.0)?, delay_ms)?;
        let run = drive.run();
        println!(
            "{delay_ms} ms: {} at {:.3} s, minimum clearance {:.3} m, checkpoints at {:?} ms",
            run.outcome,
            run.seconds,
            run.min_clearance,
            drive.checkpoint_times_ms()
        );
    }
    Ok(())
}
```

```text
150 ms: finish at 12.815 s, minimum clearance 0.760 m, checkpoints at [3766, 6869, 10069] ms
160 ms: exit at 8.772 s, minimum clearance -0.001 m, checkpoints at [3767, 6874] ms
```

It gets through the hairpin and the chicane both times. With 160 ms it then leaves the road
early in the last turn. To see that without writing code, open the
[comparison page](#compare-two-drives-in-a-browser), choose **Chicane** and move the steering
delay from 150 to 160 ms. The `tracks` and `compare_drives` examples also cover this circuit.

## Choose the speed too

`Track::drive` asks for an acceleration along with the steering. It takes a closure in
place of a `Controller`, starts at 11 m/s like the other methods and returns the same
`Run`:

```rust
use unitlap::{Controller, DriveCommand, PurePursuit, Track};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut steering = PurePursuit::new(4.0)?;
    let run = Track::LeftCorner.drive(
        |observation| {
            // Slow down to 9 m/s for the turn and speed up after it.
            let speed = if observation.pose.y < 15.0 { 9.0 } else { 15.0 };
            let acceleration = 5.0 * (speed - observation.speed);
            let curvature = steering.step(observation).curvature;
            DriveCommand::new(curvature, acceleration)
        },
        100,
    )?;
    println!("{} at {:.3} s", run.outcome, run.seconds);
    Ok(())
}
```

`cargo run --locked --example pace` drives the oval with three strategies. All have the
4 m lookahead and 100 ms of steering delay, and only the acceleration differs. The
second accelerates on the straights and brakes in time to be back at about 11 m/s for
each turn. The third always accelerates:

```text
hold 11 m/s: finish at 12.204 s, minimum clearance 1.063 m
  11.0 to 11.0 m/s, 11.0 m/s into the first turn
brake for turns: finish at 11.733 s, minimum clearance 1.063 m
  11.0 to 14.9 m/s, 11.1 m/s into the first turn
never brake: exit at 1.473 s, minimum clearance -0.001 m
  11.0 to 16.9 m/s, 14.2 m/s into the first turn
```

Braking for the turns saves 0.47 s here. Without it the vehicle enters the first turn at
14.2 m/s, where the tightest path the limits allow has a radius of about 20 m. The turn
has 15 m, so the vehicle leaves the road. To see where each strategy brakes and what it
gains, open these drives [in a browser](#compare-two-drives-in-a-browser):

```sh
cargo run --locked --example viewer -- --pace > pace.html
```

- **Requests:** the closure is called every 10 ms, also at a standstill, and
  `observation.speed` is the current speed. The acceleration is in m/s², negative to
  brake, and applies at once. The curvature waits for the steering delay.
- **Limits:** the speed stays between 0 and 20 m/s. The vehicle accelerates with at most
  4 m/s² and brakes with at most 8 m/s². The curvature is at most 0.25 1/m, and
  curvature times speed squared, the lateral acceleration, is at most 10 m/s². The speed
  that counts is the highest in the whole 10 ms interval in which the steering is
  applied. At full throttle from the start that is 11.04 m/s in the first interval.
  Larger requests are reduced to these limits.
- **Errors:** a delay that `simulate` rejects, and a curvature or an acceleration that is
  not a finite number.
- **Model:** the limits along the road and to the side are independent, because there is
  no tire model in which braking and steering share the grip. The speed does change how
  tightly the vehicle can turn, so braking before a turn helps. The numbers belong to
  this simulation and not to a real car.

`simulate`, `compare` and `record` work at constant speed only. To keep a drive with
changing speed, use [`record_drive`](#record-a-drive-with-changing-speed). To compare two
such controllers, use `compare_drives`.

### Catch a regression with changing speed

`Track::compare_drives` drives two of these controllers on one track at all 21 steering
delays and returns the same `Comparison` as `compare`. Loop over `Track::ALL` to cover all
five tracks. This is `tests/drive_regression.rs`, which `cargo test` runs. It allows no
lost finish. The two limits at the top, 50 ms and 0.10 m, are only examples. Choose margins
that suit your controller:

```rust test_harness
use std::error::Error;

use unitlap::{Controller, DriveCommand, Observation, PurePursuit, Track};

/// How much worse a finish may be. These are examples, so choose your own. No finish may
/// be lost.
const MAX_EXTRA_MS: i64 = 50;
const MAX_LOST_CLEARANCE: f64 = 0.10; // metres

/// Speeds up to 11.5 m/s and holds it.
fn driver(mut steering: PurePursuit) -> impl FnMut(&Observation) -> DriveCommand {
    move |observation| {
        let curvature = steering.step(observation).curvature;
        DriveCommand::new(curvature, 5.0 * (11.5 - observation.speed))
    }
}

/// The added time in ms. Every run ends on a whole millisecond, so rounding removes only
/// the error of the subtraction.
fn extra_ms(before: f64, after: f64) -> i64 {
    ((after - before) * 1000.0).round() as i64
}

#[test]
fn the_candidate_is_not_worse_on_any_track() -> Result<(), Box<dyn Error>> {
    let baseline = PurePursuit::new(3.0)?;
    let candidate = PurePursuit::new(4.0)?;
    let mut worse = Vec::new();
    for &track in Track::ALL {
        let comparison = track.compare_drives(|| driver(baseline), || driver(candidate))?;
        for pair in comparison.lost_finishes() {
            worse.push(format!("{track}, {pair}"));
        }
        for pair in comparison.slower_finishes() {
            let (before, after) = (pair.baseline.seconds, pair.candidate.seconds);
            if extra_ms(before, after) > MAX_EXTRA_MS {
                let delay_ms = pair.delay_ms();
                worse.push(format!(
                    "{track}, {delay_ms} ms: finish at {after:.3} s, baseline {before:.3} s"
                ));
            }
        }
        for pair in comparison.reduced_clearance() {
            let (before, after) = (pair.baseline.min_clearance, pair.candidate.min_clearance);
            if before - after > MAX_LOST_CLEARANCE {
                let delay_ms = pair.delay_ms();
                worse.push(format!(
                    "{track}, {delay_ms} ms: {after:.3} m clear, baseline {before:.3} m"
                ));
            }
        }
    }
    assert!(worse.is_empty(), "regressions:\n{}", worse.join("\n"));
    Ok(())
}

#[test]
fn added_time_is_exact_to_the_millisecond() {
    // As f64, 7.323 - 7.273 is slightly more than 0.05.
    let added = [7.322, 7.323, 7.324].map(|after| extra_ms(7.273, after));
    assert_eq!(added, [49, 50, 51]);
}
```

To see it fail, swap `3.0` and `4.0` in that file and run
`cargo test --locked --test drive_regression`. `cargo run --locked --example compare_drives`
makes that change too, from 4 m to 3 m of lookahead. It prints each lost finish and, of the
rest, the largest increase in time and the largest decrease in clearance on every track.
This is the right corner:

```text
right corner: 3 lost, 16 slower, 8 closer to the edge, at 21 delays
  lost at 160 ms: baseline finish at 7.079 s, candidate exit at 3.990 s
  lost at 170 ms: baseline finish at 7.095 s, candidate exit at 3.688 s
  lost at 180 ms: baseline finish at 7.112 s, candidate exit at 3.503 s
  time at 150 ms: baseline 7.065 s, candidate 7.117 s
  minimum clearance at 150 ms: baseline 0.360 m, candidate 0.095 m
```

- **Factories:** `compare_drives` takes two closures that each return a new controller, and
  the two can be of different types. At each delay, from 0 ms up, it calls the baseline's,
  drives, then calls the candidate's and drives. Create state inside the closure. State
  from outside it carries over from drive to drive.
- **`lost_finishes()`** depends on the outcome alone, so a faster candidate does not hide a
  loss. On the oval, braking for the turns as in the pace example is 0.47 s faster than a
  constant 11 m/s with 100 ms of delay, but it loses the finish with 190 ms.
- **`slower_finishes()`** and **`reduced_clearance()`** compare `seconds`, in s, and
  `min_clearance`, in m, but only where both finish. They use the unrounded values with no
  tolerance. A tie in one measure keeps the pair out of that list only, and a pair can be
  in both. For a tolerance, filter the pairs as the test does. It rounds the added time to
  whole milliseconds, because the difference of two times in seconds can be off in its last
  digits.
- **Errors:** a curvature or an acceleration that is not a finite number stops the
  comparison. The error names the controller, the delay and the cause but not the track.
  Leaving the road and timing out are results.

To look at every pair of this example and replay the drives behind a finding, open the
[regression report](#find-regressions-in-a-browser).

A faster lap can pass closer to the edge, so decide which of the two matters to you. The
results hold for this simulation, these tracks and the sampled delays only.

## Record and replay a drive

`record` takes the same arguments as `simulate` and keeps the whole drive. For
another track, use the method, as in `Track::SBend.record(...)`. You can save it as
a small log, and `replay` drives it again without the controller:

```rust,no_run
use std::fs::File;
use std::io::Write;

use unitlap::{PurePursuit, record, replay};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let recording = record(&mut PurePursuit::new(2.0)?, 160)?;
    // Fails if exit.log already exists, so nothing is overwritten.
    File::create_new("exit.log")?.write_all(&recording.to_log())?;

    let replayed = replay(&std::fs::read("exit.log")?)?;
    assert_eq!(replayed, recording);

    for control in replayed.controls() {
        let sample = replayed.samples()[control.time_ms];
        println!(
            "{} ms: {:.3} m clear, requested {:.3}, applied {:.3}",
            control.time_ms, sample.clearance, control.requested, control.applied
        );
    }
    Ok(())
}
```

- **`track()`** is the track of the drive. `replay` reads it from the log.
- **`run()`** is the result at the recorded speed. `record` drives at 11 m/s, like
  `simulate`. `replay` also accepts logs at the 9.5 m/s of the study's `long`
  controller.
- **`samples()`** has the position, heading and clearance at every millisecond,
  from 0 through the check that ended the run. Iterate it to play the drive back.
- **`checkpoint_times_ms()`** has the times at which the drive passed the checkpoints
  of a circuit. It is empty on the open tracks.
- **`controls()`** has one entry every 10 ms: the curvature the controller
  requested, before the limit, and the curvature applied from that moment to the
  next entry, after the limit and the delay.

`cargo run --locked --example replay` records the original controller's drive with
160 ms of steering delay, replays it from memory and prints its last second:

```text
time (ms)  clearance (m)  requested (1/m)  applied (1/m)
     3300          1.035            0.016          0.083
     3400          1.066           -0.043          0.052
     3500          0.983           -0.039         -0.010
     3600          0.988            0.075         -0.053
     3700          1.072            0.261         -0.007
     3800          0.850            0.377          0.083
     3900          0.639            0.437          0.083
     4000          0.451            0.476          0.083
     4100          0.286            0.499          0.083
     4200          0.145            0.509          0.083
     4300          0.028            0.511          0.083

exit at 4.329 s with a clearance of -0.001 m
```

At 3.6 s the controller already asks for left again, but its earlier request for
right is only now being applied. That points the disk to the outside of the turn,
and from 3.8 s on the hardest left the limit allows is not enough to bring it
back.

The log holds the speed, the delay and every request without rounding, in at most
12,022 bytes. The track, start, timing and vehicle model are not in it; the format
version stands for them. Version 1 is the left corner, 2 the right corner, 3 the
S-bend, 4 the oval and 6 the chicane, all with the same layout. These numbers keep their
meaning, so older logs replay as they did. `replay` rejects any other version, also 5,
which is for [changing speed](#record-a-drive-with-changing-speed). It computes everything
else again. It checks the log's structure and settings, that every request is finite, and that
the drive uses exactly the requests in the log. There is no checksum: a log with
changed values that passes these checks describes a different drive.

A replay equals the recording exactly with the same build on the same target.
Another compiler or platform may round differently, which can change the numbers
or end the drive at another tick, so that the log is rejected.

### Record a drive with changing speed

`Track::record_drive` takes the same closure and delay as `Track::drive` and has the same
result and errors. `replay_drive` drives the log again without the closure:

```rust,no_run
use std::fs::File;
use std::io::Write;

use unitlap::{Controller, DriveCommand, PurePursuit, Track, replay_drive};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut steering = PurePursuit::new(4.0)?;
    let recording = Track::LeftCorner.record_drive(
        |observation| {
            let speed = if observation.pose.y < 15.0 { 9.0 } else { 15.0 };
            let acceleration = 5.0 * (speed - observation.speed);
            let curvature = steering.step(observation).curvature;
            DriveCommand::new(curvature, acceleration)
        },
        100,
    )?;
    File::create_new("paced.log")?.write_all(&recording.to_log())?;

    let replayed = replay_drive(&std::fs::read("paced.log")?)?;
    assert_eq!(replayed, recording);

    let requests = replayed.requested_accelerations();
    for (control, requested) in replayed.controls().iter().zip(requests) {
        let speed = replayed.speeds()[control.time_ms];
        println!("{} ms: {speed:.2} m/s, requested {requested:.2} m/s²", control.time_ms);
    }
    Ok(())
}
```

A `DriveRecording` has the same `track()`, `run()`, `samples()`, `controls()` and
`checkpoint_times_ms()` as a `Recording`, and also:

- **`speeds()`** has the actual speed at every sample, through the one that ended the drive.
  At a control tick it is the speed that the controller saw, and the request made there
  changes the next one.
- **`requested_accelerations()`** has the request at every control tick, before any limit. It
  acts at once and until the next tick. What the vehicle did is the change from one speed to the
  next. That is less than the request beyond the limits, and nothing while the vehicle stays
  at rest or at 20 m/s. If one of these speeds is reached between two samples, the vehicle
  changes speed for only a part of that millisecond.

The log has format version 5 for every track and names the track in its header, by the
numbers 1 to 5 in the order of [the table](#drive-on-other-tracks). It holds the delay and
both parts of every request without rounding, in at most 24,016 bytes, and no results.
`replay_drive` makes the same checks as `replay` and has the same limits on exactness. It
reads only version 5, and `replay` reads only 1 to 4 and 6.

## Compare two drives in a browser

`examples/viewer` prints one HTML file that plays two drives side by side on one clock.
The file holds its data, styles and scripts and loads nothing else, so it works offline
and from disk.

```sh
cargo run --locked --example viewer > viewer.html
```

This page has the 2 m and the 4 m lookahead at 11 m/s on all five tracks at all 21
steering delays, 210 drives in about 17 MB. It opens on the left corner at 160 ms, paused
where the original leaves the road. Another track or delay opens at its first exit, or at
the start if both runs finish.

With `--pace` it compares the drives of the [pace example](#choose-the-speed-too) on the
oval, about 0.7 MB. It opens with 11 m/s all the way beside braking for the turns, and the
choice at the top replaces the first with never braking:

```sh
cargo run --locked --example viewer -- --pace > pace.html
```

To compare your own drives, save each with `to_log()` as shown above and pass the two
files. They must be from the same track and can differ in delay and speed. One or both can
have a changing speed:

```sh
cargo run --locked --example viewer -- a.log b.log > pair.html
```

Two arguments are always files, also if one is named like an option. The page calls them
Run A and Run B and does not contain the file names. If a log cannot be used, the reason goes
to standard error, nothing goes to standard output and the exit status is not 0. The shell has
emptied the output file by then.

- **Moving in time:** drag the timeline or a plot, or press an exit, finish, recorded
  checkpoint or lowest clearance to go exactly there. An exit is always the lowest
  clearance of its drive, so it has one button for both. Two buttons move by 100 ms, which
  is 1.1 m at 11 m/s. With the timeline focused, the arrow keys move by 1 ms. Playback runs at full speed or slower.
- **Times** are whole milliseconds, as recorded.
- **Positions** are rounded to 1 mm, one every 10 ms and one at the end. The disk moves in a
  straight line between them.
- **Clearance** is there for every millisecond, in metres rounded to 1 mm. Under 1 mm it is
  in millimetres with three decimals, so an exit by a fraction of a millimetre shows how
  far it is over the edge and never reads as zero. The difference between the runs is that of
  these rounded values, so it can be 1 mm off.
- **Curvature** is the value at the current control tick and never a value between two. The
  page contains every digit and shows three decimals, or an exponent from 1000 1/m on.
- **Curvature scale:** the plot reaches 0.1 1/m, or 0.25 1/m if a slower drive turns more
  tightly.
- **After the end** of the shorter drive its last values stay and are marked as held. The
  difference column shows dashes from then on.

If at least one drive comes from `record_drive`, the page also has a plot of both speeds, and
the table follows the speed and the acceleration:

- **Speed** is the actual one at every millisecond, rounded to 1 mm/s. The difference is Run
  B minus Run A, of these rounded values. The plot covers the speeds that the two drives
  use, in steps of 5 m/s.
- **Acceleration** is the actual change of speed over the millisecond that begins at the time
  shown, in m/s², rounded to 0.001 with halves away from zero. It is not the request: it is 0
  while the vehicle stays at rest or at 20 m/s, and in the millisecond in which it gets there
  it is the average. At the moment it leaves one of these speeds, the value is already that
  of the millisecond that follows. No millisecond follows the end of a drive, so there the
  value of the last one stays. The page does not contain the requested accelerations.
  `requested_accelerations()` has them.
- **Braking** is every millisecond in which that rounded acceleration is negative. Braking with
  less than 0.0005 m/s² is therefore not marked. Lines below the speeds show it, Run A above Run B, each with a mark where it begins. Wide bands show it on the plans. The
  two **Braking** buttons go to the next or the previous such mark of either run, and from the
  last one on to the first.

The scripts look up values and simulate nothing. The page needs JavaScript. It shows two
drives at a time and only the built-in tracks.

### Find regressions in a browser

With `--regressions` the page begins with a report on the two controllers of
`examples/compare_drives.rs`, 4 m of lookahead as the baseline and 3 m as the candidate. Both
target 11.5 m/s:

```sh
cargo run --locked --example viewer -- --regressions > regressions.html
```

The file has all 210 drives in about 31 MB and works offline like the others. The report shows
the five tracks by the 21 steering delays, 105 cases, and three lists that you can highlight:

| List | Cases | Contains | A case opens at |
| --- | ---: | --- | --- |
| Lost finishes | 12 | only the baseline finished; the candidate left the road or timed out | the end of the candidate's drive |
| Slower finishes | 72 | both finished, the candidate later | the baseline's finish, with the candidate still on its way |
| Reduced clearance | 34 | both finished, the candidate's minimum clearance is smaller | the candidate's minimum clearance |

These are `lost_finishes()`, `slower_finishes()` and `reduced_clearance()` of `compare_drives`,
[without a tolerance](#catch-a-regression-with-changing-speed). The limits of 50 ms and 0.10 m in
the test above do not apply here. The lists overlap: all 34 cases with reduced clearance are also
slower. In 15 cases neither controller finished. Those are in no list, because nothing was lost,
but they are not a pass either. In the other six cases, on the chicane at up to 50 ms, both
finished and the candidate was not worse.

- **Choosing a case:** press it to replay both drives side by side, with the controls described
  above. The Tab key reaches one case, and the arrow keys, Home and End move to the others. Any case
  can be opened, also one outside the highlighted list. **← Report** goes back to the same case and
  list, scrolled into view, and stops the playback. The Back button of the browser leaves the page
  instead.
- **Where it opens:** at the moment of the highlighted list. If all cases are shown, or the case is
  not in that list, it opens at the earliest of its own findings. A case without one opens at the
  first exit, or at the start if there is none. The replay has a button for each finding of the
  case. The moments are measured times. They do not say where the drives began to differ or why.
- **Differences** are candidate minus baseline and exist only if both finished. The line above the
  cases names the numbers in them and their unit. Time is in whole milliseconds. Clearance is the
  difference of the two minimum clearances, which the drives can reach at different times. The
  difference column of the replay is something else: it compares both drives at the moment shown.
- **Rounding:** lists and differences come from the unrounded results. A clearance difference is
  then rounded to 1 mm, so it can be 1 mm off from the difference of the two rounded minima beside
  it. Under 1 mm it keeps its digits, and in the overview it reads `<1` with its sign, never 0.
- **Bars** show both differences on linear scales. The longest one of each kind is the largest
  difference in the report, whether the candidate was worse or better. Filled bars are findings, and
  open ones mean that the candidate was better. A bar is at least 6 px long, so the shortest ones
  show only the direction. The numbers tell how large a difference is.

Successful CI runs of pull requests to `main` also offer this file for up to 7 days. Sign in to
GitHub with an account that can read the repository, open the run and download
`unitlap-regressions` under **Artifacts**. Unzip it and open `regressions.html` in a browser. The
page runs scripts from the pull request, so open it only if you trust that source.

The report compares the two example controllers with each other, both as they are in the revision
that CI tested. It does not compare the pull request with `main`.

To try other values, change `BASELINE`, `CANDIDATE` or `SPEED` in `examples/compare_drives.rs`. The
report and its names follow. For your own controllers, change `experiment` in
`examples/viewer/regressions.rs`. It needs a long and a short name for each, a sentence about what
they share, and two closures, which can return different types:

```rust,ignore
pub fn experiment() -> Result<Comparison, String> {
    compare(
        [["trusted driver", "trusted"], ["new driver", "new"]].map(|names| names.map(String::from)),
        "Both brake for the turns.".to_owned(),
        || trusted_driver(),
        || new_driver(),
    )
}
```

Each closure is called twice for every track and delay, first for the comparison and then to record
the drive for the replay. It has to return a controller that starts fresh and always drives the
same. If the recorded result is not exactly that of the comparison, or if a request is not a finite
number, the error names the track, the controller and the delay, and no page is written. The tests
fix the results of the example, so some of them fail after such a change.

## Export two drives for another program

`examples/export` turns two saved drives into one JSON document, for a program that draws them its
own way and does not use UnitLap. It has the road, the gates, every state at 1 ms and every request
at 10 ms, in metres and with every digit.

You need two logs from the same track. To make a pair, save this as `examples/pair.rs`:

```rust,no_run
use std::fs::File;
use std::io::Write;

use unitlap::{PurePursuit, Track};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    for (name, delay_ms) in [("a.log", 150), ("b.log", 160)] {
        let drive = Track::Chicane.record(&mut PurePursuit::new(4.0)?, delay_ms)?;
        // Fails if the file already exists, so nothing is overwritten.
        File::create_new(name)?.write_all(&drive.to_log())?;
    }
    Ok(())
}
```

```sh
cargo run --locked --example pair
cargo run --locked --example export -- a.log b.log > replay.json
```

These are the two drives on the [chicane](#take-on-the-chicane) from above, a finish at 12.815 s and
an exit at 8.772 s. The file has about 2.7 MB. Logs of both kinds work in any combination, with
different delays and speeds.

- **Results:** use the recorded times, clearances and nearest points in the document. The road in it is
  sampled for drawing, and measuring on it gives slightly different numbers.
- **Derived data:** the document can be made from the logs again, so keep the logs. Another build or
  platform may print other last digits or reject a log, as with every
  [replay](#record-and-replay-a-drive).
- **Errors:** there have to be exactly two files, whatever their names look like. If one cannot be used,
  the reason goes to standard error, nothing goes to standard output and the exit status is not 0. The
  shell has emptied the output file by then.

[The format](docs/export-format.md) explains every field, its unit and its time. It has a version of its
own and is not part of the library's interface.

[`tools/blender`](tools/blender/README.md) turns the file into two animated 3D scenes and, if you want, a
side-by-side video. It is optional and needs Blender's Python package. From the images,
[a second step](tools/blender/README.md#make-a-broadcast) makes a broadcast with names, live speeds,
splits, the steering delay and the results. CI runs neither.

## The experiment

`cargo run --locked` prints this experiment, which uses the left corner only.

| Controller | Speed | Lookahead | Finishes |
| --- | ---: | ---: | ---: |
| `short` (original) | 11 m/s | 2 m | 16/21 |
| `long` (rival) | 9.5 m/s | 4 m | 21/21 |
| `revised` | 11 m/s | 4 m | 21/21 |

Each controller drives alone at 21 steering delays, from 0 to 200 ms in 10 ms
steps.

- **Course:** the left corner: a 25 m straight, a 90° left turn with a 15 m
  centerline radius and a 35 m straight. The road is 4 m wide.
- **Vehicle:** a disk with a 0.9 m radius that starts on the centerline and moves
  at constant speed. It follows circular arcs.
- **Steering:** every 10 ms the controller picks the arc through the centerline
  point one lookahead distance past its own position. Curvature is limited to
  10 m/s² of lateral acceleration. Each request waits in a queue for the length
  of the delay, and the disk goes straight until the first one arrives.
- **Outcome:** position is checked every millisecond. `exit` means the disk
  crossed the road edge, `finish` means its center reached the end of the second
  straight, and `timeout` means neither happened within 15 s.

## Reading the results

The first failure is the lowest sampled delay that did not finish. It does not
give the exact delay at which the controller starts to fail, and a higher delay
could in principle finish again.

The controller settings were picked by hand, and `revised` was compared on the
same corner that exposed the failure. The experiment has no braking, and the
model has no tire slip, sensor error or traffic. The results say nothing about
courses other than the five built-in tracks or about the safety of a real vehicle.

## Command output

`cargo run --locked -- --csv` prints all 63 runs as CSV, and `--help` lists the
options.

| Column | Meaning |
| --- | --- |
| `driver` | `short`, `long` or `revised` |
| `speed` | Constant speed in m/s |
| `lookahead` | Lookahead distance in m |
| `delay_ms` | Steering delay in ms |
| `outcome` | `finish`, `exit` or `timeout` |
| `seconds` | Simulated time of the outcome in s |
| `min_margin` | Smallest sampled distance from the disk to the road edge in m, negative after an exit |

A run that leaves the road is a valid result, so it does not change the exit
status. The status is 2 for invalid arguments and 1 when the program detects that
its output could not be written. There are two exceptions:

- If the reader closes the pipe early, as in `unitlap --csv | head`, the program
  stops quietly with status 0.
- If standard output is already closed when the program starts (`>&-` in a Unix
  shell), the Rust runtime replaces it with `/dev/null`. The output is discarded
  and the status is 0.

## Checks

CI runs these on pull requests to `main`:

```sh
cargo fmt --all -- --check
cargo clippy --locked --all-targets -- -D warnings
cargo test --locked --all-targets
cargo test --locked --doc
RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps
node --test examples/viewer/*.test.mjs
```

Only the last one needs Node.js, and it has no packages to install. CI uses Node.js 26. If all of
them pass, CI writes the [regression report](#find-regressions-in-a-browser) and keeps it as an
artifact of the run.

The tests fix all 63 outcomes and the times around the first failure. They also
repeat the sweep with position checks every 0.5 ms, which must keep every outcome
and move no time by 1 ms or more. All 63 runs are also recorded and replayed. The
2 m and 4 m lookaheads go through the same checks on every track. Drives with changing
speed are checked against the equations of motion, recorded and replayed, and also run with
checks every 0.5 ms.
The files in `tests/` other than `cli.rs` use only the public interface.

The tests of `examples/viewer` compare every number in the page with the recordings, and the
report with `compare_drives` in all 105 cases. The lookups and the playback in its `model.js` and
the words and times in its `report.js` have their own tests, which run in Node.js. No check opens
the page in a browser, so look at it yourself after changing its layout or controls.

The tests of `examples/export` read the JSON back and compare it with the recordings bit by bit. They
check the road and the gates against the courses above and against the nearest points that the library
reports. `examples/shared` has what the export and the viewer have in common.

`docs/corner-replay.svg` is printed by `examples/render_replay.rs`. Changes to that
example, the pure pursuit controller or the simulator can make the image out of
date. Regenerate it from the repository root.

```sh
cargo run --locked --example render_replay > docs/corner-replay.svg
```

## License

UnitLap is licensed under the [Apache License 2.0](LICENSE).
