# unitlap

UnitLap tests autonomous racing controllers in simulation.

This first version reproduces one failure. A simulated controller finishes a
corner when its steering is delayed by 150 ms and leaves the road at 160 ms. At
the same speed and the same 160 ms delay, a controller that looks farther ahead
finishes. You can also drive the corner with your own controller in Rust.

## Run it

You need a current stable Rust toolchain. There are no other dependencies.

```sh
cargo run --locked            # summary for each controller
cargo run --locked -- --csv   # all 63 runs as CSV
cargo run --locked -- --help
```

The summary is computed from the runs each time. It includes:

```text
short (original): 11 m/s, 2 m lookahead
  finishes: 16/21
  first sampled failure: 160 ms, exit at 4.329 s
  preceding sample: 150 ms, finish at 7.735 s, minimum clearance 0.111 m
  revised at the same delay: 160 ms, finish at 7.600 s, minimum clearance 1.003 m
```

A run that leaves the road is a valid result, so it does not change the exit
status. The status is 2 for invalid arguments and 1 when the program detects that
its output could not be written. There are two exceptions:

- If the reader closes the pipe early, as in `unitlap --csv | head`, the program
  stops quietly with status 0.
- If standard output is already closed when the program starts (`>&-` in a Unix
  shell), the Rust runtime replaces it with `/dev/null`. The output is discarded
  and the status is 0.

## Write a controller

A controller is any type that implements `Controller`. This one aims 2 m ahead,
like the controller that fails at 160 ms, but it remembers its previous error and
reacts to the change:

```rust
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
```

It finishes at all four delays. Run it from this repository:

```sh
cargo run --locked --example damped
```

To write your own, add a file next to `examples/damped.rs`, or depend on a local
copy of this repository from another package:

```toml
[dependencies]
unitlap = { path = "../unitlap" }
```

`simulate` drives the corner once at 11 m/s and calls `step` every 10 ms:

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

## Record and replay a drive

`record` takes the same arguments as `simulate` and keeps the whole drive. You can
save it as a small log, and `replay` drives it again without the controller:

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

- **`run()`** is the result at the recorded speed. `record` drives at 11 m/s, like
  `simulate`. `replay` also accepts logs at the 9.5 m/s of the study's `long`
  controller.
- **`samples()`** has the position, heading and clearance at every millisecond,
  from 0 through the check that ended the run. Iterate it to play the drive back.
- **`controls()`** has one entry every 10 ms: the curvature the controller
  requested, before the limit, and the curvature applied from that moment to the
  next entry, after the limit and the delay.

`cargo run --locked --example replay` records the drive that fails at 160 ms,
replays it from memory and prints its last second:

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
12,022 bytes. The course, start, timing and vehicle model are not in it; the
format version stands for them. `replay` computes everything else again. It
checks the log's structure and settings, that every request is finite, and that
the drive uses exactly the requests in the log. There is no checksum: a log with
changed values that passes these checks describes a different drive.

A replay equals the recording exactly with the same build on the same target.
Another compiler or platform may round differently, which can change the numbers
or end the drive at another tick, so that the log is rejected.

## The experiment

| Controller | Speed | Lookahead | Finishes |
| --- | ---: | ---: | ---: |
| `short` (original) | 11 m/s | 2 m | 16/21 |
| `long` (rival) | 9.5 m/s | 4 m | 21/21 |
| `revised` | 11 m/s | 4 m | 21/21 |

Each controller drives alone at 21 steering delays, from 0 to 200 ms in 10 ms
steps.

- **Course:** a 25 m straight, a 90° left turn with a 15 m centerline radius and
  a 35 m straight. The road is 4 m wide.
- **Vehicle:** a disk with a 0.9 m radius that starts on the centerline and moves
  at constant speed. It follows circular arcs.
- **Steering:** every 10 ms the controller picks the arc through the centerline
  point one lookahead distance past its own position. Curvature is limited to
  10 m/s² of lateral acceleration. Each request waits in a queue for the length
  of the delay, and the disk goes straight until the first one arrives.
- **Outcome:** position is checked every millisecond. `exit` means the disk
  crossed the road edge, `finish` means its center reached the end of the second
  straight, and `timeout` means neither happened within 15 s.

## CSV columns

| Column | Meaning |
| --- | --- |
| `driver` | `short`, `long` or `revised` |
| `speed` | Constant speed in m/s |
| `lookahead` | Lookahead distance in m |
| `delay_ms` | Steering delay in ms |
| `outcome` | `finish`, `exit` or `timeout` |
| `seconds` | Simulated time of the outcome in s |
| `min_margin` | Smallest sampled distance from the disk to the road edge in m, negative after an exit |

## Reading the results

The first failure is the lowest sampled delay that did not finish. It does not
give the exact delay at which the controller starts to fail, and a higher delay
could in principle finish again.

The controller settings were picked by hand, and `revised` was compared on the
same corner that exposed the failure. The model has no tire slip, braking,
sensor error or traffic. The results say nothing about other courses or the
safety of a real vehicle.

## Checks

CI runs these on pull requests to `main`:

```sh
cargo fmt --all -- --check
cargo clippy --locked --all-targets -- -D warnings
cargo test --locked --all-targets
cargo test --locked --doc
RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps
```

The tests fix all 63 outcomes and the times around the first failure. They also
repeat the sweep with position checks every 0.5 ms, which must keep every outcome
and move no time by 1 ms or more. All 63 runs are also recorded and replayed.
`tests/library.rs` and `tests/recording.rs` use only the public interface.
