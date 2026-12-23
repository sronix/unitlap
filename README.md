# unitlap

UnitLap tests autonomous racing controllers in simulation.

This first version reproduces one failure. A simulated controller finishes a
corner when its steering is delayed by 150 ms and leaves the road at 160 ms. At
the same speed and the same 160 ms delay, a controller that looks farther ahead
finishes.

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
```

The tests fix all 63 outcomes and the times around the first failure. They also
repeat the sweep with position checks every 0.5 ms, which must keep every outcome
and move no time by 1 ms or more.
