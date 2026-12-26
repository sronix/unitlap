# Export format, version 1

`cargo run --locked --example export -- a.log b.log` replays two saved drives and prints one
JSON document. It holds what a program needs to draw the road and both vehicles, to show the
steering delay and the clearance, and to mark the results, without UnitLap and without a
simulation of its own. The [README](../README.md#export-two-drives-for-another-program) shows
how to make one.

The document is derived data. The logs are the record of a drive, and the export can be made
from them again. Take times, clearances and nearest points from the document and do not work
them out from the drawn road.

## Conventions

- **Units** are metres, seconds and radians and what follows from them: speed in m/s,
  acceleration in m/s², curvature in 1/m. Only the fields that end in `_ms` are in milliseconds.
- **World:** the drive starts at (-25, 0) and heads along +x. +y is to its left, so y points up on
  a plan. Flip it for a screen on which y points down.
- **Headings** are counterclockwise from +x and never wrap. After one lap to the left the heading
  is about 2π and not 0. That way you can interpolate them.
- **Curvature** is positive to the left.
- **Numbers:** times, delays, versions and numbers of gates are integers. Every other number has a
  fraction or an exponent and reads back as the same IEEE 754 double. All are finite. A request can
  be anything up to about 1.8e308, so read them as doubles.
- **Order:** look fields up by name. Their order has no meaning. The order in a list does.

## Document

| Field | Content |
| --- | --- |
| `schema` | `"unitlap-export"` |
| `schema_version` | 1, see [versions](#versions) |
| `producer` | `crate_version`, and the `os` and `arch` that the export was built for |
| `sample_period_ms` | 1, the time between two entries of `samples` |
| `control_period_ms` | 10, the time between two entries of `controls` |
| `track` | The [road](#track), which both drives share |
| `vehicle` | `disk_radius`, 0.9 m, and the [`limits`](#limits-and-delay) of the model |
| `runs` | The two [drives](#runs), in the order of the arguments |

## Track

| Field | Content |
| --- | --- |
| `name` | `left corner`, `right corner`, `S-bend`, `oval` or `chicane` |
| `closed` | Whether the course ends where it starts |
| `length` | Length of the centerline from the start to the finish |
| `road_width` | 4 m from edge to edge |
| `gates` | The lines across the road, in driving order |
| `road` | The road, as columns of equal length |

**`road`** has one entry per point, from the start through the finish. The points are at most
0.10 m apart along the centerline, apart from rounding, and every place where two sections meet is
one of them.

| Column | Content |
| --- | --- |
| `distance` | Distance from the start along the centerline |
| `x`, `y` | Center of the road |
| `heading` | Driving direction there |
| `left_x`, `left_y` | Left edge, seen in the driving direction |
| `right_x`, `right_y` | Right edge |

- **On a closed course** the last point has exactly the coordinates of the first one. Its distance
  is `length` and its heading 2π, up to rounding.
- **On an open course** the road of the simulation has no ends. It goes on straight before the
  first point and after the last one, along the heading there. The nearest point of a vehicle can
  be on these extensions. A finish is up to 2 cm past the line, so extend the drawn road by a few
  metres.
- **For display only:** straight lines between the points are up to about 0.1 mm away from the
  curves.

**`gates`** begins with the start, has the checkpoints of a circuit in between and ends with the
finish.

| Field | Content |
| --- | --- |
| `kind` | `start`, `checkpoint` or `finish` |
| `number` | Number of a checkpoint, from 1. `null` for the start and the finish |
| `distance` | Distance from the start along the centerline |
| `x`, `y` | Center of the line |
| `heading` | Driving direction, at a right angle to the line |
| `left`, `right` | Ends of the line at the road edges, each as `[x, y]` |

Open courses have no checkpoints, and their start and finish are two different lines. On a circuit
both are the same line, once at distance 0 and once at `length`. Leaving the start is not a
crossing, and no time belongs to the start gate. A checkpoint counts only in the driving direction
and after all the ones before it, and the finish only after all three.

## Runs

| Field | Content |
| --- | --- |
| `log_version` | Format version of the log: 1, 2, 3, 4 or 6 at fixed speed, each for one track, and 5 at changing speed |
| `type` | `fixed_speed` or `changing_speed` |
| `delay_ms` | Steering delay |
| `outcome` | `finish`, `exit` (the disk crossed the road edge) or `timeout` (neither within 15 s) |
| `elapsed_ms` | Time at which the drive ended, with any outcome |
| `checkpoints` | One `{"number", "time_ms"}` for each checkpoint that was passed, in order |
| `min_clearance` | `value`, the smallest clearance of all samples, and `time_ms`, the first time it was there |
| `samples` | The state at every millisecond, as columns |
| `controls` | The requests at every control tick, as columns |

`elapsed_ms` is a finish time only if `outcome` is `finish`. A position on the finish line does not
make a drive finished. `number` in `checkpoints` is that of the gate with the same `number`. The
list ends with the last checkpoint that was reached, so it can be shorter than the list of gates
or empty.

A gate counts at the first sample on the line or past it. The vehicle is therefore up to one
millisecond of driving past the line at that time. If the same sample finds the disk off the road,
the drive is an exit and the gate does not count.

### Samples

Entry `i` of every column is the state at `i` ms. There are `elapsed_ms + 1` entries: the first is
the start and the last is the sample that ended the drive.

| Column | Content |
| --- | --- |
| `x`, `y`, `heading` | Center and direction of the vehicle |
| `speed` | Actual speed, also there at fixed speed |
| `clearance` | Distance from the disk to the road edge, negative once the disk has crossed it |
| `nearest_x`, `nearest_y` | The point of the exact centerline that is nearest to the center |

The line from the nearest point through the center of the vehicle leads to the nearer road edge.
Use it for a close-up. If the center is on the centerline, both edges are equally near and the line
has no direction.

There is no column for the acceleration, because the speeds have it. The mean acceleration over the
millisecond that begins at `i` is `(speed[i + 1] - speed[i]) / 0.001`. It includes a stop or the
highest speed reached partway through that millisecond, which a request does not show.

### Controls

Entry `k` of every column belongs to the tick at `10 * k` ms. A tick is at every 10 ms before the
drive ended. There is none at the end, so the number of entries is `elapsed_ms / 10`, rounded up.

| Column | Content |
| --- | --- |
| `requested_curvature` | What the controller asked for, before the delay and the limit |
| `applied_curvature` | What the vehicle followed from this tick to the next one or to the end of the drive |
| `requested_acceleration` | What the controller asked for, before the limits. `null` in place of the column at fixed speed |

The motion from sample `i` to sample `i + 1` belongs to tick `i / 10`, rounded down. The two drives
can differ in length. Nothing is filled in after the end of the shorter one, and its last control
does not stand for anything after `elapsed_ms`.

## Limits and delay

The delay and the limits are two different things, and both make the applied curvature differ from
the requested one:

- **Delay:** the curvature requested at tick `k` applies from `10 * k + delay_ms` on, if the drive
  lasts that long, and for one tick. Until the first request arrives, the applied curvature is 0. The
  acceleration has no delay.
- **Limits:** a request is limited when it takes effect. This happens at a delay of 0 too.

So `applied_curvature[k]` is the limited `requested_curvature[k - delay_ms / 10]`, or 0 if there is
no such entry.

`vehicle.limits` has the limits of the model:

| Field | Value | Applies to |
| --- | --- | --- |
| `curvature` | 0.25 1/m to either side | every drive |
| `lateral_acceleration` | 10 m/s² to either side: curvature times speed squared | every drive |
| `changing_speed.speed` | `[0, 20]` m/s | `changing_speed` |
| `changing_speed.acceleration` | `[-8, 4]` m/s² | `changing_speed` |

A drive of the type `fixed_speed` keeps its first speed, so the last two mean nothing for it. The
speed that counts for the lateral acceleration is the highest of the whole 10 ms tick. The drive
can end within its last tick, and the document does not have the speed that the tick would have
reached. Show `applied_curvature` and do not compute the limit from the samples.

## Versions

`schema_version` belongs to this document only. It is not a version of the log format or of the
crate. It goes up when a field is removed or renamed or gets another meaning. New fields can appear
without that, so ignore the ones you do not know, and reject a `schema_version` that you do not
know. This is the output of an example and not part of the library's interface.

## Exactness

Every measurement comes from the replay and is not rounded. The same build on the same target prints
the same bytes for the same logs. Another compiler, target or version of the standard library may
round differently. That can change the last digits, or the log can be rejected because the drive
ends at another tick. The field `producer` does not identify a build.

The document does not name its inputs. If you need to know later where it came from, keep the logs
and note this beside it:

```sh
shasum -a 256 a.log b.log replay.json   # or sha256sum
git rev-parse HEAD                      # the revision of UnitLap
git status --short                      # empty if nothing was changed
rustc -vV                               # the compiler and the target
```

Note the Cargo profile too if it is not the default one.
