//! The JSON document. `docs/export-format.md` describes it, so change both together.
//!
//! Every string in it is written here or is the name of a track, an outcome or a platform.
//! Nothing that a log or a command line contains gets in except as a number.

use std::env::consts::{ARCH, OS};
use std::fmt::Display;

use unitlap::{CONTROL_PERIOD_MS, Track};

use crate::course::Course;
use crate::drives::{self, Drive};
use crate::road::{self, Gate, Point, ROAD_WIDTH};

/// Goes up when a reader of the previous version could misread the output.
const SCHEMA_VERSION: u32 = 1;

/// Simulated time between two samples. The index of a sample is its time.
const SAMPLE_PERIOD_MS: usize = 1;
/// Radius of the vehicle in metres, which the crate documents.
const DISK_RADIUS: f64 = 0.9;

// The limits that `Track::drive` documents. The first two hold for every drive.
/// Highest curvature to either side in 1/m.
const MAX_CURVATURE: f64 = 0.25;
/// Highest curvature times speed squared to either side in m/s².
const MAX_LATERAL_ACCELERATION: f64 = 10.0;
/// Lowest and highest speed in m/s.
const SPEEDS: [f64; 2] = [0.0, 20.0];
/// Hardest braking and highest acceleration in m/s².
const ACCELERATIONS: [f64; 2] = [-8.0, 4.0];

/// Two drives on the same track, as one line.
pub fn document(drives: &[Drive; 2]) -> Result<String, String> {
    let track = drives::common_track(drives)?;
    let document = object([
        ("schema", text("unitlap-export")),
        ("schema_version", SCHEMA_VERSION.to_string()),
        (
            "producer",
            object([
                ("crate_version", text(env!("CARGO_PKG_VERSION"))),
                ("os", text(OS)),
                ("arch", text(ARCH)),
            ]),
        ),
        ("sample_period_ms", SAMPLE_PERIOD_MS.to_string()),
        ("control_period_ms", CONTROL_PERIOD_MS.to_string()),
        ("track", course(track)),
        ("vehicle", vehicle()),
        ("runs", list(drives.iter().map(run))),
    ]);
    Ok(document + "\n")
}

fn course(track: Track) -> String {
    let course = Course::of(track);
    let points = road::points(&course);
    let column = |value: fn(&Point) -> f64| numbers(points.iter().map(value));
    let road = object([
        ("distance", column(|point| point.distance)),
        ("x", column(|point| point.center.x)),
        ("y", column(|point| point.center.y)),
        ("heading", column(|point| point.center.heading)),
        ("left_x", column(|point| point.edges()[0].0)),
        ("left_y", column(|point| point.edges()[0].1)),
        ("right_x", column(|point| point.edges()[1].0)),
        ("right_y", column(|point| point.edges()[1].1)),
    ]);
    object([
        ("name", text(track)),
        ("closed", course.is_closed().to_string()),
        ("length", number(course.length())),
        ("road_width", number(ROAD_WIDTH)),
        ("gates", list(road::gates(&course).iter().map(gate))),
        ("road", road),
    ])
}

fn gate(gate: &Gate) -> String {
    let Point { distance, center } = gate.point;
    let [left, right] = gate.point.edges().map(|(x, y)| numbers([x, y]));
    object([
        ("kind", text(gate.kind)),
        ("number", or_null(gate.number)),
        ("distance", number(distance)),
        ("x", number(center.x)),
        ("y", number(center.y)),
        ("heading", number(center.heading)),
        ("left", left),
        ("right", right),
    ])
}

fn vehicle() -> String {
    let changing_speed = object([
        ("speed", numbers(SPEEDS)),
        ("acceleration", numbers(ACCELERATIONS)),
    ]);
    let limits = object([
        ("curvature", number(MAX_CURVATURE)),
        ("lateral_acceleration", number(MAX_LATERAL_ACCELERATION)),
        ("changing_speed", changing_speed),
    ]);
    object([("disk_radius", number(DISK_RADIUS)), ("limits", limits)])
}

fn run(drive: &Drive) -> String {
    let (run, samples, speeds) = (drive.run(), drive.samples(), drive.speeds());
    let (kind, log, requested_accelerations) = match drive {
        Drive::Constant(recording) => ("fixed_speed", recording.to_log(), None),
        Drive::Paced(recording) => {
            let requested = recording.requested_accelerations();
            let requested = numbers(requested.iter().copied());
            ("changing_speed", recording.to_log(), Some(requested))
        }
    };
    let end = samples.last().expect("a drive has a first sample");
    let lowest = samples
        .iter()
        .find(|sample| sample.clearance == run.min_clearance)
        .expect("the minimum is one of the samples");
    let checkpoints = (1..)
        .zip(drive.checkpoint_times_ms())
        .map(|(number, time)| {
            let number: usize = number;
            object([
                ("number", number.to_string()),
                ("time_ms", time.to_string()),
            ])
        });
    let nearest: Vec<(f64, f64)> = samples
        .iter()
        .zip(&speeds)
        .map(|(sample, &speed)| {
            let observation = drive.track().observation(sample.pose, speed);
            observation.target(0.0)
        })
        .collect();
    let controls = drive.controls();
    object([
        ("log_version", log_version(&log).to_string()),
        ("type", text(kind)),
        ("delay_ms", run.delay_ms.to_string()),
        ("outcome", text(run.outcome)),
        ("elapsed_ms", end.time_ms.to_string()),
        ("checkpoints", list(checkpoints)),
        (
            "min_clearance",
            object([
                ("value", number(run.min_clearance)),
                ("time_ms", lowest.time_ms.to_string()),
            ]),
        ),
        (
            "samples",
            object([
                ("x", numbers(samples.iter().map(|sample| sample.pose.x))),
                ("y", numbers(samples.iter().map(|sample| sample.pose.y))),
                (
                    "heading",
                    numbers(samples.iter().map(|sample| sample.pose.heading)),
                ),
                ("speed", numbers(speeds)),
                (
                    "clearance",
                    numbers(samples.iter().map(|sample| sample.clearance)),
                ),
                ("nearest_x", numbers(nearest.iter().map(|&(x, _)| x))),
                ("nearest_y", numbers(nearest.iter().map(|&(_, y)| y))),
            ]),
        ),
        (
            "controls",
            object([
                (
                    "requested_curvature",
                    numbers(controls.iter().map(|control| control.requested)),
                ),
                (
                    "applied_curvature",
                    numbers(controls.iter().map(|control| control.applied)),
                ),
                ("requested_acceleration", or_null(requested_accelerations)),
            ]),
        ),
    ])
}

/// The format version in a log, at the offset that `Recording::to_log` and
/// `DriveRecording::to_log` document.
fn log_version(log: &[u8]) -> u16 {
    u16::from_le_bytes([log[8], log[9]])
}

/// The shortest notation that reads back as the same number. It always has a fraction or
/// an exponent, so that a reader which tells integers apart keeps the type and the sign of
/// a zero.
fn number(value: f64) -> String {
    // Neither a replay nor the course has any other number, and JSON has no way to write it.
    assert!(value.is_finite(), "{value} is not a finite number");
    format!("{value:?}")
}

fn numbers(values: impl IntoIterator<Item = f64>) -> String {
    list(values.into_iter().map(number))
}

/// A string without anything that JSON would escape.
fn text(value: impl Display) -> String {
    format!("\"{value}\"")
}

fn or_null(value: Option<impl Display>) -> String {
    value.map_or("null".to_owned(), |value| value.to_string())
}

fn list(items: impl IntoIterator<Item = String>) -> String {
    let items: Vec<String> = items.into_iter().collect();
    format!("[{}]", items.join(","))
}

fn object<const N: usize>(fields: [(&str, String); N]) -> String {
    let fields = fields.map(|(name, value)| format!("\"{name}\":{value}"));
    format!("{{{}}}", fields.join(","))
}
