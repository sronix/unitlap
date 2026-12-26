use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::fs;
use std::io::ErrorKind;
use std::path::PathBuf;
use std::process::Command as Process;

use unitlap::{
    Command, Controller, DriveCommand, DriveRecording, Observation, Pose, PurePursuit, Recording,
    Track,
};

use super::*;
use crate::document::document;
use crate::drives::{Drive, MAX_LOG_BYTES, read_log};
use json::Json;

mod json;

const OPEN: [Track; 3] = [Track::LeftCorner, Track::RightCorner, Track::SBend];
const CLOSED: [Track; 2] = [Track::Oval, Track::Chicane];

fn record(track: Track, lookahead: f64, delay_ms: usize) -> Recording {
    let mut controller = PurePursuit::new(lookahead).expect("valid lookahead");
    track.record(&mut controller, delay_ms).expect("valid run")
}

fn record_drive(
    track: Track,
    delay_ms: usize,
    controller: impl FnMut(&Observation) -> DriveCommand,
) -> DriveRecording {
    let recording = track.record_drive(controller, delay_ms);
    recording.expect("valid commands")
}

/// Brakes to a stop, waits, and then goes on faster than the turns allow.
fn stop_and_go(track: Track, delay_ms: usize) -> DriveRecording {
    let mut steering = PurePursuit::new(4.0).expect("valid lookahead");
    let mut tick = 0;
    record_drive(track, delay_ms, |observation| {
        tick += 1;
        let curvature = steering.step(observation).curvature;
        DriveCommand::new(curvature, if tick <= 200 { -7.0 } else { 100.0 })
    })
}

fn exported(drives: &[Drive; 2]) -> Json {
    Json::document(&document(drives).expect("the same track"))
}

/// The drive at the start of a document with a second one that does not matter.
fn exported_run(drive: Drive) -> Json {
    let other = Drive::Constant(record(drive.track(), 4.0, 0));
    let Json::Object(mut fields) = exported(&[drive, other]) else {
        panic!("a document is an object");
    };
    let (name, runs) = fields.pop().expect("a document has fields");
    assert_eq!(name, "runs");
    let Json::List(runs) = runs else {
        panic!("not a list");
    };
    runs.into_iter().next().expect("two runs")
}

/// Compares every bit, also the sign of a zero.
fn assert_same(shown: &Json, expected: impl IntoIterator<Item = f64>, case: &str) {
    let bits = |values: Vec<f64>| -> Vec<u64> { values.into_iter().map(f64::to_bits).collect() };
    let expected = bits(expected.into_iter().collect());
    assert!(bits(shown.numbers()) == expected, "{case}");
}

/// Checks everything that the document says about a drive against its recording.
fn assert_shows(json: &Json, drive: &Drive, case: &str) {
    let (run, samples, controls) = (drive.run(), drive.samples(), drive.controls());
    let end = samples.len() - 1;
    assert_eq!(json.at("delay_ms").number(), run.delay_ms as f64, "{case}");
    assert_eq!(json.at("outcome").text(), run.outcome.to_string(), "{case}");
    assert_eq!(json.at("elapsed_ms").number(), end as f64, "{case}");
    assert_eq!(end as f64 / 1000.0, run.seconds, "{case}");

    for (index, sample) in samples.iter().enumerate() {
        assert_eq!(sample.time_ms, index, "{case}");
    }
    let nearest: Vec<_> = samples
        .iter()
        .map(|sample| drive.track().observation(sample.pose, 1.0).target(0.0))
        .collect();
    let poses = || samples.iter().map(|sample| sample.pose);
    let shown = |name: &str| json.at("samples").at(name);
    assert_same(shown("x"), poses().map(|pose| pose.x), case);
    assert_same(shown("y"), poses().map(|pose| pose.y), case);
    assert_same(shown("heading"), poses().map(|pose| pose.heading), case);
    assert_same(shown("speed"), drive.speeds(), case);
    assert_same(
        shown("clearance"),
        samples.iter().map(|sample| sample.clearance),
        case,
    );
    assert_same(
        shown("nearest_x"),
        nearest.iter().map(|point| point.0),
        case,
    );
    assert_same(
        shown("nearest_y"),
        nearest.iter().map(|point| point.1),
        case,
    );

    // A tick every 10 ms before the end, and none at it.
    assert_eq!(controls.len(), end.div_ceil(10), "{case}");
    for (index, control) in controls.iter().enumerate() {
        assert_eq!(control.time_ms, 10 * index, "{case}");
    }
    let shown = |name: &str| json.at("controls").at(name);
    let requested = controls.iter().map(|control| control.requested);
    assert_same(shown("requested_curvature"), requested, case);
    let applied = controls.iter().map(|control| control.applied);
    assert_same(shown("applied_curvature"), applied, case);
    match drive {
        Drive::Constant(_) => {
            assert_eq!(json.at("type").text(), "fixed_speed");
            assert_eq!(*shown("requested_acceleration"), Json::Null, "{case}");
        }
        Drive::Paced(recording) => {
            assert_eq!(json.at("type").text(), "changing_speed");
            let requested = recording.requested_accelerations();
            assert_eq!(requested.len(), controls.len(), "{case}");
            assert_same(
                shown("requested_acceleration"),
                requested.iter().copied(),
                case,
            );
        }
    }

    let checkpoints = json.at("checkpoints").list();
    let times = drive.checkpoint_times_ms();
    assert_eq!(checkpoints.len(), times.len(), "{case}");
    for (index, (shown, &time)) in checkpoints.iter().zip(times).enumerate() {
        assert_eq!(shown.at("number").number(), (index + 1) as f64, "{case}");
        assert_eq!(shown.at("time_ms").number(), time as f64, "{case}");
    }

    let lowest = json.at("min_clearance");
    assert_eq!(lowest.at("value").number(), run.min_clearance, "{case}");
    let time = lowest.at("time_ms").number() as usize;
    assert_eq!(samples[time].clearance, run.min_clearance, "{case}");
    let is_higher = |sample: &unitlap::Sample| sample.clearance > run.min_clearance;
    assert!(samples[..time].iter().all(is_higher), "{case}");
}

#[test]
fn both_kinds_of_logs_are_exported_in_order_on_every_track() {
    for (&track, version) in Track::ALL.iter().zip([1.0, 2.0, 3.0, 4.0, 6.0]) {
        let fixed = || record(track, 2.0, 160).to_log();
        let changing = || stop_and_go(track, 70).to_log();
        let read = |log: Vec<u8>| read_log(&log[..]).expect("valid log");
        for (drives, versions, delays) in [
            ([fixed(), changing()], [version, 5.0], [160.0, 70.0]),
            ([changing(), fixed()], [5.0, version], [70.0, 160.0]),
            ([changing(), changing()], [5.0; 2], [70.0; 2]),
        ] {
            let drives = drives.map(read);
            let json = exported(&drives);
            assert_eq!(json.at("track.name").text(), track.to_string());
            assert_eq!(json.at("runs").list().len(), 2);
            for (index, drive) in drives.iter().enumerate() {
                let run = json.at("runs").at(&index.to_string());
                assert_eq!(run.at("log_version").number(), versions[index], "{track}");
                assert_eq!(run.at("delay_ms").number(), delays[index], "{track}");
                assert_shows(run, drive, &format!("{track}, run {index}"));
            }
        }
    }
}

#[test]
fn the_header_names_the_format_the_build_and_the_model() {
    let drive = || Drive::Constant(record(Track::Oval, 4.0, 160));
    let json = exported(&[drive(), drive()]);
    assert_eq!(json.at("schema").text(), "unitlap-export");
    assert_eq!(json.at("schema_version").number(), 1.0);
    let producer = json.at("producer");
    let version = producer.at("crate_version").text();
    assert_eq!(version, env!("CARGO_PKG_VERSION"));
    assert_eq!(producer.at("os").text(), std::env::consts::OS);
    assert_eq!(producer.at("arch").text(), std::env::consts::ARCH);
    assert_eq!(json.at("sample_period_ms").number(), 1.0);
    assert_eq!(json.at("control_period_ms").number(), 10.0);
    assert_eq!(json.at("track.road_width").number(), 4.0);
    let vehicle = json.at("vehicle");
    assert_eq!(vehicle.at("disk_radius").number(), 0.9);
    let limits = vehicle.at("limits");
    assert_eq!(limits.at("curvature").number(), 0.25);
    assert_eq!(limits.at("lateral_acceleration").number(), 10.0);
    let changing = limits.at("changing_speed");
    assert_eq!(changing.at("speed").numbers(), [0.0, 20.0]);
    assert_eq!(changing.at("acceleration").numbers(), [-8.0, 4.0]);
}

/// The limits in the document are those that drives run into.
#[test]
fn drives_reach_the_documented_limits_and_stay_within_them() {
    // Turns as tightly as possible while it stops, and then goes as fast as it can.
    let mut tick = 0;
    let stop = record_drive(Track::LeftCorner, 0, |_| {
        tick += 1;
        DriveCommand::new(if tick > 130 { 9.0 } else { 0.0 }, -100.0)
    });
    // Leaves the turn at 12 m/s and has the last straight to speed up.
    let mut steering = PurePursuit::new(4.0).expect("valid lookahead");
    let fast = record_drive(Track::LeftCorner, 0, |observation| {
        let is_turning = observation.pose.y < 14.5;
        let missing = if is_turning {
            12.11 - observation.speed
        } else {
            1.0
        };
        DriveCommand::new(steering.step(observation).curvature, missing * 100.0)
    });
    let (mut curvature, mut lateral) = (0.0_f64, 0.0_f64);
    let (mut slowest, mut fastest) = (f64::INFINITY, 0.0_f64);
    let (mut braking, mut acceleration) = (0.0_f64, 0.0_f64);
    for drive in [stop, fast] {
        let json = exported_run(Drive::Paced(drive));
        let speeds = json.at("samples.speed").numbers();
        for pair in speeds.windows(2) {
            let measured = (pair[1] - pair[0]) / 0.001;
            braking = braking.min(measured);
            acceleration = acceleration.max(measured);
        }
        for (tick, applied) in json
            .at("controls.applied_curvature")
            .numbers()
            .into_iter()
            .enumerate()
        {
            curvature = curvature.max(applied.abs());
            // The highest speed of a whole tick is at one of its ends.
            let end = (10 * tick + 10).min(speeds.len() - 1);
            let highest = speeds[10 * tick].max(speeds[end]);
            lateral = lateral.max(applied.abs() * highest.powi(2));
        }
        slowest = speeds.iter().copied().fold(slowest, f64::min);
        fastest = speeds.iter().copied().fold(fastest, f64::max);
    }
    assert_eq!((curvature, slowest, fastest), (0.25, 0.0, 20.0));
    for (measured, limit) in [(lateral, 10.0), (braking, -8.0), (acceleration, 4.0)] {
        assert!((measured - limit).abs() < 1e-9, "{measured}, {limit}");
    }
}

/// Requests the same curvature all the time.
struct Constant(f64);

impl Controller for Constant {
    fn step(&mut self, _: &Observation) -> Command {
        Command { curvature: self.0 }
    }
}

#[test]
fn steering_waits_for_the_delay_and_is_limited_even_without_one() {
    // 10 m/s² at 11 m/s.
    let limit = 10.0 / 121.0;
    for (delay_ms, waiting) in [(0, 0), (50, 5), (200, 20)] {
        let drive = Track::LeftCorner.record(&mut Constant(-1.0), delay_ms);
        let json = exported_run(Drive::Constant(drive.expect("valid run")));
        let requested = json.at("controls.requested_curvature").numbers();
        assert!(requested.iter().all(|&request| request == -1.0));
        let applied = json.at("controls.applied_curvature").numbers();
        assert!(applied.len() > waiting);
        let (before, after) = applied.split_at(waiting);
        assert!(before.iter().all(|&curvature| curvature == 0.0));
        assert!(after.iter().all(|&curvature| curvature == -limit));
    }
}

#[test]
fn a_speed_limit_within_a_millisecond_shows_in_the_speeds() {
    let json = exported_run(Drive::Paced(stop_and_go(Track::LeftCorner, 0)));
    let speeds = json.at("samples.speed").numbers();
    // Stops after 1571.4 ms and moves off again with 4 m/s² at 2 s.
    for (time_ms, expected) in [(0, -7.0), (1571, -3.0), (1572, 0.0), (2000, 4.0)] {
        let measured = (speeds[time_ms + 1] - speeds[time_ms]) / 0.001;
        assert!((measured - expected).abs() < 1e-9, "{time_ms}: {measured}");
    }
    let requested = json.at("controls.requested_acceleration").numbers();
    assert_eq!((requested[158], requested[200]), (-7.0, 100.0));
}

#[test]
fn outcomes_differ_even_where_drives_start_and_finish_on_one_line() {
    let summary = |drive: Drive| {
        let json = exported_run(drive);
        let times = json.at("checkpoints").list().iter();
        let times: Vec<_> = times.map(|gate| gate.at("time_ms").number()).collect();
        let samples = json.at("samples.x").list().len();
        let controls = json.at("controls.applied_curvature").list().len();
        let (outcome, elapsed) = (json.at("outcome").text(), json.at("elapsed_ms").number());
        (outcome.to_owned(), elapsed, times, samples, controls)
    };
    let fixed =
        |track, lookahead, delay_ms| summary(Drive::Constant(record(track, lookahead, delay_ms)));
    let text = String::from;
    assert_eq!(
        fixed(Track::Oval, 4.0, 160),
        (
            text("finish"),
            12211.0,
            vec![3054.0, 6106.0, 9159.0],
            12212,
            1222
        )
    );
    assert_eq!(
        fixed(Track::Oval, 4.0, 200),
        (text("exit"), 7729.0, vec![3066.0, 6124.0], 7730, 773)
    );
    assert_eq!(
        fixed(Track::Oval, 2.0, 160),
        (text("exit"), 2966.0, vec![], 2967, 297)
    );
    // This one ends on a tick, which has no request.
    assert_eq!(
        fixed(Track::LeftCorner, 4.0, 160),
        (text("finish"), 7600.0, vec![], 7601, 760)
    );
    // Never leaves the straight on which the circuit starts and finishes.
    let stopped = record_drive(Track::Oval, 0, |_| DriveCommand::new(0.0, -8.0));
    assert_eq!(
        summary(Drive::Paced(stopped)),
        (text("timeout"), 15000.0, vec![], 15001, 1500)
    );
}

#[test]
fn the_first_of_equal_minimum_clearances_counts() {
    let lowest = |drive| {
        let json = exported_run(Drive::Paced(drive));
        let lowest = json.at("min_clearance");
        let clearances = json.at("samples.clearance").numbers();
        let value = lowest.at("value").number();
        let ties = clearances.iter().filter(|&&other| other == value).count();
        (lowest.at("time_ms").number(), ties)
    };
    // On the centerline all the time.
    let straight = record_drive(Track::LeftCorner, 0, |_| DriveCommand::new(0.0, -8.0));
    assert_eq!(lowest(straight), (0.0, 15_001));
    // Turns away from it until it stops, 1375 ms after the start.
    let aside = record_drive(Track::LeftCorner, 0, |_| DriveCommand::new(0.01, -8.0));
    assert_eq!(lowest(aside), (1375.0, 15_001 - 1375));
}

#[test]
fn clearances_keep_their_sign_and_digits() {
    let json = exported_run(Drive::Constant(record(Track::LeftCorner, 2.0, 160)));
    let clearances = json.at("samples.clearance").numbers();
    let [.., before, exit] = clearances[..] else {
        panic!("two samples");
    };
    // Both are less than a millimetre from the edge.
    assert!(before > 0.0 && before < 0.001, "{before}");
    assert!(exit < 0.0 && exit > -0.001, "{exit}");
    assert_eq!(json.at("min_clearance.value").number(), exit);
    assert_eq!(json.at("min_clearance.time_ms").number(), 4329.0);
}

#[test]
fn extreme_requests_keep_every_bit() {
    let extremes = [
        f64::MAX,
        f64::MIN,
        f64::MIN_POSITIVE,
        f64::from_bits(1),
        -0.0,
        0.1 + 0.2,
        1e16,
    ];
    let mut tick = 0;
    let drive = record_drive(Track::SBend, 100, |_| {
        let request = extremes[tick % extremes.len()];
        tick += 1;
        DriveCommand::new(request, -request)
    });
    let drives = [Drive::Paced(drive.clone()), Drive::Paced(drive)];
    let text = document(&drives).expect("the same track");
    let json = Json::document(&text);
    assert_shows(json.at("runs.0"), &drives[0], "extremes");
    assert!(text.contains(
        "\"requested_curvature\":[1.7976931348623157e308,-1.7976931348623157e308,\
         2.2250738585072014e-308,5e-324,-0.0,0.30000000000000004,1e16,"
    ));
}

/// Every point of a column pair of the road.
fn line(json: &Json, x: &str, y: &str) -> Vec<(f64, f64)> {
    let road = json.at("track.road");
    let (xs, ys) = (road.at(x).numbers(), road.at(y).numbers());
    assert_eq!(xs.len(), ys.len());
    xs.into_iter().zip(ys).collect()
}

fn apart(a: (f64, f64), b: (f64, f64)) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

fn road_of(track: Track) -> Json {
    let drive = || Drive::Constant(record(track, 4.0, 0));
    exported(&[drive(), drive()])
}

#[test]
fn the_road_is_sampled_from_start_to_finish() {
    // The length and the places where sections meet, which the README and `Track` give.
    let bend = 0.75_f64.atan();
    let chicane = [
        (-15.0, 0.0),
        (5.0, 20.0),
        (-8.0, 33.0),
        (-12.0, 33.0),
        (-21.0, 30.0),
        (-30.0, 27.0),
        (-34.0, 27.0),
        (-34.0, 0.0),
        (-25.0, 0.0),
    ];
    let half = 15.0 * 0.5_f64.sqrt();
    let s_bend = [
        (0.0, 0.0),
        (half, 15.0 - half),
        (2.0 * half, 30.0 - 2.0 * half),
        (2.0 * half + 35.0, 30.0 - 2.0 * half),
    ];
    let oval = [
        (-15.0, 0.0),
        (-15.0, 30.0),
        (-35.0, 30.0),
        (-35.0, 0.0),
        (-25.0, 0.0),
    ];
    // The track, its length, where its sections end, and how far it turns in all.
    let courses = [
        (
            Track::LeftCorner,
            60.0 + 7.5 * PI,
            &[(0.0, 0.0), (15.0, 15.0), (15.0, 50.0)][..],
            FRAC_PI_2,
        ),
        (
            Track::RightCorner,
            60.0 + 6.5 * PI,
            &[(0.0, 0.0), (13.0, -13.0), (13.0, -48.0)],
            -FRAC_PI_2,
        ),
        (Track::SBend, 60.0 + 7.5 * PI, &s_bend, 0.0),
        (Track::Oval, 40.0 + 30.0 * PI, &oval, TAU),
        (
            Track::Chicane,
            27.0 + 30.0 * PI + 30.0 * bend,
            &chicane,
            TAU,
        ),
    ];
    assert_eq!(courses.map(|(track, ..)| track), Track::ALL);
    for (track, length, joins, turned) in courses {
        let json = road_of(track);
        let shown = json.at("track.length").number();
        assert!((shown - length).abs() < 1e-9, "{track}: {shown}");

        let distances = json.at("track.road.distance").numbers();
        assert_eq!((distances[0], distances[distances.len() - 1]), (0.0, shown));
        for pair in distances.windows(2) {
            let step = pair[1] - pair[0];
            assert!(step > 0.0 && step < 0.1 + 1e-9, "{track}: {pair:?}");
        }

        let center = line(&json, "x", "y");
        assert_eq!(center.len(), distances.len());
        assert_eq!(center[0], (-25.0, 0.0));
        for &join in joins {
            let is_join = |&point: &(f64, f64)| apart(point, join) < 1e-9;
            assert!(center.iter().any(is_join), "{track}: {join:?}");
        }
        let end = center[center.len() - 1];
        assert!(apart(end, joins[joins.len() - 1]) < 1e-9, "{track}");

        let headings = json.at("track.road.heading").numbers();
        assert_eq!(headings.len(), distances.len());
        assert_eq!(headings[0], 0.0);
        assert!((headings[headings.len() - 1] - turned).abs() < 1e-9);
        for (index, pair) in center.windows(2).enumerate() {
            // From one point to the next the road goes the way between their headings.
            let step = distances[index + 1] - distances[index];
            let heading = (headings[index] + headings[index + 1]) / 2.0;
            let expected = (
                pair[0].0 + step * heading.cos(),
                pair[0].1 + step * heading.sin(),
            );
            assert!(apart(expected, pair[1]) < 1e-6, "{track} at {index}");
            // The tightest centerline radius is 13 m.
            let turn = (headings[index + 1] - headings[index]).abs();
            assert!(turn < 0.1 / 13.0 + 1e-9, "{track} at {index}");
        }

        for (x, y, side) in [("left_x", "left_y", 2.0), ("right_x", "right_y", -2.0)] {
            let edge = line(&json, x, y);
            assert_eq!(edge.len(), center.len());
            for ((edge, center), heading) in edge.iter().zip(&center).zip(&headings) {
                let (dx, dy) = (edge.0 - center.0, edge.1 - center.1);
                let (sin, cos) = heading.sin_cos();
                assert!((dx * cos + dy * sin).abs() < 1e-9, "{track}");
                assert!((dy * cos - dx * sin - side).abs() < 1e-9, "{track}");
            }
        }
    }
}

#[test]
fn only_circuits_are_closed_and_without_a_gap() {
    for &track in Track::ALL {
        let json = road_of(track);
        let is_closed = CLOSED.contains(&track);
        assert_eq!(*json.at("track.closed"), Json::Bool(is_closed));
        for (x, y) in [("x", "y"), ("left_x", "left_y"), ("right_x", "right_y")] {
            let line = line(&json, x, y);
            // Exactly, so that no renderer sees a seam.
            assert_eq!(line[0] == line[line.len() - 1], is_closed, "{track}: {x}");
        }
    }
}

#[test]
fn the_gates_are_numbered_and_point_in_the_driving_direction() {
    let start = ("start", None, (-25.0, 0.0), (1.0, 0.0));
    let finish = |center, forward| ("finish", None, center, forward);
    let checkpoint = |number, center, forward| ("checkpoint", Some(number), center, forward);
    let end = 30.0 * 0.5_f64.sqrt();
    for (track, expected) in [
        (
            Track::LeftCorner,
            vec![start, finish((15.0, 50.0), (0.0, 1.0))],
        ),
        (
            Track::RightCorner,
            vec![start, finish((13.0, -48.0), (0.0, -1.0))],
        ),
        (
            Track::SBend,
            vec![start, finish((end + 35.0, 30.0 - end), (1.0, 0.0))],
        ),
        (
            Track::Oval,
            vec![
                start,
                checkpoint(1.0, (0.0, 15.0), (0.0, 1.0)),
                checkpoint(2.0, (-25.0, 30.0), (-1.0, 0.0)),
                checkpoint(3.0, (-50.0, 15.0), (0.0, -1.0)),
                finish((-25.0, 0.0), (1.0, 0.0)),
            ],
        ),
        (
            Track::Chicane,
            vec![
                start,
                checkpoint(1.0, (5.0, 20.0), (0.0, 1.0)),
                checkpoint(2.0, (-21.0, 30.0), (-0.8, -0.6)),
                checkpoint(3.0, (-47.5, 13.5), (0.0, -1.0)),
                finish((-25.0, 0.0), (1.0, 0.0)),
            ],
        ),
    ] {
        let json = road_of(track);
        let gates = json.at("track.gates").list();
        assert_eq!(gates.len(), expected.len(), "{track}");
        for (gate, (kind, number, center, forward)) in gates.iter().zip(expected) {
            assert_eq!(gate.at("kind").text(), kind, "{track}");
            let shown = gate.at("number");
            assert_eq!(*shown, number.map_or(Json::Null, Json::Number), "{track}");
            let (sin, cos) = gate.at("heading").number().sin_cos();
            assert!(apart((cos, sin), forward) < 1e-9, "{track}, {kind}");
            let shown = (gate.at("x").number(), gate.at("y").number());
            assert!(apart(shown, center) < 1e-9, "{track}, {kind}");
            for (name, side) in [("left", 2.0), ("right", -2.0)] {
                let edge = gate.at(name).numbers();
                let expected = (center.0 - side * forward.1, center.1 + side * forward.0);
                assert!(apart((edge[0], edge[1]), expected) < 1e-9, "{track}");
            }
        }
        let distances: Vec<_> = gates.iter().map(|g| g.at("distance").number()).collect();
        assert!(distances.is_sorted_by(|a, b| a < b), "{track}");
        assert_eq!(distances[0], 0.0);
        assert_eq!(
            distances[distances.len() - 1],
            json.at("track.length").number()
        );
    }
}

/// Recorded times belong to the gate with the same number.
#[test]
fn drives_cross_each_gate_at_its_time() {
    for &track in Track::ALL {
        let json = road_of(track);
        let run = json.at("runs.0");
        assert_eq!(run.at("outcome").text(), "finish");
        let mut times = run.at("checkpoints").list().iter().collect::<Vec<_>>();
        let (xs, ys) = (run.at("samples.x"), run.at("samples.y"));
        for gate in &json.at("track.gates").list()[1..] {
            let time = if gate.at("kind").text() == "finish" {
                run.at("elapsed_ms").number()
            } else {
                let passed = times.remove(0);
                assert_eq!(passed.at("number"), gate.at("number"));
                passed.at("time_ms").number()
            } as usize;
            let (sin, cos) = gate.at("heading").number().sin_cos();
            let past = |time: usize| {
                let (x, y) = (xs.list()[time].number(), ys.list()[time].number());
                (x - gate.at("x").number()) * cos + (y - gate.at("y").number()) * sin
            };
            assert!(past(time - 1) < 1e-9 && past(time) > -1e-9, "{track}");
        }
        assert!(times.is_empty());
    }
}

/// The distance from a point to the centerline of the document. An open road goes on
/// straight before its start and after its finish.
fn distance_to(center: &[(f64, f64)], headings: &[f64], is_closed: bool, p: (f64, f64)) -> f64 {
    let segments = center.windows(2).map(|pair| {
        let (from, to) = (pair[0], pair[1]);
        let (dx, dy) = (to.0 - from.0, to.1 - from.1);
        let along = ((p.0 - from.0) * dx + (p.1 - from.1) * dy) / (dx * dx + dy * dy);
        let along = along.clamp(0.0, 1.0);
        apart(p, (from.0 + along * dx, from.1 + along * dy))
    });
    let nearest = segments.fold(f64::INFINITY, f64::min);
    if is_closed {
        return nearest;
    }
    let last = center.len() - 1;
    let ends = [(0, -1.0), (last, 1.0)].map(|(index, sign)| {
        let (end, (sin, cos)) = (center[index], headings[index].sin_cos());
        let ahead = ((p.0 - end.0) * cos + (p.1 - end.1) * sin) * sign;
        let ahead = ahead.max(0.0) * sign;
        apart(p, (end.0 + ahead * cos, end.1 + ahead * sin))
    });
    ends.into_iter().fold(nearest, f64::min)
}

#[test]
fn projected_points_lie_on_the_road_and_agree_with_the_clearance() {
    for &track in Track::ALL {
        let is_closed = CLOSED.contains(&track);
        let drives = [
            Drive::Constant(record(track, 2.0, 160)),
            Drive::Paced(stop_and_go(track, 130)),
        ];
        let json = exported(&drives);
        let center = line(&json, "x", "y");
        let headings = json.at("track.road.heading").numbers();
        for run in json.at("runs").list() {
            let column = |name| run.at("samples").at(name).numbers();
            let (xs, ys) = (column("x"), column("y"));
            let (nearest_x, nearest_y) = (column("nearest_x"), column("nearest_y"));
            let end = xs.len() - 1;
            for (time, clearance) in column("clearance").into_iter().enumerate() {
                let nearest = (nearest_x[time], nearest_y[time]);
                let measured = 1.1 - apart((xs[time], ys[time]), nearest);
                assert!((measured - clearance).abs() < 1e-8, "{track}, {time} ms");
                // Every 9 ms, which is no more than 18 cm, and at the end.
                if time % 9 == 0 || time == end {
                    let off = distance_to(&center, &headings, is_closed, nearest);
                    assert!(off < 0.000_2, "{track}, {time} ms: {off}");
                }
            }
        }
    }
}

/// A drive can turn back past the start, and it ends up to 2 cm behind the finish.
#[test]
fn an_open_road_goes_on_straight_past_both_ends() {
    for track in OPEN {
        let json = road_of(track);
        let center = line(&json, "x", "y");
        let headings = json.at("track.road.heading").numbers();
        for (index, sign) in [(0, -1.0), (center.len() - 1, 1.0)] {
            let (end, (sin, cos)) = (center[index], headings[index].sin_cos());
            for ahead in [0.01, 1.0, 40.0] {
                for side in [-1.5, 0.0, 1.1] {
                    let pose = Pose {
                        x: end.0 + sign * ahead * cos - side * sin,
                        y: end.1 + sign * ahead * sin + side * cos,
                        heading: 0.0,
                    };
                    let nearest = track.observation(pose, 11.0).target(0.0);
                    let expected = (end.0 + sign * ahead * cos, end.1 + sign * ahead * sin);
                    let case = format!("{track}: {sign} * {ahead}, {side}");
                    assert!(apart(nearest, expected) < 1e-9, "{case}");
                    let off = distance_to(&center, &headings, false, nearest);
                    assert!(off < 0.000_2, "{case}: {off}");
                }
            }
        }
    }
}

fn call(args: &[&str]) -> (Result<(), (u8, String)>, String) {
    let args: Vec<OsString> = args.iter().map(OsString::from).collect();
    let mut out = Vec::new();
    let result = export(&args, &mut out);
    (result, String::from_utf8(out).expect("JSON is UTF-8"))
}

/// A directory for the files of one test, which is gone after it.
struct Directory(PathBuf);

impl Directory {
    fn new(name: &str) -> Self {
        let name = format!("unitlap export's {name} {}", std::process::id());
        let path = std::env::temp_dir().join(name);
        fs::create_dir(&path).expect("a new directory");
        Self(path)
    }

    fn save(&self, name: &str, content: &[u8]) -> String {
        let path = self.0.join(name);
        fs::write(&path, content).expect("a new file");
        path.to_str().expect("a readable path").to_owned()
    }
}

impl Drop for Directory {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

#[test]
fn two_files_become_one_document_without_their_names() {
    let files = Directory::new("pair");
    let (fixed, changing) = (record(Track::Oval, 4.0, 200), stop_and_go(Track::Oval, 0));
    let a = files.save("--pace ü's a.log", &fixed.to_log());
    let b = files.save("-b.log", &changing.to_log());
    let (result, text) = call(&[&a, &b]);
    assert_eq!(result, Ok(()));
    let drives = [Drive::Constant(fixed), Drive::Paced(changing)];
    assert!(text == document(&drives).expect("the same track"));
    assert!(text == call(&[&a, &b]).1);
    assert_eq!(text.matches('\n').count(), 1);
    assert!(text.ends_with("}\n"));
    for absent in ["pace", "b.log", "unitlap export's"] {
        assert!(!text.contains(absent), "{absent}");
    }
    // The order of the arguments is that of the runs.
    let json = Json::document(&call(&[&b, &a]).1);
    assert_eq!(json.at("runs.0.log_version").number(), 5.0);
    assert_eq!(json.at("runs.1.log_version").number(), 4.0);
}

#[test]
fn unusable_input_writes_nothing() {
    for args in [&[][..], &["a.log"], &["--help"], &["a", "b", "c"]] {
        let (result, text) = call(args);
        let (status, message) = result.expect_err("not two files");
        assert_eq!((status, text.as_str()), (USAGE_ERROR, ""));
        assert_eq!(message, format!("expected two logs\n{USAGE}"));
    }

    let files = Directory::new("errors");
    let log = record(Track::LeftCorner, 2.0, 160).to_log();
    let good = files.save("good.log", &log);
    let other = files.save("other.log", &record(Track::Oval, 4.0, 0).to_log());
    let cut = files.save("cut.log", &log[..log.len() - 1]);
    let large = files.save("large.log", &vec![0; MAX_LOG_BYTES as usize + 1]);
    let mut unknown = log.clone();
    unknown[8] = 7;
    let unknown = files.save("unknown.log", &unknown);
    let directory = files.0.to_str().expect("a readable path").to_owned();
    let missing = files.0.join("missing.log");
    let missing = missing.to_str().expect("a readable path").to_owned();
    for (a, b, expected) in [
        (&missing, &good, "missing.log\" as run A: "),
        (&good, &missing, "missing.log\" as run B: "),
        (&good, &directory, "as run B: "),
        (&cut, &good, "as run A: the log is incomplete"),
        (&good, &large, "as run B: too large for a log"),
        (&good, &unknown, "as run B: unsupported log version 7"),
        (
            &good,
            &other,
            "run A is on the left corner and run B on the oval",
        ),
    ] {
        let (result, text) = call(&[a, b]);
        let (status, message) = result.expect_err(expected);
        assert_eq!((status, text.as_str()), (FAILURE, ""), "{message}");
        assert!(message.contains(expected), "{message}");
    }
}

/// Set only for the process that a test starts in a directory of its own. It says whether
/// that directory has files with the names of options.
const HAS_FILES: &str = "UNITLAP_EXPORT_TEST_HAS_FILES";

/// Two arguments are files even if they look like options. Such names are relative, so this
/// runs itself again where it knows what they lead to. The directory from which the tests
/// were started may have files with these names.
#[test]
fn two_arguments_are_files_even_if_they_look_like_options() {
    if let Some(has_files) = std::env::var_os(HAS_FILES) {
        return assert_options_are_files(has_files == "true");
    }
    let this_test = "tests::two_arguments_are_files_even_if_they_look_like_options";
    let files = Directory::new("options");
    let log = record(Track::LeftCorner, 2.0, 160).to_log();
    files.save("good.log", &log);
    for has_files in [false, true] {
        if has_files {
            files.save("--help", &log);
            files.save("--pace", &stop_and_go(Track::LeftCorner, 0).to_log());
        }
        let output = Process::new(std::env::current_exe().expect("a path to the tests"))
            .args(["--exact", this_test])
            .env(HAS_FILES, has_files.to_string())
            .current_dir(&files.0)
            .output()
            .expect("the tests start again");
        assert!(output.status.success(), "{has_files}: {output:?}");
        // Under another name the test would not have run, which is no failure either.
        let text = String::from_utf8_lossy(&output.stdout);
        assert!(text.contains("1 passed"), "{has_files}: {text}");
    }
}

fn assert_options_are_files(has_files: bool) {
    if has_files {
        let (result, text) = call(&["--help", "--pace"]);
        assert_eq!(result, Ok(()));
        let json = Json::document(&text);
        assert_eq!(json.at("runs.0.log_version").number(), 1.0);
        assert_eq!(json.at("runs.1.log_version").number(), 5.0);
        return;
    }
    for (args, expected) in [
        (["--pace", "good.log"], "cannot use \"--pace\" as run A: "),
        (["good.log", "--help"], "cannot use \"--help\" as run B: "),
    ] {
        let (result, text) = call(&args);
        let (status, message) = result.expect_err(expected);
        assert_eq!((status, text.as_str()), (FAILURE, ""), "{message}");
        assert!(message.starts_with(expected), "{message}");
    }
}

/// A writer that fails, at once or only when it is flushed.
struct Broken {
    kind: ErrorKind,
    takes_bytes: bool,
}

impl Write for Broken {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        if self.takes_bytes {
            Ok(bytes.len())
        } else {
            Err(self.kind.into())
        }
    }

    fn flush(&mut self) -> io::Result<()> {
        Err(self.kind.into())
    }
}

#[test]
fn only_a_reader_that_leaves_early_is_no_error() {
    let files = Directory::new("output");
    let log = files.save("a.log", &record(Track::LeftCorner, 2.0, 160).to_log());
    let args = [&log, &log].map(OsString::from);
    for takes_bytes in [false, true] {
        let write = |kind| export(&args, &mut Broken { kind, takes_bytes });
        assert_eq!(write(ErrorKind::BrokenPipe), Ok(()));
        let (status, message) = write(ErrorKind::StorageFull).expect_err("a full disk");
        assert_eq!(status, FAILURE);
        assert!(message.starts_with("cannot write the JSON: "), "{message}");
    }
}
