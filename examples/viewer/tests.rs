use std::io;

use unitlap::{Controller, DriveCommand, DriveRecording, Outcome, Recording, Sample};

use super::*;
use crate::data::{self, clearance};
use crate::drives::{MAX_LOG_BYTES, read_log};

mod regressions;

fn record(track: Track, lookahead: f64, delay_ms: usize) -> Recording {
    let mut controller = PurePursuit::new(lookahead).expect("valid lookahead");
    track.record(&mut controller, delay_ms).expect("valid run")
}

/// A drive as it is on a page where no speed changes.
fn drive(recording: &Recording) -> String {
    data::drive(&Drive::Constant(recording.clone()), false)
}

/// Slows down, waits, and then goes on faster than the turns allow.
fn stop_and_go(track: Track, delay_ms: usize) -> DriveRecording {
    let mut steering = PurePursuit::new(4.0).expect("valid lookahead");
    let mut tick = 0;
    let controller = |observation: &unitlap::Observation| {
        tick += 1;
        let curvature = steering.step(observation).curvature;
        DriveCommand::new(curvature, if tick <= 200 { -7.0 } else { 100.0 })
    };
    let recording = track.record_drive(controller, delay_ms);
    recording.expect("valid commands")
}

/// The text of one value of a drive.
fn field<'a>(json: &'a str, name: &str) -> &'a str {
    let key = format!("\"{name}\":");
    let start = json.find(&key).expect("the drive has the field") + key.len();
    let rest = &json[start..];
    let end = if rest.starts_with("[[") {
        rest.find("]]").map(|end| end + 2)
    } else if rest.starts_with('[') {
        rest.find(']').map(|end| end + 1)
    } else {
        rest.find([',', '}'])
    };
    &rest[..end.expect("the value ends")]
}

fn numbers(json: &str, name: &str) -> Vec<f64> {
    let items = field(json, name).trim_matches(['[', ']']).split(',');
    items
        .filter(|item| !item.is_empty())
        .map(|item| item.parse().expect("a number"))
        .collect()
}

fn assert_shows(json: &str, recording: &Drive) {
    let (run, samples) = (recording.run(), recording.samples());
    let end = samples.len() - 1;
    assert_eq!(field(json, "delay"), run.delay_ms.to_string());
    let speed = match recording {
        Drive::Constant(recording) => recording.speed().to_string(),
        Drive::Paced(_) => "null".to_owned(),
    };
    assert_eq!(field(json, "speed"), speed);
    assert_eq!(field(json, "outcome"), format!("\"{}\"", run.outcome));
    assert_eq!(field(json, "end"), end.to_string());
    assert_eq!(end as f64 / 1000.0, run.seconds);

    // A position at every tick before the end and then the end, which is not repeated
    // if it is on a tick.
    let times: Vec<usize> = (0..end).step_by(10).chain([end]).collect();
    let (xs, ys) = (numbers(json, "x"), numbers(json, "y"));
    assert_eq!((xs.len(), ys.len()), (times.len(), times.len()));
    for ((x, y), time) in xs.iter().zip(&ys).zip(times) {
        let pose = samples[time].pose;
        assert!((x / 1000.0 - pose.x).abs() < 0.000_501, "x at {time} ms");
        assert!((y / 1000.0 - pose.y).abs() < 0.000_501, "y at {time} ms");
    }

    let shown = numbers(json, "clearance");
    assert_eq!(shown.len(), samples.len());
    for (shown, sample) in shown.iter().zip(samples) {
        let precise = sample.clearance * 1000.0;
        let tolerance = if precise.abs() < 1.0 { 0.0 } else { 0.500_001 };
        assert!((shown - precise).abs() <= tolerance, "{shown}: {sample:?}");
        assert_eq!(*shown < 0.0, sample.clearance < 0.0, "{sample:?}");
    }
    let lowest: usize = field(json, "lowest").parse().expect("a time");
    assert_eq!(samples[lowest].clearance, run.min_clearance);
    let is_lowest = |sample: &Sample| sample.clearance == run.min_clearance;
    assert_eq!(samples.iter().position(is_lowest), Some(lowest));

    let expected = recording.checkpoint_times_ms().iter().map(|&ms| ms as f64);
    assert_eq!(numbers(json, "checkpoints"), expected.collect::<Vec<_>>());

    // The steering keeps every bit, also the sign of a zero.
    let bits = |values: Vec<f64>| -> Vec<u64> { values.into_iter().map(f64::to_bits).collect() };
    let controls = recording.controls();
    assert_eq!(
        bits(numbers(json, "requested")),
        bits(controls.iter().map(|control| control.requested).collect())
    );
    assert_eq!(
        bits(numbers(json, "applied")),
        bits(controls.iter().map(|control| control.applied).collect())
    );
}

#[test]
fn the_built_in_page_has_all_210_drives_in_order() {
    let comparison = built_in().expect("valid runs");
    assert_eq!(comparison.delays, Vec::from_iter((0..=200).step_by(10)));
    let json = comparison.to_json();
    let mut drives = json.split("{\"delay\":").skip(1);
    for &track in Track::ALL {
        for delay_ms in (0..=200).step_by(10) {
            for lookahead in [2.0, 4.0] {
                let drive = drives.next().expect("a drive for every setting");
                let drive = format!("{{\"delay\":{drive}");
                let recording = record(track, lookahead, delay_ms);
                assert_shows(&drive, &Drive::Constant(recording));
            }
        }
    }
    assert_eq!(drives.count(), 0);
    // No speed changes, so there is nothing about that.
    for absent in ["speeds", "accelerations", "states", "braking", "baselines"] {
        assert!(!json.contains(absent), "{absent}");
    }
}

#[test]
fn the_built_in_page_opens_with_the_reference_failure() {
    let comparison = built_in().expect("valid runs");
    let [track, delay] = comparison.first;
    let (track, pairs) = &comparison.tracks[track];
    assert_eq!(*track, Track::LeftCorner);
    let [original, revised] = pairs[delay].each_ref().map(Drive::run);
    assert_eq!((original.delay_ms, revised.delay_ms), (160, 160));
    assert_eq!((original.outcome, original.seconds), (Outcome::Exit, 4.329));
    assert_eq!((revised.outcome, revised.seconds), (Outcome::Finish, 7.6));
}

#[test]
fn a_drive_can_end_on_a_tick_or_between_two() {
    let exit = drive(&record(Track::LeftCorner, 2.0, 160));
    assert_eq!(field(&exit, "end"), "4329");
    // Ticks 0 to 432 and the end. The last tick is at 4320 ms.
    assert_eq!(numbers(&exit, "x").len(), 434);
    assert_eq!(numbers(&exit, "applied").len(), 433);

    let finish = drive(&record(Track::LeftCorner, 4.0, 160));
    assert_eq!(field(&finish, "end"), "7600");
    assert_eq!(numbers(&finish, "x").len(), 761);
    // No tick follows the end, so there is one value less.
    assert_eq!(numbers(&finish, "applied").len(), 760);
}

#[test]
fn an_early_exit_keeps_the_checkpoints_it_reached() {
    let exit = drive(&record(Track::Oval, 4.0, 200));
    assert_eq!(field(&exit, "outcome"), "\"exit\"");
    assert_eq!(field(&exit, "end"), "7729");
    assert_eq!(field(&exit, "checkpoints"), "[3066,6124]");
    let exit = drive(&record(Track::Oval, 2.0, 160));
    assert_eq!(field(&exit, "checkpoints"), "[]");
}

/// The label of an oblique gate is beside the end of its line and not at a corner.
#[test]
fn an_oblique_gate_is_drawn_at_its_angle() {
    let drives = || Drive::Constant(record(Track::Chicane, 4.0, 160));
    let comparison = pair([drives(), drives()]).expect("the same track");
    let json = comparison.to_json();
    for line in [
        r#"{"label":"1","at":[50,-200],"turned":-90,"toward":[-1,0]}"#,
        r#"{"label":"2","at":[-210,-300],"turned":-216.87,"toward":[0.6,0.8]}"#,
        r#"{"label":"3","at":[-475,-135],"turned":-270,"toward":[1,0]}"#,
        r#"{"label":"Start and finish","at":[-250,0],"turned":0,"toward":[0,-1]}"#,
    ] {
        assert!(json.contains(line), "{line}");
    }
    let shown = drive(&record(Track::Chicane, 4.0, 160));
    assert_eq!(field(&shown, "checkpoints"), "[3767,6874]");
    assert_eq!(field(&shown, "end"), "8772");
}

#[test]
fn clearances_under_a_millimetre_keep_their_digits() {
    let shown = |metres: f64| -> f64 { clearance(metres).parse().expect("a number") };
    assert_eq!(
        [
            1.1, 0.0016, 0.0014, 0.001, 0.0, -0.0, -0.001, -0.0014, -0.0016
        ]
        .map(shown),
        [1100.0, 2.0, 1.0, 1.0, 0.0, 0.0, -1.0, -1.0, -2.0]
    );
    assert_eq!([0.0004, -0.0009].map(shown), [0.4, -0.9]);
    // However little a disk is over the edge, it never reads as zero.
    assert!(shown(-f64::from_bits(1)) < 0.0);

    let last = |track, lookahead, delay_ms| {
        let shown = numbers(&drive(&record(track, lookahead, delay_ms)), "clearance");
        [shown[shown.len() - 2], shown[shown.len() - 1]]
    };
    let assert_near = |shown: f64, expected: f64| {
        assert!((shown - expected).abs() < 5e-4, "{shown} is not {expected}");
    };
    let [before, exit] = last(Track::LeftCorner, 2.0, 160);
    assert_near(before, 0.158);
    assert_near(exit, -0.811);
    assert_near(last(Track::SBend, 2.0, 160)[1], -0.119);
    assert_near(last(Track::Oval, 4.0, 200)[1], -0.279);
}

// Offsets in a log, which `Recording::to_log` documents.
const VERSION: usize = 8;
const SPEED: usize = 12;
const COUNT: usize = 20;
const REQUESTS: usize = 22;

fn with(log: &[u8], offset: usize, bytes: &[u8]) -> Vec<u8> {
    let mut changed = log.to_vec();
    changed[offset..offset + bytes.len()].copy_from_slice(bytes);
    changed
}

fn error(log: &[u8]) -> String {
    read_log(log).err().expect("the log should be rejected")
}

#[test]
fn saved_drives_can_differ_in_speed_and_delay() {
    let a = read_log(&record(Track::LeftCorner, 2.0, 160).to_log()[..]).expect("valid log");
    // Straight ahead at 9.5 m/s, into the outside of the turn.
    let log = |count: u16| {
        let mut log = record(Track::LeftCorner, 2.0, 0).to_log();
        log.truncate(REQUESTS);
        log = with(&log, SPEED, &9.5_f64.to_le_bytes());
        log = with(&log, COUNT, &count.to_le_bytes());
        log.extend([0; 8].repeat(count.into()));
        log
    };
    let b = (1..1500).find_map(|count| read_log(&log(count)[..]).ok());
    let b = b.expect("one of these logs has the right length");

    let [json_a, json_b] = [&a, &b].map(|recording| data::drive(recording, false));
    let comparison = pair([a, b]).expect("the same track");
    let json = comparison.to_json();
    let start = r#"{"runs":[{"name":"Run A","short":"A","role":""},{"name":"Run B","short":"B","role":""}],"delays":[],"first":[0,0],"tracks":[{"name":"left corner","#;
    assert!(json.starts_with(start), "{}", &json[..300]);
    assert!(json.ends_with(&format!("\"pairs\":[[{json_a},{json_b}]]}}]}}")));
    assert!(json_a.starts_with(r#"{"delay":160,"speed":11,"#));
    assert!(json_b.starts_with(r#"{"delay":0,"speed":9.5,"#));
    assert_shows(&json_b, &comparison.tracks[0].1[0][1]);
}

#[test]
fn extreme_requests_keep_their_value_and_stay_short() {
    let mut log = record(Track::LeftCorner, 2.0, 160).to_log();
    let extremes = [
        f64::MAX,
        f64::MIN,
        f64::MIN_POSITIVE,
        f64::from_bits(1),
        -0.0,
        -1e-7,
    ];
    // The last requests never take effect, so the drive stays the same.
    let start = log.len() - 8 * extremes.len();
    for (index, value) in extremes.iter().enumerate() {
        log = with(&log, start + 8 * index, &value.to_le_bytes());
    }
    let recording = read_log(&log[..]).expect("valid log");
    let json = data::drive(&recording, false);
    assert_shows(&json, &recording);
    let requested = field(&json, "requested");
    assert!(requested.ends_with(
        ",1.7976931348623157e308,-1.7976931348623157e308,2.2250738585072014e-308,5e-324,-0,-1e-7]"
    ));
    assert!(requested.split(',').all(|value| value.len() <= 25));
}

#[test]
fn damaged_logs_are_rejected() {
    let log = record(Track::LeftCorner, 2.0, 160).to_log();
    assert_eq!(error(b""), "not a unitlap log");
    assert_eq!(error(b"<script>alert(1)</script>"), "not a unitlap log");
    assert_eq!(error(&log[..log.len() - 1]), "the log is incomplete");
    assert_eq!(
        error(&[&log[..], b"\n"].concat()),
        "unexpected data after the log: 1 bytes"
    );
    assert_eq!(
        error(&with(&log, VERSION, &[9])),
        "unsupported log version 9: expected 1, 2, 3, 4, 5 or 6"
    );
    assert_eq!(
        error(&with(&log, SPEED, &12.0_f64.to_le_bytes())),
        "unsupported speed of 12 m/s: expected 11 or 9.5"
    );
    let not_a_number = with(&log, REQUESTS, &f64::NAN.to_le_bytes());
    assert!(error(&not_a_number).starts_with("the log requests a curvature of NaN"));
}

#[test]
fn an_endless_file_is_not_read_to_its_end() {
    let message = read_log(io::repeat(0)).err().expect("too large");
    assert_eq!(
        message,
        "too large for a log, which has at most 24016 bytes"
    );

    // The limit leaves room for the longest log, and one byte more is too much.
    let recording = Track::Oval.record_drive(|_| DriveCommand::new(0.0, -8.0), 0);
    let mut longest = recording.expect("valid commands").to_log();
    assert_eq!(longest.len() as u64, MAX_LOG_BYTES);
    let timeout = read_log(&longest[..]).expect("valid log");
    assert_eq!(timeout.run().outcome, Outcome::Timeout);
    longest.push(0);
    assert!(error(&longest).starts_with("too large for a log"));

    // The longest log at constant speed has too many requests for its drive, but it is
    // read completely.
    let mut log = record(Track::LeftCorner, 2.0, 160).to_log();
    log.truncate(REQUESTS);
    log = with(&log, COUNT, &1500_u16.to_le_bytes());
    log.extend([0; 8 * 1500]);
    assert_eq!(log.len(), 12_022);
    assert!(error(&log).starts_with("the log has too many requests"));
}

#[test]
fn logs_from_different_tracks_are_rejected() {
    let constant = |track| Drive::Constant(record(track, 4.0, 100));
    let paced = Drive::Paced(stop_and_go(Track::LeftCorner, 0));
    assert!(pair([paced, constant(Track::SBend)]).is_err());
    let drives = [Track::LeftCorner, Track::Oval].map(constant);
    assert_eq!(
        pair(drives).err().expect("two tracks"),
        "the logs are from different tracks: run A is on the left corner and run B on the oval"
    );
    // Both circuits, one drive at constant and one at changing speed.
    let drives = [
        constant(Track::Chicane),
        Drive::Paced(stop_and_go(Track::Oval, 0)),
    ];
    assert_eq!(
        pair(drives).err().expect("two tracks"),
        "the logs are from different tracks: run A is on the chicane and run B on the oval"
    );
}

#[test]
fn an_unreadable_file_is_named_in_the_error() {
    let missing = OsString::from("no such directory/a.log");
    let message = saved(&missing, &missing).err().expect("no such file");
    assert!(message.starts_with("cannot use \"no such directory/a.log\" as run A: "));
}

/// Checks what a page with changing speed says about it, from the recorded speeds alone.
fn assert_shows_motion(json: &str, recording: &Drive) {
    let speeds = recording.speeds();
    let shown = numbers(json, "speeds");
    assert_eq!(shown.len(), recording.samples().len());
    for (shown, speed) in shown.iter().zip(&speeds) {
        assert!((shown / 1000.0 - speed).abs() < 0.000_501);
    }
    let [slowest, fastest] = numbers(json, "range")[..] else {
        panic!("a range has two ends");
    };
    assert!(
        shown
            .iter()
            .all(|speed| (slowest..=fastest).contains(speed))
    );
    assert!(shown.contains(&slowest) && shown.contains(&fastest));

    // One value for every millisecond and none after the end.
    let accelerations = numbers(json, "accelerations");
    assert_eq!(accelerations.len(), speeds.len() - 1);
    for (shown, pair) in accelerations.iter().zip(speeds.windows(2)) {
        assert!((-8000.0..=4000.0).contains(shown), "{shown}");
        let actual = (pair[1] - pair[0]) / 0.001;
        assert!((shown / 1000.0 - actual).abs() < 0.000_501, "{shown}");
    }

    // The intervals are apart and have exactly the milliseconds with braking.
    let braking = field(json, "braking").split(['[', ']', ',']);
    let braking = braking.filter(|part| !part.is_empty());
    let times: Vec<usize> = braking.map(|part| part.parse().expect("a time")).collect();
    let intervals: Vec<_> = times.chunks(2).map(|pair| pair[0]..pair[1]).collect();
    assert!(intervals.windows(2).all(|pair| pair[0].end < pair[1].start));
    for (time, acceleration) in accelerations.iter().enumerate() {
        let count = intervals.iter().filter(|interval| interval.contains(&time));
        assert_eq!(count.count(), usize::from(*acceleration < 0.0), "{time} ms");
    }
}

#[test]
fn rest_and_the_highest_speed_are_not_shown_as_the_request() {
    // Stops 1571.4 ms after the start and moves off at 2 s.
    let recording = Drive::Paced(stop_and_go(Track::LeftCorner, 0));
    let json = data::drive(&recording, true);
    assert_shows(&json, &recording);
    assert_shows_motion(&json, &recording);
    let accelerations = numbers(&json, "accelerations");
    // Within its millisecond the stop takes 3/7 of the time.
    assert_eq!(accelerations[1569..1573], [-7000.0, -7000.0, -3000.0, 0.0]);
    assert_eq!(accelerations[1999..2001], [0.0, 4000.0]);
    assert_eq!(field(&json, "braking"), "[[0,1572]]");
    let states = field(&json, "states");
    assert!(states.starts_with(r#"[[0,"braking"],[1572,"at rest"],[2000,"accelerating"]"#));

    // The last straight of the left corner is long enough to reach 20 m/s.
    let mut steering = PurePursuit::new(4.0).expect("valid lookahead");
    let controller = |observation: &unitlap::Observation| {
        let is_turning = observation.pose.y < 14.5;
        let missing = if is_turning {
            12.11 - observation.speed
        } else {
            1.0
        };
        DriveCommand::new(steering.step(observation).curvature, missing * 100.0)
    };
    let fast = Track::LeftCorner.record_drive(controller, 0);
    let fast = Drive::Paced(fast.expect("valid commands"));
    let json = data::drive(&fast, true);
    assert_shows_motion(&json, &fast);
    let reached = fast.speeds().iter().position(|&speed| speed == TOP_SPEED);
    let reached = reached.expect("reaches the highest speed");
    let accelerations = numbers(&json, "accelerations");
    assert!((1.0..4000.0).contains(&accelerations[reached - 1]));
    assert!(accelerations[reached..].iter().all(|&value| value == 0.0));
    let last = format!(r#",[{reached},"at 20 m/s"]]"#);
    assert!(field(&json, "states").ends_with(&last));
}

/// Highest speed in m/s that `Track::drive` allows.
const TOP_SPEED: f64 = 20.0;

#[test]
fn a_braking_drive_can_end_before_it_stops() {
    let recording = Track::SBend.record_drive(|_| DriveCommand::new(0.2, -1.0), 0);
    let recording = Drive::Paced(recording.expect("valid commands"));
    assert_eq!(recording.run().outcome, Outcome::Exit);
    let json = data::drive(&recording, true);
    assert_shows_motion(&json, &recording);
    let end = recording.samples().len() - 1;
    assert_eq!(field(&json, "braking"), format!("[[0,{end}]]"));
}

/// Speeds in the last digits that a controller swings around are no braking.
#[test]
fn holding_a_speed_with_rounding_errors_is_steady() {
    let mut tick = 0;
    let controller = |_: &unitlap::Observation| {
        tick += 1;
        DriveCommand::new(0.0, if tick % 2 == 0 { 1e-12 } else { -1e-12 })
    };
    let recording = Track::LeftCorner.record_drive(controller, 0);
    let json = data::drive(&Drive::Paced(recording.expect("valid commands")), true);
    assert_eq!(field(&json, "states"), r#"[[0,"steady"]]"#);
    assert!(json.ends_with(r#""braking":[]}"#));
    assert_eq!(field(&json, "range"), "[11000,11000]");
}

/// The case has to be the same for the whole drive, whatever the speeds round to.
#[test]
fn accelerations_that_round_either_way_do_not_flicker() {
    let half = 0.000_5_f64;
    for (requested, shown) in [
        (half, 1),
        (half.next_down(), 0),
        (half.next_up(), 1),
        (0.000_499, 0),
        (0.001_5, 2),
        (0.002_5, 3),
        (0.0, 0),
        // Beyond the limits, which are 4 and -8 m/s².
        (3.999_5, 4000),
        (4.000_5, 4000),
        (7.999_5, 8000),
        (8.000_5, 8000),
    ] {
        for sign in [1, -1] {
            let shown = if sign == 1 { shown.min(4000) } else { -shown };
            let mut steering = PurePursuit::new(4.0).expect("valid lookahead");
            let controller = |observation: &unitlap::Observation| {
                let curvature = steering.step(observation).curvature;
                DriveCommand::new(curvature, f64::from(sign) * requested)
            };
            let recording = Track::Oval.record_drive(controller, 0);
            let recording = Drive::Paced(recording.expect("valid commands"));
            let json = data::drive(&recording, true);
            assert_shows_motion(&json, &recording);

            let speeds = recording.speeds();
            let is_free = |pair: &[f64]| pair[1] > 0.0 && pair[1] < TOP_SPEED;
            let free = speeds.windows(2).take_while(|pair| is_free(pair)).count();
            assert!(free > 1000, "{requested}");
            let accelerations = numbers(&json, "accelerations");
            let expected = f64::from(shown);
            assert!(accelerations[..free].iter().all(|&value| value == expected));
            // It can only stop after that, within a millisecond, and then rests.
            assert!(
                accelerations
                    .iter()
                    .skip(free + 1)
                    .all(|&value| value == 0.0)
            );

            let braking = field(&json, "braking");
            assert_eq!(braking != "[]", shown < 0, "{sign} * {requested}");
            assert!(braking == "[]" || braking.starts_with("[[0,"), "{braking}");
            assert!(!braking.contains("],["), "{braking}");
        }
    }
}

#[test]
fn a_half_is_stable_at_rest_at_the_highest_speed_and_when_leaving_it() {
    // At rest nothing brakes, and leaving it counts from its first millisecond on.
    let mut requests = [-8.0, -0.000_5, 0.000_5, 0.0]
        .into_iter()
        .flat_map(|acceleration| [acceleration; 200])
        .chain(std::iter::repeat(0.0));
    let controller =
        |_: &unitlap::Observation| DriveCommand::new(0.0, requests.next().expect("never ends"));
    let recording = Track::LeftCorner.record_drive(controller, 0);
    let recording = Drive::Paced(recording.expect("valid commands"));
    assert_eq!(
        field(&data::drive(&recording, true), "states"),
        r#"[[0,"braking"],[1375,"at rest"],[4000,"accelerating"],[6000,"steady"]]"#
    );

    // Stays at 20 m/s for five ticks and then slows down by a half.
    let mut steering = PurePursuit::new(4.0).expect("valid lookahead");
    let mut at_top = 0;
    let recording = Track::LeftCorner.record_drive(
        |observation| {
            let curvature = steering.step(observation).curvature;
            at_top += usize::from(observation.speed == TOP_SPEED);
            let acceleration = if observation.pose.y < 14.5 {
                (12.11 - observation.speed) / 0.01
            } else if at_top == 0 {
                4.0
            } else if at_top <= 5 {
                0.000_5
            } else {
                -0.000_5
            };
            DriveCommand::new(curvature, acceleration)
        },
        0,
    );
    let recording = Drive::Paced(recording.expect("valid commands"));
    let json = data::drive(&recording, true);
    assert_shows_motion(&json, &recording);
    let states = field(&json, "states");
    let (_, after) = states.split_once(r#""at 20 m/s"],["#).expect("gets there");
    let (time, state) = after.split_once(',').expect("a time and a state");
    assert_eq!(state, r#""braking"]]"#, "{states}");
    let end = recording.samples().len() - 1;
    let braking = field(&json, "braking");
    assert!(braking.ends_with(&format!("[{time},{end}]]")), "{braking}");
}

#[test]
fn old_and_new_logs_can_be_compared_in_either_order() {
    for &track in Track::ALL {
        let (constant, paced) = (record(track, 2.0, 160), stop_and_go(track, 100));
        let read = |log: Vec<u8>| read_log(&log[..]).expect("valid log");
        let orders = [
            [read(constant.to_log()), read(paced.to_log())],
            [read(paced.to_log()), read(constant.to_log())],
            [read(paced.to_log()), read(paced.to_log())],
        ];
        for drives in orders {
            let comparison = pair(drives).expect("the same track");
            let json = comparison.to_json();
            let mut shown = json.split("{\"delay\":").skip(1);
            for recording in &comparison.tracks[0].1[0] {
                let drive = format!("{{\"delay\":{}", shown.next().expect("two drives"));
                assert_shows(&drive, recording);
                assert_shows_motion(&drive, recording);
                match recording {
                    Drive::Constant(drive) => assert!(*drive == constant),
                    Drive::Paced(drive) => assert!(*drive == paced),
                }
            }
            assert_eq!(shown.count(), 0);
        }
    }
}

#[test]
fn damaged_logs_with_changing_speed_are_rejected() {
    let log = stop_and_go(Track::LeftCorner, 0).to_log();
    assert_eq!(error(&log[..log.len() - 1]), "the log is incomplete");
    assert_eq!(
        error(&with(&log, 10, &[7])),
        "unknown track 7: expected 1, 2, 3, 4 or 5"
    );
    let not_a_number = with(&log, 24, &f64::NAN.to_le_bytes());
    assert!(error(&not_a_number).starts_with("the log requests an acceleration of NaN"));
}

/// The page has the drives of the example, whose output the README shows.
#[test]
fn the_pace_page_compares_the_strategies_of_the_example() {
    let comparison = paced().expect("valid runs");
    let name = |[name, _, _]: data::Label| name;
    assert_eq!(
        comparison.runs.clone().map(name),
        ["hold 11 m/s", "brake for turns"]
    );
    let baselines: Vec<_> = comparison.baselines.iter().cloned().map(name).collect();
    assert_eq!(baselines, ["hold 11 m/s", "never brake"]);
    assert_eq!(comparison.first, [0, 0]);
    let [(Track::Oval, pairs)] = &comparison.tracks[..] else {
        panic!("one track");
    };

    let readme = include_str!("../../README.md");
    let json = comparison.to_json();
    let mut shown = json.split("{\"delay\":").skip(1);
    for (baseline, pair) in baselines.iter().zip(pairs) {
        for (name, drive) in [baseline.as_str(), "brake for turns"].iter().zip(pair) {
            let run = drive.run();
            assert_eq!(run.delay_ms, 100);
            let line = format!(
                "{name}: {} at {:.3} s, minimum clearance {:.3} m\n",
                run.outcome, run.seconds, run.min_clearance
            );
            assert!(readme.contains(&line), "{line}");
            let json = format!("{{\"delay\":{}", shown.next().expect("four drives"));
            assert_shows(&json, drive);
            assert_shows_motion(&json, drive);
            // One time to brake before each of the two turns.
            let points = field(&json, "braking").matches("],[").count() + 1;
            let brakes = field(&json, "braking") != "[]";
            assert_eq!(
                (brakes, points),
                (*name == "brake for turns", 1 + usize::from(brakes))
            );
        }
    }
    assert_eq!(shown.count(), 0);
}

#[test]
fn two_arguments_are_files_even_if_they_look_like_options() {
    let requested = |args: &[&str]| {
        let args: Vec<OsString> = args.iter().map(OsString::from).collect();
        super::requested(&args)
    };
    let error = |args| requested(args).expect("two files").err();
    let message = error(&["--pace", "--pace"]).expect("no such file");
    assert!(message.starts_with("cannot use \"--pace\" as run A: "));
    let page = requested(&["--pace"]).expect("an option");
    assert_eq!(page.expect("valid runs").baselines.len(), 2);
    for args in [&["a.log"][..], &["--help"], &["--pace", "a.log", "b.log"]] {
        assert!(requested(args).is_none(), "{args:?}");
    }
}

/// Every kind of page is the same document apart from the measurements, load nothing
/// and are the same every time.
#[test]
fn the_page_stands_alone() {
    let saved_pair = || {
        let revised = Drive::Constant(record(Track::Oval, 4.0, 150));
        pair([Drive::Paced(stop_and_go(Track::Oval, 150)), revised])
    };
    let documents = [built_in, paced, saved_pair as fn() -> _].map(|source| {
        let comparison = source().expect("valid runs");
        let page = page(&comparison);
        assert!(page == super::page(&source().expect("valid runs")));

        let json = comparison.to_json();
        assert!(!json.contains(['<', '&', '\n']) && !json.contains("{{"));
        assert_eq!(page.matches(&json).count(), 1);
        page.replace(&json, "")
    });
    assert!(documents[0] == documents[1] && documents[0] == documents[2]);

    assert_loads_nothing(&documents[0], 3);
}

/// Checks a page without its data.
fn assert_loads_nothing(document: &str, scripts: usize) {
    assert!(document.starts_with("<!DOCTYPE html>"));
    assert!(document.contains("content=\"default-src 'none'; "));
    for (part, count) in [("<script", scripts), ("</script>", scripts), ("<style>", 1)] {
        assert_eq!(document.matches(part).count(), count, "{part}");
    }
    for absent in [
        "{{",
        "://",
        " src=",
        "<link",
        "@import",
        "@font-face",
        "fetch(",
        "XMLHttpRequest",
        "WebSocket",
        "sendBeacon",
        "import(",
        "Storage",
        "cookie",
        "indexedDB",
        "<audio",
        "Audio(",
        "autoplay",
        "innerHTML",
    ] {
        assert!(!document.contains(absent), "{absent}");
    }
    // The hatching below the road edge is part of the page.
    assert_eq!(document.matches("url(").count(), 1);
    assert!(document.contains("fill=\"url(#hatch)\""));
}
