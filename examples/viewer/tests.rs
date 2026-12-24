use std::io;

use unitlap::{Outcome, Sample};

use super::*;
use crate::data::{clearance, drive};

fn record(track: Track, lookahead: f64, delay_ms: usize) -> Recording {
    let mut controller = PurePursuit::new(lookahead).expect("valid lookahead");
    track.record(&mut controller, delay_ms).expect("valid run")
}

/// The text of one value of a drive.
fn field<'a>(json: &'a str, name: &str) -> &'a str {
    let key = format!("\"{name}\":");
    let start = json.find(&key).expect("the drive has the field") + key.len();
    let rest = &json[start..];
    let end = if rest.starts_with('[') {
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

fn assert_shows(json: &str, recording: &Recording) {
    let (run, samples) = (recording.run(), recording.samples());
    let end = samples.len() - 1;
    assert_eq!(field(json, "delay"), run.delay_ms.to_string());
    assert_eq!(field(json, "speed"), recording.speed().to_string());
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
fn the_built_in_page_has_all_168_drives_in_order() {
    let comparison = built_in().expect("valid runs");
    assert_eq!(comparison.delays, Vec::from_iter((0..=200).step_by(10)));
    let json = comparison.to_json();
    let mut drives = json.split("{\"delay\":").skip(1);
    for &track in Track::ALL {
        for delay_ms in (0..=200).step_by(10) {
            for lookahead in [2.0, 4.0] {
                let drive = drives.next().expect("a drive for every setting");
                let drive = format!("{{\"delay\":{drive}");
                assert_shows(&drive, &record(track, lookahead, delay_ms));
            }
        }
    }
    assert_eq!(drives.count(), 0);
}

#[test]
fn the_built_in_page_opens_with_the_reference_failure() {
    let comparison = built_in().expect("valid runs");
    let [track, delay] = comparison.first;
    let (track, pairs) = &comparison.tracks[track];
    assert_eq!(*track, Track::LeftCorner);
    let [original, revised] = pairs[delay].each_ref().map(Recording::run);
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
    read_log(log).expect_err("the log should be rejected")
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

    let (json_a, json_b) = (drive(&a), drive(&b));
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
    let json = drive(&recording);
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
        "unsupported log version 9: expected 1, 2, 3 or 4"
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
    let message = read_log(io::repeat(0)).expect_err("too large");
    assert_eq!(
        message,
        "too large for a log, which has at most 12022 bytes"
    );

    // The limit leaves room for the longest log. This one has too many requests for
    // its drive, but it is read completely.
    let mut log = record(Track::LeftCorner, 2.0, 160).to_log();
    log.truncate(REQUESTS);
    log = with(&log, COUNT, &1500_u16.to_le_bytes());
    log.extend([0; 8 * 1500]);
    assert_eq!(log.len() as u64, MAX_LOG_BYTES);
    assert!(error(&log).starts_with("the log has too many requests"));
}

#[test]
fn logs_from_different_tracks_are_rejected() {
    let drives = [Track::LeftCorner, Track::Oval].map(|track| record(track, 4.0, 100));
    assert_eq!(
        pair(drives).err().expect("two tracks"),
        "the logs are from different tracks: run A is on the left corner and run B on the oval"
    );
}

#[test]
fn an_unreadable_file_is_named_in_the_error() {
    let missing = OsString::from("no such directory/a.log");
    let message = saved(&missing, &missing).err().expect("no such file");
    assert!(message.starts_with("cannot use \"no such directory/a.log\" as run A: "));
}

/// Both kinds of page are the same document apart from the measurements, load nothing
/// and are the same every time.
#[test]
fn the_page_stands_alone() {
    let saved_pair = || pair([2.0, 4.0].map(|lookahead| record(Track::Oval, lookahead, 150)));
    let documents = [built_in, saved_pair as fn() -> _].map(|source| {
        let comparison = source().expect("valid runs");
        let page = page(&comparison);
        assert!(page == super::page(&source().expect("valid runs")));

        let json = comparison.to_json();
        assert!(!json.contains(['<', '&', '\n']) && !json.contains("{{"));
        assert_eq!(page.matches(&json).count(), 1);
        page.replace(&json, "")
    });
    assert!(documents[0] == documents[1]);

    let document = &documents[0];
    assert!(document.starts_with("<!DOCTYPE html>"));
    assert!(document.contains("content=\"default-src 'none'; "));
    for (part, count) in [("<script", 3), ("</script>", 3), ("<style>", 1)] {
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
