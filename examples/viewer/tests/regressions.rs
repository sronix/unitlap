//! Tests of the report on two controllers.

use std::cell::Cell;

use unitlap::{Observation, Pair};

use super::*;
use crate::regressions::{Case, Report, compare, experiment};

/// The driver of the README's recipe, written again.
fn towards(lookahead: f64, speed: f64) -> impl FnMut(&Observation) -> DriveCommand {
    let mut steering = PurePursuit::new(lookahead).expect("valid lookahead");
    move |observation| {
        let curvature = steering.step(observation).curvature;
        DriveCommand::new(curvature, 5.0 * (speed - observation.speed))
    }
}

/// A drive that never gets anywhere.
fn stop() -> impl FnMut(&Observation) -> DriveCommand {
    |_| DriveCommand::new(0.0, -8.0)
}

fn names() -> [[String; 2]; 2] {
    ["old", "new"].map(|name| [name.to_owned(), name.to_owned()])
}

fn report_on<B, C>(baseline: impl FnMut() -> B, candidate: impl FnMut() -> C) -> Comparison
where
    B: FnMut(&Observation) -> DriveCommand,
    C: FnMut(&Observation) -> DriveCommand,
{
    compare(names(), String::new(), baseline, candidate).expect("valid commands")
}

fn cases(comparison: &Comparison) -> Vec<&Case> {
    let report = comparison.report.as_ref().expect("a report");
    report.cases.iter().flatten().collect()
}

fn count(cases: &[&Case], finding: &str) -> usize {
    let has_it = |case: &&&Case| case.findings.contains(&finding);
    cases.iter().filter(has_it).count()
}

#[test]
fn the_report_has_the_example_on_every_track_at_every_delay() {
    let page = experiment().expect("valid runs");
    assert_eq!(
        page.runs,
        [
            ["4 m lookahead", "4 m", "baseline"],
            ["3 m lookahead", "3 m", "candidate"]
        ]
    );
    assert_eq!(page.delays, Vec::from_iter((0..=200).step_by(10)));
    let tracks: Vec<Track> = page.tracks.iter().map(|&(track, _)| track).collect();
    assert_eq!(tracks, Track::ALL);

    let json = page.to_json();
    assert!(json.contains(r#""report":{"setting":"Target speed 11.5 m/s","#));
    let mut shown = json.split("{\"delay\":").skip(1);
    let mut all_cases = cases(&page).into_iter();
    for (track, drives) in &page.tracks {
        let expected = track
            .compare_drives(|| towards(4.0, 11.5), || towards(3.0, 11.5))
            .expect("valid commands");
        assert_eq!(drives.len(), 21);
        let is_in = |mut list: Box<dyn Iterator<Item = &Pair> + '_>, pair| {
            list.any(|listed| std::ptr::eq(listed, pair))
        };
        for (pair, drives) in expected.pairs().iter().zip(drives) {
            let case = all_cases.next().expect("a case for every pair");
            let place = format!("{track}, {pair}");
            let mut findings = Vec::new();
            if is_in(Box::new(expected.lost_finishes()), pair) {
                findings.push("lost");
            }
            if is_in(Box::new(expected.slower_finishes()), pair) {
                findings.push("slower");
            }
            if is_in(Box::new(expected.reduced_clearance()), pair) {
                findings.push("closer");
            }
            assert_eq!(case.findings, findings, "{place}");

            let (before, after) = (pair.baseline, pair.candidate);
            let both = [before, after].map(|run| run.outcome) == [Outcome::Finish; 2];
            assert_eq!(case.differences.is_some(), both, "{place}");
            if let Some((time, clearance)) = case.differences {
                assert!((time as f64 / 1000.0 - (after.seconds - before.seconds)).abs() < 1e-9);
                assert_eq!(clearance, after.min_clearance - before.min_clearance);
                assert_eq!(time > 0, findings.contains(&"slower"), "{place}");
                assert_eq!(clearance < 0.0, findings.contains(&"closer"), "{place}");
            }

            for (drive, run) in drives.iter().zip([before, after]) {
                assert_eq!((drive.track(), drive.run()), (*track, run), "{place}");
                let json = format!("{{\"delay\":{}", shown.next().expect("two drives"));
                assert_shows(&json, drive);
            }
        }
    }
    // Each drive is there once.
    assert_eq!((all_cases.count(), shown.count()), (0, 0));
}

#[test]
fn the_findings_of_the_example_overlap() {
    let page = experiment().expect("valid runs");
    let cases = cases(&page);
    assert_eq!(cases.len(), 105);
    let counts = |cases: &[&Case]| ["lost", "slower", "closer"].map(|name| count(cases, name));
    assert_eq!(counts(&cases), [12, 72, 34]);
    // The four tracks before the chicane.
    assert_eq!(counts(&cases[..84]), [9, 68, 30]);
    let readme = include_str!("../../../README.md");
    for row in [
        "Lost finishes | 12",
        "Slower finishes | 72",
        "Reduced clearance | 34",
    ] {
        assert!(readme.contains(&format!("| {row} |")), "{row}");
    }
    let both = cases.iter().filter(|case| case.findings.len() == 2);
    assert_eq!(both.count(), 34);

    let pairs = page.tracks.iter().flat_map(|(_, pairs)| pairs);
    let exits = pairs.zip(&cases).filter(|(pair, case)| {
        let is_exit = |drive: &Drive| drive.run().outcome == Outcome::Exit;
        pair.iter().all(is_exit) && case.findings.is_empty() && case.differences.is_none()
    });
    assert_eq!(exits.count(), 15);
    // On the chicane the candidate is a little better at short delays, and at 50 ms both
    // take the same time.
    let unchanged: Vec<_> = cases[84..]
        .iter()
        .filter(|case| case.findings.is_empty())
        .filter_map(|case| case.differences)
        .collect();
    let times: Vec<i64> = unchanged.iter().map(|&(time, _)| time).collect();
    assert_eq!(times, [-3, -2, -2, -1, -1, 0]);
    assert!(unchanged.iter().all(|&(_, clearance)| clearance > 0.0));
}

#[test]
fn ties_and_gains_are_no_findings() {
    let same = report_on(|| towards(4.0, 11.5), || towards(4.0, 11.5));
    for case in cases(&same) {
        assert!(case.findings.is_empty());
        assert!(matches!(case.differences, None | Some((0, 0.0))));
    }

    // The example the other way around.
    let better = report_on(|| towards(3.0, 11.5), || towards(4.0, 11.5));
    let cases = cases(&better);
    let faster = |cases: &[&Case]| {
        let differences = cases.iter().filter_map(|case| case.differences);
        differences.filter(|&(time, _)| time < 0).count()
    };
    let (others, chicane) = cases.split_at(84);
    assert_eq!(count(&cases, "lost") + count(others, "slower"), 0);
    assert_eq!((faster(others), faster(chicane)), (68, 4));
    // Its smaller clearances at short delays are findings although it is faster.
    assert_eq!(count(others, "closer"), 38);
    // On the chicane it is slower at five of the six delays where it is closer.
    assert_eq!(count(chicane, "closer"), 6);
    assert_eq!(count(chicane, "slower"), 5);
}

#[test]
fn a_timeout_loses_a_finish_and_two_failures_do_not() {
    let lost = report_on(|| towards(4.0, 11.0), stop);
    let mut finishes = 0;
    for ((_, pairs), cases) in lost.tracks.iter().zip(&lost.report.as_ref().unwrap().cases) {
        for ([baseline, candidate], case) in pairs.iter().zip(cases) {
            assert_eq!(candidate.run().outcome, Outcome::Timeout);
            let is_finish = baseline.run().outcome == Outcome::Finish;
            finishes += usize::from(is_finish);
            assert_eq!(case.findings, ["lost"][..usize::from(is_finish)]);
            assert!(case.differences.is_none());
        }
    }
    assert!((1..105).contains(&finishes));

    let gained = report_on(stop, || towards(4.0, 11.0));
    assert!(cases(&gained).iter().all(|case| case.findings.is_empty()));
}

#[test]
fn small_differences_keep_their_digits_and_sign() {
    let case = |findings: &[&'static str], differences| Case {
        findings: findings.to_vec(),
        differences,
    };
    let report = Report {
        setting: "</script>\"\\{{data}}".to_owned(),
        cases: vec![vec![
            case(&["slower", "closer"], Some((1, -0.000_4))),
            case(&[], Some((-3, 0.012_4))),
            case(&["lost"], None),
        ]],
    };
    assert_eq!(
        report.to_json(),
        concat!(
            r#""report":{"setting":"\u003c/script\u003e\u0022\u005c\u007b\u007bdata\u007d\u007d","#,
            r#""cases":[[{"findings":["slower","closer"],"time":1,"clearance":-0.4},"#,
            r#"{"findings":[],"time":-3,"clearance":12},{"findings":["lost"]}]]},"#
        )
    );
}

#[test]
fn a_controller_that_does_not_repeat_its_drive_is_an_error() {
    let error = |[baseline, candidate]: [&dyn Fn() -> f64; 2]| {
        let drives = [baseline, candidate].map(|lookahead| move || towards(lookahead(), 11.5));
        let [baseline, candidate] = drives;
        let page = compare(names(), String::new(), baseline, candidate);
        page.err().expect("two drives differ")
    };
    // The first 21 calls are for the comparison on the first track.
    let calls = Cell::new(0);
    let changing = || {
        calls.set(calls.get() + 1);
        if calls.get() == 21 + 3 { 2.0 } else { 4.0 }
    };
    let message = error([&changing, &|| 4.0]);
    let start = "left corner, baseline at 20 ms: two drives differ, finish at ";
    assert!(message.starts_with(start), "{message}");
    calls.set(0);
    let message = error([&|| 4.0, &changing]);
    assert!(message.starts_with("left corner, candidate at 20 ms: two drives differ, "));
}

#[test]
fn an_invalid_request_names_the_track_and_the_controller() {
    let broken = || {
        |observation: &Observation| {
            let is_oval = observation.target(100.0).0 < -30.0;
            DriveCommand::new(if is_oval { f64::NAN } else { 0.0 }, 0.0)
        }
    };
    let message = compare(names(), String::new(), || towards(4.0, 11.5), broken).err();
    let message = message.expect("not a number");
    assert!(
        message.starts_with("oval, candidate at 0 ms: controller requested a curvature of NaN"),
        "{message}"
    );
    let unnamed = compare(
        [const { [String::new(), String::new()] }; 2],
        String::new(),
        stop,
        stop,
    );
    assert!(unnamed.is_err());
}

#[test]
fn the_option_is_exact_and_two_arguments_stay_files() {
    let requested = |args: &[&str]| {
        let args: Vec<OsString> = args.iter().map(OsString::from).collect();
        super::requested(&args)
    };
    let page = requested(&["--regressions"]).expect("an option");
    assert!(page.expect("valid runs").report.is_some());
    let files = requested(&["--regressions", "--regressions"]).expect("two files");
    let message = files.err().expect("no such file");
    assert!(message.starts_with("cannot use \"--regressions\" as run A: "));
    for args in [&["--regression"][..], &["--regressions", "a.log", "b.log"]] {
        assert!(requested(args).is_none(), "{args:?}");
    }
    for source in [built_in, paced] {
        assert!(source().expect("valid runs").report.is_none());
    }
}

/// The report is one more script and some markup, and no other page has them.
#[test]
fn only_the_report_page_has_a_report_and_it_loads_nothing() {
    let comparison = experiment().expect("valid runs");
    let page = page(&comparison);
    assert!(page == super::page(&experiment().expect("valid runs")));
    let json = comparison.to_json();
    assert!(!json.contains(['<', '&', '\n']) && !json.contains("{{"));
    assert_eq!(page.matches(&json).count(), 1);
    let document = page.replace(&json, "");
    assert_loads_nothing(&document, 4);

    let other = super::page(&paced().expect("valid runs"));
    for part in ["id=\"overview\"", "#matrix", "function createReport"] {
        assert!(document.contains(part) && !other.contains(part), "{part}");
    }
    assert!(!other.contains("\"report\":"));
}
