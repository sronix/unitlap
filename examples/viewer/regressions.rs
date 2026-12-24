//! The report of `--regressions`: where a candidate does worse than its baseline.

use std::fmt::Display;

use unitlap::{DriveCommand, Observation, Outcome, Pair, Run, Track};

use crate::data::{Comparison, Drive, clearance, list, text};

/// The controllers of `examples/compare_drives.rs`, taken from the example itself.
#[expect(dead_code, reason = "the example also prints its results")]
mod example {
    include!("../compare_drives.rs");

    pub fn compared() -> Result<super::Comparison, String> {
        let steering = |lookahead| PurePursuit::new(lookahead).map_err(|error| error.to_string());
        let [baseline, candidate] = [steering(BASELINE)?, steering(CANDIDATE)?];
        super::compare(
            [BASELINE, CANDIDATE]
                .map(|lookahead| [format!("{lookahead} m lookahead"), format!("{lookahead} m")]),
            format!("Both speed up to {SPEED} m/s and hold it."),
            || driver(baseline),
            || driver(candidate),
        )
    }
}

/// The comparison to report on. For your own controllers, call [`compare`] here.
pub fn experiment() -> Result<Comparison, String> {
    example::compared()
}

/// What the report says about the pairs, in the order of their tracks and delays.
pub struct Report {
    /// What both controllers have in common.
    pub setting: String,
    pub cases: Vec<Vec<Case>>,
}

/// One pair of drives, as measured and before any rounding for the page.
pub struct Case {
    /// The lists of `unitlap::Comparison` that have this pair: `lost`, `slower` and
    /// `closer`.
    pub findings: Vec<&'static str>,
    /// The candidate's time in ms and its minimum clearance in m, minus those of the
    /// baseline. Without two finishes there is nothing to compare.
    pub differences: Option<(i64, f64)>,
}

impl Report {
    /// A field of the page's data.
    pub fn to_json(&self) -> String {
        let case = |case: &Case| {
            let findings = list(case.findings.iter().map(|finding| text(finding)));
            let differences = case.differences.map_or(String::new(), |(time, room)| {
                format!(r#","time":{time},"clearance":{}"#, clearance(room))
            });
            format!(r#"{{"findings":{findings}{differences}}}"#)
        };
        let cases = self.cases.iter().map(|cases| list(cases.iter().map(case)));
        let setting = text(&self.setting);
        format!(
            r#""report":{{"setting":{setting},"cases":{}}},"#,
            list(cases)
        )
    }
}

/// Compares two controllers on every track at every delay and records the same drives.
///
/// The names are a long and a short one of each controller, and the setting is a sentence
/// about what they share. Each closure is called twice for every setting, once for the
/// comparison and once for the recording. It must return a controller that starts fresh and
/// always drives the same. If a recording has another result than the comparison, this is an
/// error.
pub fn compare<B, C>(
    names: [[String; 2]; 2],
    setting: String,
    mut baseline: impl FnMut() -> B,
    mut candidate: impl FnMut() -> C,
) -> Result<Comparison, String>
where
    B: FnMut(&Observation) -> DriveCommand,
    C: FnMut(&Observation) -> DriveCommand,
{
    if names.iter().flatten().any(String::is_empty) {
        return Err("both controllers need a name and a short name".to_owned());
    }
    let (mut tracks, mut cases) = (Vec::new(), Vec::new());
    let mut delays = Vec::new();
    for &track in Track::ALL {
        let comparison = track
            .compare_drives(&mut baseline, &mut candidate)
            .map_err(|error| format!("{track}, {error}"))?;
        delays = comparison.pairs().iter().map(Pair::delay_ms).collect();
        let pairs: Result<Vec<_>, String> = comparison
            .pairs()
            .iter()
            .map(|pair| {
                Ok([
                    record(track, "baseline", baseline(), pair.baseline)?,
                    record(track, "candidate", candidate(), pair.candidate)?,
                ])
            })
            .collect();
        tracks.push((track, pairs?));
        cases.push(classified(&comparison));
    }
    // They last as long as the program, like the names in the other pages.
    let label = |[name, short]: [String; 2], role| [&*name.leak(), &*short.leak(), role];
    let [a, b] = names;
    Ok(Comparison {
        runs: [label(a, "baseline"), label(b, "candidate")],
        baselines: Vec::new(),
        delays,
        first: [0, 0],
        tracks,
        report: Some(Report { setting, cases }),
    })
}

/// The drive behind a result of the comparison.
fn record(
    track: Track,
    side: impl Display,
    controller: impl FnMut(&Observation) -> DriveCommand,
    expected: Run,
) -> Result<Drive, String> {
    let delay_ms = expected.delay_ms;
    let recording = track
        .record_drive(controller, delay_ms)
        .map_err(|error| format!("{track}, {side} at {delay_ms} ms: {error}"))?;
    if recording.run() != expected {
        let [first, second] = [expected, recording.run()].map(|run| {
            let (outcome, seconds, clearance) = (run.outcome, run.seconds, run.min_clearance);
            format!("{outcome} at {seconds:.3} s with a minimum clearance of {clearance} m")
        });
        return Err(format!(
            "{track}, {side} at {delay_ms} ms: two drives differ, {first} and then {second}. \
             Its closure must return a fresh, deterministic controller every time"
        ));
    }
    Ok(Drive::Paced(recording))
}

fn classified(comparison: &unitlap::Comparison) -> Vec<Case> {
    let delays = |pairs: &mut dyn Iterator<Item = &Pair>| -> Vec<usize> {
        pairs.map(Pair::delay_ms).collect()
    };
    let lists = [
        ("lost", delays(&mut comparison.lost_finishes())),
        ("slower", delays(&mut comparison.slower_finishes())),
        ("closer", delays(&mut comparison.reduced_clearance())),
    ];
    let case = |pair: &Pair| {
        let has_pair = |(_, delays): &&(_, Vec<usize>)| delays.contains(&pair.delay_ms());
        let (before, after) = (pair.baseline, pair.candidate);
        let is_finish = [before, after].map(|run| run.outcome == Outcome::Finish);
        Case {
            findings: lists
                .iter()
                .filter(has_pair)
                .map(|&(name, _)| name)
                .collect(),
            differences: (is_finish == [true; 2]).then(|| {
                // Every drive ends on a whole millisecond, so rounding removes only the
                // error of the subtraction.
                let time = ((after.seconds - before.seconds) * 1000.0).round() as i64;
                (time, after.min_clearance - before.min_clearance)
            }),
        }
    };
    comparison.pairs().iter().map(case).collect()
}
