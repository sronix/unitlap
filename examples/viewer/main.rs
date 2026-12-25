//! Prints a page that compares two drives side by side. See the README.
//!
//! Without arguments the page holds the original and the revised controller on every
//! built-in track at every steering delay. With `--pace` it holds the strategies of
//! `examples/pace.rs`, and with the paths of two saved logs those two drives. With
//! `--regressions` it begins with a report on the controllers of
//! `examples/compare_drives.rs`. Everything it shows is measured here, and its scripts only
//! look it up.

mod course;
mod data;
mod regressions;

use std::ffi::OsString;
use std::fs::File;
use std::io::{self, Read, Write};
use std::process::ExitCode;

use unitlap::{
    CONTROL_PERIOD_MS, DriveReplayError, MAX_DELAY_MS, PurePursuit, ReplayError, Track, replay,
    replay_drive,
};

use data::{Comparison, Drive};

const USAGE: &str = "\
Usage: cargo run --locked --example viewer > viewer.html
       cargo run --locked --example viewer -- --pace > pace.html
       cargo run --locked --example viewer -- --regressions > regressions.html
       cargo run --locked --example viewer -- a.log b.log > pair.html";

/// The drives that the page opens with.
const FIRST_TRACK: Track = Track::LeftCorner;
const FIRST_DELAY_MS: usize = 160;

/// The size of the longest log of either kind, which `DriveRecording::to_log` documents.
const MAX_LOG_BYTES: u64 = 24_016;

const FAILURE: u8 = 1;
const USAGE_ERROR: u8 = 2;

fn main() -> ExitCode {
    let args: Vec<OsString> = std::env::args_os().skip(1).collect();
    let Some(comparison) = requested(&args) else {
        eprintln!("viewer: expected no arguments, --pace, --regressions or two logs\n{USAGE}");
        return ExitCode::from(USAGE_ERROR);
    };
    let written = comparison.and_then(|comparison| {
        let mut out = io::stdout().lock();
        match out.write_all(page(&comparison).as_bytes()) {
            // The reader needs no more, as in `viewer | head`.
            Err(error) if error.kind() == io::ErrorKind::BrokenPipe => Ok(()),
            written => written
                .and_then(|()| out.flush())
                .map_err(|error| format!("cannot write the page: {error}")),
        }
    });
    match written {
        Ok(()) => ExitCode::SUCCESS,
        Err(message) => {
            eprintln!("viewer: {message}");
            ExitCode::from(FAILURE)
        }
    }
}

/// The comparison that the arguments ask for, if they are valid.
fn requested(args: &[OsString]) -> Option<Result<Comparison, String>> {
    match args {
        [] => Some(built_in()),
        [option] if option == "--pace" => Some(paced()),
        [option] if option == "--regressions" => Some(regressions::experiment()),
        // Two arguments are always files, whatever their names look like.
        [a, b] => Some(saved(a, b)),
        _ => None,
    }
}

/// Both controllers on every track at every delay.
fn built_in() -> Result<Comparison, String> {
    let drive = |track: Track, lookahead, delay_ms| -> Result<Drive, String> {
        let mut controller = PurePursuit::new(lookahead).map_err(|error| error.to_string())?;
        let recording = track.record(&mut controller, delay_ms);
        recording
            .map(Drive::Constant)
            .map_err(|error| error.to_string())
    };
    let delays: Vec<usize> = (0..=MAX_DELAY_MS).step_by(CONTROL_PERIOD_MS).collect();
    let mut tracks = Vec::new();
    for &track in Track::ALL {
        let pairs: Result<Vec<_>, String> = delays
            .iter()
            .map(|&delay_ms| Ok([drive(track, 2.0, delay_ms)?, drive(track, 4.0, delay_ms)?]))
            .collect();
        tracks.push((track, pairs?));
    }
    let position = |found: Option<usize>| found.expect("the first drives are built in");
    Ok(Comparison {
        runs: [
            ["2 m lookahead", "2 m", "original"],
            ["4 m lookahead", "4 m", "revised"],
        ]
        .map(|label| label.map(String::from)),
        baselines: Vec::new(),
        first: [
            position(Track::ALL.iter().position(|&track| track == FIRST_TRACK)),
            position(delays.iter().position(|&delay| delay == FIRST_DELAY_MS)),
        ],
        delays,
        tracks,
        report: None,
    })
}

/// The strategies of `examples/pace.rs`, taken from the example itself.
#[expect(dead_code, reason = "the example also prints them")]
mod pace {
    use unitlap::DriveRecording;

    include!("../pace.rs");

    /// Holding the speed, braking for the turns and never braking, by name.
    pub fn record() -> Result<[(&'static str, DriveRecording); 3], Box<dyn Error>> {
        let record = |(name, pace)| -> Result<_, Box<dyn Error>> {
            Ok((name, Track::Oval.record_drive(controller(pace)?, DELAY_MS)?))
        };
        let [hold, brake, never] = STRATEGIES;
        Ok([record(hold)?, record(brake)?, record(never)?])
    }
}

/// Braking for the turns, beside each of the strategies that do not.
fn paced() -> Result<Comparison, String> {
    let [hold, brake, never] = pace::record().map_err(|error| error.to_string())?;
    let label = |name: &str| [name, name.split(' ').next().unwrap_or(name), ""].map(String::from);
    let pair = |baseline| [Drive::Paced(baseline), Drive::Paced(brake.1.clone())];
    Ok(Comparison {
        runs: [label(hold.0), label(brake.0)],
        baselines: vec![label(hold.0), label(never.0)],
        first: [0, 0],
        delays: Vec::new(),
        tracks: vec![(brake.1.track(), vec![pair(hold.1), pair(never.1)])],
        report: None,
    })
}

/// The drives in two log files.
fn saved(a: &OsString, b: &OsString) -> Result<Comparison, String> {
    let read = |name: &str, path: &OsString| {
        let file = File::open(path).map_err(|error| error.to_string());
        file.and_then(read_log)
            .map_err(|error| format!("cannot use {path:?} as {name}: {error}"))
    };
    pair([read("run A", a)?, read("run B", b)?])
}

/// Reads no more than one byte past the longest log, however much there is.
fn read_log(source: impl Read) -> Result<Drive, String> {
    let mut log = Vec::new();
    let mut source = source.take(MAX_LOG_BYTES + 1);
    source
        .read_to_end(&mut log)
        .map_err(|error| error.to_string())?;
    if log.len() as u64 > MAX_LOG_BYTES {
        return Err(format!(
            "too large for a log, which has at most {MAX_LOG_BYTES} bytes"
        ));
    }
    let version = match replay(&log) {
        Ok(recording) => return Ok(Drive::Constant(recording)),
        Err(ReplayError::UnsupportedVersion { version }) => version,
        Err(error) => return Err(error.to_string()),
    };
    replay_drive(&log)
        .map(Drive::Paced)
        .map_err(|error| match error {
            DriveReplayError::UnsupportedVersion { .. } => {
                format!("unsupported log version {version}: expected 1, 2, 3, 4, 5 or 6")
            }
            error => error.to_string(),
        })
}

/// Two drives that belong together. Their page has nothing to select.
fn pair(drives: [Drive; 2]) -> Result<Comparison, String> {
    let [track, other] = [drives[0].track(), drives[1].track()];
    if track != other {
        return Err(format!(
            "the logs are from different tracks: run A is on the {track} and run B on the {other}"
        ));
    }
    Ok(Comparison {
        runs: [["Run A", "A", ""], ["Run B", "B", ""]].map(|label| label.map(String::from)),
        baselines: Vec::new(),
        first: [0, 0],
        delays: Vec::new(),
        tracks: vec![(track, vec![drives])],
        report: None,
    })
}

fn page(comparison: &Comparison) -> String {
    // Only a page with a report contains anything for it.
    let [report, report_style] = if comparison.report.is_some() {
        [include_str!("report.html"), include_str!("report.css")]
    } else {
        [""; 2]
    };
    include_str!("page.html")
        .replace("{{report}}", report)
        .replace("{{report_style}}", report_style)
        .replace("{{report_script}}", include_str!("report.js"))
        .replace("{{style}}", include_str!("style.css"))
        .replace("{{model}}", include_str!("model.js"))
        .replace("{{page}}", include_str!("page.js"))
        .replace("{{data}}", &comparison.to_json())
}

#[cfg(test)]
mod tests;
