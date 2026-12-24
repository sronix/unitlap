//! Prints a page that compares two drives side by side. See the README.
//!
//! Without arguments the page holds the original and the revised controller on every
//! built-in track at every steering delay. With the paths of two saved logs it holds
//! those two drives. Everything it shows is measured here, and its scripts only look
//! it up.

mod course;
mod data;

use std::ffi::OsString;
use std::fs::File;
use std::io::{self, Read, Write};
use std::process::ExitCode;

use unitlap::{CONTROL_PERIOD_MS, MAX_DELAY_MS, PurePursuit, Recording, Track, replay};

use data::Comparison;

const USAGE: &str = "\
Usage: cargo run --locked --example viewer > viewer.html
       cargo run --locked --example viewer -- a.log b.log > pair.html";

/// The drives that the page opens with.
const FIRST_TRACK: Track = Track::LeftCorner;
const FIRST_DELAY_MS: usize = 160;

/// The size of the longest log, which `Recording::to_log` documents.
const MAX_LOG_BYTES: u64 = 12_022;

const FAILURE: u8 = 1;
const USAGE_ERROR: u8 = 2;

fn main() -> ExitCode {
    let args: Vec<OsString> = std::env::args_os().skip(1).collect();
    let comparison = match args.as_slice() {
        [] => built_in(),
        [a, b] => saved(a, b),
        _ => {
            let count = args.len();
            eprintln!("viewer: expected no arguments or two logs, but got {count}\n{USAGE}");
            return ExitCode::from(USAGE_ERROR);
        }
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

/// Both controllers on every track at every delay.
fn built_in() -> Result<Comparison, String> {
    let drive = |track: Track, lookahead, delay_ms| -> Result<Recording, String> {
        let mut controller = PurePursuit::new(lookahead).map_err(|error| error.to_string())?;
        let recording = track.record(&mut controller, delay_ms);
        recording.map_err(|error| error.to_string())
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
        ],
        first: [
            position(Track::ALL.iter().position(|&track| track == FIRST_TRACK)),
            position(delays.iter().position(|&delay| delay == FIRST_DELAY_MS)),
        ],
        delays,
        tracks,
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
fn read_log(source: impl Read) -> Result<Recording, String> {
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
    replay(&log).map_err(|error| error.to_string())
}

/// Two drives that belong together. Their page has nothing to select.
fn pair(drives: [Recording; 2]) -> Result<Comparison, String> {
    let [track, other] = [drives[0].track(), drives[1].track()];
    if track != other {
        return Err(format!(
            "the logs are from different tracks: run A is on the {track} and run B on the {other}"
        ));
    }
    Ok(Comparison {
        runs: [["Run A", "A", ""], ["Run B", "B", ""]],
        first: [0, 0],
        delays: Vec::new(),
        tracks: vec![(track, vec![drives])],
    })
}

fn page(comparison: &Comparison) -> String {
    include_str!("page.html")
        .replace("{{style}}", include_str!("style.css"))
        .replace("{{model}}", include_str!("model.js"))
        .replace("{{page}}", include_str!("page.js"))
        .replace("{{data}}", &comparison.to_json())
}

#[cfg(test)]
mod tests;
