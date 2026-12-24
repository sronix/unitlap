//! The measurements in the page, as JSON.
//!
//! Every string in it is written in this example or is the name of a track or an
//! outcome. Nothing that a log or a command line contains gets in except as a number.

use std::fmt::Display;

use unitlap::{Recording, Track};

use crate::course::{Course, units};

pub struct Comparison {
    /// Name, short name and role of the two runs.
    pub runs: [[&'static str; 3]; 2],
    /// The delays to choose from, one for each pair of a track. Empty if there is
    /// only one pair.
    pub delays: Vec<usize>,
    /// Index of the track and of the pair that the page opens with.
    pub first: [usize; 2],
    pub tracks: Vec<(Track, Vec<[Recording; 2]>)>,
}

impl Comparison {
    pub fn to_json(&self) -> String {
        let runs = self.runs.map(|[name, short, role]| {
            format!(r#"{{"name":"{name}","short":"{short}","role":"{role}"}}"#)
        });
        let tracks = self.tracks.iter().map(|(track, pairs)| {
            let pairs = pairs.iter().map(|pair| list(pair.iter().map(drive)));
            format!("{{{},\"pairs\":{}}}", course(*track), list(pairs))
        });
        format!(
            r#"{{"runs":{},"delays":{},"first":{},"tracks":{}}}"#,
            list(runs),
            list(&self.delays),
            list(self.first),
            list(tracks),
        )
    }
}

fn course(track: Track) -> String {
    let course = Course::of(track);
    let lines = course.lines().into_iter().map(|line| {
        let (sin, cos) = line.pose.heading.sin_cos();
        // To the left of the driving direction, on a plan where y points down.
        let toward_label = [-sin, -cos].map(|part| (part * line.label_side).round() + 0.0);
        format!(
            r#"{{"label":"{}","at":{},"turned":{},"toward":{}}}"#,
            line.label,
            list([units(line.pose.x), units(-line.pose.y)]),
            -line.pose.heading.to_degrees().round() + 0.0,
            list(toward_label),
        )
    });
    format!(
        r#""name":"{track}","road":"{}","frame":{},"bar":{},"lines":{}"#,
        course.road(),
        list(course.frame),
        list(course.scale_bar),
        list(lines),
    )
}

/// One drive. Times are whole milliseconds and lengths whole millimetres, except for
/// clearances under one. Curvatures have every digit.
pub fn drive(recording: &Recording) -> String {
    let (run, samples) = (recording.run(), recording.samples());
    let end = samples.len() - 1;
    // One position at every control tick, and the one that ended the drive, once.
    let positions = || {
        let ticks = samples[..end].iter().step_by(unitlap::CONTROL_PERIOD_MS);
        ticks.chain(&samples[end..])
    };
    let lowest = samples
        .iter()
        .position(|sample| sample.clearance == run.min_clearance)
        .expect("the minimum is one of the samples");
    let controls = recording.controls();
    format!(
        concat!(
            r#"{{"delay":{},"speed":{},"outcome":"{}","end":{},"lowest":{},"checkpoints":{},"#,
            r#""x":{},"y":{},"clearance":{},"requested":{},"applied":{}}}"#
        ),
        run.delay_ms,
        recording.speed(),
        run.outcome,
        end,
        lowest,
        list(recording.checkpoint_times_ms()),
        list(positions().map(|sample| millimetres(sample.pose.x))),
        list(positions().map(|sample| millimetres(sample.pose.y))),
        list(samples.iter().map(|sample| clearance(sample.clearance))),
        list(controls.iter().map(|control| exact(control.requested))),
        list(controls.iter().map(|control| exact(control.applied))),
    )
}

fn millimetres(metres: f64) -> i64 {
    (metres * 1000.0).round() as i64
}

/// Millimetres: whole ones, or every digit where the disk is less than one from the
/// edge. There rounding would hide on which side of it the disk is, or by how much.
pub fn clearance(metres: f64) -> String {
    let precise = metres * 1000.0;
    if precise != 0.0 && precise.abs() < 1.0 {
        exact(precise)
    } else {
        millimetres(metres).to_string()
    }
}

/// The shorter of two notations that both read back as the same number. A log may
/// hold any finite request, and some would take 300 digits without an exponent.
fn exact(value: f64) -> String {
    let (plain, scientific) = (value.to_string(), format!("{value:e}"));
    if plain.len() <= scientific.len() {
        plain
    } else {
        scientific
    }
}

fn list(items: impl IntoIterator<Item = impl Display>) -> String {
    let items: Vec<String> = items.into_iter().map(|item| item.to_string()).collect();
    format!("[{}]", items.join(","))
}
