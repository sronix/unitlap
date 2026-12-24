//! The measurements in the page, as JSON.
//!
//! Every string in it is written in this example or is the name of a track or an
//! outcome. Nothing that a log or a command line contains gets in except as a number.

use std::fmt::Display;

use unitlap::{Control, DriveRecording, Recording, Run, Sample, Track};

use crate::course::{Course, units};

/// Highest speed of the vehicle in m/s, which `Track::drive` documents.
const TOP_SPEED: f64 = 20.0;

/// A drive at constant speed or one that can change it.
pub enum Drive {
    Constant(Recording),
    Paced(DriveRecording),
}

impl Drive {
    pub fn track(&self) -> Track {
        match self {
            Self::Constant(recording) => recording.track(),
            Self::Paced(recording) => recording.track(),
        }
    }

    pub fn run(&self) -> Run {
        match self {
            Self::Constant(recording) => recording.run(),
            Self::Paced(recording) => recording.run(),
        }
    }

    pub fn samples(&self) -> &[Sample] {
        match self {
            Self::Constant(recording) => recording.samples(),
            Self::Paced(recording) => recording.samples(),
        }
    }

    pub fn controls(&self) -> &[Control] {
        match self {
            Self::Constant(recording) => recording.controls(),
            Self::Paced(recording) => recording.controls(),
        }
    }

    pub fn checkpoint_times_ms(&self) -> &[usize] {
        match self {
            Self::Constant(recording) => recording.checkpoint_times_ms(),
            Self::Paced(recording) => recording.checkpoint_times_ms(),
        }
    }

    /// The speed in m/s at every sample.
    pub fn speeds(&self) -> Vec<f64> {
        match self {
            Self::Constant(recording) => vec![recording.speed(); recording.samples().len()],
            Self::Paced(recording) => recording.speeds().to_vec(),
        }
    }
}

pub struct Comparison {
    /// Name, short name and role of the two runs.
    pub runs: [[&'static str; 3]; 2],
    /// The same for the first run of each pair, to choose from. Empty if it is always
    /// that of `runs`.
    pub baselines: Vec<[&'static str; 3]>,
    /// The delays to choose from, one for each pair of a track. Empty if there is
    /// only one pair.
    pub delays: Vec<usize>,
    /// Index of the track and of the pair that the page opens with.
    pub first: [usize; 2],
    pub tracks: Vec<(Track, Vec<[Drive; 2]>)>,
}

impl Comparison {
    pub fn to_json(&self) -> String {
        let label = |[name, short, role]: &[&str; 3]| {
            format!(r#"{{"name":"{name}","short":"{short}","role":"{role}"}}"#)
        };
        let baselines = if self.baselines.is_empty() {
            String::new()
        } else {
            let labels = self.baselines.iter().map(label);
            format!(r#""baselines":{},"#, list(labels))
        };
        // A page in which no drive can change its speed has nothing about that.
        let mut drives = self
            .tracks
            .iter()
            .flat_map(|(_, pairs)| pairs.iter().flatten());
        let is_paced = drives.any(|drive| matches!(drive, Drive::Paced(_)));
        let tracks = self.tracks.iter().map(|(track, pairs)| {
            let drive = |recording| drive(recording, is_paced);
            let pairs = pairs.iter().map(|pair| list(pair.iter().map(drive)));
            format!("{{{},\"pairs\":{}}}", course(*track), list(pairs))
        });
        format!(
            r#"{{"runs":{},{baselines}"delays":{},"first":{},"tracks":{}}}"#,
            list(self.runs.iter().map(label)),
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
/// clearances under one. Curvatures have every digit. A drive that can change its speed
/// has no single one, so there it is `null`, and [`motion`] has the actual speeds.
pub fn drive(recording: &Drive, has_motion: bool) -> String {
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
    let speed = match recording {
        Drive::Constant(recording) => recording.speed().to_string(),
        Drive::Paced(_) => "null".to_owned(),
    };
    let motion = if has_motion {
        motion(&recording.speeds())
    } else {
        String::new()
    };
    format!(
        concat!(
            r#"{{"delay":{},"speed":{},"outcome":"{}","end":{},"lowest":{},"checkpoints":{},"#,
            r#""x":{},"y":{},"clearance":{},"requested":{},"applied":{}{}}}"#
        ),
        run.delay_ms,
        speed,
        run.outcome,
        end,
        lowest,
        list(recording.checkpoint_times_ms()),
        list(positions().map(|sample| millimetres(sample.pose.x))),
        list(positions().map(|sample| millimetres(sample.pose.y))),
        list(samples.iter().map(|sample| clearance(sample.clearance))),
        list(controls.iter().map(|control| exact(control.requested))),
        list(controls.iter().map(|control| exact(control.applied))),
        motion,
    )
}

/// How the speed changes, from its values at every millisecond, in mm/s and mm/s².
///
/// The acceleration at a time is the change of speed over the millisecond that begins
/// there. If the vehicle stops or reaches its highest speed within that millisecond, it is
/// the average, which is less than before. What the controller requested is not in here.
fn motion(speeds: &[f64]) -> String {
    let steps = || speeds.windows(2).map(|pair| [pair[0], pair[1]]);
    // What the vehicle does from each of these times on.
    let mut states: Vec<(usize, &str)> = Vec::new();
    for (time, step) in steps().enumerate() {
        let state = match (acceleration(step), step[1]) {
            (..0, _) => "braking",
            (1.., _) => "accelerating",
            (0, 0.0) => "at rest",
            (0, TOP_SPEED) => "at 20 m/s",
            (0, _) => "steady",
        };
        if states.last().is_none_or(|&(_, last)| last != state) {
            states.push((time, state));
        }
    }
    let ends = states.iter().skip(1).map(|&(time, _)| time);
    let braking = states.iter().zip(ends.chain([speeds.len() - 1]));
    let braking = braking.filter(|((_, state), _)| *state == "braking");
    let slowest = speeds.iter().copied().fold(f64::INFINITY, f64::min);
    let fastest = speeds.iter().copied().fold(0.0, f64::max);
    format!(
        r#","range":{},"speeds":{},"accelerations":{},"states":{},"braking":{}"#,
        list([slowest, fastest].map(millimetres)),
        list(speeds.iter().map(|&speed| millimetres(speed))),
        list(steps().map(acceleration)),
        list(
            states
                .iter()
                .map(|(time, state)| format!(r#"[{time},"{state}"]"#))
        ),
        list(braking.map(|((from, _), to)| list([from, &to]))),
    )
}

/// The change of speed over one millisecond as mm/s². Rounding hides changes in the last
/// digits of a speed that a controller tries to hold.
fn acceleration([from, to]: [f64; 2]) -> i64 {
    millimetres((to - from) * 1000.0)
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
