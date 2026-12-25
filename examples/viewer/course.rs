//! What the page draws of each track: the road, its lines and the frame of the plan.
//!
//! The library does not publish its geometry, so the course is described here again,
//! by the sections that the README gives. The tests check it against the public
//! centerline and against recorded drives.

use std::f64::consts::PI;
use std::fmt::Write;

use unitlap::{Pose, Track};

/// The plan has ten units to the metre and y points down.
pub const UNITS_PER_METRE: f64 = 10.0;

const START: Pose = Pose {
    x: -25.0,
    y: 0.0,
    heading: 0.0,
};
/// How far the drawn road goes on before the start and after the finish of an open
/// track.
const RUN_OFF: f64 = 3.0;
/// Angle of both arcs of the chicane, the arctangent of 3/4.
const BEND: f64 = 0.643_501_108_793_284_4;

pub struct Course {
    /// Length in metres and curvature in 1/m of every section from start to finish.
    sections: &'static [(f64, f64)],
    /// Distances from the start to the checkpoints. A course that has them ends where it
    /// starts.
    checkpoints: &'static [f64],
    /// Left, top, width and height of the plan in its own units.
    pub frame: [i32; 4],
    /// Left end of the 10 m scale bar.
    pub scale_bar: [i32; 2],
    /// Which side of the road has room for the labels of the start and of the
    /// finish: 1 for the left and -1 for the right.
    label_sides: [f64; 2],
}

/// A line across the road.
pub struct Line {
    pub label: String,
    /// Center of the line and driving direction there.
    pub pose: Pose,
    /// Side of the label, as in [`Course::label_sides`].
    pub label_side: f64,
}

impl Course {
    pub fn of(track: Track) -> Self {
        match track {
            Track::LeftCorner => Self {
                sections: &[(25.0, 0.0), (7.5 * PI, 1.0 / 15.0), (35.0, 0.0)],
                checkpoints: &[],
                frame: [-290, -545, 475, 580],
                scale_bar: [-280, -500],
                label_sides: [1.0, 1.0],
            },
            Track::RightCorner => Self {
                sections: &[(25.0, 0.0), (6.5 * PI, -1.0 / 13.0), (35.0, 0.0)],
                checkpoints: &[],
                frame: [-290, -35, 475, 580],
                scale_bar: [-280, 510],
                label_sides: [-1.0, -1.0],
            },
            Track::SBend => Self {
                sections: &[
                    (25.0, 0.0),
                    (3.75 * PI, 1.0 / 15.0),
                    (3.75 * PI, -1.0 / 15.0),
                    (35.0, 0.0),
                ],
                checkpoints: &[],
                frame: [-290, -125, 895, 160],
                scale_bar: [-280, -85],
                label_sides: [1.0, -1.0],
            },
            Track::Oval => Self {
                sections: &[
                    (10.0, 0.0),
                    (15.0 * PI, 1.0 / 15.0),
                    (20.0, 0.0),
                    (15.0 * PI, 1.0 / 15.0),
                    (10.0, 0.0),
                ],
                checkpoints: &[10.0 + 7.5 * PI, 20.0 + 15.0 * PI, 30.0 + 22.5 * PI],
                frame: [-535, -335, 570, 370],
                scale_bar: [-300, -105],
                label_sides: [1.0, 1.0],
            },
            Track::Chicane => Self {
                sections: &[
                    (10.0, 0.0),
                    (10.0 * PI, 1.0 / 20.0),
                    (6.5 * PI, 1.0 / 13.0),
                    (4.0, 0.0),
                    (15.0 * BEND, 1.0 / 15.0),
                    (15.0 * BEND, -1.0 / 15.0),
                    (4.0, 0.0),
                    (13.5 * PI, 1.0 / 13.5),
                    (9.0, 0.0),
                ],
                checkpoints: &[
                    10.0 + 10.0 * PI,
                    14.0 + 16.5 * PI + 15.0 * BEND,
                    18.0 + 23.25 * PI + 30.0 * BEND,
                ],
                frame: [-510, -365, 595, 400],
                scale_bar: [-300, -116],
                label_sides: [1.0, 1.0],
            },
            _ => unimplemented!("no plan for the {track}"),
        }
    }

    fn is_closed(&self) -> bool {
        !self.checkpoints.is_empty()
    }

    fn length(&self) -> f64 {
        self.sections.iter().map(|(length, _)| length).sum()
    }

    /// The centerline `distance` metres after the start.
    fn at(&self, distance: f64) -> Pose {
        let mut pose = START;
        let mut left = distance;
        for &(length, curvature) in self.sections {
            pose = follow(pose, left.min(length), curvature);
            left = (left - length).max(0.0);
        }
        pose
    }

    /// The centerline as SVG path data. A stroke 4 m wide is the road.
    pub fn road(&self) -> String {
        let run_off = if self.is_closed() { 0.0 } else { RUN_OFF };
        let mut pose = follow(START, -run_off, 0.0);
        let mut path = format!("M{}", point(pose));
        let last = self.sections.len() - 1;
        for (index, &(length, curvature)) in self.sections.iter().enumerate() {
            let before = if index == 0 { run_off } else { 0.0 };
            let after = if index == last { run_off } else { 0.0 };
            pose = follow(pose, before + length + after, curvature);
            let command = if curvature == 0.0 {
                "L".to_owned()
            } else {
                let radius = units(1.0 / curvature.abs());
                format!("A{radius} {radius} 0 0 {} ", u8::from(curvature < 0.0))
            };
            let _ = write!(path, "{command}{}", point(pose));
        }
        if self.is_closed() {
            path.push('Z');
        }
        path
    }

    /// The start, the checkpoints in order and the finish.
    pub fn lines(&self) -> Vec<Line> {
        let line = |label: &str, distance, label_side| Line {
            label: label.to_owned(),
            pose: self.at(distance),
            label_side,
        };
        let [at_start, at_finish] = self.label_sides;
        if !self.is_closed() {
            return vec![
                line("Start", 0.0, at_start),
                line("Finish", self.length(), at_finish),
            ];
        }
        let gates = (1..).zip(self.checkpoints);
        let mut lines: Vec<Line> = gates
            .map(|(gate, &distance)| line(&i32::to_string(&gate), distance, at_start))
            .collect();
        lines.push(line("Start and finish", 0.0, at_finish));
        lines
    }
}

/// Moves `length` metres along an arc.
fn follow(pose: Pose, length: f64, curvature: f64) -> Pose {
    let heading = pose.heading + length * curvature;
    let (dx, dy) = if curvature == 0.0 {
        (length * heading.cos(), length * heading.sin())
    } else {
        (
            (heading.sin() - pose.heading.sin()) / curvature,
            (pose.heading.cos() - heading.cos()) / curvature,
        )
    };
    Pose {
        x: pose.x + dx,
        y: pose.y + dy,
        heading,
    }
}

/// Metres in units of the plan, to a tenth of a millimetre.
pub fn units(metres: f64) -> f64 {
    // Adding zero turns -0 into 0.
    (metres * UNITS_PER_METRE * 1000.0).round() / 1000.0 + 0.0
}

fn point(pose: Pose) -> String {
    format!("{} {}", units(pose.x), units(-pose.y))
}

#[cfg(test)]
mod tests {
    use super::*;
    use unitlap::{Outcome, PurePursuit};

    #[test]
    fn the_outline_is_the_public_centerline() {
        for &track in Track::ALL {
            let course = Course::of(track);
            for step in 0..=400 {
                let pose = course.at(course.length() * f64::from(step) / 400.0);
                let (x, y) = track.observation(pose, 11.0).target(0.0);
                let distance = (pose.x - x).hypot(pose.y - y);
                assert!(distance < 1e-9, "{track}, step {step}: {pose:?}");
                // A little farther on, the road goes the way this points.
                let (x, y) = track.observation(pose, 11.0).target(0.01);
                let ahead = (x - pose.x) * pose.heading.cos() + (y - pose.y) * pose.heading.sin();
                assert!((ahead - 0.01).abs() < 1e-6, "{track}, step {step}");
            }
        }
    }

    #[test]
    fn the_roads_are_drawn_from_these_paths() {
        let roads: Vec<String> = Track::ALL.iter().map(|&t| Course::of(t).road()).collect();
        assert_eq!(
            roads,
            [
                "M-280 0L0 0A150 150 0 0 0 150 -150L150 -530",
                "M-280 0L0 0A130 130 0 0 1 130 130L130 510",
                "M-280 0L0 0A150 150 0 0 0 106.066 -43.934\
                 A150 150 0 0 1 212.132 -87.868L592.132 -87.868",
                "M-250 0L-150 0A150 150 0 0 0 -150 -300L-350 -300\
                 A150 150 0 0 0 -350 0L-250 0Z",
                "M-250 0L-150 0A200 200 0 0 0 50 -200A130 130 0 0 0 -80 -330L-120 -330\
                 A150 150 0 0 0 -210 -300A150 150 0 0 1 -300 -270L-340 -270\
                 A135 135 0 0 0 -340 0L-250 0Z",
            ]
        );
    }

    /// Drives cross each line at the time that the library reports for it.
    #[test]
    fn the_lines_are_where_drives_are_timed() {
        for &track in Track::ALL {
            let mut controller = PurePursuit::new(4.0).expect("valid lookahead");
            let drive = track.record(&mut controller, 100).expect("valid run");
            assert_eq!(drive.run().outcome, Outcome::Finish);
            let finish = drive.samples().len() - 1;
            let mut times = drive.checkpoint_times_ms().to_vec();
            times.push(finish);

            let lines = Course::of(track).lines();
            let timed = &lines[lines.len() - times.len()..];
            for (line, time) in timed.iter().zip(times) {
                let past = |time_ms: usize| {
                    let (pose, line) = (drive.samples()[time_ms].pose, line.pose);
                    (pose.x - line.x) * line.heading.cos() + (pose.y - line.y) * line.heading.sin()
                };
                assert!(past(time - 1) < 1e-9, "{track}, {}", line.label);
                assert!(past(time) > -1e-9, "{track}, {}", line.label);
            }
        }
    }

    /// Each line of a circuit crosses the road at a gate that the library documents.
    #[test]
    fn the_lines_of_the_circuits_are_their_gates() {
        for (track, gates) in [
            (
                Track::Oval,
                [
                    ((0.0, 15.0), (0.0, 1.0)),
                    ((-25.0, 30.0), (-1.0, 0.0)),
                    ((-50.0, 15.0), (0.0, -1.0)),
                    ((-25.0, 0.0), (1.0, 0.0)),
                ],
            ),
            (
                Track::Chicane,
                [
                    ((5.0, 20.0), (0.0, 1.0)),
                    ((-21.0, 30.0), (-0.8, -0.6)),
                    ((-47.5, 13.5), (0.0, -1.0)),
                    ((-25.0, 0.0), (1.0, 0.0)),
                ],
            ),
        ] {
            let lines = Course::of(track).lines();
            let labels: Vec<_> = lines.iter().map(|line| line.label.as_str()).collect();
            assert_eq!(labels, ["1", "2", "3", "Start and finish"]);
            for (Line { label, pose, .. }, (center, forward)) in lines.iter().zip(gates) {
                let apart = (pose.x - center.0).hypot(pose.y - center.1);
                let (sin, cos) = pose.heading.sin_cos();
                let turned = (cos - forward.0).hypot(sin - forward.1);
                assert!(apart < 1e-9 && turned < 1e-9, "{track}, {label}: {pose:?}");
            }
        }
    }

    /// Marks and type keep their size on the screen, so they need more of a small plan.
    #[test]
    fn the_scale_of_a_circuit_fits_between_its_labels() {
        for track in [Track::Oval, Track::Chicane] {
            assert_scale_fits(&Course::of(track));
        }
    }

    fn assert_scale_fits(course: &Course) {
        let [_, _, width, height] = course.frame.map(f64::from);
        let bar = f64::from(course.scale_bar[1]);
        // The circle of the second checkpoint is below the road, on the line across it.
        let gate = course.at(course.checkpoints[1]);
        let down = gate.heading.cos().abs();
        // Pixels of a plan on a 320 px wide screen, beside the close-up on a 720 px wide
        // one, in the lowest single window, and in a tall one.
        for (window_width, window_height) in [
            (147.0, 216.0),
            (166.0, 216.0),
            (282.0, 118.0),
            (400.0, 240.0),
        ] {
            let pixel = f64::max(width / window_width, height / window_height);
            // The sizes from page.js, page.html and style.css, with the outline of the
            // text: the circle of the second checkpoint, `10 m` and `Start and finish`.
            let circle = -10.0 * gate.y + 20.0 * down + (15.0 * down + 9.0 + 0.65) * pixel;
            let text = [bar - (9.0 + 8.0) * pixel, bar - (9.0 - 8.0) * pixel];
            let start = -20.0 - (9.0 + 3.0 + 8.0) * pixel;
            let case = format!("{window_width} px: {circle} {text:?} {start}");
            assert!(circle < text[0], "{case}");
            assert!(text[1] < bar && bar + pixel < start, "{case}");
        }
    }

    #[test]
    fn every_drive_stays_inside_the_frame() {
        for &track in Track::ALL {
            let [left, top, width, height] = Course::of(track).frame.map(f64::from);
            for delay_ms in (0..=200).step_by(10) {
                for lookahead in [2.0, 4.0] {
                    let mut controller = PurePursuit::new(lookahead).expect("valid lookahead");
                    let drive = track.record(&mut controller, delay_ms).expect("valid run");
                    for sample in drive.samples() {
                        let (x, y) = (units(sample.pose.x), units(-sample.pose.y));
                        assert!(x - 9.0 > left && x + 9.0 < left + width, "{track}: {x}");
                        assert!(y - 9.0 > top && y + 9.0 < top + height, "{track}: {y}");
                    }
                }
            }
        }
    }
}
