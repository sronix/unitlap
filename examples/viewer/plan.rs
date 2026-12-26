//! What the page draws of each track: the road, its lines and the frame of the plan.

use std::fmt::Write;

use unitlap::{Pose, Track};

use crate::course::{Course, START, follow};

/// The plan has ten units to the metre and y points down.
pub const UNITS_PER_METRE: f64 = 10.0;

/// How far the drawn road goes on before the start and after the finish of an open
/// track.
const RUN_OFF: f64 = 3.0;

pub struct Plan {
    course: Course,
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
    /// Side of the label, as in [`Plan::label_sides`].
    pub label_side: f64,
}

impl Plan {
    pub fn of(track: Track) -> Self {
        let (frame, scale_bar, label_sides) = match track {
            Track::LeftCorner => ([-290, -545, 475, 580], [-280, -500], [1.0, 1.0]),
            Track::RightCorner => ([-290, -35, 475, 580], [-280, 510], [-1.0, -1.0]),
            Track::SBend => ([-290, -125, 895, 160], [-280, -85], [1.0, -1.0]),
            Track::Oval => ([-535, -335, 570, 370], [-300, -105], [1.0, 1.0]),
            Track::Chicane => ([-510, -365, 595, 400], [-300, -116], [1.0, 1.0]),
            _ => unimplemented!("no plan for the {track}"),
        };
        Self {
            course: Course::of(track),
            frame,
            scale_bar,
            label_sides,
        }
    }

    /// The centerline as SVG path data. A stroke 4 m wide is the road.
    pub fn road(&self) -> String {
        let (is_closed, sections) = (self.course.is_closed(), self.course.sections);
        let run_off = if is_closed { 0.0 } else { RUN_OFF };
        let mut pose = follow(START, -run_off, 0.0);
        let mut path = format!("M{}", point(pose));
        let last = sections.len() - 1;
        for (index, &(length, curvature)) in sections.iter().enumerate() {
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
        if is_closed {
            path.push('Z');
        }
        path
    }

    /// The start, the checkpoints in order and the finish.
    pub fn lines(&self) -> Vec<Line> {
        let line = |label: &str, distance, label_side| Line {
            label: label.to_owned(),
            pose: self.course.at(distance),
            label_side,
        };
        let [at_start, at_finish] = self.label_sides;
        if !self.course.is_closed() {
            return vec![
                line("Start", 0.0, at_start),
                line("Finish", self.course.length(), at_finish),
            ];
        }
        let gates = (1..).zip(self.course.checkpoints);
        let mut lines: Vec<Line> = gates
            .map(|(gate, &distance)| line(&i32::to_string(&gate), distance, at_start))
            .collect();
        lines.push(line("Start and finish", 0.0, at_finish));
        lines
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
    fn the_roads_are_drawn_from_these_paths() {
        let roads: Vec<String> = Track::ALL.iter().map(|&t| Plan::of(t).road()).collect();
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

            let lines = Plan::of(track).lines();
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
            let lines = Plan::of(track).lines();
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
            assert_scale_fits(&Plan::of(track));
        }
    }

    fn assert_scale_fits(plan: &Plan) {
        let [_, _, width, height] = plan.frame.map(f64::from);
        let bar = f64::from(plan.scale_bar[1]);
        // The circle of the second checkpoint is below the road, on the line across it.
        let gate = plan.course.at(plan.course.checkpoints[1]);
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
            let [left, top, width, height] = Plan::of(track).frame.map(f64::from);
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
