//! Geometry of the chicane circuit and the places of its gates.
//!
//! The course is a closed line of nine sections, driven counterclockwise, each tangent
//! to the next. As on the oval, distances count from the start of the drive and wrap
//! after a lap.

use std::f64::consts::PI;

use super::lap::Gate;
use super::{RoadPosition, START};

/// Angle of each arc of the chicane, the arctangent of 3/4. Its cosine is 4/5 and its
/// sine 3/5.
const BEND: f64 = 0.643_501_108_793_284_4;

/// Length of a lap.
pub const LAP: f64 = 27.0 + 30.0 * PI + 30.0 * BEND;

/// A piece of the centerline and the part of the plane beside it.
struct Section {
    /// Distance from the start of the drive at which the section begins.
    begin: f64,
    /// Where it ends and the next one begins.
    end: Join,
    shape: Shape,
}

/// A point where two sections meet, or the start line.
struct Join {
    at: (f64, f64),
    /// The driving direction there, of any length.
    forward: (f64, f64),
}

enum Shape {
    /// Runs along the x axis.
    Straight {
        /// One of its points and the distance from the start of the drive there.
        point: (f64, f64),
        at: f64,
        /// 1 towards +x and -1 towards -x.
        forward: f64,
    },
    Arc {
        center: (f64, f64),
        radius: f64,
        /// Unit vector from the center to the beginning of the arc.
        start: (f64, f64),
        /// 1 for a left turn and -1 for a right turn.
        turn: f64,
        /// How far it turns, at most half a circle.
        angle: f64,
    },
}

/// Every section in driving order. The last one ends at the start line, where the first
/// one begins.
static SECTIONS: [Section; 9] = [
    Section {
        begin: 0.0,
        end: Join {
            at: (-15.0, 0.0),
            forward: (1.0, 0.0),
        },
        shape: Shape::Straight {
            point: (START.x, START.y),
            at: 0.0,
            forward: 1.0,
        },
    },
    // The hairpin, which tightens halfway.
    Section {
        begin: 10.0,
        end: Join {
            at: (5.0, 20.0),
            forward: (0.0, 1.0),
        },
        shape: Shape::Arc {
            center: (-15.0, 20.0),
            radius: 20.0,
            start: (0.0, -1.0),
            turn: 1.0,
            angle: PI / 2.0,
        },
    },
    Section {
        begin: 10.0 + 10.0 * PI,
        end: Join {
            at: (-8.0, 33.0),
            forward: (-1.0, 0.0),
        },
        shape: Shape::Arc {
            center: (-8.0, 20.0),
            radius: 13.0,
            start: (1.0, 0.0),
            turn: 1.0,
            angle: PI / 2.0,
        },
    },
    Section {
        begin: 10.0 + 16.5 * PI,
        end: Join {
            at: (-12.0, 33.0),
            forward: (-1.0, 0.0),
        },
        shape: Shape::Straight {
            point: (-8.0, 33.0),
            at: 10.0 + 16.5 * PI,
            forward: -1.0,
        },
    },
    // The chicane, first left and then right.
    Section {
        begin: 14.0 + 16.5 * PI,
        end: Join {
            at: (-21.0, 30.0),
            forward: (-4.0, -3.0),
        },
        shape: Shape::Arc {
            center: (-12.0, 18.0),
            radius: 15.0,
            start: (0.0, 1.0),
            turn: 1.0,
            angle: BEND,
        },
    },
    Section {
        begin: 14.0 + 16.5 * PI + 15.0 * BEND,
        end: Join {
            at: (-30.0, 27.0),
            forward: (-1.0, 0.0),
        },
        shape: Shape::Arc {
            center: (-30.0, 42.0),
            radius: 15.0,
            start: (0.6, -0.8),
            turn: -1.0,
            angle: BEND,
        },
    },
    Section {
        begin: 14.0 + 16.5 * PI + 30.0 * BEND,
        end: Join {
            at: (-34.0, 27.0),
            forward: (-1.0, 0.0),
        },
        shape: Shape::Straight {
            point: (-30.0, 27.0),
            at: 14.0 + 16.5 * PI + 30.0 * BEND,
            forward: -1.0,
        },
    },
    Section {
        begin: 18.0 + 16.5 * PI + 30.0 * BEND,
        end: Join {
            at: (-34.0, 0.0),
            forward: (1.0, 0.0),
        },
        shape: Shape::Arc {
            center: (-34.0, 13.5),
            radius: 13.5,
            start: (0.0, 1.0),
            turn: 1.0,
            angle: PI,
        },
    },
    Section {
        begin: 18.0 + 30.0 * PI + 30.0 * BEND,
        end: Join {
            at: (START.x, START.y),
            forward: (1.0, 0.0),
        },
        // Measured from its end, so that a whole lap leads exactly to the start.
        shape: Shape::Straight {
            point: (START.x, START.y),
            at: LAP,
            forward: 1.0,
        },
    },
];

impl Join {
    /// Positive for a position past the line across the road here and negative before
    /// it. Not in metres, because `forward` can have any length.
    fn past(&self, x: f64, y: f64) -> f64 {
        (x - self.at.0) * self.forward.0 + (y - self.at.1) * self.forward.1
    }
}

impl Section {
    /// Unsigned distance to the section from a position between the lines at its ends.
    fn offset(&self, x: f64, y: f64) -> f64 {
        match self.shape {
            Shape::Straight { point, .. } => (y - point.1).abs(),
            Shape::Arc { center, radius, .. } => {
                ((x - center.0).hypot(y - center.1) - radius).abs()
            }
        }
    }

    /// How far along the lap such a position is.
    fn distance(&self, x: f64, y: f64) -> f64 {
        match self.shape {
            Shape::Straight { point, at, forward } => at + forward * (x - point.0),
            Shape::Arc {
                center,
                radius,
                start,
                turn,
                angle,
            } => {
                let (dx, dy) = (x - center.0, y - center.1);
                let along = turn * (start.0 * dy - start.1 * dx);
                let out = start.0 * dx + start.1 * dy;
                // Adding zero turns -0 into 0, so that the center belongs to the
                // beginning of the arc. The limits only remove rounding errors.
                let turned = (along + 0.0).atan2(out + 0.0).clamp(0.0, angle);
                self.begin + radius * turned
            }
        }
    }

    fn point(&self, distance: f64) -> (f64, f64) {
        match self.shape {
            Shape::Straight { point, at, forward } => {
                (point.0 + forward * (distance - at), point.1)
            }
            Shape::Arc {
                center,
                radius,
                start,
                turn,
                ..
            } => {
                let (sin, cos) = (turn * (distance - self.begin) / radius).sin_cos();
                (
                    center.0 + radius * (start.0 * cos - start.1 * sin),
                    center.1 + radius * (start.0 * sin + start.1 * cos),
                )
            }
        }
    }
}

/// A point of the centerline, any number of laps ahead of the start or behind it.
pub fn centerline(distance: f64) -> (f64, f64) {
    // Just behind the start this can round to a whole lap, which the last section puts
    // on the start.
    let distance = distance.rem_euclid(LAP);
    let section = SECTIONS.iter().rev().find(|s| s.begin <= distance);
    section.unwrap_or(&SECTIONS[0]).point(distance)
}

/// The section with the centerline point nearest to a position, and the distance to it.
/// If several are equally near, the one that comes first after the start counts.
///
/// The centerline has no corners, so the line from the nearest point to the position is
/// at a right angle to it. Only sections with the position between the lines across
/// their ends can have such a point. Neighbors test the line where they meet with the
/// same number, so no position falls between them. The ends themselves are not compared:
/// near a join they are as far away as the nearest point to the last digit.
fn nearest(x: f64, y: f64) -> (&'static Section, f64) {
    let mut nearest = (&SECTIONS[0], f64::INFINITY);
    let mut past_begin = SECTIONS[SECTIONS.len() - 1].end.past(x, y);
    for section in &SECTIONS {
        let past_end = section.end.past(x, y);
        if past_begin >= 0.0 && past_end <= 0.0 {
            let offset = section.offset(x, y);
            if offset < nearest.1 {
                nearest = (section, offset);
            }
        }
        past_begin = past_end;
    }
    nearest
}

/// Distance from a position to the centerline. The simulation needs it at every step, and
/// unlike [`locate`] it takes no trigonometry.
pub fn offset(x: f64, y: f64) -> f64 {
    nearest(x, y).1
}

/// Projects a position onto the nearest centerline point, or the one that comes first
/// after the start if several are equally near.
pub fn locate(x: f64, y: f64) -> RoadPosition {
    let (section, offset) = nearest(x, y);
    RoadPosition {
        distance: section.distance(x, y),
        offset,
    }
}

/// The three checkpoints in driving order and then the finish.
pub static GATES: [Gate; 4] = [
    // Where the hairpin tightens.
    Gate {
        center: (5.0, 20.0),
        forward: (0.0, 1.0),
    },
    // Between the two arcs of the chicane.
    Gate {
        center: (-21.0, 30.0),
        forward: (-0.8, -0.6),
    },
    // Halfway around the last turn.
    Gate {
        center: (-47.5, 13.5),
        forward: (0.0, -1.0),
    },
    Gate {
        center: (START.x, START.y),
        forward: (1.0, 0.0),
    },
];

#[cfg(test)]
mod tests {
    use super::*;
    use crate::track::lap::Lap;
    use crate::track::{Passed, Pose, Progress, Track};
    use Passed::{Checkpoint, Finish};
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, TAU};

    /// Length in metres and curvature in 1/m of every section, and the point where it
    /// ends, worked out by hand.
    fn course() -> [(f64, f64, (f64, f64)); 9] {
        let bend = 0.75_f64.atan();
        [
            (10.0, 0.0, (-15.0, 0.0)),
            (10.0 * PI, 1.0 / 20.0, (5.0, 20.0)),
            (6.5 * PI, 1.0 / 13.0, (-8.0, 33.0)),
            (4.0, 0.0, (-12.0, 33.0)),
            (15.0 * bend, 1.0 / 15.0, (-21.0, 30.0)),
            (15.0 * bend, -1.0 / 15.0, (-30.0, 27.0)),
            (4.0, 0.0, (-34.0, 27.0)),
            (13.5 * PI, 1.0 / 13.5, (-34.0, 0.0)),
            (9.0, 0.0, (-25.0, 0.0)),
        ]
    }

    /// Distance from the start at which section `index` begins. 9 gives the whole lap.
    fn begin(index: usize) -> f64 {
        course()[..index].iter().map(|(length, ..)| length).sum()
    }

    /// Follows the sections one after the other from the start, which shares nothing
    /// with the geometry under test.
    fn walk(distance: f64) -> Pose {
        let mut pose = START;
        let mut left = distance;
        for (length, curvature, _) in course() {
            let part = left.clamp(0.0, length);
            if curvature == 0.0 {
                pose.x += part * pose.heading.cos();
                pose.y += part * pose.heading.sin();
            } else {
                let next = pose.heading + part * curvature;
                pose.x += (next.sin() - pose.heading.sin()) / curvature;
                pose.y -= (next.cos() - pose.heading.cos()) / curvature;
                pose.heading = next;
            }
            left -= part;
        }
        pose
    }

    fn assert_near(actual: (f64, f64), expected: (f64, f64), case: &str) {
        let distance = (actual.0 - expected.0).hypot(actual.1 - expected.1);
        assert!(distance < 1e-9, "{case}: {actual:?} is not {expected:?}");
    }

    #[test]
    fn the_sections_meet_where_they_were_worked_out_and_close_the_lap() {
        assert_eq!(BEND, 0.75_f64.atan());
        assert!((LAP - 140.553).abs() < 5e-4 && (LAP - begin(9)).abs() < 1e-9);
        for (index, (.., end)) in course().into_iter().enumerate() {
            let distance = begin(index + 1);
            let pose = walk(distance);
            assert_near((pose.x, pose.y), end, "walked");
            for laps in [-3.0, -1.0, 0.0, 1.0, 2.0] {
                assert_near(centerline(distance + laps * LAP), end, "centerline");
            }
        }
        assert!((walk(LAP).heading - TAU).abs() < 1e-12);
        // Exactly, however the end of the lap is rounded.
        for distance in [0.0, -0.0, LAP, -LAP, -1e-300, -f64::from_bits(1)] {
            assert_eq!(centerline(distance), (-25.0, 0.0), "{distance}");
        }
    }

    #[test]
    fn the_centerline_passes_through_the_middle_of_every_turn() {
        let half = 0.5_f64.sqrt();
        // The tangent of half the angle whose tangent is 3/4 is 1/3.
        let (cos, sin) = (3.0 / 10.0_f64.sqrt(), 1.0 / 10.0_f64.sqrt());
        for (index, point, heading) in [
            (1, (-15.0 + 20.0 * half, 20.0 - 20.0 * half), FRAC_PI_4),
            (2, (-8.0 + 13.0 * half, 20.0 + 13.0 * half), 3.0 * FRAC_PI_4),
            (4, (-12.0 - 15.0 * sin, 18.0 + 15.0 * cos), PI + sin.asin()),
            (5, (-30.0 + 15.0 * sin, 42.0 - 15.0 * cos), PI + sin.asin()),
            (7, (-47.5, 13.5), 3.0 * FRAC_PI_2),
        ] {
            let distance = f64::midpoint(begin(index), begin(index + 1));
            assert_near(centerline(distance), point, &format!("section {index}"));
            // The direction, from two points a millimetre apart.
            let (from, to) = (centerline(distance - 5e-4), centerline(distance + 5e-4));
            let (dx, dy) = (1e3 * (to.0 - from.0), 1e3 * (to.1 - from.1));
            let error = (dx - heading.cos()).hypot(dy - heading.sin());
            assert!(error < 1e-4, "section {index}: ({dx}, {dy})");
        }
    }

    /// Distances on every section and on both sides of every place where two meet.
    fn distances() -> Vec<f64> {
        let around = |join: f64| {
            [-1e-3, -1e-6, -1e-9, -1e-12, 0.0, 1e-12, 1e-9, 1e-6, 1e-3].map(|d| join + d)
        };
        let joins = (1..9).map(begin).flat_map(around);
        let start = [1e-12, 1e-9, 1e-6, 1e-3].map(|d| [d, LAP - d]);
        (0..=281)
            .map(|i| f64::from(i) / 2.0)
            .chain(joins)
            .chain(start.into_iter().flatten())
            .collect()
    }

    #[test]
    fn positions_beside_the_road_locate_to_their_section() {
        for distance in distances() {
            let pose = walk(distance);
            assert_near(centerline(distance), (pose.x, pose.y), "centerline");
            // To both sides, across the disk's limit of 1.1 m.
            for left in [-5.0, -2.0, -1.1001, -1.0999, 0.0, 1.0999, 1.1001, 2.0, 5.0] {
                let case = format!("{distance} m, {left} m to the left");
                let x = pose.x - left * pose.heading.sin();
                let y = pose.y + left * pose.heading.cos();
                let position = locate(x, y);
                // The start is at both ends of the lap.
                let apart = (position.distance - distance).abs();
                assert!(apart.min(LAP - apart) < 1e-9, "{case}: {apart}");
                assert!((0.0..=LAP).contains(&position.distance), "{case}");
                assert!((position.offset - left.abs()).abs() < 1e-9, "{case}");
                assert_eq!(offset(x, y), position.offset, "{case}");
                let clearance = Track::Chicane.clearance(x, y);
                assert_eq!(clearance, 1.1 - position.offset, "{case}");
                assert_eq!(clearance < 0.0, left.abs() > 1.1, "{case}");
            }
        }
    }

    #[test]
    fn no_centerline_point_is_nearer_than_the_projection() {
        let points: Vec<_> = distances().into_iter().map(|d| (d, walk(d))).collect();
        // Every center of a turn is on this grid, and so are places far outside.
        let xs = (-75..=30).map(f64::from);
        for x in xs.chain([-1e6, -300.0, 300.0, 1e6]) {
            let ys = (-60..=130).map(|i| f64::from(i) / 2.0);
            for y in ys.chain([-1e6, -300.0, 300.0, 1e6]) {
                let position = locate(x, y);
                assert!((0.0..=LAP).contains(&position.distance), "({x}, {y})");
                let nearest = walk(position.distance);
                let offset = (nearest.x - x).hypot(nearest.y - y);
                assert!((offset - position.offset).abs() < 1e-9, "({x}, {y})");
                for (distance, point) in &points {
                    let other = (point.x - x).hypot(point.y - y);
                    let case = format!("({x}, {y}) at {distance} m: {other}");
                    assert!(other >= position.offset - 1e-9, "{case}");
                    // Of equally near points the first one counts. Points a little
                    // before it can be as near within the tolerance.
                    assert!(
                        other > position.offset + 1e-9 || *distance >= position.distance - 2e-3,
                        "{case}, but {} m is not the first",
                        position.distance
                    );
                }
            }
        }
    }

    #[test]
    fn the_first_point_after_the_start_wins_a_tie() {
        for (position, nearest, distance) in [
            // The start line is at both ends of the lap.
            ((-25.0, 1.0), (-25.0, 0.0), 0.0),
            ((-25.0, -1.0), (-25.0, 0.0), 0.0),
            // Halfway between the straights before and after the last turn.
            ((-32.0, 13.5), (-32.0, 27.0), begin(6) + 2.0),
            ((-32.0, 13.5 - 1e-12), (-32.0, 0.0), begin(8) + 2.0),
            ((-32.0, 13.5 + 1e-12), (-32.0, 27.0), begin(6) + 2.0),
            // The whole arc is equally far from its center, so its beginning counts.
            ((-8.0, 20.0), (5.0, 20.0), begin(2)),
            ((-12.0, 18.0), (-12.0, 33.0), begin(4)),
            ((-30.0, 42.0), (-21.0, 30.0), begin(5)),
            ((-34.0, 13.5), (-34.0, 27.0), begin(7)),
        ] {
            let found = locate(position.0, position.1);
            let case = format!("{position:?}: {} m", found.distance);
            assert!((found.distance - distance).abs() < 1e-9, "{case}");
            let target = Track::Chicane.target(position.0, position.1, 0.0);
            assert_near(target, nearest, &case);
        }
        // Around the center of the wide half of the hairpin the chicane is nearer than
        // the hairpin. Its second arc is as far as its center, less the radius.
        let found = locate(-15.0, 20.0);
        let expected = 15.0_f64.hypot(22.0) - 15.0;
        assert!((found.offset - expected).abs() < 1e-12 && expected < 12.0);
        let turned = (22.0_f64 / 15.0).atan() - (4.0_f64 / 3.0).atan();
        assert!((found.distance - begin(5) - 15.0 * turned).abs() < 1e-9);
    }

    /// Around the center of an arc the nearest point depends on the direction only,
    /// however small the distance to the center is.
    #[test]
    fn the_direction_decides_next_to_the_centers() {
        let bend_from = |tangent: f64| 15.0 * (tangent.atan() - (4.0_f64 / 3.0).atan());
        for (center, directions) in [
            (
                (-8.0, 20.0),
                vec![
                    ((1.0, 1.0), begin(2) + 13.0 * FRAC_PI_4),
                    ((1.0, 0.0), begin(2)),
                    ((1.0, -1.0), begin(2)),
                    ((0.0, -1.0), begin(2)),
                    ((-1.0, -2.0), begin(2)),
                    ((-2.0, -1.0), begin(3)),
                    ((-1.0, 0.0), begin(3)),
                    ((0.0, 1.0), begin(3)),
                ],
            ),
            (
                (-12.0, 18.0),
                vec![
                    ((0.0, 1.0), begin(4)),
                    ((-1.0, 2.0), begin(4) + 15.0 * 0.5_f64.atan()),
                    ((-1.0, 1.0), begin(5)),
                    ((-1.0, 0.0), begin(5)),
                    ((-1.0, -1.0), begin(5)),
                    ((1.0, -1.0), begin(4)),
                    ((1.0, 1.0), begin(4)),
                ],
            ),
            (
                (-30.0, 42.0),
                vec![
                    ((1.0, -2.0), begin(5) + bend_from(2.0)),
                    ((1.0, -1.0), begin(5)),
                    ((1.0, 1.0), begin(5)),
                    ((-0.1, 1.0), begin(5)),
                    ((-1.0, 2.0), begin(6)),
                    ((-1.0, 0.0), begin(6)),
                    ((0.0, -1.0), begin(6)),
                ],
            ),
            (
                (-34.0, 13.5),
                vec![
                    ((0.0, 1.0), begin(7)),
                    ((1.0, 0.0), begin(7)),
                    ((-1.0, 1.0), begin(7) + 13.5 * FRAC_PI_4),
                    ((-1.0, 0.0), begin(7) + 13.5 * FRAC_PI_2),
                    ((0.0, -1.0), begin(8)),
                    ((1.0, -1.0), begin(8)),
                ],
            ),
        ] {
            for ((dx, dy), expected) in directions {
                for scale in [1e-12, 1e-9, 1e-6, 1e-3] {
                    let position = locate(center.0 + scale * dx, center.1 + scale * dy);
                    let distance = position.distance;
                    // The coordinates are rounded, which matters at the smallest scale.
                    let case = format!("{center:?} + {scale} * ({dx}, {dy}): {distance}");
                    assert!((distance - expected).abs() < 0.05, "{case}");
                }
            }
        }
    }

    // Steps of 0.2 m across each gate in the driving direction, or backwards when
    // reversed.
    const FIRST: [(f64, f64); 2] = [(5.0, 19.9), (5.0, 20.1)];
    const SECOND: [(f64, f64); 2] = [(-20.92, 30.06), (-21.08, 29.94)];
    const THIRD: [(f64, f64); 2] = [(-47.5, 13.6), (-47.5, 13.4)];
    const LAST: [(f64, f64); 2] = [(-25.1, 0.0), (-24.9, 0.0)];

    fn passed(steps: &[[(f64, f64); 2]]) -> Vec<Passed> {
        let mut progress = Progress::new(Track::Chicane);
        let positions = steps.iter().flatten();
        positions
            .filter_map(|&(x, y)| progress.advance(x, y))
            .collect()
    }

    #[test]
    fn a_lap_needs_every_gate_in_order_and_in_its_direction() {
        let all = [Checkpoint, Checkpoint, Checkpoint, Finish];
        assert_eq!(passed(&[FIRST, SECOND, THIRD, LAST]), all);
        assert_eq!(passed(&[FIRST, SECOND, THIRD, LAST, LAST]), all);
        let back = |[from, to]: [(f64, f64); 2]| [to, from];
        let around = [(-24.9, 13.4), (-24.9, 0.0)];
        for (steps, count) in [
            (vec![LAST], 0),
            (vec![SECOND, THIRD, LAST], 0),
            (vec![FIRST, FIRST, LAST], 1),
            (vec![FIRST, THIRD, LAST], 1),
            (vec![THIRD, SECOND, FIRST, LAST], 1),
            (vec![FIRST, SECOND, back(SECOND), SECOND, LAST], 2),
            // Around the finish, and then backwards through it.
            (vec![FIRST, SECOND, THIRD, around, back(LAST)], 3),
        ] {
            assert_eq!(passed(&steps), vec![Checkpoint; count], "{steps:?}");
        }
        let backwards = [LAST, THIRD, SECOND, FIRST, LAST].map(back);
        assert_eq!(passed(&backwards), []);
        // Leaving the start is not a crossing.
        assert_eq!(passed(&[[(-25.0, 0.0), (-24.989, 0.0)]]), []);
    }

    #[test]
    fn a_gate_is_passed_on_the_line_between_the_road_edges() {
        // Each gate with the place and the direction that the walk has there.
        let gates = [begin(2), begin(5), begin(7) + 6.75 * PI, 0.0].map(walk);
        for (index, gate) in gates.into_iter().enumerate() {
            let (sin, cos) = gate.heading.sin_cos();
            let at = |(ahead, left): (f64, f64)| {
                (
                    gate.x + ahead * cos - left * sin,
                    gate.y + ahead * sin + left * cos,
                )
            };
            // Metres ahead of the gate and to the left of its center.
            for (from, to, counts) in [
                ((-0.01, 0.0), (0.001, 0.0), true),
                ((-0.01, 0.0), (-0.001, 0.0), false),
                ((0.001, 0.0), (0.01, 0.0), false),
                ((0.01, 0.0), (-0.01, 0.0), false),
                ((-0.01, 1.999), (0.01, 1.999), true),
                ((-0.01, -1.999), (0.01, -1.999), true),
                ((-0.01, 2.001), (0.01, 2.001), false),
                ((-0.01, -2.001), (0.01, -2.001), false),
                // At an angle, the place on the line decides.
                ((-0.01, 2.01), (0.01, 1.97), true),
                ((-0.01, 1.98), (0.01, 2.04), false),
                // The line goes on beside the road, and that of the second gate even
                // crosses the hairpin.
                ((-0.01, 31.6), (0.01, 31.6), false),
            ] {
                let (x, y) = at(to);
                let found = Lap::resumed(&GATES, at(from), index).advance(x, y);
                let gives = if index == 3 { Finish } else { Checkpoint };
                let case = format!("gate {}: {from:?} to {to:?}", index + 1);
                assert_eq!(found, counts.then_some(gives), "{case}");
            }
        }
        // On the line itself, where these numbers are exact.
        let found = Lap::resumed(&GATES, SECOND[0], 1).advance(-21.0, 30.0);
        assert_eq!(found, Some(Checkpoint));
        let found = Lap::resumed(&GATES, (-21.0, 30.0), 1).advance(SECOND[1].0, SECOND[1].1);
        assert_eq!(found, None);
    }
}
