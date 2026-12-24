//! Geometry of the closed circuit and the gates that make a lap count.
//!
//! The course is a stadium, driven counterclockwise: two horizontal straights that
//! are joined by two half circles. Unlike on the open tracks, distances count from
//! the start of the drive, halfway along the lower straight, and wrap after a lap.

use std::f64::consts::PI;
use std::mem;

use super::{Passed, ROAD_HALF_WIDTH, RoadPosition, START, locate_on_circle, turn_centerline};

/// Radius of both turns, and the height of their centers above the lower straight.
const RADIUS: f64 = 15.0;
/// Where the straights meet the first turn, on the right, and its center.
const RIGHT: f64 = -15.0;
/// Where the straights meet the second turn, on the left, and its center.
const LEFT: f64 = -35.0;
/// Height of the upper straight.
const TOP: f64 = 2.0 * RADIUS;

// Distances from the start at which the sections begin.
const RIGHT_TURN: f64 = RIGHT - START.x;
const UPPER_STRAIGHT: f64 = RIGHT_TURN + PI * RADIUS;
const LEFT_TURN: f64 = UPPER_STRAIGHT + RIGHT - LEFT;
const HOME_STRAIGHT: f64 = LEFT_TURN + PI * RADIUS;
const LAP: f64 = HOME_STRAIGHT + START.x - LEFT;

/// The part of a signed distance that is left after all whole laps.
///
/// Adding a position to a very long distance would round the position away, so the
/// laps have to go first.
pub fn without_whole_laps(distance: f64) -> f64 {
    if distance.abs() < LAP {
        distance
    } else {
        distance % LAP
    }
}

/// A point of the centerline, any number of laps ahead of the start or behind it.
pub fn centerline(distance: f64) -> (f64, f64) {
    // Just behind the start this can round to a whole lap, which the last branch
    // puts on the start.
    let distance = distance.rem_euclid(LAP);
    if distance < RIGHT_TURN {
        (START.x + distance, 0.0)
    } else if distance < UPPER_STRAIGHT {
        let (x, y) = turn_centerline(RADIUS, distance - RIGHT_TURN);
        (RIGHT + x, y)
    } else if distance < LEFT_TURN {
        (RIGHT - (distance - UPPER_STRAIGHT), TOP)
    } else if distance < HOME_STRAIGHT {
        let (x, y) = turn_centerline(RADIUS, distance - LEFT_TURN);
        (LEFT - x, TOP - y)
    } else {
        (START.x - (LAP - distance), 0.0)
    }
}

/// Projects a position onto the nearest centerline point, or the one that comes
/// first after the start if several are equally near.
pub fn locate(x: f64, y: f64) -> RoadPosition {
    if x > RIGHT {
        let turn = locate_on_circle(RADIUS, x - RIGHT, RADIUS - y);
        RoadPosition {
            distance: RIGHT_TURN + turn.distance,
            offset: turn.offset,
        }
    } else if x < LEFT {
        let turn = locate_on_circle(RADIUS, LEFT - x, y - RADIUS);
        RoadPosition {
            distance: LEFT_TURN + turn.distance,
            offset: turn.offset,
        }
    } else if y < RADIUS || (y == RADIUS && x >= START.x) {
        // Halfway between the straights both are equally near. The part of the lower
        // one that lies ahead of the start comes before the upper one, and the part
        // behind the start comes after it.
        RoadPosition {
            distance: if x < START.x {
                LAP - (START.x - x)
            } else {
                x - START.x
            },
            offset: y.abs(),
        }
    } else {
        RoadPosition {
            distance: UPPER_STRAIGHT + (RIGHT - x),
            offset: (y - TOP).abs(),
        }
    }
}

/// A line across the road, from edge to edge, that counts in one direction.
struct Gate {
    center: (f64, f64),
    /// Unit vector along the driving direction.
    forward: (f64, f64),
}

/// The three checkpoints in driving order and then the finish.
const GATES: [Gate; 4] = [
    Gate {
        center: (RIGHT + RADIUS, RADIUS),
        forward: (0.0, 1.0),
    },
    Gate {
        center: (START.x, TOP),
        forward: (-1.0, 0.0),
    },
    Gate {
        center: (LEFT - RADIUS, RADIUS),
        forward: (0.0, -1.0),
    },
    Gate {
        center: (START.x, START.y),
        forward: (1.0, 0.0),
    },
];

impl Gate {
    /// Whether a straight step begins before the gate and ends on it or past it,
    /// and passes between the road edges.
    fn is_crossed(&self, from: (f64, f64), to: (f64, f64)) -> bool {
        // How far a position is past the gate and to the left of its center.
        let relative = |(x, y): (f64, f64)| {
            let (dx, dy) = (x - self.center.0, y - self.center.1);
            let (forward_x, forward_y) = self.forward;
            (
                dx * forward_x + dy * forward_y,
                dy * forward_x - dx * forward_y,
            )
        };
        let (before, from_side) = relative(from);
        let (after, to_side) = relative(to);
        if before >= 0.0 || after < 0.0 {
            return false;
        }
        let side = from_side + (to_side - from_side) * before / (before - after);
        side.abs() <= ROAD_HALF_WIDTH
    }
}

/// How much of the lap one drive has completed.
pub struct Lap {
    position: (f64, f64),
    /// How many of the gates have been passed. Only the next one can count.
    passed: usize,
}

impl Lap {
    /// A lap that begins at the start, which is on the finish line and not before it.
    pub fn new() -> Self {
        Self {
            position: (START.x, START.y),
            passed: 0,
        }
    }

    /// Moves to the next position and tells whether that passed the next gate.
    pub fn advance(&mut self, x: f64, y: f64) -> Option<Passed> {
        let from = mem::replace(&mut self.position, (x, y));
        let next = GATES.get(self.passed)?;
        if !next.is_crossed(from, (x, y)) {
            return None;
        }
        self.passed += 1;
        Some(if self.passed == GATES.len() {
            Passed::Finish
        } else {
            Passed::Checkpoint
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::track::{Pose, Track};
    use Passed::{Checkpoint, Finish};
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, TAU};

    /// Length of a lap from the measurements of the course.
    const LENGTH: f64 = 40.0 + 30.0 * PI;

    fn assert_near(actual: (f64, f64), expected: (f64, f64), case: &str) {
        let distance = (actual.0 - expected.0).hypot(actual.1 - expected.1);
        assert!(distance < 1e-9, "{case}: {actual:?} is not {expected:?}");
    }

    /// Follows the sections one after the other from the start, which shares nothing
    /// with the geometry under test.
    fn walk(distance: f64) -> Pose {
        let mut pose = START;
        let mut left = distance;
        for (length, curvature) in [
            (10.0, 0.0),
            (15.0 * PI, 1.0 / 15.0),
            (20.0, 0.0),
            (15.0 * PI, 1.0 / 15.0),
            (10.0, 0.0),
        ] {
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

    #[test]
    fn the_centerline_passes_through_points_worked_out_by_hand() {
        let diagonal = 15.0 * 0.5_f64.sqrt();
        for (distance, point, heading) in [
            (0.0, (-25.0, 0.0), 0.0),
            (4.0, (-21.0, 0.0), 0.0),
            (10.0, (-15.0, 0.0), 0.0),
            (
                10.0 + 3.75 * PI,
                (-15.0 + diagonal, 15.0 - diagonal),
                FRAC_PI_4,
            ),
            (10.0 + 7.5 * PI, (0.0, 15.0), FRAC_PI_2),
            (10.0 + 15.0 * PI, (-15.0, 30.0), PI),
            (20.0 + 15.0 * PI, (-25.0, 30.0), PI),
            (30.0 + 15.0 * PI, (-35.0, 30.0), PI),
            (
                30.0 + 18.75 * PI,
                (-35.0 - diagonal, 15.0 + diagonal),
                PI + FRAC_PI_4,
            ),
            (30.0 + 22.5 * PI, (-50.0, 15.0), PI + FRAC_PI_2),
            (30.0 + 30.0 * PI, (-35.0, 0.0), TAU),
            (36.0 + 30.0 * PI, (-29.0, 0.0), TAU),
        ] {
            for laps in [-3.0, -1.0, 0.0, 1.0, 2.0] {
                let case = format!("{distance} m and {laps} laps");
                let distance = distance + laps * LENGTH;
                assert_near(centerline(distance), point, &case);

                // The direction, from two points a millimetre apart.
                let (from_x, from_y) = centerline(distance - 5e-4);
                let (to_x, to_y) = centerline(distance + 5e-4);
                let (dx, dy) = (1e3 * (to_x - from_x), 1e3 * (to_y - from_y));
                let error = (dx - heading.cos()).hypot(dy - heading.sin());
                assert!(error < 1e-4, "{case}: ({dx}, {dy})");
            }
        }
    }

    /// Distances on every section and on both sides of every place where two meet.
    fn distances() -> Vec<f64> {
        let joins = [
            10.0,
            10.0 + 15.0 * PI,
            30.0 + 15.0 * PI,
            30.0 + 30.0 * PI,
            LENGTH / 2.0,
        ];
        let around = |join: f64| [-1e-3, -1e-6, -1e-9, 0.0, 1e-9, 1e-6, 1e-3].map(|d| join + d);
        (0..=268)
            .map(|i| f64::from(i) / 2.0)
            .chain(joins.into_iter().flat_map(around))
            .chain([1e-9, 1e-6, 1e-3].into_iter().flat_map(|d| [d, LENGTH - d]))
            .collect()
    }

    #[test]
    fn positions_beside_the_road_locate_to_their_section() {
        for distance in distances() {
            let pose = walk(distance);
            assert_near(centerline(distance), (pose.x, pose.y), "centerline");
            // Inside and outside, across the disk's limit of 1.1 m.
            for left in [-5.0, -2.0, -1.1001, -1.0999, 0.0, 1.0999, 1.1001, 2.0, 5.0] {
                let case = format!("{distance} m, {left} m to the left");
                let x = pose.x - left * pose.heading.sin();
                let y = pose.y + left * pose.heading.cos();
                let position = locate(x, y);
                // The start is at both ends of the lap.
                let apart = (position.distance - distance).abs();
                assert!(apart.min(LENGTH - apart) < 1e-9, "{case}: {apart}");
                assert!((0.0..=LAP).contains(&position.distance), "{case}");
                assert!((position.offset - left.abs()).abs() < 1e-9, "{case}");
                let clearance = Track::Oval.clearance(x, y);
                assert!((clearance - (1.1 - left.abs())).abs() < 1e-9, "{case}");
                assert_eq!(clearance < 0.0, left.abs() > 1.1, "{case}");
            }
        }
    }

    #[test]
    fn no_centerline_point_is_nearer_than_the_projection() {
        let points: Vec<_> = distances().into_iter().map(|d| (d, walk(d))).collect();
        // The centers of the turns and the line between them are on this grid.
        for x in (-75..=30).step_by(5).map(f64::from) {
            for y in (-30..=60).step_by(5).map(f64::from) {
                let position = locate(x, y);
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
            // Between the straights: ahead of the start the lower one comes first.
            ((-25.0, 15.0), (-25.0, 0.0), 0.0),
            ((-20.0, 15.0), (-20.0, 0.0), 5.0),
            // Behind the start the upper one comes first.
            ((-25.001, 15.0), (-25.001, 30.0), 20.001 + 15.0 * PI),
            ((-30.0, 15.0), (-30.0, 30.0), 25.0 + 15.0 * PI),
            // The whole turn is equally far from its center.
            ((-15.0, 15.0), (-15.0, 0.0), 10.0),
            ((-35.0, 15.0), (-35.0, 30.0), 30.0 + 15.0 * PI),
            // The slightest difference is not a tie.
            ((-20.0, 15.0 + 1e-12), (-20.0, 30.0), 15.0 + 15.0 * PI),
            ((-30.0, 15.0 - 1e-12), (-30.0, 0.0), 35.0 + 30.0 * PI),
            ((-15.0 + 1e-12, 15.0), (0.0, 15.0), 10.0 + 7.5 * PI),
            ((-35.0 - 1e-12, 15.0), (-50.0, 15.0), 30.0 + 22.5 * PI),
        ] {
            let found = locate(position.0, position.1);
            assert!((found.distance - distance).abs() < 1e-9, "{position:?}");
            assert!((found.offset - 15.0).abs() < 1e-9, "{position:?}");
            let target = Track::Oval.target(position.0, position.1, 0.0);
            assert_near(target, nearest, &format!("{position:?}"));
        }
    }

    /// Drives a new lap through positions joined by straight steps.
    fn lap(positions: &[(f64, f64)]) -> Vec<Option<Passed>> {
        let mut lap = Lap::new();
        positions.iter().map(|&(x, y)| lap.advance(x, y)).collect()
    }

    /// What the positions passed, without the steps that passed nothing.
    fn passed(positions: &[(f64, f64)]) -> Vec<Passed> {
        lap(positions).into_iter().flatten().collect()
    }

    // Steps across each gate in the driving direction, or backwards when reversed.
    const FIRST: [(f64, f64); 2] = [(0.0, 14.9), (0.0, 15.1)];
    const SECOND: [(f64, f64); 2] = [(-24.9, 30.0), (-25.1, 30.0)];
    const THIRD: [(f64, f64); 2] = [(-50.0, 15.1), (-50.0, 14.9)];
    const LAST: [(f64, f64); 2] = [(-25.1, 0.0), (-24.9, 0.0)];

    fn reversed([from, to]: [(f64, f64); 2]) -> [(f64, f64); 2] {
        [to, from]
    }

    #[test]
    fn a_lap_needs_every_gate_in_order() {
        let in_order = [FIRST, SECOND, THIRD, LAST].concat();
        let all = [Checkpoint, Checkpoint, Checkpoint, Finish];
        assert_eq!(passed(&in_order), all);
        // Nothing counts after the finish.
        assert_eq!(passed(&[&in_order[..], &in_order[..]].concat()), all);

        for (positions, count) in [
            (vec![LAST], 0),
            (vec![SECOND, THIRD, LAST], 0),
            (vec![THIRD, SECOND, FIRST, LAST], 1),
            (vec![FIRST, LAST], 1),
            (vec![FIRST, THIRD, LAST], 1),
            (vec![FIRST, FIRST, FIRST, LAST], 1),
            (vec![FIRST, reversed(FIRST), FIRST, LAST], 1),
            (vec![FIRST, SECOND, LAST], 2),
            (vec![FIRST, SECOND, FIRST, SECOND, LAST], 2),
            (vec![FIRST, SECOND, THIRD], 3),
        ] {
            let expected = vec![Checkpoint; count];
            assert_eq!(passed(&positions.concat()), expected, "{positions:?}");
        }
        // Around the finish between the straights, and then backwards through it.
        let around = [(-24.9, 14.9)];
        let steps = [&in_order[..6], &around[..], &reversed(LAST)[..]].concat();
        assert_eq!(passed(&steps), [Checkpoint; 3]);
        // Backwards around the whole course.
        let backwards = [LAST, THIRD, SECOND, FIRST, LAST].map(reversed).concat();
        assert_eq!(passed(&backwards), []);
    }

    #[test]
    fn a_finish_that_was_missed_counts_on_the_next_crossing() {
        let to_third = [FIRST, SECOND, THIRD].concat();
        // Past the finish line, but beside the road.
        let beside = [(-25.1, -2.1), (-24.9, -2.1)];
        let steps = [&to_third[..], &beside[..], &LAST[..]].concat();
        assert_eq!(
            lap(&steps)[6..],
            [None, None, None, Some(Finish)],
            "{steps:?}"
        );
        let steps = [&to_third[..], &beside[..], &FIRST[..], &SECOND[..]].concat();
        assert_eq!(passed(&steps), [Checkpoint; 3]);
    }

    #[test]
    fn the_start_is_not_a_crossing() {
        // The first position again, forward from it, and back and forth across it.
        assert_eq!(lap(&[(-25.0, 0.0), (-24.989, 0.0)]), [None, None]);
        assert_eq!(
            lap(&[(-25.0, -0.0), (-25.011, 0.0), (-25.0, 0.0)]),
            [None; 3]
        );
    }

    #[test]
    fn a_gate_is_passed_on_the_line_between_the_road_edges() {
        // Every gate with the ones before it already passed: its center, the way
        // through it and what it gives.
        for (index, center, forward, gives) in [
            (0, (0.0, 15.0), (0.0, 1.0), Checkpoint),
            (1, (-25.0, 30.0), (-1.0, 0.0), Checkpoint),
            (2, (-50.0, 15.0), (0.0, -1.0), Checkpoint),
            (3, (-25.0, 0.0), (1.0, 0.0), Finish),
        ] {
            let step = |from: (f64, f64), to: (f64, f64)| {
                let at = |(ahead, left): (f64, f64)| {
                    (
                        center.0 + ahead * forward.0 - left * forward.1,
                        center.1 + ahead * forward.1 + left * forward.0,
                    )
                };
                let mut lap = Lap {
                    position: at(from),
                    passed: index,
                };
                let (x, y) = at(to);
                lap.advance(x, y)
            };
            // Metres ahead of the gate and to the left of its center.
            for (from, to, counts) in [
                ((-0.01, 0.0), (0.001, 0.0), true),
                ((-0.01, 0.0), (0.0, 0.0), true),
                ((-0.01, 0.0), (-0.001, 0.0), false),
                ((0.0, 0.0), (0.01, 0.0), false),
                ((0.01, 0.0), (-0.01, 0.0), false),
                ((0.01, 0.0), (0.0, 0.0), false),
                ((-0.01, 1.999), (0.01, 1.999), true),
                ((-0.01, -1.999), (0.01, -1.999), true),
                ((-0.01, 2.0), (0.01, 2.0), true),
                ((-0.01, 2.001), (0.01, 2.001), false),
                ((-0.01, -2.001), (0.01, -2.001), false),
                ((-0.01, 30.0), (0.01, 30.0), false),
                ((-0.01, -30.0), (0.01, -30.0), false),
                // At an angle, the place on the line decides.
                ((-0.01, 2.01), (0.01, 1.97), true),
                ((-0.01, 1.98), (0.01, 2.04), false),
            ] {
                let expected = counts.then_some(gives);
                assert_eq!(step(from, to), expected, "{index}: {from:?} to {to:?}");
            }
        }
    }
}
