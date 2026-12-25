//! Geometry of the built-in tracks. All lengths are in metres and angles in radians.
//!
//! The open tracks are a straight, one or two tangent arcs and a second straight. On
//! each the first arc starts at the origin, where the road points along +x. The
//! closed ones are in [`oval`] and [`chicane`], and [`lap`] has what they share.
//!
//! On the open tracks only left turns that start at the origin are worked out here.
//! The right corner is a mirrored left one. The S-bend is its own first half, up to
//! the point where the arcs meet, followed by the same half turned by 180 degrees.

use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_4, SQRT_2};
use std::fmt;

mod chicane;
mod exact;
mod lap;
mod oval;

use lap::Lap;

const LEFT_CORNER_RADIUS: f64 = 15.0;
const RIGHT_CORNER_RADIUS: f64 = 13.0;
const S_BEND_RADIUS: f64 = 15.0;
/// Length of each of the two arcs of the S-bend.
const S_BEND_ARC_LENGTH: f64 = S_BEND_RADIUS * FRAC_PI_4;
/// Where the second arc of the S-bend ends, straight above its center.
const S_BEND_END: (f64, f64) = (
    2.0 * S_BEND_RADIUS * FRAC_1_SQRT_2,
    2.0 * S_BEND_RADIUS * (1.0 - FRAC_1_SQRT_2),
);
/// Height of the center of the second arc of the S-bend.
const S_BEND_SECOND_CENTER_Y: f64 = S_BEND_RADIUS - S_BEND_END.0;
const APPROACH_LENGTH: f64 = 25.0;
const EXIT_LENGTH: f64 = 35.0;

const ROAD_HALF_WIDTH: f64 = 2.0;
const DISK_RADIUS: f64 = 0.9;
/// Clearance to the road edge while the disk is on the centerline.
const CENTERED_CLEARANCE: f64 = ROAD_HALF_WIDTH - DISK_RADIUS;

/// Where every run starts: on the centerline, at the beginning of an open track's
/// approach or on the start line of a circuit.
pub const START: Pose = Pose {
    x: -APPROACH_LENGTH,
    y: 0.0,
    heading: 0.0,
};

/// Position and direction of the vehicle.
///
/// Every run starts at `(-25, 0)` with a heading of 0. On the open tracks the first
/// turn then starts at the origin.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    /// Metres along the direction of the first straight.
    pub x: f64,
    /// Metres to the left of the first straight.
    pub y: f64,
    /// Radians counterclockwise from +x.
    pub heading: f64,
}

/// One of the built-in tracks.
///
/// The first three are open courses: a 25 m straight, the turns and a 35 m straight,
/// each tangent to the next. A drive finishes at the end of the second straight.
/// [`Oval`](Self::Oval) and [`Chicane`](Self::Chicane) are closed circuits, and a drive
/// finishes after one lap. The road is 4 m wide, and the vehicle, the speed of 11 m/s at
/// the start and all other rules are the same on every track.
///
/// [`simulate`](Self::simulate), [`compare`](Self::compare) and
/// [`record`](Self::record) drive on the chosen track. The free functions with the
/// same names drive on [`LeftCorner`](Self::LeftCorner). All of these keep the speed
/// constant. [`drive`](Self::drive), [`record_drive`](Self::record_drive) and
/// [`compare_drives`](Self::compare_drives) let the controller change it.
///
/// ```
/// use unitlap::{PurePursuit, Track};
///
/// for &track in Track::ALL {
///     let run = track.simulate(&mut PurePursuit::new(4.0)?, 100)?;
///     println!("{track}: {} at {:.3} s", run.outcome, run.seconds);
/// }
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Track {
    /// A 90° left turn with a 15 m centerline radius. The reference track.
    LeftCorner,
    /// A 90° right turn with a 13 m centerline radius.
    RightCorner,
    /// A 45° left turn and then a 45° right turn, both with a 15 m centerline
    /// radius. The two straights are parallel.
    SBend,
    /// A closed circuit, driven counterclockwise: two 20 m straights joined by two
    /// 180° left turns with a 15 m centerline radius. A lap is 40 + 30π m along the
    /// centerline, about 134 m.
    ///
    /// The start is at `(-25, 0)`, halfway along the lower straight and heading
    /// along +x. A lap has to pass three checkpoints in this order and then the
    /// start line again:
    ///
    /// | Gate | Center | Direction |
    /// | --- | --- | --- |
    /// | 1, halfway around the first turn | `(0, 15)` | +y |
    /// | 2, halfway along the upper straight | `(-25, 30)` | -x |
    /// | 3, halfway around the second turn | `(-50, 15)` | -y |
    /// | Finish, the start line | `(-25, 0)` | +x |
    ///
    /// Each gate runs across the road from edge to edge. It counts when the center of
    /// the disk crosses it in the driving direction and all gates before it have
    /// counted. Leaving the start is not a crossing. A gate counts at the first
    /// check, one every millisecond, that finds the disk on the line or past it. If
    /// the disk is off the road at that same check, the drive ends as an exit and the
    /// gate does not count.
    ///
    /// [`Run::seconds`](crate::Run::seconds) of a finished drive is the lap time, and
    /// [`Recording::checkpoint_times_ms`](crate::Recording::checkpoint_times_ms) has
    /// the times at the three checkpoints.
    Oval,
    /// A closed circuit with a hairpin that tightens and a chicane, driven
    /// counterclockwise. A lap is 27 + 30π + 30 atan(3/4) m along the centerline,
    /// about 141 m. These are its sections in driving order:
    ///
    /// | Section | Centerline | Ends at |
    /// | --- | --- | --- |
    /// | Straight | 10 m | `(-15, 0)` |
    /// | Hairpin, first half | 90° left, 20 m radius | `(5, 20)` |
    /// | Hairpin, second half | 90° left, 13 m radius | `(-8, 33)` |
    /// | Straight | 4 m | `(-12, 33)` |
    /// | Chicane, first arc | atan(3/4), about 37°, left, 15 m radius | `(-21, 30)` |
    /// | Chicane, second arc | the same angle right, 15 m radius | `(-30, 27)` |
    /// | Straight | 4 m | `(-34, 27)` |
    /// | Last turn | 180° left, 13.5 m radius | `(-34, 0)` |
    /// | Straight | 9 m | `(-25, 0)` |
    ///
    /// The start is at `(-25, 0)`, heading along +x. The gates count by the same rules
    /// as those of the [`Oval`](Self::Oval), but they do not divide the lap evenly:
    ///
    /// | Gate | Center | Direction |
    /// | --- | --- | --- |
    /// | 1, where the hairpin tightens | `(5, 20)` | +y |
    /// | 2, between the arcs of the chicane | `(-21, 30)` | `(-0.8, -0.6)` |
    /// | 3, halfway around the last turn | `(-47.5, 13.5)` | -y |
    /// | Finish, the start line | `(-25, 0)` | +x |
    Chicane,
}

impl fmt::Display for Track {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::LeftCorner => "left corner",
            Self::RightCorner => "right corner",
            Self::SBend => "S-bend",
            Self::Oval => "oval",
            Self::Chicane => "chicane",
        })
    }
}

impl Track {
    /// Every built-in track, the reference track first.
    pub const ALL: &'static [Self] = &[
        Self::LeftCorner,
        Self::RightCorner,
        Self::SBend,
        Self::Oval,
        Self::Chicane,
    ];

    /// Distance from the disk to the road edge. Negative once the disk has crossed
    /// it.
    pub(crate) fn clearance(self, x: f64, y: f64) -> f64 {
        let offset = match self {
            Self::Chicane => chicane::offset(x, y),
            _ => self.locate(x, y).offset,
        };
        CENTERED_CLEARANCE - offset
    }

    /// The centerline point `lookahead` metres past the one nearest to a position.
    pub(crate) fn target(self, x: f64, y: f64, lookahead: f64) -> (f64, f64) {
        // The projection onto the chicane needs a finite position.
        if self == Self::Chicane && !(x.is_finite() && y.is_finite()) {
            return (f64::NAN, f64::NAN);
        }
        let lookahead = match self {
            Self::Oval => lap::without_whole_laps(lookahead, oval::LAP),
            Self::Chicane => lap::without_whole_laps(lookahead, chicane::LAP),
            Self::LeftCorner | Self::RightCorner | Self::SBend => lookahead,
        };
        self.centerline(self.locate(x, y).distance + lookahead)
    }

    fn centerline(self, distance: f64) -> (f64, f64) {
        match self {
            Self::LeftCorner => corner_centerline(LEFT_CORNER_RADIUS, distance),
            Self::RightCorner => {
                let (x, y) = corner_centerline(RIGHT_CORNER_RADIUS, distance);
                (x, -y)
            }
            Self::SBend if distance > S_BEND_ARC_LENGTH => {
                let from_end = 2.0 * S_BEND_ARC_LENGTH - distance;
                let (x, y) = turn_centerline(S_BEND_RADIUS, from_end);
                (S_BEND_END.0 - x, S_BEND_END.1 - y)
            }
            Self::SBend => turn_centerline(S_BEND_RADIUS, distance),
            Self::Oval => oval::centerline(distance),
            Self::Chicane => chicane::centerline(distance),
        }
    }

    /// Projects a position onto the nearest centerline point, or the one that comes
    /// first along the course if several are equally near.
    fn locate(self, x: f64, y: f64) -> RoadPosition {
        match self {
            Self::LeftCorner => locate_on_corner(LEFT_CORNER_RADIUS, x, y),
            Self::RightCorner => locate_on_corner(RIGHT_CORNER_RADIUS, x, -y),
            Self::SBend => locate_on_s_bend(x, y),
            Self::Oval => oval::locate(x, y),
            Self::Chicane => chicane::locate(x, y),
        }
    }
}

/// Something that counts towards the end of the course.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Passed {
    /// The next checkpoint of a circuit.
    Checkpoint,
    /// The end of the course.
    Finish,
}

/// Follows one drive to the end of its course.
pub struct Progress {
    track: Track,
    /// Has no gates on the open tracks.
    lap: Lap,
}

impl Progress {
    /// A drive that is still at the start.
    pub fn new(track: Track) -> Self {
        let gates: &[_] = match track {
            Track::LeftCorner | Track::RightCorner | Track::SBend => &[],
            Track::Oval => &oval::GATES,
            Track::Chicane => &chicane::GATES,
        };
        Self {
            track,
            lap: Lap::new(gates),
        }
    }

    /// Takes the next position of the center of the disk and tells what it passed.
    pub fn advance(&mut self, x: f64, y: f64) -> Option<Passed> {
        // An open track ends with its second straight.
        let is_finished = match self.track {
            Track::LeftCorner => y >= LEFT_CORNER_RADIUS + EXIT_LENGTH,
            Track::RightCorner => -y >= RIGHT_CORNER_RADIUS + EXIT_LENGTH,
            Track::SBend => x >= S_BEND_END.0 + EXIT_LENGTH,
            Track::Oval | Track::Chicane => return self.lap.advance(x, y),
        };
        is_finished.then_some(Passed::Finish)
    }
}

/// A position relative to the centerline.
struct RoadPosition {
    /// Distance along the centerline from the start of the first turn, or from the
    /// start of the drive on a circuit.
    distance: f64,
    /// Unsigned distance to the side of the centerline.
    offset: f64,
}

/// A point on the first straight or on a left turn that follows it.
fn turn_centerline(radius: f64, distance: f64) -> (f64, f64) {
    if distance < 0.0 {
        (distance, 0.0)
    } else {
        let angle = distance / radius;
        (radius * angle.sin(), radius * (1.0 - angle.cos()))
    }
}

/// A point on a course with one 90 degree left turn.
fn corner_centerline(radius: f64, distance: f64) -> (f64, f64) {
    let turn_length = radius * FRAC_PI_2;
    if distance > turn_length {
        (radius, radius + distance - turn_length)
    } else {
        turn_centerline(radius, distance)
    }
}

/// Projects a position onto a course with one 90 degree left turn.
fn locate_on_corner(radius: f64, x: f64, y: f64) -> RoadPosition {
    // Behind the turn and above its center both straights are candidates: the
    // first is y away and the second radius - x.
    if x < 0.0 && y <= radius - x {
        RoadPosition {
            distance: x,
            offset: y.abs(),
        }
    } else if y > radius {
        RoadPosition {
            distance: radius * FRAC_PI_2 + y - radius,
            offset: (x - radius).abs(),
        }
    } else {
        locate_on_circle(radius, x, radius - y)
    }
}

/// Projects a position onto the S-bend.
///
/// The section is chosen by where the position lies and not by comparing rounded
/// distances. Near the center of an arc all its points are almost equally far, so a
/// comparison could pick one that is metres away from the nearest.
fn locate_on_s_bend(x: f64, y: f64) -> RoadPosition {
    let first_arc = || locate_on_circle(S_BEND_RADIUS, x, S_BEND_RADIUS - y);
    let second_arc = || {
        let from_end =
            locate_on_circle(S_BEND_RADIUS, S_BEND_END.0 - x, y - S_BEND_SECOND_CENTER_Y);
        RoadPosition {
            distance: 2.0 * S_BEND_ARC_LENGTH - from_end.distance,
            offset: from_end.offset,
        }
    };

    if x < 0.0 {
        if y - S_BEND_RADIUS <= s_bend_tie(-x) {
            RoadPosition {
                distance: x,
                offset: y.abs(),
            }
        } else {
            second_arc()
        }
    } else if x > S_BEND_END.0 {
        // The same turned by 180 degrees, but here the arc comes first in a tie.
        if S_BEND_SECOND_CENTER_Y - y < s_bend_tie(x - S_BEND_END.0) {
            RoadPosition {
                distance: 2.0 * S_BEND_ARC_LENGTH + (x - S_BEND_END.0),
                offset: (y - S_BEND_END.1).abs(),
            }
        } else {
            first_arc()
        }
    } else if x <= S_BEND_RADIUS - y && y <= S_BEND_RADIUS - x {
        // The line x + y = S_BEND_RADIUS crosses the road where the arcs meet and
        // goes through both centers. On each side of it one arc is the nearest.
        // Both conditions say the same, but the first is free of rounding near the
        // center of the first arc and the second near that of the second arc.
        first_arc()
    } else {
        second_arc()
    }
}

/// How far above the center of the first arc of the S-bend a position is as near to
/// the first straight as to the second arc, `behind` metres before the arc.
///
/// With `c` for the arc's radius, `b` for `behind` and `h` for this height, the
/// straight is `c + h` away and the second arc's center is `√2 c + b` to the side of
/// the position and `√2 c + h` below it. Solving
/// `(c + h + c)² = (√2 c + b)² + (√2 c + h)²` for `h` gives a parabola.
fn s_bend_tie(behind: f64) -> f64 {
    (1.0 + SQRT_2) * behind * (1.0 + SQRT_2 * behind / (4.0 * S_BEND_RADIUS))
}

/// Projects a position onto the full circle of a left turn, from how far it is past
/// the start of the turn and below its center.
fn locate_on_circle(radius: f64, x: f64, below_center: f64) -> RoadPosition {
    RoadPosition {
        distance: radius * x.atan2(below_center),
        offset: (x.hypot(below_center) - radius).abs(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use Track::{Chicane, LeftCorner, Oval, RightCorner, SBend};

    /// The tracks with two straights that go on without end. The circuits have their
    /// own tests.
    const OPEN: [Track; 3] = [LeftCorner, RightCorner, SBend];

    fn assert_close(actual: f64, expected: f64) {
        assert!(
            (actual - expected).abs() < 1e-9,
            "{actual} is not {expected}"
        );
    }

    fn assert_near(actual: (f64, f64), expected: (f64, f64), case: &str) {
        let distance = (actual.0 - expected.0).hypot(actual.1 - expected.1);
        assert!(distance < 1e-9, "{case}: {actual:?} is not {expected:?}");
    }

    /// Length in metres and curvature in 1/m of every section between the straights.
    fn arcs(track: Track) -> &'static [(f64, f64)] {
        match track {
            LeftCorner => &[(15.0 * FRAC_PI_2, 1.0 / 15.0)],
            RightCorner => &[(13.0 * FRAC_PI_2, -1.0 / 13.0)],
            SBend => &[
                (15.0 * FRAC_PI_4, 1.0 / 15.0),
                (15.0 * FRAC_PI_4, -1.0 / 15.0),
            ],
            Oval | Chicane => unreachable!("the {track} is not an open track"),
        }
    }

    fn turns_length(track: Track) -> f64 {
        arcs(track).iter().map(|(length, _)| length).sum()
    }

    /// Follows the sections one after the other, which shares nothing with the
    /// geometry under test.
    fn walk(track: Track, distance: f64) -> Pose {
        let mut pose = Pose {
            x: distance.min(0.0),
            y: 0.0,
            heading: 0.0,
        };
        let mut left = distance.max(0.0);
        for &(length, curvature) in arcs(track) {
            let next = pose.heading + left.min(length) * curvature;
            pose.x += (next.sin() - pose.heading.sin()) / curvature;
            pose.y -= (next.cos() - pose.heading.cos()) / curvature;
            pose.heading = next;
            left = (left - length).max(0.0);
        }
        pose.x += left * pose.heading.cos();
        pose.y += left * pose.heading.sin();
        pose
    }

    #[test]
    fn the_centerline_follows_its_sections() {
        for track in OPEN {
            let turns = turns_length(track);
            // Every quarter metre, and both sides of every place where sections meet.
            let mut distances: Vec<f64> = (-160..=400).map(|i| f64::from(i) / 4.0).collect();
            for join in [0.0, arcs(track)[0].0, turns] {
                distances.extend([join - 1e-6, join, join + 1e-6]);
            }
            for distance in distances {
                let case = format!("{track} at {distance} m");
                let expected = walk(track, distance);
                let (x, y) = track.centerline(distance);
                assert_near((x, y), (expected.x, expected.y), &case);

                // The direction, from two points a millimetre apart.
                let (from_x, from_y) = track.centerline(distance - 5e-4);
                let (to_x, to_y) = track.centerline(distance + 5e-4);
                let heading = (to_y - from_y).atan2(to_x - from_x);
                assert!((heading - expected.heading).abs() < 1e-4, "{case}");
            }
        }
    }

    #[test]
    fn positions_beside_the_road_locate_to_their_section() {
        for track in OPEN {
            let turns = turns_length(track);
            let middle = arcs(track)[0].0;
            for distance in [
                -25.0,
                -1e-6,
                0.0,
                1e-6,
                5.0,
                middle - 1e-3,
                middle - 1e-6,
                middle,
                middle + 1e-6,
                middle + 1e-3,
                turns - 1e-6,
                turns,
                turns + 1e-6,
                turns + 35.0,
            ] {
                let pose = walk(track, distance);
                // To the left and to the right, across the disk's limit of 1.1 m.
                for side in [-5.0, -2.0, -1.1001, -1.0999, 0.0, 1.0999, 1.1001, 2.0, 5.0] {
                    let case = format!("{track} at {distance} m, {side} m to the left");
                    let x = pose.x - side * pose.heading.sin();
                    let y = pose.y + side * pose.heading.cos();
                    let position = track.locate(x, y);
                    assert!((position.distance - distance).abs() < 1e-9, "{case}");
                    assert!((position.offset - side.abs()).abs() < 1e-9, "{case}");
                    let clearance = track.clearance(x, y);
                    assert!((clearance - (1.1 - side.abs())).abs() < 1e-9, "{case}");
                    assert_eq!(clearance < 0.0, side.abs() > 1.1, "{case}");
                }
            }
        }
    }

    #[test]
    fn offset_is_measured_on_every_section() {
        assert_close(LeftCorner.locate(-10.0, -1.5).offset, 1.5);
        assert_close(LeftCorner.locate(0.0, 0.5).offset, 0.5);
        assert_close(LeftCorner.locate(16.5, 20.0).offset, 1.5);
    }

    #[test]
    fn the_nearer_straight_wins_where_both_are_candidates() {
        for (x, y, nearest) in [
            (-1.0, 50.0, (15.0, 50.0)),
            (-0.1, 16.0, (15.0, 16.0)),
            (-1.0, 16.001, (15.0, 16.001)),
            (-1.0, 15.999, (-1.0, 0.0)),
            (-20.0, 16.0, (-20.0, 0.0)),
            // Both are 16 m away, and the first straight comes first.
            (-1.0, 16.0, (-1.0, 0.0)),
        ] {
            assert_near(LeftCorner.target(x, y, 0.0), nearest, "left");
        }
        for (x, y, nearest) in [
            (-1.0, -14.001, (13.0, -14.001)),
            (-1.0, -13.999, (-1.0, 0.0)),
            (-1.0, -14.0, (-1.0, 0.0)),
        ] {
            assert_near(RightCorner.target(x, y, 0.0), nearest, "right");
        }
    }

    /// Every point of an arc is equally far from its center, so the start of the arc
    /// counts there.
    #[test]
    fn the_start_of_an_arc_wins_at_its_center() {
        for (track, y) in [(LeftCorner, 15.0), (RightCorner, -13.0), (SBend, 15.0)] {
            assert_close(track.locate(0.0, y).distance, 0.0);
            assert_close(track.locate(0.0, y).offset, y.abs());
        }
        let second_center = (S_BEND_END.0, S_BEND_END.1 - 15.0);
        let position = SBend.locate(second_center.0, second_center.1);
        assert_close(position.distance, 15.0 * FRAC_PI_4);
        assert_close(position.offset, 15.0);
    }

    /// Around the center of an arc the nearest point depends on the direction only,
    /// however small the distance to the center is.
    #[test]
    fn the_direction_decides_next_to_the_centers_of_the_s_bend() {
        let (arc, end) = (15.0 * FRAC_PI_4, 30.0 * FRAC_PI_4);
        let at_30_degrees = 3.0_f64.sqrt();
        // The tie between a straight and the other arc leaves the center with a
        // slope of 1 + √2, about 2.414.
        for (dx, dy, near_first, near_second) in [
            (0.0, -1.0, 0.0, arc),
            (1.0, -at_30_degrees, 15.0 * FRAC_PI_2 / 3.0, end),
            (1.0, -1.01, 15.0 * (1.0_f64 / 1.01).atan(), end),
            (1.0, -0.99, arc, end),
            (1.0, 0.0, arc, end),
            (1.0, 1.0, arc, end),
            (0.0, 1.0, arc, end),
            (-1.0, 2.5, arc, end - 15.0 * 0.4_f64.atan()),
            (-1.0, 2.3, 0.0, end - 15.0 * (1.0_f64 / 2.3).atan()),
            (-1.0, 1.01, 0.0, end - 15.0 * (1.0_f64 / 1.01).atan()),
            (-1.0, 0.99, 0.0, arc),
            (-1.0, 0.0, 0.0, arc),
            (-1.0, -1.0, 0.0, arc),
            (1.0, -2.3, 15.0 * (1.0_f64 / 2.3).atan(), end),
            (1.0, -2.5, 15.0 * 0.4_f64.atan(), arc),
        ] {
            for scale in [1e-12, 1e-9, 1e-6, 1e-3] {
                for ((x, y), expected) in [
                    ((0.0, 15.0), near_first),
                    ((S_BEND_END.0, 15.0 - S_BEND_END.0), near_second),
                ] {
                    let position = SBend.locate(x + scale * dx, y + scale * dy);
                    let case = format!("({x}, {y}) + {scale} * ({dx}, {dy})");
                    let distance = position.distance;
                    // The coordinates are rounded, which matters at the smallest scale.
                    assert!((distance - expected).abs() < 0.05, "{case}: {distance}");
                    assert!((position.offset - 15.0).abs() < 0.01, "{case}");
                }
            }
        }
    }

    #[test]
    fn no_centerline_point_is_nearer_than_the_projection() {
        for track in OPEN {
            let centerline: Vec<_> = (-480..=960)
                .map(|i| f64::from(i) / 8.0)
                .map(|distance| (distance, walk(track, distance)))
                .collect();
            for x in (-60..=80).step_by(4).map(f64::from) {
                for y in (-80..=80).step_by(4).map(f64::from) {
                    let position = track.locate(x, y);
                    let nearest = walk(track, position.distance);
                    assert_near(track.target(x, y, 0.0), (nearest.x, nearest.y), "zero");
                    assert_close((nearest.x - x).hypot(nearest.y - y), position.offset);
                    for (distance, point) in &centerline {
                        let other = (point.x - x).hypot(point.y - y);
                        let case = format!("{track}: ({x}, {y}) at {distance} m");
                        assert!(other >= position.offset - 1e-9, "{case}");
                        // Of equally near points the first one counts.
                        assert!(
                            other > position.offset + 1e-9 || *distance >= position.distance - 1e-4,
                            "{case}"
                        );
                    }
                }
            }
        }
    }

    fn is_finished(track: Track, x: f64, y: f64) -> bool {
        Progress::new(track).advance(x, y) == Some(Passed::Finish)
    }

    #[test]
    fn every_open_track_is_covered() {
        let all: Vec<_> = OPEN.into_iter().chain([Oval, Chicane]).collect();
        assert_eq!(Track::ALL, all);
    }

    #[test]
    fn every_open_course_starts_and_ends_on_the_centerline() {
        assert_eq!((START.x, START.y, START.heading), (-25.0, 0.0, 0.0));
        // Each arc of the S-bend covers 15 m times the sine of 45 degrees along x
        // and 15 m less that along y.
        let half = 15.0 * 0.5_f64.sqrt();
        for (track, end, forward) in [
            (LeftCorner, (15.0, 50.0), (0.0, 1.0)),
            (RightCorner, (13.0, -48.0), (0.0, -1.0)),
            (SBend, (2.0 * half + 35.0, 30.0 - 2.0 * half), (1.0, 0.0)),
        ] {
            let length = turns_length(track) + 35.0;
            assert_near(track.centerline(length), end, "end");
            assert_close(track.clearance(START.x, START.y), 1.1);
            assert_close(track.clearance(end.0, end.1), 1.1);
            assert!(!is_finished(track, START.x, START.y));
            // The finish line runs across the road, at a right angle to it.
            for side in [-1.0, 0.0, 1.0] {
                for (ahead, finished) in [(-1e-6, false), (1e-6, true)] {
                    let x = end.0 + ahead * forward.0 - side * forward.1;
                    let y = end.1 + ahead * forward.1 + side * forward.0;
                    assert_eq!(is_finished(track, x, y), finished, "{track}: ({x}, {y})");
                }
            }
        }
    }

    #[test]
    fn clearance_is_negative_past_the_road_edge() {
        assert_close(LeftCorner.clearance(-10.0, 1.6), -0.5);
        assert_close(LeftCorner.clearance(16.6, 20.0), -0.5);
        assert_close(RightCorner.clearance(-10.0, 1.6), -0.5);
        assert_close(RightCorner.clearance(14.6, -20.0), -0.5);
        let exit = 30.0 - 30.0 * 0.5_f64.sqrt();
        assert_close(SBend.clearance(-10.0, -1.6), -0.5);
        assert_close(SBend.clearance(40.0, exit + 1.6), -0.5);
    }

    #[test]
    fn targets_lie_ahead_of_the_nearest_centerline_point() {
        assert_near(LeftCorner.target(-10.0, 1.0, 4.0), (-6.0, 0.0), "straight");
        for (track, end) in [
            (LeftCorner, (15.0, 17.0)),
            (RightCorner, (13.0, -15.0)),
            (SBend, (S_BEND_END.0 + 2.0, S_BEND_END.1)),
        ] {
            let across = 1.0 + turns_length(track) + 2.0;
            assert_near(track.target(-1.0, 0.0, across), end, "across the turns");
            assert_near(track.target(end.0, end.1, -across), (-1.0, 0.0), "back");
        }
    }
}
