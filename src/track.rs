//! Geometry of the built-in tracks: a straight, one or two tangent arcs and a
//! second straight.
//!
//! On every track the first arc starts at the origin, where the road points along
//! +x. All lengths are in metres and angles in radians.
//!
//! Only left turns that start at the origin are worked out here. The right corner
//! is a mirrored left one. The S-bend is its own first half, up to the point where
//! the arcs meet, followed by the same half turned by 180 degrees.

use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_4};
use std::fmt;

const LEFT_CORNER_RADIUS: f64 = 15.0;
const RIGHT_CORNER_RADIUS: f64 = 13.0;
const S_BEND_RADIUS: f64 = 15.0;
/// Length of each of the two arcs of the S-bend.
const S_BEND_ARC_LENGTH: f64 = S_BEND_RADIUS * FRAC_PI_4;
/// Where the arcs of the S-bend meet, 45 degrees around the first one.
const S_BEND_MIDDLE: (f64, f64) = (
    S_BEND_RADIUS * FRAC_1_SQRT_2,
    S_BEND_RADIUS * (1.0 - FRAC_1_SQRT_2),
);
/// Where the second arc of the S-bend ends.
const S_BEND_END: (f64, f64) = (2.0 * S_BEND_MIDDLE.0, 2.0 * S_BEND_MIDDLE.1);
const APPROACH_LENGTH: f64 = 25.0;
const EXIT_LENGTH: f64 = 35.0;

const ROAD_HALF_WIDTH: f64 = 2.0;
const DISK_RADIUS: f64 = 0.9;
/// Clearance to the road edge while the disk is on the centerline.
const CENTERED_CLEARANCE: f64 = ROAD_HALF_WIDTH - DISK_RADIUS;

/// Where every run starts: on the centerline, at the beginning of the approach.
pub const START: Pose = Pose {
    x: -APPROACH_LENGTH,
    y: 0.0,
    heading: 0.0,
};

/// Position and direction of the vehicle.
///
/// On every [`Track`] the first turn starts at the origin, where the road points
/// along +x.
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
/// Every track is an open course on a road 4 m wide: a 25 m straight, the turns
/// and a 35 m straight, each tangent to the next. The vehicle, the speed of 11 m/s
/// and all other rules are the same on each.
///
/// [`simulate`](Self::simulate), [`compare`](Self::compare) and
/// [`record`](Self::record) drive on the chosen track. The free functions with the
/// same names drive on [`LeftCorner`](Self::LeftCorner).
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
}

impl fmt::Display for Track {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::LeftCorner => "left corner",
            Self::RightCorner => "right corner",
            Self::SBend => "S-bend",
        })
    }
}

impl Track {
    /// Every built-in track, the reference track first.
    pub const ALL: &'static [Self] = &[Self::LeftCorner, Self::RightCorner, Self::SBend];

    /// Distance from the disk to the road edge. Negative once the disk has crossed
    /// it.
    pub(crate) fn clearance(self, x: f64, y: f64) -> f64 {
        CENTERED_CLEARANCE - self.locate(x, y).offset
    }

    /// Whether the center of the disk has reached the end of the second straight.
    pub(crate) fn is_finished(self, x: f64, y: f64) -> bool {
        match self {
            Self::LeftCorner => y >= LEFT_CORNER_RADIUS + EXIT_LENGTH,
            Self::RightCorner => -y >= RIGHT_CORNER_RADIUS + EXIT_LENGTH,
            Self::SBend => x >= S_BEND_END.0 + EXIT_LENGTH,
        }
    }

    /// The centerline point `lookahead` metres past the one nearest to a position.
    pub(crate) fn target(self, x: f64, y: f64, lookahead: f64) -> (f64, f64) {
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
        }
    }

    /// Projects a position onto the nearest centerline point, or the one that comes
    /// first along the course if several are equally near.
    fn locate(self, x: f64, y: f64) -> RoadPosition {
        match self {
            Self::LeftCorner => locate_on_corner(LEFT_CORNER_RADIUS, x, y),
            Self::RightCorner => locate_on_corner(RIGHT_CORNER_RADIUS, x, -y),
            Self::SBend => {
                let first = locate_on_s_bend_half(x, y);
                let second = locate_on_s_bend_half(S_BEND_END.0 - x, S_BEND_END.1 - y);
                // Rounding must not decide a tie in favor of the second half.
                if second.offset < first.offset - 1e-12 {
                    RoadPosition {
                        distance: 2.0 * S_BEND_ARC_LENGTH - second.distance,
                        offset: second.offset,
                    }
                } else {
                    first
                }
            }
        }
    }
}

/// A position relative to the centerline.
struct RoadPosition {
    /// Distance along the centerline from the start of the first turn.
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
        locate_on_circle(radius, x, y)
    }
}

/// Projects a position onto the first straight and the first arc of the S-bend.
///
/// Behind the arc it considers the straight only. Where the end of the arc is
/// nearer than that, the second half finds it, because it begins there.
fn locate_on_s_bend_half(x: f64, y: f64) -> RoadPosition {
    if x < 0.0 {
        return RoadPosition {
            distance: x,
            offset: y.abs(),
        };
    }
    let position = locate_on_circle(S_BEND_RADIUS, x, y);
    if position.distance <= S_BEND_ARC_LENGTH {
        position
    } else {
        RoadPosition {
            distance: S_BEND_ARC_LENGTH,
            offset: (x - S_BEND_MIDDLE.0).hypot(y - S_BEND_MIDDLE.1),
        }
    }
}

/// Projects a position onto the full circle of a left turn.
fn locate_on_circle(radius: f64, x: f64, y: f64) -> RoadPosition {
    let below_center = radius - y;
    RoadPosition {
        distance: radius * x.atan2(below_center),
        offset: (x.hypot(below_center) - radius).abs(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use Track::{LeftCorner, RightCorner, SBend};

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
        for &track in Track::ALL {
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
        for &track in Track::ALL {
            let turns = turns_length(track);
            let middle = arcs(track)[0].0;
            for distance in [
                -25.0,
                -1e-6,
                0.0,
                1e-6,
                5.0,
                middle - 1e-3,
                middle,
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
                    // Next to a join, rounding may pick the join itself, which is
                    // at most a few micrometres away.
                    let position = track.locate(x, y);
                    assert!((position.distance - distance).abs() < 1e-5, "{case}");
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

    #[test]
    fn no_centerline_point_is_nearer_than_the_projection() {
        for &track in Track::ALL {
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

    #[test]
    fn every_course_starts_and_ends_on_the_centerline() {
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
            assert!(!track.is_finished(START.x, START.y));
            // The finish line runs across the road, at a right angle to it.
            for side in [-1.0, 0.0, 1.0] {
                for (ahead, finished) in [(-1e-6, false), (1e-6, true)] {
                    let x = end.0 + ahead * forward.0 - side * forward.1;
                    let y = end.1 + ahead * forward.1 + side * forward.0;
                    assert_eq!(track.is_finished(x, y), finished, "{track}: ({x}, {y})");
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
