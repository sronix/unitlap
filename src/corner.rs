//! Geometry of the one course: a straight, a tangent 90 degree left turn and a
//! second straight.
//!
//! The turn starts at the origin, where the road points along +x. All lengths
//! are in metres and angles in radians.

use std::f64::consts::FRAC_PI_2;

const TURN_RADIUS: f64 = 15.0;
const TURN_LENGTH: f64 = TURN_RADIUS * FRAC_PI_2;
const APPROACH_LENGTH: f64 = 25.0;
const EXIT_LENGTH: f64 = 35.0;

const ROAD_HALF_WIDTH: f64 = 2.0;
const DISK_RADIUS: f64 = 0.9;
/// Clearance to the road edge while the disk is on the centerline.
pub const CENTERED_CLEARANCE: f64 = ROAD_HALF_WIDTH - DISK_RADIUS;

/// Where every run starts: on the centerline, at the beginning of the approach.
pub const START: Pose = Pose {
    x: -APPROACH_LENGTH,
    y: 0.0,
    heading: 0.0,
};

/// Position and direction of the vehicle.
///
/// The turn starts at the origin, where the road points along +x, and bends to
/// the left, towards +y.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    /// Metres along the direction of the first straight.
    pub x: f64,
    /// Metres along the direction of the second straight.
    pub y: f64,
    /// Radians counterclockwise from +x.
    pub heading: f64,
}

/// Distance from the disk to the road edge. Negative once the disk has crossed
/// it.
pub fn clearance(x: f64, y: f64) -> f64 {
    CENTERED_CLEARANCE - locate(x, y).offset
}

/// Whether the center of the disk has reached the end of the second straight.
pub fn is_finished(y: f64) -> bool {
    y >= TURN_RADIUS + EXIT_LENGTH
}

/// The centerline point `lookahead` metres past the one nearest to a position.
pub fn target(x: f64, y: f64, lookahead: f64) -> (f64, f64) {
    centerline(locate(x, y).distance + lookahead)
}

/// A position relative to the centerline.
struct RoadPosition {
    /// Distance along the centerline from the start of the turn.
    distance: f64,
    /// Unsigned distance to the side of the centerline.
    offset: f64,
}

fn centerline(distance: f64) -> (f64, f64) {
    if distance < 0.0 {
        (distance, 0.0)
    } else if distance > TURN_LENGTH {
        (TURN_RADIUS, TURN_RADIUS + distance - TURN_LENGTH)
    } else {
        let angle = distance / TURN_RADIUS;
        (TURN_RADIUS * angle.sin(), TURN_RADIUS * (1.0 - angle.cos()))
    }
}

/// Projects a position onto the nearest centerline point, or the one that comes
/// first along the course if several are equally near.
fn locate(x: f64, y: f64) -> RoadPosition {
    // Behind the turn and above its center both straights are candidates: the
    // first is y away and the second TURN_RADIUS - x.
    if x < 0.0 && y <= TURN_RADIUS - x {
        RoadPosition {
            distance: x,
            offset: y.abs(),
        }
    } else if y > TURN_RADIUS {
        RoadPosition {
            distance: TURN_LENGTH + y - TURN_RADIUS,
            offset: (x - TURN_RADIUS).abs(),
        }
    } else {
        let below_center = TURN_RADIUS - y;
        RoadPosition {
            distance: TURN_RADIUS * x.atan2(below_center),
            offset: (x.hypot(below_center) - TURN_RADIUS).abs(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assert_close(actual: f64, expected: f64) {
        assert!(
            (actual - expected).abs() < 1e-9,
            "{actual} is not {expected}"
        );
    }

    #[test]
    fn centerline_points_locate_to_themselves() {
        for distance in [-25.0, -0.1, 0.0, 5.0, TURN_LENGTH, 30.0, 58.0] {
            let (x, y) = centerline(distance);
            let position = locate(x, y);
            assert_close(position.distance, distance);
            assert_close(position.offset, 0.0);
        }
    }

    #[test]
    fn offset_is_measured_on_every_section() {
        assert_close(locate(-10.0, -1.5).offset, 1.5);
        assert_close(locate(0.0, 0.5).offset, 0.5);
        assert_close(locate(16.5, 20.0).offset, 1.5);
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
            let (target_x, target_y) = target(x, y, 0.0);
            assert_close(target_x, nearest.0);
            assert_close(target_y, nearest.1);
        }
    }

    #[test]
    fn no_centerline_point_is_nearer_than_the_projection() {
        for x in (-60..=60).step_by(4).map(f64::from) {
            for y in (-60..=80).step_by(4).map(f64::from) {
                let (nearest_x, nearest_y) = target(x, y, 0.0);
                let offset = locate(x, y).offset;
                assert_close((nearest_x - x).hypot(nearest_y - y), offset);
                for distance in (-60..=100).map(f64::from) {
                    let (other_x, other_y) = centerline(distance);
                    let other = (other_x - x).hypot(other_y - y);
                    assert!(other >= offset - 1e-9, "({x}, {y}) at {distance} m");
                }
            }
        }
    }

    #[test]
    fn the_course_starts_and_ends_on_the_centerline() {
        assert_eq!((START.x, START.y, START.heading), (-25.0, 0.0, 0.0));
        assert_close(clearance(START.x, START.y), 1.1);
        assert_close(clearance(15.0, 50.0), 1.1);
        assert!(!is_finished(50.0 - 1e-6));
        assert!(is_finished(50.0 + 1e-6));
    }

    #[test]
    fn clearance_is_negative_past_the_road_edge() {
        assert_close(clearance(-10.0, 1.6), -0.5);
        assert_close(clearance(16.6, 20.0), -0.5);
    }

    #[test]
    fn targets_lie_ahead_of_the_nearest_centerline_point() {
        let (x, y) = target(-10.0, 1.0, 4.0);
        assert_close(x, -6.0);
        assert_close(y, 0.0);
        let (x, y) = target(-1.0, 0.0, 1.0 + TURN_LENGTH + 2.0);
        assert_close(x, 15.0);
        assert_close(y, 17.0);
    }
}
