//! The road and the lines across it, in metres and radians of the simulated world.

use std::f64::consts::TAU;

use unitlap::Pose;

use crate::course::{Course, START};

/// From edge to edge, in metres. `Track` documents it.
pub const ROAD_WIDTH: f64 = 4.0;
/// Highest distance along the centerline between two points of the road, in metres.
pub const MAX_SPACING: f64 = 0.1;

/// The road at one distance from the start.
pub struct Point {
    pub distance: f64,
    /// Center of the road and driving direction. The heading counts on past half a turn,
    /// like that of a recorded pose.
    pub center: Pose,
}

impl Point {
    pub fn at(course: &Course, distance: f64) -> Self {
        let mut center = course.at(distance);
        if course.is_closed() && distance == course.length() {
            // The circuit ends exactly where it starts, one turn to the left later.
            center = Pose {
                heading: START.heading + TAU,
                ..START
            };
        }
        Self { distance, center }
    }

    /// The left and the right edge of the road, seen in the driving direction.
    pub fn edges(&self) -> [(f64, f64); 2] {
        let (sin, cos) = self.center.heading.sin_cos();
        [ROAD_WIDTH / 2.0, -ROAD_WIDTH / 2.0]
            .map(|left| (self.center.x - left * sin, self.center.y + left * cos))
    }
}

/// The road from the start through the end of the course. Every place where two sections
/// meet is one of the points.
pub fn points(course: &Course) -> Vec<Point> {
    let mut points = vec![Point::at(course, 0.0)];
    let mut before = 0.0;
    for &(length, _) in course.sections {
        let steps = (length / MAX_SPACING).ceil() as usize;
        points.extend((1..=steps).map(|step| {
            let distance = before + length * (step as f64 / steps as f64);
            Point::at(course, distance)
        }));
        before += length;
    }
    points
}

/// A line across the road that a drive starts at or is timed at.
pub struct Gate {
    pub kind: &'static str,
    /// Which checkpoint it is, counted from 1.
    pub number: Option<usize>,
    pub point: Point,
}

/// The start, the checkpoints in order and the finish.
pub fn gates(course: &Course) -> Vec<Gate> {
    let gate = |kind, number, distance| Gate {
        kind,
        number,
        point: Point::at(course, distance),
    };
    let checkpoints = (1..).zip(course.checkpoints);
    let checkpoints =
        checkpoints.map(|(number, &distance)| gate("checkpoint", Some(number), distance));
    let mut gates = vec![gate("start", None, 0.0)];
    gates.extend(checkpoints);
    gates.push(gate("finish", None, course.length()));
    gates
}
