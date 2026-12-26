//! The geometry of the built-in tracks, for the examples that draw them.
//!
//! The library does not publish its geometry, so the courses are described here again,
//! by the sections that the README gives. The tests check them against the public
//! centerline. This is for display only: measurements come from the recordings.

use std::f64::consts::PI;

use unitlap::{Pose, Track};

/// Where every drive starts, on the centerline.
pub const START: Pose = Pose {
    x: -25.0,
    y: 0.0,
    heading: 0.0,
};
/// Angle of both arcs of the chicane, the arctangent of 3/4.
const BEND: f64 = 0.643_501_108_793_284_4;

pub struct Course {
    /// Length in metres and curvature in 1/m of every section from start to finish.
    pub sections: &'static [(f64, f64)],
    /// Distances from the start to the checkpoints. A course that has them ends where it
    /// starts.
    pub checkpoints: &'static [f64],
}

impl Course {
    pub fn of(track: Track) -> Self {
        match track {
            Track::LeftCorner => Self {
                sections: &[(25.0, 0.0), (7.5 * PI, 1.0 / 15.0), (35.0, 0.0)],
                checkpoints: &[],
            },
            Track::RightCorner => Self {
                sections: &[(25.0, 0.0), (6.5 * PI, -1.0 / 13.0), (35.0, 0.0)],
                checkpoints: &[],
            },
            Track::SBend => Self {
                sections: &[
                    (25.0, 0.0),
                    (3.75 * PI, 1.0 / 15.0),
                    (3.75 * PI, -1.0 / 15.0),
                    (35.0, 0.0),
                ],
                checkpoints: &[],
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
            },
            _ => unimplemented!("no course for the {track}"),
        }
    }

    pub fn is_closed(&self) -> bool {
        !self.checkpoints.is_empty()
    }

    pub fn length(&self) -> f64 {
        self.sections.iter().map(|(length, _)| length).sum()
    }

    /// The centerline `distance` metres after the start.
    pub fn at(&self, distance: f64) -> Pose {
        let mut pose = START;
        let mut left = distance;
        for &(length, curvature) in self.sections {
            pose = follow(pose, left.min(length), curvature);
            left = (left - length).max(0.0);
        }
        pose
    }
}

/// Moves `length` metres along an arc.
pub fn follow(pose: Pose, length: f64, curvature: f64) -> Pose {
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

#[cfg(test)]
mod tests {
    use super::*;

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
}
