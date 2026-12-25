//! What the closed circuits have in common: distances that wrap after a lap, and gates
//! that make one count.

use std::mem;

use super::{Passed, ROAD_HALF_WIDTH, START};

/// The part of a signed distance that is left after all whole laps of length `lap`.
///
/// Adding a position to a very long distance would round the position away, so the
/// laps have to go first.
pub fn without_whole_laps(distance: f64, lap: f64) -> f64 {
    if distance.abs() < lap {
        distance
    } else {
        distance % lap
    }
}

/// A line across the road, from edge to edge, that counts in one direction.
pub struct Gate {
    pub center: (f64, f64),
    /// The driving direction, of any length.
    pub forward: (f64, f64),
}

impl Gate {
    /// Whether a straight step begins before the gate and ends on it or past it,
    /// and passes between the road edges.
    fn is_crossed(&self, from: (f64, f64), to: (f64, f64)) -> bool {
        // How far a position is past the gate and to the left of its center, in metres
        // times the length of `forward`.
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
        side.abs() <= ROAD_HALF_WIDTH * self.forward.0.hypot(self.forward.1)
    }
}

/// How much of the lap one drive has completed.
pub struct Lap {
    /// The checkpoints in driving order and then the finish.
    gates: &'static [Gate],
    position: (f64, f64),
    /// How many of the gates have been passed. Only the next one can count.
    passed: usize,
}

impl Lap {
    /// A lap that begins at the start, which is on the finish line and not before it.
    pub fn new(gates: &'static [Gate]) -> Self {
        Self {
            gates,
            position: (START.x, START.y),
            passed: 0,
        }
    }

    /// A lap at `position` that has already passed the first gates.
    #[cfg(test)]
    pub fn resumed(gates: &'static [Gate], position: (f64, f64), passed: usize) -> Self {
        Self {
            gates,
            position,
            passed,
        }
    }

    /// Moves to the next position and tells whether that passed the next gate.
    pub fn advance(&mut self, x: f64, y: f64) -> Option<Passed> {
        let from = mem::replace(&mut self.position, (x, y));
        let next = self.gates.get(self.passed)?;
        if !next.is_crossed(from, (x, y)) {
            return None;
        }
        self.passed += 1;
        Some(if self.passed == self.gates.len() {
            Passed::Finish
        } else {
            Passed::Checkpoint
        })
    }
}
