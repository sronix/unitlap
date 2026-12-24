//! Two controllers driven at the same steering delays.

use std::error::Error;
use std::fmt;

use crate::controller::Controller;
use crate::sim::{CONTROL_PERIOD_MS, MAX_DELAY_MS, Outcome, Run, RunError};
use crate::track::Track;

/// Both drives at one steering delay.
///
/// It is displayed as one line, such as
/// `160 ms: baseline finish at 7.600 s, candidate exit at 4.329 s`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pair {
    /// The baseline's run.
    pub baseline: Run,
    /// The candidate's run at the same delay.
    pub candidate: Run,
}

impl Pair {
    /// Steering delay of both runs in milliseconds.
    pub fn delay_ms(&self) -> usize {
        self.baseline.delay_ms
    }
}

impl fmt::Display for Pair {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Self {
            baseline,
            candidate,
        } = self;
        write!(
            f,
            "{} ms: baseline {} at {:.3} s, candidate {} at {:.3} s",
            self.delay_ms(),
            baseline.outcome,
            baseline.seconds,
            candidate.outcome,
            candidate.seconds
        )
    }
}

/// Every pair of drives made by [`compare`] or [`Track::compare`].
#[derive(Clone, Debug, PartialEq)]
pub struct Comparison {
    pairs: Vec<Pair>,
}

impl Comparison {
    /// All pairs in order of increasing delay, whatever their outcomes.
    pub fn pairs(&self) -> &[Pair] {
        &self.pairs
    }

    /// The pairs in which the baseline finished and the candidate did not, in
    /// order of increasing delay.
    ///
    /// Only the outcomes count, not times or clearances.
    pub fn lost_finishes(&self) -> impl Iterator<Item = &Pair> {
        self.pairs.iter().filter(|pair| {
            pair.baseline.outcome == Outcome::Finish && pair.candidate.outcome != Outcome::Finish
        })
    }

    /// The pairs in which the candidate finished and the baseline did not, in
    /// order of increasing delay.
    ///
    /// They do not make up for [`lost_finishes`](Self::lost_finishes).
    pub fn gained_finishes(&self) -> impl Iterator<Item = &Pair> {
        self.pairs.iter().filter(|pair| {
            pair.baseline.outcome != Outcome::Finish && pair.candidate.outcome == Outcome::Finish
        })
    }
}

/// One of the two controllers in a comparison.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    /// The controller to compare with.
    Baseline,
    /// The controller under test.
    Candidate,
}

impl fmt::Display for Side {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Baseline => "baseline",
            Self::Candidate => "candidate",
        })
    }
}

/// The drive that stopped a comparison, and why.
#[derive(Clone, Copy, Debug)]
pub struct CompareError {
    /// The controller that was driving.
    pub side: Side,
    /// Steering delay of the drive in milliseconds.
    pub delay_ms: usize,
    /// The error from [`Track::simulate`].
    pub source: RunError,
}

impl fmt::Display for CompareError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} at {} ms: {}", self.side, self.delay_ms, self.source)
    }
}

impl Error for CompareError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        Some(&self.source)
    }
}

/// Drives two controllers on the reference track, [`Track::LeftCorner`], at the same
/// steering delays. See [`Track::compare`] for the others.
///
/// The delays run from 0 to [`MAX_DELAY_MS`] in steps of [`CONTROL_PERIOD_MS`],
/// in increasing order. At each one the baseline drives first, then the
/// candidate, both through [`simulate`](crate::simulate) at 11 m/s. A drive that leaves the road
/// or times out is a result, and the comparison goes on.
///
/// Each factory is called once per drive, just before it, and must return a
/// controller in its starting state. State that the factory shares between its
/// controllers carries over from drive to drive. The controllers should also be
/// deterministic, because each one drives only once at each delay.
///
/// ```
/// use unitlap::{PurePursuit, compare};
///
/// let baseline = PurePursuit::new(4.0)?;
/// let candidate = PurePursuit::new(2.0)?;
/// let comparison = compare(|| baseline, || candidate)?;
///
/// let lost: Vec<_> = comparison.lost_finishes().map(|pair| pair.delay_ms()).collect();
/// assert_eq!(lost, [160, 170, 180, 190, 200]);
/// assert_eq!(comparison.gained_finishes().count(), 0);
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
///
/// The result covers this track, this speed and the sampled delays only. No
/// lost finishes here does not mean that the candidate is as good elsewhere.
///
/// # Errors
///
/// Stops at the first drive that [`simulate`](crate::simulate) rejects, which happens when a
/// controller requests a curvature that is not finite. The error names the
/// controller and the delay. The results before it are not returned.
pub fn compare<B: Controller, C: Controller>(
    baseline: impl FnMut() -> B,
    candidate: impl FnMut() -> C,
) -> Result<Comparison, CompareError> {
    Track::LeftCorner.compare(baseline, candidate)
}

impl Track {
    /// Drives two controllers on this track at the same steering delays. Everything
    /// but the track is as in [`compare`].
    ///
    /// ```
    /// use unitlap::{PurePursuit, Track};
    ///
    /// let baseline = PurePursuit::new(2.0)?;
    /// let candidate = PurePursuit::new(4.0)?;
    /// for &track in Track::ALL {
    ///     let comparison = track.compare(|| baseline, || candidate)?;
    ///     assert_eq!(comparison.lost_finishes().count(), 0, "{track}");
    /// }
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    ///
    /// # Errors
    ///
    /// Returns the same errors as [`compare`]. They do not name the track.
    pub fn compare<B: Controller, C: Controller>(
        self,
        mut baseline: impl FnMut() -> B,
        mut candidate: impl FnMut() -> C,
    ) -> Result<Comparison, CompareError> {
        let pairs = (0..=MAX_DELAY_MS)
            .step_by(CONTROL_PERIOD_MS)
            .map(|delay_ms| {
                let failed = |side| {
                    move |source| CompareError {
                        side,
                        delay_ms,
                        source,
                    }
                };
                Ok(Pair {
                    baseline: self
                        .simulate(&mut baseline(), delay_ms)
                        .map_err(failed(Side::Baseline))?,
                    candidate: self
                        .simulate(&mut candidate(), delay_ms)
                        .map_err(failed(Side::Candidate))?,
                })
            })
            .collect::<Result<_, _>>()?;
        Ok(Comparison { pairs })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use Outcome::{Exit, Finish, Timeout};

    /// No controller times out at 11 m/s on these tracks, so the outcomes are made
    /// up. The candidate is always faster, which must not matter.
    #[test]
    fn finishes_are_lost_and_gained_by_outcome_alone() {
        let outcomes = [
            (Finish, Finish),
            (Finish, Exit),
            (Exit, Finish),
            (Finish, Timeout),
            (Timeout, Finish),
            (Exit, Exit),
            (Exit, Timeout),
            (Timeout, Exit),
            (Timeout, Timeout),
        ];
        let run = |index, outcome, seconds| Run {
            delay_ms: index * CONTROL_PERIOD_MS,
            outcome,
            seconds,
            min_clearance: 0.5,
        };
        let comparison = Comparison {
            pairs: outcomes
                .iter()
                .enumerate()
                .map(|(index, &(baseline, candidate))| Pair {
                    baseline: run(index, baseline, 8.0),
                    candidate: run(index, candidate, 7.0),
                })
                .collect(),
        };

        let lost: Vec<_> = comparison.lost_finishes().map(Pair::delay_ms).collect();
        let gained: Vec<_> = comparison.gained_finishes().map(Pair::delay_ms).collect();
        assert_eq!(lost, [10, 30]);
        assert_eq!(gained, [20, 40]);
    }
}
