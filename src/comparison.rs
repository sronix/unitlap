//! Two controllers driven at the same steering delays.

use std::error::Error;
use std::fmt;

use crate::controller::{Controller, Observation};
use crate::drive::{DriveCommand, DriveError};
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

/// Every pair of drives made by [`compare`], [`Track::compare`] or
/// [`Track::compare_drives`].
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

    /// The pairs in which both finished and the candidate took longer, in order of
    /// increasing delay.
    ///
    /// This compares [`Run::seconds`] exactly as measured, without a tolerance, and an
    /// equal time is not slower. A pair with an exit or a timeout is never included,
    /// because that time is not a finishing time. See
    /// [`lost_finishes`](Self::lost_finishes) for those.
    pub fn slower_finishes(&self) -> impl Iterator<Item = &Pair> {
        self.both_finished()
            .filter(|pair| pair.candidate.seconds > pair.baseline.seconds)
    }

    /// The pairs in which both finished and the candidate's smallest clearance was
    /// lower, in order of increasing delay.
    ///
    /// This compares [`Run::min_clearance`] exactly as measured, without a tolerance,
    /// and an equal clearance is not reduced. A pair with an exit or a timeout is never
    /// included. A pair can also be among the [`slower_finishes`](Self::slower_finishes).
    ///
    /// To allow for a margin of your own, filter further:
    ///
    /// ```
    /// use unitlap::{PurePursuit, compare};
    ///
    /// let baseline = PurePursuit::new(4.0)?;
    /// let candidate = PurePursuit::new(3.0)?;
    /// let comparison = compare(|| baseline, || candidate)?;
    ///
    /// // Only where more than 5 cm of clearance is gone.
    /// let much_closer = comparison
    ///     .reduced_clearance()
    ///     .filter(|pair| pair.baseline.min_clearance - pair.candidate.min_clearance > 0.05);
    /// assert!(much_closer.count() < comparison.reduced_clearance().count());
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    pub fn reduced_clearance(&self) -> impl Iterator<Item = &Pair> {
        self.both_finished()
            .filter(|pair| pair.candidate.min_clearance < pair.baseline.min_clearance)
    }

    fn both_finished(&self) -> impl Iterator<Item = &Pair> {
        self.pairs.iter().filter(|pair| {
            pair.baseline.outcome == Outcome::Finish && pair.candidate.outcome == Outcome::Finish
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

/// The drive that stopped [`Track::compare_drives`], and why.
#[derive(Clone, Copy, Debug)]
pub struct CompareDrivesError {
    /// The controller that was driving.
    pub side: Side,
    /// Steering delay of the drive in milliseconds.
    pub delay_ms: usize,
    /// The error from [`Track::drive`].
    pub source: DriveError,
}

impl fmt::Display for CompareDrivesError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} at {} ms: {}", self.side, self.delay_ms, self.source)
    }
}

impl Error for CompareDrivesError {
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
        sweep(|delay_ms| {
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
    }

    /// Drives two controllers that choose steering and acceleration on this track at
    /// the same steering delays.
    ///
    /// The delays run from 0 to [`MAX_DELAY_MS`] in steps of [`CONTROL_PERIOD_MS`], in
    /// increasing order. At each one the baseline drives first, then the candidate, both
    /// through [`drive`](Self::drive). A drive that leaves the road or times out is a
    /// result, and the comparison goes on.
    ///
    /// Each factory is called once per drive, just before it, and returns the controller
    /// for that drive, which is dropped at its end. Create state inside the factory so
    /// that every drive starts fresh. State from outside carries over from drive to drive.
    /// The two controllers can be of different types.
    ///
    /// ```
    /// use unitlap::{Controller, DriveCommand, Observation, PurePursuit, Track};
    ///
    /// /// Speeds up to 11.5 m/s and holds it.
    /// fn driver(mut steering: PurePursuit) -> impl FnMut(&Observation) -> DriveCommand {
    ///     move |observation| {
    ///         let curvature = steering.step(observation).curvature;
    ///         DriveCommand::new(curvature, 5.0 * (11.5 - observation.speed))
    ///     }
    /// }
    ///
    /// let baseline = PurePursuit::new(3.0)?;
    /// let candidate = PurePursuit::new(4.0)?;
    /// for &track in Track::ALL {
    ///     let comparison = track.compare_drives(|| driver(baseline), || driver(candidate))?;
    ///     for pair in comparison.lost_finishes() {
    ///         println!("{track}, {pair}");
    ///     }
    ///     for pair in comparison.slower_finishes() {
    ///         let seconds = pair.candidate.seconds - pair.baseline.seconds;
    ///         println!("{track}, {} ms: {seconds:.3} s slower", pair.delay_ms());
    ///     }
    /// }
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    ///
    /// A shorter time and a larger clearance can exclude each other, so which of
    /// [`slower_finishes`](Comparison::slower_finishes) and
    /// [`reduced_clearance`](Comparison::reduced_clearance) matters is up to you. The
    /// result covers this track in this simulation at the sampled delays only.
    ///
    /// # Errors
    ///
    /// Stops at the first drive that [`drive`](Self::drive) rejects, which happens when a
    /// controller requests a curvature or an acceleration that is not finite. The error
    /// names the controller and the delay but not the track. The results before it are not
    /// returned.
    pub fn compare_drives<B, C>(
        self,
        mut baseline: impl FnMut() -> B,
        mut candidate: impl FnMut() -> C,
    ) -> Result<Comparison, CompareDrivesError>
    where
        B: FnMut(&Observation) -> DriveCommand,
        C: FnMut(&Observation) -> DriveCommand,
    {
        sweep(|delay_ms| {
            let failed = |side| {
                move |source| CompareDrivesError {
                    side,
                    delay_ms,
                    source,
                }
            };
            Ok(Pair {
                baseline: self
                    .drive(baseline(), delay_ms)
                    .map_err(failed(Side::Baseline))?,
                candidate: self
                    .drive(candidate(), delay_ms)
                    .map_err(failed(Side::Candidate))?,
            })
        })
    }
}

/// Makes a pair at every supported delay in increasing order, up to the first error.
fn sweep<E>(pair: impl FnMut(usize) -> Result<Pair, E>) -> Result<Comparison, E> {
    let pairs = (0..=MAX_DELAY_MS)
        .step_by(CONTROL_PERIOD_MS)
        .map(pair)
        .collect::<Result<_, _>>()?;
    Ok(Comparison { pairs })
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

    /// Every combination of outcomes with a time and a clearance that are better, equal
    /// and worse by the smallest possible step.
    #[test]
    fn times_and_clearances_count_strictly_and_only_if_both_finish() {
        let outcomes = [Finish, Exit, Timeout];
        let seconds = [8.0_f64.next_down(), 8.0, 8.0_f64.next_up()];
        let clearances = [0.5_f64.next_down(), 0.5, 0.5_f64.next_up()];
        let mut pairs = Vec::new();
        for baseline in outcomes {
            for candidate in outcomes {
                for seconds in seconds {
                    for min_clearance in clearances {
                        let delay_ms = pairs.len() * CONTROL_PERIOD_MS;
                        pairs.push(Pair {
                            baseline: Run {
                                delay_ms,
                                outcome: baseline,
                                seconds: 8.0,
                                min_clearance: 0.5,
                            },
                            candidate: Run {
                                delay_ms,
                                outcome: candidate,
                                seconds,
                                min_clearance,
                            },
                        });
                    }
                }
            }
        }
        let comparison = Comparison { pairs };
        let slower: Vec<_> = comparison.slower_finishes().map(Pair::delay_ms).collect();
        let closer: Vec<_> = comparison.reduced_clearance().map(Pair::delay_ms).collect();
        // Both finish in the first nine pairs only. The one at 60 ms is worse in both.
        assert_eq!(slower, [60, 70, 80]);
        assert_eq!(closer, [0, 30, 60]);
    }
}
