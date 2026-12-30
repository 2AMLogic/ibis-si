//! Transmit and receive equalization of a pulse response, and a search
//! over settings for the tallest or widest eye.
//!
//! The stages follow the signal: a transmit filter of taps one unit interval
//! apart, a receive filter given by its DC gain, zeros and poles, and a
//! decision-feedback stage that subtracts earlier bits' post-cursors at the
//! sampling phase. Each takes the pulse convention of the [`eye`] module,
//! which computes the eye.
//!
//! ```
//! use ibis_si::equalize::{Ctle, Dfe, Ffe, Request};
//!
//! // One sample per unit interval: a cursor of 1 with a geometric tail.
//! // One post-cursor tap of -0.5 cancels the tail inside the record.
//! let samples = [1.0, 0.5, 0.25, 0.125, 0.0];
//! let (transmit, receive, feedback) = (
//!     Ffe { pre: vec![], main: 1.0, post: vec![-0.5] },
//!     Ctle { dc_gain: 1.0, zeros: vec![], poles: vec![] },
//!     Dfe { post_cursors: 0, tap_limit: 0.0 },
//! );
//! let request = Request {
//!     samples: &samples, step_s: 1e-12, ui_s: 1e-12,
//!     low_v: 0.0, high_v: 1.0, threshold_v: 0.5,
//!     transmit: &transmit, receive: &receive, feedback: &feedback, peak_swing: 1.5,
//! };
//! assert_eq!(request.equalize()?.samples, [1.0, 0.0, 0.0, 0.0, -0.0625, 0.0]);
//! let report = request.analyse()?;
//! assert_eq!(report.eye.worst_one, ibis_si::eye::Pattern { bits: vec![0, 4] });
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! # Transmit filter
//!
//! [`Ffe`] holds the main tap, `n_pre` pre-cursor taps and `n_post`
//! post-cursor taps, at most [`MAX_TAPS`] in all. With tap `w_k` at cursor
//! index `k`, from `-n_pre` to `n_post`, the output is
//!
//! `y(t) = sum over k of w_k * p(t - k * ui_s)`,
//!
//! so a pre-cursor tap copies the pulse earlier and a post-cursor tap later.
//! Each copy is read where it falls: an offset of `k * ui_s / step_s` within
//! 1e-9 samples of a whole sample lands on that sample, and any other offset
//! is read by linear interpolation between its neighbouring samples. The
//! output is sampled on the input's grid. It starts `n_pre` unit intervals
//! before the input and ends `n_post` unit intervals after its last sample,
//! each rounded down to whole samples.
//!
//! The peak swing `sum over k of |w_k|` is the worst-case output of a unit
//! swing. It must not exceed `peak_swing`, or the request fails with
//! [`Error::PeakSwing`].
//!
//! # Receive filter
//!
//! [`Ctle`] is the rational function
//!
//! `H(s) = dc_gain * product over zeros of (1 + s / w_z) / product over poles of (1 + s / w_p)`,
//!
//! with `w = 2 * pi * f` and every zero and pole a positive finite frequency
//! in hertz, so each is a left half-plane real root. There are at most
//! [`MAX_POLES`] poles and at most as many zeros as poles. Two poles may
//! not be equal, and a complex pair cannot be written as a real frequency.
//! The filter is realised as its high-frequency gain in
//! parallel with one first-order low-pass per pole, the partial-fraction form
//! of `H`. Over one step of a piecewise-linear input each low-pass state has a
//! closed-form update, so the output is exact at the sample times. Between
//! them the eye still interpolates linearly.
//!
//! A filter rings past the end of its input. The output record runs on for
//! `ln(1 / RING_DECAY)` time constants of the slowest pole, rounded up to
//! samples, where the free response is below [`RING_DECAY`] of the envelope
//! bound it had at the input's last sample. With no pole there is no ring.
//! The input is zero outside its record, and the filter starts from rest at
//! the input's first sample, which it sees through the high-frequency gain
//! alone. A record that does not start or end at zero makes the filter ring
//! from that step too.
//!
//! # Record and time origin
//!
//! The equalized record has at most [`MAX_SAMPLES`] samples, including the
//! transmit filter's extension and the ring; more is [`Error::SampleLimit`].
//! [`Record::origin_s`] is the time of its first sample in the input's own
//! frame, zero or negative. The eye's times are relative to the record, so
//! add `origin_s` to put them in the input's frame. [`Report::origin_s`] is
//! the same number.
//!
//! # Levels
//!
//! The equalized pulse is still the deviation from the all-zeros level, and
//! `low_v` stays where it is. A DC gain other than one moves the all-ones
//! level to `low_v + (high_v - low_v) * dc_gain` and leaves `threshold_v`
//! unscaled, so an attenuating filter closes the eye at a threshold the
//! height alone does not predict. The height does not depend on this
//! convention; the width does.
//!
//! # Decision feedback
//!
//! [`Dfe`] names a number of post-cursors and a limit on the magnitude of a
//! tap. The taps are the post-cursors `p_1..=p_n` of the main-cursor sample,
//! the centre of the eye's phase window, each held to `+-tap_limit`.
//! [`Report::feedback_taps`] lists them. At every sampling phase the same
//! taps are subtracted, so cursor `k` in `1..=n` reads `p_k - d_k` there: at
//! the centre a tap equal to its post-cursor leaves exactly zero, and a tap
//! at its limit leaves the remainder. Earlier bits are assumed decided right,
//! and the correction is applied instantaneously at the sampling instant. The
//! timing of the feedback loop is left out: its delay, and the first
//! post-cursor it cannot reach in time, are not modelled.
//!
//! # Search
//!
//! [`Search`] takes a list of settings for each stage and evaluates every
//! combination, the Cartesian product of the lists, for the greatest
//! [`Phase::height_v`](eye::Phase::height_v) at the best phase or the
//! greatest [`Width::width_s`](eye::Width::width_s). A later case replaces
//! the best one only when its measure is strictly greater, so ties go to the
//! earliest case in the order transmit, receive, feedback. A grid of more
//! than [`MAX_CASES`] cases fails with [`Error::CaseLimit`] before any case
//! runs. [`SearchResult::cases_tried`] counts every case of the grid,
//! including those rejected for peak swing, which are not evaluated and are
//! counted again in `rejected`. Any other invalid case is an error.
//!
//! # Bounds
//!
//! The limits above are errors, never truncated results, and the eye's own
//! limits apply through [`Error::Eye`]. The same input gives the same report.

use std::fmt;

use serde::Serialize;

use crate::eye;
use Error::Invalid;

/// Most taps of one transmit filter, counting the main tap, and most
/// post-cursors one feedback stage removes.
pub const MAX_TAPS: usize = 64;

/// Most poles of one receive filter, which also bounds its zeros.
pub const MAX_POLES: usize = 16;

/// Most cases in one search grid.
pub const MAX_CASES: usize = 4096;

/// Most samples in one equalized record.
pub const MAX_SAMPLES: usize = 1_000_000;

/// Where the receive filter's ring ends: the fraction of its envelope bound.
pub const RING_DECAY: f64 = 1e-12;

/// A tap offset within this many samples of a whole sample lands on it.
const ALIGN: f64 = 1e-9;

const TAU: f64 = 2.0 * std::f64::consts::PI;

/// A transmit filter with one tap per unit interval.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Ffe {
    /// Pre-cursor taps, the earliest first: `pre[0]` multiplies the copy
    /// that leads the main tap by `pre.len()` unit intervals.
    pub pre: Vec<f64>,
    /// The tap on the pulse itself.
    pub main: f64,
    /// Post-cursor taps, the first unit interval after the main tap first.
    pub post: Vec<f64>,
}

impl Ffe {
    fn check(&self) -> Result<(), Error> {
        if 1 + self.pre.len() + self.post.len() > MAX_TAPS {
            return Err(Error::TapLimit);
        }
        if ![self.main]
            .iter()
            .chain(&self.pre)
            .chain(&self.post)
            .all(|t| t.is_finite())
        {
            return Err(Invalid("transmit taps must be finite"));
        }
        Ok(())
    }

    /// The peak swing: the sum of the absolute taps.
    fn peak(&self) -> f64 {
        self.pre
            .iter()
            .chain(&self.post)
            .fold(self.main.abs(), |sum, t| sum + t.abs())
    }
}

/// A receive filter given by its DC gain and its real zeros and poles.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Ctle {
    /// Finite gain at DC.
    pub dc_gain: f64,
    /// Zero frequencies in hertz.
    pub zeros: Vec<f64>,
    /// Pole frequencies in hertz, all distinct.
    pub poles: Vec<f64>,
}

/// A decision-feedback stage.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Dfe {
    /// Post-cursors removed, counted from the main cursor.
    pub post_cursors: usize,
    /// Largest magnitude of one tap, finite and not negative.
    pub tap_limit: f64,
}

impl Dfe {
    fn check(&self) -> Result<(), Error> {
        if self.post_cursors > MAX_TAPS {
            return Err(Error::TapLimit);
        }
        if !self.tap_limit.is_finite() || self.tap_limit < 0.0 {
            return Err(Invalid("tap_limit must be finite and not negative"));
        }
        Ok(())
    }
}

/// A sampled pulse response with its timing and levels, and the settings.
/// The pulse follows [`eye::Request`].
#[derive(Clone, Copy, Debug)]
pub struct Request<'a> {
    /// Non-empty, finite response to one unit pulse of one UI. Sample `i` is
    /// at `i * step_s`.
    pub samples: &'a [f64],
    /// Finite sample spacing in seconds, greater than zero.
    pub step_s: f64,
    /// Finite unit interval in seconds, greater than zero.
    pub ui_s: f64,
    /// Finite voltage of a zero, which the filters do not move.
    pub low_v: f64,
    /// Finite voltage of a one, above `low_v`.
    pub high_v: f64,
    /// Finite voltage the eye width is measured at.
    pub threshold_v: f64,
    pub transmit: &'a Ffe,
    pub receive: &'a Ctle,
    pub feedback: &'a Dfe,
    /// Largest allowed peak swing of the transmit filter, finite and
    /// greater than zero.
    pub peak_swing: f64,
}

/// The equalized pulse after the two linear filters.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Record {
    /// Samples of the pulse at `origin_s + i * step_s`.
    pub samples: Vec<f64>,
    pub step_s: f64,
    /// Time of the first sample in the input's frame.
    pub origin_s: f64,
}

/// Result of [`Request::analyse`].
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Report {
    /// The eye of the equalized record at the feedback taps.
    pub eye: eye::Report,
    /// Time of the equalized record's first sample in the input's frame.
    pub origin_s: f64,
    /// Samples in the equalized record.
    pub samples: usize,
    /// The feedback taps, cursor 1 first, after the limit.
    pub feedback_taps: Vec<f64>,
}

impl Request<'_> {
    /// The pulse through the transmit and receive filters.
    pub fn equalize(&self) -> Result<Record, Error> {
        self.check()?;
        self.transmit.check()?;
        if self.transmit.peak() > self.peak_swing {
            return Err(Error::PeakSwing);
        }
        let (forward, first) = transmit(self.samples, self.step_s, self.ui_s, self.transmit)?;
        let samples = Receive::new(self.receive, self.step_s)?.apply(forward)?;
        Ok(Record {
            samples,
            step_s: self.step_s,
            origin_s: first as f64 * self.step_s,
        })
    }

    /// The worst-case eye of the equalized pulse with decision feedback.
    pub fn analyse(&self) -> Result<Report, Error> {
        let (record, feedback_taps) = self.settle()?;
        let eye = self
            .pulse(&record)
            .analyse_with(&feedback_taps)
            .map_err(Error::Eye)?;
        Ok(Report {
            eye,
            origin_s: record.origin_s,
            samples: record.samples.len(),
            feedback_taps,
        })
    }

    /// The equalized eye's envelopes for an [`eye::mask`] check, as
    /// [`eye::Request::envelopes`] with the feedback taps of
    /// [`Self::analyse`]. Decision feedback is applied at every phase.
    pub fn envelopes(&self, center_s: f64) -> Result<eye::mask::Envelopes, Error> {
        let (record, feedback_taps) = self.settle()?;
        self.pulse(&record)
            .envelopes_with(&feedback_taps, center_s)
            .map_err(Error::Eye)
    }

    fn pulse<'r>(&self, record: &'r Record) -> eye::Request<'r> {
        eye::Request {
            samples: &record.samples,
            step_s: self.step_s,
            ui_s: self.ui_s,
            low_v: self.low_v,
            high_v: self.high_v,
            threshold_v: self.threshold_v,
        }
    }

    /// The equalized record and its feedback taps.
    fn settle(&self) -> Result<(Record, Vec<f64>), Error> {
        let record = self.equalize()?;
        self.feedback.check()?;
        let limit = self.feedback.tap_limit;
        let feedback_taps: Vec<f64> = self
            .pulse(&record)
            .post_cursors(self.feedback.post_cursors)
            .map_err(Error::Eye)?
            .into_iter()
            .map(|p| {
                let tap = p.clamp(-limit, limit);
                if tap == 0.0 {
                    0.0
                } else {
                    tap
                }
            })
            .collect();
        Ok((record, feedback_taps))
    }

    fn check(&self) -> Result<(), Error> {
        if self.samples.is_empty() {
            return Err(Invalid("expected at least one pulse sample"));
        }
        if self.samples.iter().any(|s| !s.is_finite()) {
            return Err(Invalid("pulse samples must be finite"));
        }
        if !self.step_s.is_finite() || self.step_s <= 0.0 {
            return Err(Invalid("step_s must be finite and positive"));
        }
        if !self.ui_s.is_finite() || self.ui_s <= 0.0 {
            return Err(Invalid("ui_s must be finite and positive"));
        }
        if !self.peak_swing.is_finite() || self.peak_swing <= 0.0 {
            return Err(Invalid("peak_swing must be finite and positive"));
        }
        Ok(())
    }
}

/// The pulse at a fractional sample index, linear between samples and zero
/// outside the record.
fn sample_at(samples: &[f64], pos: f64) -> f64 {
    let last = (samples.len() - 1) as f64;
    if !(0.0..=last).contains(&pos) {
        return 0.0;
    }
    let i = pos.floor();
    if i == pos {
        return samples[pos as usize];
    }
    let fraction = pos - i;
    samples[i as usize] * (1.0 - fraction) + samples[i as usize + 1] * fraction
}

/// A tap's offset in samples, as the whole sample it falls on when within
/// `ALIGN` of one.
fn align(offset: f64) -> f64 {
    let whole = offset.round();
    if (offset - whole).abs() <= ALIGN {
        whole
    } else {
        offset
    }
}

/// The transmit filter's output on the input's grid, and the index of its
/// first sample in that grid.
fn transmit(samples: &[f64], step_s: f64, ui_s: f64, ffe: &Ffe) -> Result<(Vec<f64>, i64), Error> {
    let per_ui = ui_s / step_s;
    let lead = align(ffe.pre.len() as f64 * per_ui);
    let lag = align(ffe.post.len() as f64 * per_ui);
    let length = samples.len() as f64 + lead + lag;
    if !(length.is_finite() && length <= MAX_SAMPLES as f64) {
        return Err(Error::SampleLimit);
    }
    let first = -(lead.floor() as i64);
    let last = (samples.len() as f64 - 1.0 + lag).floor() as i64;
    let mut out = Vec::with_capacity((last - first + 1) as usize);
    for m in first..=last {
        let t = m as f64;
        let mut sum = 0.0;
        for (j, &tap) in ffe.pre.iter().enumerate() {
            let before = (ffe.pre.len() - j) as f64 * per_ui;
            sum += tap * sample_at(samples, t + align(before));
        }
        sum += ffe.main * sample_at(samples, t);
        for (j, &tap) in ffe.post.iter().enumerate() {
            sum += tap * sample_at(samples, t - align((j + 1) as f64 * per_ui));
        }
        out.push(sum);
    }
    Ok((out, first))
}

/// One first-order low-pass of the receive filter, with its state.
struct Branch {
    gain: f64,
    decay: f64,
    track: f64,
    ramp: f64,
    state: f64,
}

/// The receive filter in partial-fraction form: a feedthrough gain and one
/// low-pass per pole.
struct Receive {
    feedthrough: f64,
    branches: Vec<Branch>,
    ring: usize,
}

impl Receive {
    fn new(ctle: &Ctle, step_s: f64) -> Result<Self, Error> {
        if !ctle.dc_gain.is_finite() {
            return Err(Invalid("dc_gain must be finite"));
        }
        if ctle.zeros.len() > ctle.poles.len() {
            return Err(Invalid(
                "a receive filter has at most as many zeros as poles",
            ));
        }
        if ctle.poles.len() > MAX_POLES {
            return Err(Error::PoleLimit);
        }
        let angular = |list: &[f64], what: &'static str| -> Result<Vec<f64>, Error> {
            list.iter()
                .map(|&f| {
                    if f.is_finite() && f > 0.0 {
                        Ok(TAU * f)
                    } else {
                        Err(Invalid(what))
                    }
                })
                .collect()
        };
        let zeros = angular(&ctle.zeros, "zeros must be finite positive frequencies")?;
        let poles = angular(&ctle.poles, "poles must be finite positive frequencies")?;
        if (0..poles.len()).any(|j| poles[..j].contains(&poles[j])) {
            return Err(Invalid("poles must be distinct"));
        }
        let ratio = poles.iter().product::<f64>() / zeros.iter().product::<f64>();
        let feedthrough = if zeros.len() == poles.len() {
            ctle.dc_gain * ratio
        } else {
            0.0
        };
        let mut branches = Vec::with_capacity(poles.len());
        for (j, &pole) in poles.iter().enumerate() {
            let mut residue = ctle.dc_gain * ratio;
            for &z in &zeros {
                residue *= z - pole;
            }
            for (k, &other) in poles.iter().enumerate() {
                if k != j {
                    residue /= other - pole;
                }
            }
            let a = pole * step_s;
            let track = -(-a).exp_m1();
            branches.push(Branch {
                gain: residue / pole,
                decay: (-a).exp(),
                track,
                ramp: if a > 0.0 { 1.0 - track / a } else { 0.0 },
                state: 0.0,
            });
        }
        let ring = match poles.iter().copied().reduce(f64::min) {
            Some(slowest) => (RING_DECAY.recip().ln() / (slowest * step_s)).ceil(),
            None => 0.0,
        };
        if !ring.is_finite() || ring > MAX_SAMPLES as f64 {
            return Err(Error::SampleLimit);
        }
        Ok(Self {
            feedthrough,
            branches,
            ring: ring as usize,
        })
    }

    /// The response to `samples`, zero outside its record, on to the end of
    /// the ring, written over the input.
    fn apply(mut self, mut samples: Vec<f64>) -> Result<Vec<f64>, Error> {
        let length = samples.len() as f64 + self.ring as f64;
        if length > MAX_SAMPLES as f64 {
            return Err(Error::SampleLimit);
        }
        samples.reserve_exact(self.ring);
        for i in 0..samples.len() {
            // `next` is still the input: only earlier samples are overwritten.
            let u = samples[i];
            let next = samples.get(i + 1).copied();
            let mut y = self.feedthrough * u;
            for b in &mut self.branches {
                y += b.gain * b.state;
                b.state = match next {
                    Some(next) => b.decay * b.state + b.track * u + b.ramp * (next - u),
                    None => b.decay * b.state,
                };
            }
            samples[i] = y;
        }
        for _ in 0..self.ring {
            let mut y = 0.0;
            for b in &mut self.branches {
                y += b.gain * b.state;
                b.state *= b.decay;
            }
            samples.push(y);
        }
        Ok(samples)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gain_only_receive_filter_reuses_the_input_buffer() {
        let ctle = Ctle {
            dc_gain: 0.5,
            zeros: vec![],
            poles: vec![],
        };
        let input = vec![1.0, -2.0, 4.0];
        let buffer = input.as_ptr();
        let out = Receive::new(&ctle, 1e-12).unwrap().apply(input).unwrap();
        assert_eq!(out, [0.5, -1.0, 2.0]);
        assert_eq!(out.as_ptr(), buffer);
    }

    #[test]
    fn sample_cap_counts_the_input_and_the_tail() {
        let ctle = Ctle {
            dc_gain: 1.0,
            zeros: vec![],
            poles: vec![1e9],
        };
        let filter = || Receive::new(&ctle, 1e-10).unwrap();
        let fits = MAX_SAMPLES - filter().ring;
        let out = filter().apply(vec![0.0; fits]).unwrap();
        assert_eq!(out.len(), MAX_SAMPLES);
        assert_eq!(filter().apply(vec![0.0; fits + 1]), Err(Error::SampleLimit));
    }
}

/// What a search maximises.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub enum Objective {
    /// [`Phase::height_v`](eye::Phase::height_v) at the best phase.
    Height,
    /// [`Width::width_s`](eye::Width::width_s).
    Width,
}

/// Every combination of the listed settings, evaluated in the order
/// transmit, receive, feedback.
#[derive(Clone, Copy, Debug)]
pub struct Search<'a> {
    pub samples: &'a [f64],
    pub step_s: f64,
    pub ui_s: f64,
    pub low_v: f64,
    pub high_v: f64,
    pub threshold_v: f64,
    pub transmits: &'a [Ffe],
    pub receives: &'a [Ctle],
    pub feedbacks: &'a [Dfe],
    /// Largest allowed peak swing of every transmit filter.
    pub peak_swing: f64,
    pub objective: Objective,
}

impl Search<'_> {
    /// The best case of the grid. See the module documentation.
    pub fn run(&self) -> Result<SearchResult, Error> {
        let cases = self.transmits.len() as u128
            * self.receives.len() as u128
            * self.feedbacks.len() as u128;
        if cases > MAX_CASES as u128 {
            return Err(Error::CaseLimit);
        }
        let mut result = SearchResult {
            objective: self.objective,
            cases_tried: cases as usize,
            rejected: 0,
            best: None,
        };
        for (t, transmit) in self.transmits.iter().enumerate() {
            for (r, receive) in self.receives.iter().enumerate() {
                for (f, feedback) in self.feedbacks.iter().enumerate() {
                    let request = Request {
                        samples: self.samples,
                        step_s: self.step_s,
                        ui_s: self.ui_s,
                        low_v: self.low_v,
                        high_v: self.high_v,
                        threshold_v: self.threshold_v,
                        transmit,
                        receive,
                        feedback,
                        peak_swing: self.peak_swing,
                    };
                    let report = match request.analyse() {
                        Err(Error::PeakSwing) => {
                            result.rejected += 1;
                            continue;
                        }
                        other => other?,
                    };
                    if result
                        .best
                        .as_ref()
                        .is_none_or(|best| self.measure(&report) > self.measure(&best.report))
                    {
                        result.best = Some(Best {
                            transmit: t,
                            receive: r,
                            feedback: f,
                            report,
                        });
                    }
                }
            }
        }
        Ok(result)
    }

    fn measure(&self, report: &Report) -> f64 {
        match self.objective {
            Objective::Height => report.eye.phases[report.eye.best].height_v,
            Objective::Width => report.eye.width.width_s,
        }
    }
}

/// Result of [`Search::run`].
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct SearchResult {
    pub objective: Objective,
    /// Cases in the grid, rejected ones included.
    pub cases_tried: usize,
    /// Cases rejected for peak swing.
    pub rejected: usize,
    /// `None` when every case was rejected or a list is empty.
    pub best: Option<Best>,
}

/// The best case of a search.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Best {
    /// Index of the chosen settings in the search's lists.
    pub transmit: usize,
    pub receive: usize,
    pub feedback: usize,
    pub report: Report,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Invalid(&'static str),
    /// The transmit taps exceed the peak swing.
    PeakSwing,
    TapLimit,
    PoleLimit,
    CaseLimit,
    SampleLimit,
    Eye(eye::Error),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Invalid(reason) => f.write_str(reason),
            Self::PeakSwing => f.write_str("the transmit taps exceed the peak swing"),
            Self::TapLimit => write!(f, "more than {MAX_TAPS} taps"),
            Self::PoleLimit => write!(f, "more than {MAX_POLES} poles"),
            Self::CaseLimit => write!(f, "more than {MAX_CASES} cases in the grid"),
            Self::SampleLimit => {
                write!(f, "an equalized record of more than {MAX_SAMPLES} samples")
            }
            Self::Eye(error) => write!(f, "eye: {error}"),
        }
    }
}

impl std::error::Error for Error {}
