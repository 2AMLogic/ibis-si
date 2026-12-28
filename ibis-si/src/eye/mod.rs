//! Worst-case eye of a two-level link from one pulse response, by
//! peak-distortion analysis. The [statistical] module computes openings at a
//! specified bit-error rate on the same pulse and phase grid.
//!
//! Implemented from B. Casper, M. Haycock and R. Mooney, "An accurate and
//! efficient analysis method for multi-Gb/s chip-to-chip signaling schemes",
//! IEEE Symposium on VLSI Circuits, 2002.
//!
//! ```
//! use ibis_si::eye::{Pattern, Request};
//!
//! // An ideal one-UI pulse of unit swing, five samples per UI, at 10 ps.
//! let samples = [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
//! let request = Request {
//!     samples: &samples, step_s: 10e-12, ui_s: 50e-12,
//!     low_v: 0.0, high_v: 1.0, threshold_v: 0.5,
//! };
//! let eye = request.analyse()?;
//! assert!((eye.phases[eye.best].height_v - 1.0).abs() < 1e-12);
//! assert!((eye.width.width_s - 40e-12).abs() < 1e-15);
//! assert_eq!(eye.worst_one, Pattern { bits: vec![0] });
//! assert_eq!(eye.worst_zero, Pattern { bits: vec![] });
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! # Pulse response and levels
//!
//! `samples[i]` is the link's response at `i * step_s` to one isolated pulse
//! of one unit interval and unit swing at the transmitter: the deviation
//! from the all-zeros steady state. A linear link superposes shifted copies,
//! so a pattern with bits `b_k` sits at
//!
//! `low_v + (high_v - low_v) * sum over k of b_k * p(t - k * ui_s)`
//!
//! at time `t`, where `p` is the pulse response. A settled unit-DC-gain
//! response sums to one over each unit interval of samples, so all-ones rests
//! at `high_v`. Divide a response simulated with another swing by that swing
//! first. `threshold_v` is an absolute receiver voltage on the scale of
//! `low_v` and `high_v`.
//!
//! `p` is linear between samples and zero before the first and after the
//! last sample. Nothing is extrapolated.
//!
//! # Cursors and the phase window
//!
//! A sampling phase reads cursors `p_k = p(phase + k * ui_s)` at that exact
//! time, so a unit interval of 2.5 samples puts cursor 1 half a sample past
//! an integer index. `p_0` is the main cursor. The window is centred on the
//! main-cursor sample: the middle of the first run of samples equal to the
//! maximum, taking the later of two middle samples when the run has even
//! length. The phases are that sample's time plus `j * step_s` for every
//! integer `j` from `-a` to `a`, where `a` is the smallest integer whose
//! offset reaches half a unit interval. [`Report::peak_time_s`] is the
//! sample's time and [`Phase::offset_s`] the offset from it.
//!
//! # Peak distortion
//!
//! The lowest level with the main bit 1 has another 1 exactly where a cursor
//! is negative, and the highest level with the main bit 0 has a 1 exactly
//! where a cursor is positive. A cursor of exactly zero gets a 0 in both
//! patterns. So
//!
//! `height = (high_v - low_v) * (p_0 - sum over k != 0 of |p_k|)`,
//!
//! which is negative when the eye is closed. [`Report::worst_one`] and
//! [`Report::worst_zero`] are the two patterns at the phase of greatest
//! [`Phase::height_v`]: the one nearest zero offset on a tie, then the
//! earliest. Their bits are cursor indices counted from the main bit at 0.
//!
//! # Eye width
//!
//! A phase is open at `threshold_v` when `worst_one_v > threshold_v >
//! worst_zero_v`. The width is the time from the first to the last open phase
//! of the widest run of open phases, so one open phase alone has width zero.
//! On a tie the earliest run is reported. With no open phase the width is
//! zero and [`Width::open`] is `None`.
//!
//! # Bounds
//!
//! A report reads at most [`MAX_PHASES`] phases and [`MAX_CURSORS`] cursors
//! at each. Exceeding either is [`Error::PhaseLimit`] or
//! [`Error::CursorLimit`], never a truncated result, so a pattern has at
//! most `MAX_CURSORS` bits. The same input gives the same report.

pub mod statistical;

use std::fmt;

use serde::Serialize;

use Error::Invalid;

/// Most sampling phases in one [`Report`].
pub const MAX_PHASES: usize = 4096;

/// Most cursors read at one sampling phase, and so the most bits in a
/// [`Pattern`]. The record may span at most this many unit intervals.
pub const MAX_CURSORS: usize = 10_000;

/// A sampled pulse response with its timing, the signalling levels and a
/// slicer threshold. See the module documentation for every convention.
#[derive(Clone, Copy, Debug)]
pub struct Request<'a> {
    /// Non-empty, finite response to one unit pulse of one UI. Sample `i` is
    /// at `i * step_s`.
    pub samples: &'a [f64],
    /// Finite sample spacing in seconds, greater than zero.
    pub step_s: f64,
    /// Finite unit interval in seconds, greater than zero.
    pub ui_s: f64,
    /// Finite voltage of a zero.
    pub low_v: f64,
    /// Finite voltage of a one, above `low_v`.
    pub high_v: f64,
    /// Finite voltage the eye width is measured at.
    pub threshold_v: f64,
}

/// Result of [`Request::analyse`].
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Report {
    /// Time of the main-cursor sample, the centre of the phase window.
    pub peak_time_s: f64,
    /// One entry per sampling phase, in order of time.
    pub phases: Vec<Phase>,
    /// Index in `phases` of the greatest [`Phase::height_v`].
    pub best: usize,
    pub width: Width,
    /// Worst patterns at `phases[best]`.
    pub worst_one: Pattern,
    pub worst_zero: Pattern,
}

/// The worst case at one sampling phase.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Phase {
    /// Sampling instant less [`Report::peak_time_s`].
    pub offset_s: f64,
    /// `(high_v - low_v) * p_0`: what the main bit alone adds to `low_v`.
    pub cursor_v: f64,
    /// Lowest level of a pattern whose main bit is 1.
    pub worst_one_v: f64,
    /// Highest level of a pattern whose main bit is 0.
    pub worst_zero_v: f64,
    /// `worst_one_v - worst_zero_v`; negative when the eye is closed.
    pub height_v: f64,
}

/// Eye width at one threshold. See the module documentation.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Width {
    pub threshold_v: f64,
    /// Time from the first to the last open phase of the reported run. Zero
    /// when fewer than two phases are open.
    pub width_s: f64,
    /// [`Phase::offset_s`] of the first and last open phase of that run.
    /// `None` when no phase is open.
    pub open: Option<(f64, f64)>,
}

/// A bit pattern as the cursor indices that carry a one, ascending. Index 0
/// is the main bit.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Pattern {
    pub bits: Vec<i64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Invalid(&'static str),
    PhaseLimit,
    CursorLimit,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Invalid(reason) => f.write_str(reason),
            Self::PhaseLimit => write!(f, "more than {MAX_PHASES} sampling phases"),
            Self::CursorLimit => {
                write!(f, "a sampling phase reads more than {MAX_CURSORS} cursors")
            }
        }
    }
}

impl std::error::Error for Error {}

struct Pulse<'a> {
    samples: &'a [f64],
    step_s: f64,
    /// Time of the last sample.
    t_max: f64,
}

impl Pulse<'_> {
    /// Linear between samples; zero outside the record.
    fn at(&self, t: f64) -> f64 {
        let n = self.samples.len();
        if t.is_nan() || t < 0.0 || t > self.t_max {
            return 0.0;
        }
        let pos = t / self.step_s;
        let i = pos.floor() as usize;
        if i + 1 >= n {
            return self.samples[n - 1];
        }
        let fraction = pos - i as f64;
        self.samples[i] * (1.0 - fraction) + self.samples[i + 1] * fraction
    }

    /// Index of the main-cursor sample.
    fn main_sample(&self) -> usize {
        let mut first = 0;
        for (i, &s) in self.samples.iter().enumerate() {
            if s > self.samples[first] {
                first = i;
            }
        }
        let peak = self.samples[first];
        let run = self.samples[first..]
            .iter()
            .take_while(|&&s| s == peak)
            .count();
        first + run / 2
    }

    /// Number of sample steps `a` that reach half a unit interval.
    fn reach(&self, ui_s: f64) -> Result<usize, Error> {
        let half = ui_s / 2.0;
        let estimate = (half / self.step_s).ceil();
        if !estimate.is_finite() || estimate > (MAX_PHASES / 2) as f64 {
            return Err(Error::PhaseLimit);
        }
        let mut a = estimate as usize;
        while a > 0 && (a - 1) as f64 * self.step_s >= half {
            a -= 1;
        }
        while a as f64 * self.step_s < half {
            a += 1;
        }
        if 2 * a + 1 > MAX_PHASES {
            return Err(Error::PhaseLimit);
        }
        Ok(a)
    }

    /// Calls `read` with every cursor index `k` and its value at `phase`.
    /// One cursor beyond each end of the record is included; it reads zero.
    fn cursors(&self, phase: f64, ui_s: f64, mut read: impl FnMut(i64, f64)) -> Result<(), Error> {
        let lo = (-phase / ui_s).ceil() - 1.0;
        let hi = ((self.t_max - phase) / ui_s).floor() + 1.0;
        let (lo, hi) = (lo.min(0.0), hi.max(0.0));
        let count = hi - lo + 1.0;
        if !count.is_finite() || count > MAX_CURSORS as f64 {
            return Err(Error::CursorLimit);
        }
        for k in lo as i64..=hi as i64 {
            read(k, self.at(phase + k as f64 * ui_s));
        }
        Ok(())
    }
}

struct Grid {
    main: i64,
    reach: i64,
    step: f64,
}

impl Grid {
    fn len(&self) -> usize {
        (2 * self.reach + 1) as usize
    }

    fn time(&self, i: usize) -> f64 {
        (self.main + i as i64 - self.reach) as f64 * self.step
    }

    fn offset(&self, i: usize) -> f64 {
        (i as i64 - self.reach) as f64 * self.step
    }

    fn best(&self, heights: impl Iterator<Item = f64>) -> usize {
        heights
            .enumerate()
            .max_by(|(i, a), (j, b)| {
                a.total_cmp(b)
                    .then_with(|| self.offset(*j).abs().total_cmp(&self.offset(*i).abs()))
                    .then_with(|| j.cmp(i))
            })
            .unwrap()
            .0
    }

    fn width(&self, threshold_v: f64, open: impl Iterator<Item = bool>) -> Width {
        let mut widest = None;
        let mut start = None;
        for (i, open) in open.chain([false]).enumerate() {
            if open {
                start.get_or_insert(i);
            } else if let Some(s) = start.take() {
                widest = wider(widest, (s, i - 1));
            }
        }
        Width {
            threshold_v,
            width_s: widest.map_or(0.0, |(s, e)| (e - s) as f64 * self.step),
            open: widest.map(|(s, e)| (self.offset(s), self.offset(e))),
        }
    }
}

impl Request<'_> {
    fn prepare(&self) -> Result<(Pulse<'_>, Grid), Error> {
        let n = self.samples.len();
        if n == 0 {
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
        let swing = self.high_v - self.low_v;
        if !self.low_v.is_finite()
            || !self.high_v.is_finite()
            || !(swing.is_finite() && swing > 0.0)
        {
            return Err(Invalid("expected finite levels with high_v above low_v"));
        }
        if !self.threshold_v.is_finite() {
            return Err(Invalid("threshold_v must be finite"));
        }
        let pulse = Pulse {
            samples: self.samples,
            step_s: self.step_s,
            t_max: (n - 1) as f64 * self.step_s,
        };
        if !pulse.t_max.is_finite() {
            return Err(Invalid("the pulse response must have a finite duration"));
        }

        let grid = Grid {
            main: pulse.main_sample() as i64,
            reach: pulse.reach(self.ui_s)? as i64,
            step: self.step_s,
        };
        if !grid.time(grid.len() - 1).is_finite() {
            return Err(Invalid("the phase window must have finite times"));
        }
        Ok((pulse, grid))
    }

    fn phase(
        &self,
        pulse: &Pulse<'_>,
        time: f64,
        offset_s: f64,
        mut side_cursor: impl FnMut(f64),
    ) -> Result<Phase, Error> {
        let swing = self.high_v - self.low_v;
        let (mut cursor, mut negative, mut positive) = (0.0, 0.0, 0.0);
        pulse.cursors(time, self.ui_s, |k, p| {
            if k != 0 && p != 0.0 {
                side_cursor(p);
            }
            match k {
                0 => cursor = p,
                _ if p < 0.0 => negative -= p,
                _ if p > 0.0 => positive += p,
                _ => {}
            }
        })?;
        let cursor_v = swing * cursor;
        let worst_one_v = self.low_v + swing * (cursor - negative);
        let worst_zero_v = self.low_v + swing * positive;
        let height_v = worst_one_v - worst_zero_v;
        if ![cursor_v, worst_one_v, worst_zero_v, height_v]
            .iter()
            .all(|v| v.is_finite())
        {
            return Err(Invalid(
                "the pulse response overflows the signalling levels",
            ));
        }
        Ok(Phase {
            offset_s,
            cursor_v,
            worst_one_v,
            worst_zero_v,
            height_v,
        })
    }

    /// Worst-case eye over the phase window. See the module documentation.
    pub fn analyse(&self) -> Result<Report, Error> {
        let (pulse, grid) = self.prepare()?;
        let phases: Vec<_> = (0..grid.len())
            .map(|i| self.phase(&pulse, grid.time(i), grid.offset(i), |_| {}))
            .collect::<Result<_, _>>()?;
        let best = grid.best(phases.iter().map(|p| p.height_v));
        let width = grid.width(
            self.threshold_v,
            phases
                .iter()
                .map(|p| p.worst_one_v > self.threshold_v && self.threshold_v > p.worst_zero_v),
        );
        let best_time = grid.time(best);
        let mut one_bits = Vec::new();
        let mut zero_bits = Vec::new();
        pulse.cursors(best_time, self.ui_s, |k, p| {
            if k == 0 || p < 0.0 {
                one_bits.push(k);
            } else if p > 0.0 {
                zero_bits.push(k);
            }
        })?;

        Ok(Report {
            peak_time_s: grid.main as f64 * grid.step,
            phases,
            best,
            width,
            worst_one: Pattern { bits: one_bits },
            worst_zero: Pattern { bits: zero_bits },
        })
    }
}

/// The longer of two runs of phases, the first on a tie.
fn wider(current: Option<(usize, usize)>, run: (usize, usize)) -> Option<(usize, usize)> {
    match current {
        Some((s, e)) if e - s >= run.1 - run.0 => current,
        _ => Some(run),
    }
}
