use std::ops::RangeInclusive;

use serde::Serialize;

use crate::link::{Crossing, MAX_BITS, MAX_SAMPLES};

use super::{interpolate, mask, opening, phase_grid, validate_timing, Error, Width};
use Error::Invalid;

/// Fold a uniformly sampled receiver voltage by the bits that launched it.
///
/// Bit `k` launches at `k * ui_s`. Its aligned receiver boundary is that
/// time plus `alignment_delay_s`. Offset zero is half a UI after the
/// aligned boundary. At each phase offset on the grid of [`super::Request`],
/// read the voltage at `boundary + ui_s / 2 + offset_s`, interpolating
/// linearly between samples. Sample `i` is at `first_sample_s + i * step_s`.
/// For a [link waveform](crate::link::Waveform), use `step_s / 2` as the
/// first sample time and the receiver's die trace (pin trace for a receiver
/// without a separate die trace).
///
/// Discard the first `skip_bits` launches and any bit whose full phase
/// window falls even partly outside the recorded samples. All phases
/// therefore measure the same bits. Both bit values must remain.
/// The input limits are [`crate::link::MAX_BITS`] bits and
/// [`crate::link::MAX_SAMPLES`] samples. The report has at most
/// [`super::MAX_PHASES`] phases and one crossing summary.
///
/// ```
/// use ibis_si::eye::WaveformRequest;
///
/// // Midpoint samples from a trace with a half-step receiver delay.
/// let eye = WaveformRequest {
///     samples: &[0.0, 0.1, 0.4, 0.9, 1.0],
///     bits: &[false, true],
///     step_s: 1e-9, ui_s: 2e-9,
///     first_sample_s: 0.5e-9, alignment_delay_s: 0.5e-9,
///     skip_bits: 0, threshold_v: 0.5,
/// }.analyse()?;
/// let centre = eye.phases[eye.best];
/// assert_eq!((centre.offset_s, centre.worst_zero_v, centre.worst_one_v),
///            (0.0, 0.1, 0.9));
/// # Ok::<(), ibis_si::eye::Error>(())
/// ```
#[derive(Clone, Copy, Debug)]
pub struct WaveformRequest<'a> {
    /// Absolute receiver voltages, in time order.
    pub samples: &'a [f64],
    /// Transmitter bits in launch order, starting at time zero.
    pub bits: &'a [bool],
    /// Positive sample spacing in seconds.
    pub step_s: f64,
    /// Positive unit interval in seconds.
    pub ui_s: f64,
    /// Timestamp of the first recorded voltage, relative to launch of bit 0.
    pub first_sample_s: f64,
    /// Signed shift from a launch to its nominal received boundary.
    pub alignment_delay_s: f64,
    /// Number of launches to discard at startup.
    pub skip_bits: usize,
    /// Absolute slicer voltage, used for width and crossings.
    pub threshold_v: f64,
}

/// Measured envelopes and transitions of the retained pattern.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct MeasuredReport {
    /// Launch index of the first complete bit after the startup skip.
    pub first_bit: usize,
    /// Count of retained ones, common to all phases.
    pub ones: usize,
    /// Count of retained zeros, common to all phases.
    pub zeros: usize,
    /// Sampling phases in order of increasing offset.
    pub phases: Vec<MeasuredPhase>,
    /// Index of the greatest height, nearest the centre then earliest on a tie.
    pub best: usize,
    /// Widest run of phases strictly open at the requested threshold.
    pub width: Width,
    /// `None` when no retained transition has a qualifying crossing.
    pub crossings: Option<CrossingSpread>,
}

/// The voltage envelope observed at one offset from the aligned bit centre.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct MeasuredPhase {
    pub offset_s: f64,
    /// Minimum recorded or interpolated voltage for a one.
    pub worst_one_v: f64,
    /// Maximum recorded or interpolated voltage for a zero.
    pub worst_zero_v: f64,
    /// Signed difference `worst_one_v - worst_zero_v`.
    pub height_v: f64,
}

/// Timing of threshold crossings between adjacent retained bits that differ.
/// Between their centres (left inclusive, right exclusive), take the first
/// crossing in the transition's direction. Its time is linearly interpolated
/// between samples strictly on opposite sides of the threshold. A sample
/// equal to the threshold, including a plateau, qualifies on neither side.
/// Later ringing, repeated bits and transitions with no such crossing add
/// nothing. Offsets are relative to the new bit's aligned boundary.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct CrossingSpread {
    pub count: usize,
    pub earliest_s: f64,
    pub latest_s: f64,
    /// Latest minus earliest, zero for a single crossing.
    pub spread_s: f64,
}

impl WaveformRequest<'_> {
    /// Measure each retained bit over the phase grid of [`super::Request`].
    pub fn analyse(&self) -> Result<MeasuredReport, Error> {
        let fold = self.fold()?;
        let phases = self.inner(&fold)?;
        let Fold {
            delay,
            ui,
            first_bit,
            last_bit,
            ones,
            zeros,
            ..
        } = fold;
        let boundary = |k: usize| (k as f64).mul_add(ui, delay);
        let centre = |k: usize| (k as f64 + 0.5).mul_add(ui, delay);
        let (best, width) = opening(&phases, self.step_s, self.threshold_v, |p| *p);
        let offsets = (first_bit + 1..=last_bit)
            .filter(|&k| self.bits[k] != self.bits[k - 1])
            .filter_map(|k| {
                self.first_crossing(centre(k - 1), centre(k), self.bits[k])
                    .map(|position| (position - boundary(k)) * self.step_s)
            });
        Ok(MeasuredReport {
            first_bit,
            ones,
            zeros,
            phases,
            best,
            width,
            crossings: CrossingSpread::of(offsets),
        })
    }

    /// The inner and outer envelopes over one UI centred `center_s` after
    /// the aligned bit centre, for a [`mask`](super::mask) check. Phases are
    /// at offsets `center_s + j * step_s` for the `j` of [`Self::analyse`],
    /// so with `center_s` zero the inner envelope is that of the report.
    /// Bits are retained as for [`Self::analyse`] with
    /// `alignment_delay_s + center_s`. `center_s` is at most half a UI either
    /// way.
    pub fn envelopes(&self, center_s: f64) -> Result<mask::Envelopes, Error> {
        validate_timing(self.ui_s, self.step_s, self.threshold_v)?;
        mask::check_center(center_s, self.ui_s)?;
        let shifted = Self {
            alignment_delay_s: self.alignment_delay_s + center_s,
            ..*self
        };
        let fold = shifted.fold()?;
        let mut inner = shifted.inner(&fold)?;
        for phase in &mut inner {
            phase.offset_s += center_s;
        }
        let half = fold.ui / 2.0;
        let last = (self.samples.len() - 1) as f64;
        let mut outer = mask::Outer::new(fold.grid.clone(), self.step_s, center_s);
        for k in fold.first_bit..=fold.last_bit {
            let centre = (k as f64 + 0.5).mul_add(fold.ui, fold.delay);
            // The trace of this bit bends only at its samples.
            let (start, end) = ((centre - half).max(0.0), (centre + half).min(last));
            let mut read = |position: f64| {
                let v = interpolate(self.samples, position);
                outer.fold(mask::snap(position - centre), v, v);
            };
            read(start);
            read(end);
            for i in start.ceil() as usize..=end.floor() as usize {
                read(i as f64);
            }
        }
        Ok(mask::Envelopes {
            inner,
            outer: outer.finish()?,
        })
    }

    /// The validated trace and the bits whose phase windows it covers.
    fn fold(&self) -> Result<Fold, Error> {
        if self.samples.len() > MAX_SAMPLES {
            return Err(Error::SampleLimit);
        }
        if self.bits.len() > MAX_BITS {
            return Err(Error::BitLimit);
        }
        if self.samples.is_empty() || self.samples.iter().any(|v| !v.is_finite()) {
            return Err(Invalid("expected a non-empty trace of finite voltages"));
        }
        validate_timing(self.ui_s, self.step_s, self.threshold_v)?;
        // Use sample coordinates from the start of the trace for coverage,
        // interpolation and crossing selection.
        let delay = sample_units(self.alignment_delay_s - self.first_sample_s, self.step_s);
        let last = (self.samples.len() - 1) as f64;
        if !delay.is_finite() || !(last * self.step_s).is_finite() {
            return Err(Invalid("waveform timing must be finite"));
        }
        let grid = phase_grid(self.ui_s, self.step_s)?;
        let ui = sample_units(self.ui_s, self.step_s);
        let reach = *grid.end() as f64;
        let centre = |k: usize| (k as f64 + 0.5).mul_add(ui, delay);
        let first_phase = centre(0) - reach;
        let last_phase = centre(self.bits.len().saturating_sub(1)) + reach;
        if !(first_phase * self.step_s).is_finite() || !(last_phase * self.step_s).is_finite() {
            return Err(Invalid("the phase window must have finite times"));
        }

        // Centres increase with the launch index, so the complete windows
        // form one contiguous range shared by all phases.
        let mut complete = (self.skip_bits..self.bits.len())
            .filter(|&k| centre(k) - reach >= 0.0 && centre(k) + reach <= last);
        let first_bit = complete
            .next()
            .ok_or(Invalid("no complete retained bits"))?;
        let last_bit = complete.next_back().unwrap_or(first_bit);
        let bits = &self.bits[first_bit..=last_bit];
        let ones = bits.iter().filter(|&&bit| bit).count();
        let zeros = bits.len() - ones;
        if ones == 0 || zeros == 0 {
            return Err(Invalid(
                "the complete retained bits must include a one and a zero",
            ));
        }

        Ok(Fold {
            delay,
            ui,
            grid,
            first_bit,
            last_bit,
            ones,
            zeros,
        })
    }

    fn inner(&self, fold: &Fold) -> Result<Vec<MeasuredPhase>, Error> {
        let Fold {
            delay,
            ui,
            first_bit,
            last_bit,
            ..
        } = *fold;
        let grid = fold.grid.clone();
        let centre = |k: usize| (k as f64 + 0.5).mul_add(ui, delay);
        let mut phases = Vec::with_capacity(grid.clone().count());
        for j in grid {
            let offset = j as f64;
            let (mut worst_one_v, mut worst_zero_v) = (f64::INFINITY, f64::NEG_INFINITY);
            for k in first_bit..=last_bit {
                let v = interpolate(self.samples, centre(k) + offset);
                if self.bits[k] {
                    worst_one_v = worst_one_v.min(v);
                } else {
                    worst_zero_v = worst_zero_v.max(v);
                }
            }
            let height_v = worst_one_v - worst_zero_v;
            if !height_v.is_finite() {
                return Err(Invalid("the waveform eye height overflows"));
            }
            phases.push(MeasuredPhase {
                offset_s: offset * self.step_s,
                worst_one_v,
                worst_zero_v,
                height_v,
            });
        }
        Ok(phases)
    }

    /// First crossing in a half-open interval of sample positions.
    fn first_crossing(&self, start: f64, end: f64, rising: bool) -> Option<f64> {
        let first = start.floor() as usize;
        let last = end.ceil() as usize;
        for i in first..last {
            let Some((fraction, edge_rising)) =
                Crossing::fraction_between(self.samples[i], self.samples[i + 1], self.threshold_v)
            else {
                continue;
            };
            let sample = i as f64;
            if edge_rising == rising && (start - sample..end - sample).contains(&fraction) {
                return Some(sample + fraction);
            }
        }
        None
    }
}

/// Positions are in sample units from the start of the trace.
struct Fold {
    delay: f64,
    ui: f64,
    grid: RangeInclusive<i64>,
    first_bit: usize,
    last_bit: usize,
    ones: usize,
    zeros: usize,
}

fn sample_units(time_s: f64, step_s: f64) -> f64 {
    let position = time_s / step_s;
    let half_step = (position * 2.0).round() / 2.0;
    // Recover whole and half steps when multiplying them by the step produced
    // the supplied timestamp. Division can otherwise put them one ULP off.
    if half_step * step_s == time_s {
        half_step
    } else {
        position
    }
}

impl CrossingSpread {
    fn of(mut offsets: impl Iterator<Item = f64>) -> Option<Self> {
        let first = offsets.next()?;
        let (mut earliest_s, mut latest_s, mut count) = (first, first, 1);
        for offset in offsets {
            earliest_s = earliest_s.min(offset);
            latest_s = latest_s.max(offset);
            count += 1;
        }
        Some(Self {
            earliest_s,
            latest_s,
            count,
            spread_s: latest_s - earliest_s,
        })
    }
}
