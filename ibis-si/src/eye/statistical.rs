//! Statistical eye of a linear two-level link driven by independent,
//! equiprobable bits. Pulse scaling, interpolation, phase offsets and width
//! follow the [peak-distortion analysis](super). The method of convolving
//! cursor voltage distributions follows V. Stojanović and M. Horowitz,
//! [“Modeling and analysis of high-speed links”](https://doi.org/10.1109/CICC.2003.1249467),
//! IEEE CICC, 2003, pp. 589–594.
//!
//! # Voltage and timing model
//!
//! At a fixed time, condition on the main bit. Starting at the highest
//! zero or lowest one voltage, flipping each side bit moves the level
//! inward on its rail by either zero or the absolute cursor voltage,
//! each with probability 1/2. Convolving these two-point distributions
//! gives the same distribution of distances for both rails. We round
//! each distance increment to the nearest multiple of `bin_width_v`.
//! When mixing sampling times we also round each rail origin relative
//! to the first time's origin. For `n` nonzero side cursors the coupled
//! exact and binned voltages differ by at most `(n+1) * bin_width_v / 2`
//! apart from floating-point arithmetic. The report takes the maximum
//! over phases and timing samples. At a single sampling time both
//! worst-case voltages are represented exactly as in peak distortion.
//!
//! All cursors are sampled at the *same* displaced receiver time. The
//! offset is the sum of independent Gaussian random jitter and bounded
//! deterministic jitter (dual Dirac, equal weights at ± the amplitude).
//! The main bit keeps its identity even across a UI boundary. Gaussian
//! timing offsets are rounded to the nearest 1/32 of a timing standard
//! deviation and clipped at ±10 standard deviations. Each cell receives
//! its Gaussian probability, including both exterior tails in the end
//! cells. Inside this range the time error is at most σt/64. Outside
//! it the total probability is below 1.6e-23. Steep edges or threshold
//! crossings inside a cell can affect BER. The bounded offsets are
//! applied directly. Additive, independent Gaussian voltage noise is
//! integrated analytically at each voltage bin. This model assumes an
//! ideal sampling clock apart from the specified receiver jitter and
//! independent data. Transmitter edge jitter, crosstalk, coding and
//! clock recovery require other models.
//!
//! # BER and contours
//!
//! At threshold T, count a zero at or above T and a one at or below T as
//! errors (a tie on either rail fails). The bathtub reports both conditional
//! error probabilities and their equiprobable mean. The contour uses a
//! per-rail error budget: **each** conditional error must be at most the
//! requested BER, which bounds the mean. The zero and one boundaries are
//! the limiting thresholds for their respective tails. With discrete
//! voltage, a boundary at a probability jump itself fails if the jump
//! takes the tail above budget. With Gaussian noise, we bisect the direct
//! lower-tail mixture until the bracketing voltages coincide or are
//! adjacent representable values.
//! An interval where the floating-point CDF equals the target is treated
//! as meeting the budget.
//!
//! Height is the greatest signed difference (one boundary minus zero
//! boundary), with the peak analysis's phase tie rule. Width is the
//! widest consecutive run meeting both tail budgets at the requested
//! receiver threshold. Both use every phase. Contour slices supply both
//! boundary voltages, including where they cross in a closed eye.
//! The point cap counts two points per slice. For a single slice we keep
//! the best phase. For two or more, we take equally spaced indices rounded
//! down, including both ends. A cap below two omits the contour.
//!
//! A report serializes at most [`super::MAX_PHASES`] bathtub entries and
//! [`MAX_RATES`] eyes. Each contour contains at most one slice per phase.
//! A cursor convolution or a mixed rail exceeding [`MAX_VOLTAGE_BINS`]
//! returns an error. Increasing `bin_width_v` allows a wider voltage range
//! at the expense of resolution.
//!
//! ```
//! use ibis_si::eye::{Request, statistical::Options};
//! let pulse = Request {
//!     samples: &[0.0, 1.0, 0.0], step_s: 1e-12, ui_s: 4e-12,
//!     low_v: 0.0, high_v: 1.0, threshold_v: 0.5,
//! };
//! let eye = pulse.statistical(&Options {
//!     bers: &[1e-6, 1e-12], bin_width_v: 0.001, noise_sigma_v: 0.02,
//!     random_jitter_sigma_s: 0.0, deterministic_jitter_s: 0.0,
//!     max_contour_points: 6,
//! })?;
//! assert!(eye.eyes[0].height_v > eye.eyes[1].height_v);
//! let json = serde_json::to_string(&eye)?;
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use super::{Error, Pulse, Request, Width};
use serde::Serialize;
use std::collections::BTreeMap;
use std::f64::consts::FRAC_1_SQRT_2;

use Error::Invalid;

/// Maximum number of requested rates per report.
pub const MAX_RATES: usize = 16;
/// Maximum length of a cursor convolution or occupied bins of a mixed rail.
pub const MAX_VOLTAGE_BINS: usize = 16_384;

#[derive(Clone, Copy, Debug)]
pub struct Options<'a> {
    /// One to [`MAX_RATES`] probabilities strictly between zero and one half.
    pub bers: &'a [f64],
    /// Positive spacing of the voltage histogram, in volts.
    pub bin_width_v: f64,
    /// RMS additive receiver noise in volts.
    pub noise_sigma_v: f64,
    /// RMS Gaussian sampling-time jitter in seconds.
    pub random_jitter_sigma_s: f64,
    /// Amplitude (half the peak-to-peak separation) of bounded jitter, in seconds.
    pub deterministic_jitter_s: f64,
    /// Maximum number of contour points per BER, across both rails.
    pub max_contour_points: usize,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Report {
    pub peak_time_s: f64,
    /// Worst accumulated voltage binning error, in volts.
    pub bin_error_v: f64,
    /// Errors at the receiver threshold, in phase order (up to [`super::MAX_PHASES`]).
    pub bathtub: Vec<Decision>,
    /// One eye per requested BER, in request order.
    pub eyes: Vec<Eye>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Decision {
    pub offset_s: f64,
    pub zero_error: f64,
    pub one_error: f64,
    /// Mean of the two conditional errors.
    pub ber: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Eye {
    pub target_ber: f64,
    /// Best phase index in [`Report::bathtub`].
    pub best: usize,
    pub height_v: f64,
    pub width: Width,
    pub contour: Vec<ContourSlice>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct ContourSlice {
    pub offset_s: f64,
    pub zero_v: f64,
    pub one_v: f64,
}

fn finite(value: f64, message: &'static str) -> Result<f64, Error> {
    value.is_finite().then_some(value).ok_or(Invalid(message))
}

impl Options<'_> {
    fn validate(&self) -> Result<(), Error> {
        if self.bers.is_empty() || self.bers.len() > MAX_RATES {
            return Err(Invalid("expected between 1 and 16 BER targets"));
        }
        if self.bers.iter().any(|&p| !(0.0 < p && p < 0.5)) {
            return Err(Invalid("BER targets must lie between zero and one half"));
        }
        if !(self.bin_width_v.is_finite() && self.bin_width_v > 0.0) {
            return Err(Invalid("bin_width_v must be finite and positive"));
        }
        if [
            self.noise_sigma_v,
            self.random_jitter_sigma_s,
            self.deterministic_jitter_s,
        ]
        .iter()
        .any(|x| !x.is_finite() || *x < 0.0)
        {
            return Err(Invalid("noise and jitter must be finite and nonnegative"));
        }
        Ok(())
    }

    fn timing(&self) -> Vec<(f64, f64)> {
        let mut offsets = Vec::new();
        let mut add = |t, mass| {
            if self.deterministic_jitter_s == 0.0 {
                offsets.push((t, mass));
            } else {
                offsets.push((t - self.deterministic_jitter_s, mass * 0.5));
                offsets.push((t + self.deterministic_jitter_s, mass * 0.5));
            }
        };
        if self.random_jitter_sigma_s == 0.0 {
            add(0.0, 1.0);
        } else {
            // Subtract survival probabilities on the positive side to retain
            // small cell masses in both tails even where the CDF rounds to 1.
            const PER_SIGMA: i32 = 32;
            const LAST: i32 = 10 * PER_SIGMA;
            let unit = 1.0 / f64::from(PER_SIGMA);
            add(0.0, libm::erf(0.5 * unit * FRAC_1_SQRT_2));
            for k in 1..=LAST {
                let z = f64::from(k) * unit;
                let left = normal_tail(z - unit * 0.5);
                let right = if k == LAST {
                    0.0
                } else {
                    normal_tail(z + unit * 0.5)
                };
                let t = self.random_jitter_sigma_s * z;
                add(-t, left - right);
                add(t, left - right);
            }
        }
        offsets
    }
}

fn normal_tail(z: f64) -> f64 {
    0.5 * libm::erfc(z * FRAC_1_SQRT_2)
}

/// PMF of inward distance from either worst level, in whole voltage bins.
fn distances(shifts: &mut [usize]) -> Result<Vec<f64>, Error> {
    let mut mass = vec![1.0];
    // Small shifts first keep the intermediate histograms short.
    shifts.sort_unstable();
    for &shift in shifts.iter().filter(|&&s| s != 0) {
        let len = mass.len();
        if shift > MAX_VOLTAGE_BINS - len {
            return Err(Invalid("cursor convolution too wide: increase bin_width_v"));
        }
        mass.resize(len + shift, 0.0);
        for i in (0..len).rev() {
            mass[i] *= 0.5;
            mass[i + shift] += mass[i];
        }
    }
    Ok(mass)
}

/// The zero rail uses -V and the one rail +V, so even tiny errors on either
/// rail can be evaluated directly as lower tails without subtracting from 1.
#[derive(Default)]
struct Histogram {
    origin: Option<f64>,
    bins: BTreeMap<i64, f64>,
}

impl Histogram {
    fn mix(&mut self, edge: f64, pmf: &[f64], weight: f64, step: f64) -> Result<(), Error> {
        let origin = *self.origin.get_or_insert(edge);
        let shift = ((edge - origin) / step).round();
        // Leave enough exact integer range for every index of the PMF.
        if shift.abs() > (1u64 << 52) as f64 {
            return Err(Invalid("timing mixture spans too many bin widths"));
        }
        for (i, &p) in pmf.iter().enumerate().filter(|(_, p)| **p > 0.0) {
            *self.bins.entry(shift as i64 + i as i64).or_default() += weight * p;
        }
        if self.bins.len() > MAX_VOLTAGE_BINS {
            return Err(Invalid(
                "too many occupied voltage bins: increase bin_width_v",
            ));
        }
        Ok(())
    }

    fn rail(self, step: f64) -> Result<Rail, Error> {
        let origin = self.origin.unwrap();
        let atoms = self
            .bins
            .into_iter()
            .map(|(i, p)| {
                let level = finite((i as f64).mul_add(step, origin), "voltage bins overflow")?;
                Ok((level, p))
            })
            .collect::<Result<_, Error>>()?;
        Ok(Rail { atoms })
    }
}

struct Rail {
    /// Sorted by voltage, before addition of independent Gaussian noise.
    atoms: Vec<(f64, f64)>,
}

impl Rail {
    fn cdf(&self, threshold: f64, sigma: f64) -> f64 {
        let sum: f64 = if sigma == 0.0 {
            self.atoms
                .iter()
                .take_while(|(v, _)| *v <= threshold)
                .map(|(_, p)| p)
                .sum()
        } else {
            self.atoms
                .iter()
                .map(|(v, p)| p * normal_tail((v - threshold) / sigma))
                .sum()
        };
        sum.min(1.0)
    }

    fn boundary(&self, target: f64, sigma: f64) -> Result<f64, Error> {
        if sigma == 0.0 {
            let mut total = 0.0;
            for &(v, p) in &self.atoms {
                total += p;
                if total > target {
                    return Ok(v);
                }
            }
            return Err(Invalid("conditional probability mass is below the target"));
        }
        // Q(40) underflows even for the smallest positive f64 target.
        let mut lo = finite(
            self.atoms[0].0 - 40.0 * sigma,
            "noise tail overflows voltage range",
        )?;
        let mut hi = self.atoms.last().unwrap().0;
        loop {
            let mid = lo.midpoint(hi);
            if mid == lo || mid == hi {
                return Ok(mid);
            }
            if self.cdf(mid, sigma) <= target {
                lo = mid;
            } else {
                hi = mid;
            }
        }
    }
}

impl Request<'_> {
    /// Statistical eyes and bathtub on the [peak analysis](Self::analyse)'s phase grid.
    pub fn statistical(&self, options: &Options<'_>) -> Result<Report, Error> {
        options.validate()?;
        let (pulse, grid) = self.prepare()?;
        let timing = options.timing();
        let mut bathtub = Vec::with_capacity(grid.len());
        let mut contours = vec![Vec::new(); options.bers.len()];
        let mut bin_error_v = 0.0_f64;

        for j in grid.sample_offsets() {
            let offset_s = j as f64 * grid.step;
            let (zero, one, error) = self.rails(&pulse, pulse.time_at(j), options, &timing)?;
            bin_error_v = bin_error_v.max(error);
            let zero_error = zero.cdf(-self.threshold_v, options.noise_sigma_v);
            let one_error = one.cdf(self.threshold_v, options.noise_sigma_v);
            bathtub.push(Decision {
                offset_s,
                zero_error,
                one_error,
                ber: 0.5 * (zero_error + one_error),
            });
            for (contour, &target) in contours.iter_mut().zip(options.bers) {
                let zero_v = -zero.boundary(target, options.noise_sigma_v)?;
                let one_v = one.boundary(target, options.noise_sigma_v)?;
                finite(one_v - zero_v, "eye height overflows voltage range")?;
                contour.push(ContourSlice {
                    offset_s,
                    zero_v,
                    one_v,
                });
            }
        }
        let eyes = contours
            .into_iter()
            .zip(options.bers)
            .map(|(slices, &target)| {
                let best = grid.best(slices.iter().map(|s| s.one_v - s.zero_v));
                let height_v = slices[best].one_v - slices[best].zero_v;
                let width = grid.width(
                    self.threshold_v,
                    bathtub
                        .iter()
                        .map(|b| b.zero_error <= target && b.one_error <= target),
                );
                finite(width.width_s, "eye width overflows time range")?;
                Ok(Eye {
                    target_ber: target,
                    best,
                    height_v,
                    width,
                    contour: thin(&slices, best, options.max_contour_points),
                })
            })
            .collect::<Result<_, Error>>()?;
        Ok(Report {
            peak_time_s: pulse.time_at(0),
            bin_error_v,
            bathtub,
            eyes,
        })
    }

    fn rails(
        &self,
        pulse: &Pulse<'_>,
        time: f64,
        options: &Options<'_>,
        timing: &[(f64, f64)],
    ) -> Result<(Rail, Rail, f64), Error> {
        let step = options.bin_width_v;
        let swing = self.high_v - self.low_v;
        let mut zero = Histogram::default();
        let mut one = Histogram::default();
        let mut max_roundings = 0;
        for &(offset, weight) in timing {
            let shifted = finite(time + offset, "jittered time must be finite")?;
            let mut shifts = Vec::new();
            let phase = self.phase(pulse, shifted, 0.0, &[], |p| {
                shifts.push((p.abs() * swing / step).round() as usize);
            })?;
            max_roundings = max_roundings.max(shifts.len() + usize::from(timing.len() > 1));
            let pmf = distances(&mut shifts)?;
            zero.mix(-phase.worst_zero_v, &pmf, weight, step)?;
            one.mix(phase.worst_one_v, &pmf, weight, step)?;
        }
        let error = finite(
            (0.5 * max_roundings as f64) * step,
            "voltage bin error overflows",
        )?;
        Ok((zero.rail(step)?, one.rail(step)?, error))
    }
}

fn thin(slices: &[ContourSlice], best: usize, cap: usize) -> Vec<ContourSlice> {
    let count = slices.len().min(cap / 2);
    match count {
        0 => Vec::new(),
        1 => vec![slices[best]],
        _ => (0..count)
            .map(|i| slices[i * (slices.len() - 1) / (count - 1)])
            .collect(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mass_is_conserved_before_evaluating_either_tail() {
        let r = Request {
            samples: &[0.0, 0.26, -0.5, 0.7, 1.0, 0.5, -0.2, 0.45, -0.3, 0.0],
            step_s: 1.0,
            ui_s: 2.5,
            low_v: -0.1,
            high_v: 1.2,
            threshold_v: 0.55,
        };
        let (pulse, grid) = r.prepare().unwrap();
        for (sigma, amplitude) in [(0.0, 0.0), (0.125, 0.0), (0.0, 0.25), (0.125, 0.25)] {
            let opt = Options {
                bers: &[1e-4],
                bin_width_v: 0.03,
                noise_sigma_v: 0.02,
                random_jitter_sigma_s: sigma,
                deterministic_jitter_s: amplitude,
                max_contour_points: 10,
            };
            let timing = opt.timing();
            for j in grid.sample_offsets() {
                let (zero, one, _) = r.rails(&pulse, pulse.time_at(j), &opt, &timing).unwrap();
                for rail in [zero, one] {
                    let total: f64 = rail.atoms.iter().map(|(_, p)| p).sum();
                    assert!((total - 1.0).abs() < 1e-12, "mass = {total}");
                }
            }
        }
    }
}
