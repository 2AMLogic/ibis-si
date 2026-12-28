//! Rational functions fitted on the imaginary axis, and the coefficients
//! of their recursive convolution.
//!
//! A fitted function is `d + Σ cᵢ / (s + ωᵢ)`: a constant and real
//! first-order terms with poles `−ωᵢ` on a logarithmic grid over the
//! frequency band. The residues are the least-squares solution of the
//! function's samples on `s = jω`, with the value at DC held exactly.
//! Both the constant and the DC value are known limits of the functions
//! a line needs, so only the residues are unknown. Each kernel
//! `cᵢ·e^{−ωᵢt}` decays causally. The solver checks passivity on the
//! resulting discrete two-port, including its delay.
//!
//! The convolution of such a function with a signal held piecewise
//! linear between samples is exact by recursion: A. Semlyen and A.
//! Dabuleanu, “Shunt compensation and the voltage stabilisation of a
//! transmission line”, IEEE Trans. Power Apparatus and Systems 94(2),
//! 1975, pp. 507–514, where the history term of each pole carries the
//! exponential of its pole times the step, and the two integrals below
//! weight the previous and the new sample. With `z = −ωᵢ·Δt`,
//!
//! ```text
//! x(k) = eᶻ·x(k−1) + cᵢ·Δt·(A·v(k−1) + B·v(k))
//! A = (eᶻ − (eᶻ − 1)/z)/z,   B = (eᶻ − 1 − z)/z²
//! ```
//!
//! and for a constant `v` the term settles at `cᵢ·v/ωᵢ`, its share of
//! the DC value.

use std::ops::{Add, AddAssign, Div, Mul, Neg, Sub};

/// A complex number in rectangular form.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Cx {
    pub re: f64,
    pub im: f64,
}

impl Cx {
    pub fn new(re: f64, im: f64) -> Self {
        Self { re, im }
    }

    pub fn abs(self) -> f64 {
        self.re.hypot(self.im)
    }

    /// The principal square root.
    pub fn sqrt(self) -> Self {
        if self.re == 0.0 && self.im == 0.0 {
            return Self::new(0.0, 0.0);
        }
        // Compute the larger component first. For a low-loss line ZY
        // is almost negative real, so |ZY| + Re(ZY) loses the attenuation.
        let larger = (0.5 * self.abs() + 0.5 * self.re.abs()).sqrt();
        if self.re >= 0.0 {
            Self::new(larger, self.im / (2.0 * larger))
        } else {
            Self::new(self.im.abs() / (2.0 * larger), larger.copysign(self.im))
        }
    }

    pub fn exp(self) -> Self {
        let scale = self.re.exp();
        Self::new(scale * self.im.cos(), scale * self.im.sin())
    }
}

impl Add for Cx {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self::new(self.re + rhs.re, self.im + rhs.im)
    }
}

impl Sub for Cx {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        Self::new(self.re - rhs.re, self.im - rhs.im)
    }
}

impl Mul for Cx {
    type Output = Self;
    fn mul(self, rhs: Self) -> Self {
        Self::new(
            self.re * rhs.re - self.im * rhs.im,
            self.re * rhs.im + self.im * rhs.re,
        )
    }
}

impl Div for Cx {
    type Output = Self;
    fn div(self, rhs: Self) -> Self {
        let denominator = rhs.re * rhs.re + rhs.im * rhs.im;
        Self::new(
            (self.re * rhs.re + self.im * rhs.im) / denominator,
            (self.im * rhs.re - self.re * rhs.im) / denominator,
        )
    }
}

impl Mul<f64> for Cx {
    type Output = Self;
    fn mul(self, rhs: f64) -> Self {
        Self::new(self.re * rhs, self.im * rhs)
    }
}

impl Neg for Cx {
    type Output = Self;
    fn neg(self) -> Self {
        Self::new(-self.re, -self.im)
    }
}

impl AddAssign for Cx {
    fn add_assign(&mut self, rhs: Self) {
        self.re += rhs.re;
        self.im += rhs.im;
    }
}

/// A fitted function `direct + Σ dcᵢ·ωᵢ / (s + ωᵢ)`, where `dcᵢ` is the
/// term's share of the value at DC.
#[derive(Debug, PartialEq)]
pub(super) struct Rational {
    pub poles: Vec<f64>,
    pub dc: Vec<f64>,
    pub direct: f64,
}

/// One pole's recursive convolution over intervals of `dt`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Term {
    /// The factor on the previous value, `e^{−ωᵢ·dt}`.
    pub e: f64,
    /// The weight of the signal at the start of the interval.
    pub before: f64,
    /// The weight of the signal at the end of the interval.
    pub after: f64,
    /// The settled value per unit of a constant signal, `dcᵢ`.
    pub settled: f64,
}

/// A fit with the largest error it showed over its band, and the size
/// of its residues.
#[derive(Debug, PartialEq)]
pub(super) struct Fit {
    pub function: Rational,
    /// The largest distance from the fitted function to the exact one
    /// over the band, relative to the exact function's largest magnitude
    /// there.
    pub error: f64,
    /// The residues' magnitudes summed, relative to that same peak.
    pub residues: f64,
}

impl Fit {
    pub fn constant(value: f64) -> Self {
        Self {
            function: Rational {
                direct: value,
                poles: Vec::new(),
                dc: Vec::new(),
            },
            error: 0.0,
            residues: 0.0,
        }
    }
}

/// Poles per decade of frequency to try, in order, until a fit meets
/// its tolerance.
pub(super) const DENSITIES: [f64; 2] = [8.0, 16.0];
/// Decades of poles below the band, through which each function bends to
/// its value at DC.
const BELOW: f64 = 4.0;
/// Decades of poles above the band, through which each function settles
/// to its limit at infinite frequency.
const ABOVE: f64 = 1.0;
/// The ridge on the residues, relative to their columns' norms.
const RIDGE: f64 = 1e-12;
/// Samples per decade of frequency in the least-squares problem.
const SAMPLES_PER_DECADE: f64 = 24.0;
/// Samples per decade on which the error is measured.
const CHECK_PER_DECADE: f64 = 96.0;
/// The weight of the equation holding the DC value, against rows of
/// unit scale.
const DC_WEIGHT: f64 = 1e6;
/// Below this, `|z|` uses the series for the two integrals.
const SMALL: f64 = 0.01;

impl Rational {
    /// The function at `s = jω`.
    pub fn at(&self, omega: f64) -> Cx {
        let mut value = Cx::new(self.direct, 0.0);
        for (&pole, &dc) in self.poles.iter().zip(&self.dc) {
            let residue = dc * pole;
            let denominator = pole * pole + omega * omega;
            value.re += residue * pole / denominator;
            value.im -= residue * omega / denominator;
        }
        value
    }

    /// The function's value at DC.
    pub fn at_dc(&self) -> f64 {
        self.direct + self.dc.iter().sum::<f64>()
    }

    /// The recursive convolution of the function with a signal sampled
    /// every `dt`: one term per pole, and the conductance the signal
    /// sees at the interval's end.
    pub fn terms(&self, dt: f64) -> (f64, Vec<Term>) {
        let terms: Vec<_> = self
            .poles
            .iter()
            .zip(&self.dc)
            .map(|(&pole, &dc)| {
                let z = -pole * dt;
                let (before, after) = integrals(z);
                let scale = dc * pole * dt;
                Term {
                    e: z.exp(),
                    before: scale * before,
                    after: scale * after,
                    settled: dc,
                }
            })
            .collect();
        (
            self.direct + terms.iter().map(|term| term.after).sum::<f64>(),
            terms,
        )
    }
}

/// The two integrals of `e^{z(1−λ)}` against a signal rising linearly
/// from `before` to `after` over the interval, in units of the interval.
fn integrals(z: f64) -> (f64, f64) {
    if z.abs() < SMALL {
        let (mut before, mut after) = (0.0, 0.0);
        let (mut power, mut factorial) = (1.0, 2.0);
        for m in 0..6 {
            before += power * (m + 1) as f64 / factorial;
            after += power / factorial;
            power *= z;
            factorial *= (m + 3) as f64;
        }
        (before, after)
    } else {
        let mean = z.exp_m1() / z;
        ((z.exp() - mean) / z, (mean - 1.0) / z)
    }
}

/// Fit `function` over the angular frequencies in `support` by the
/// least-squares residues of a logarithmic pole grid of `density` poles
/// per decade, with the constant `direct` and the value `dc` at DC
/// held exactly. The error is the largest distance from the fitted
/// function to the exact one over the band, relative to the exact
/// function's largest magnitude there.
pub(super) fn fit(
    band: (f64, f64),
    support: (f64, f64),
    density: f64,
    function: impl Fn(f64) -> Cx,
    direct: f64,
    dc: f64,
) -> Fit {
    let (low, high) = support;
    let decades = (high / low).log10();
    let samples = ((decades * SAMPLES_PER_DECADE).ceil() as usize).max(4);
    let omegas: Vec<f64> = (0..samples)
        .map(|k| low * (high / low).powf(k as f64 / samples as f64))
        .collect();
    let count = ((decades + BELOW + ABOVE) * density).ceil() as usize + 2;
    let poles: Vec<f64> = (0..count)
        .map(|i| low * 10f64.powf((i as f64 - 0.5) / density - BELOW))
        .collect();
    let residues = solve_fit(&poles, &omegas, &function, direct, dc);
    let function_fit = Rational {
        poles,
        dc: residues,
        direct,
    };
    let (peak, error) = measure(band, |omega| function_fit.at(omega), function);
    let residues = function_fit.dc.iter().map(|dc| dc.abs()).sum::<f64>();
    let relative = |value| if value == 0.0 { 0.0 } else { value / peak };
    Fit {
        function: function_fit,
        error: relative(error),
        residues: relative(residues),
    }
}

/// The exact function's largest magnitude over `band`, and the largest
/// distance from `approximation` to it there, on a grid denser than the
/// fit's samples and including both ends.
pub(super) fn measure(
    band: (f64, f64),
    approximation: impl Fn(f64) -> Cx,
    exact: impl Fn(f64) -> Cx,
) -> (f64, f64) {
    let (low, high) = band;
    let checks = (((high / low).log10() * CHECK_PER_DECADE).ceil() as usize).max(8) * 4;
    let mut peak = 0.0_f64;
    let mut error = 0.0_f64;
    for k in 0..=checks {
        let omega = low * (high / low).powf(k as f64 / checks as f64);
        let exact = exact(omega);
        let magnitude = exact.abs();
        let distance = (approximation(omega) - exact).abs();
        if !distance.is_finite() || !magnitude.is_finite() {
            error = f64::INFINITY;
            break;
        }
        peak = peak.max(magnitude);
        error = error.max(distance);
    }
    (peak, error)
}

/// The residues of `poles` that fit `function` over `omegas` in the
/// least-squares sense, with the constant `direct` and the value `dc`
/// at DC.
fn solve_fit(
    poles: &[f64],
    omegas: &[f64],
    function: impl Fn(f64) -> Cx,
    direct: f64,
    dc: f64,
) -> Vec<f64> {
    let unknowns = poles.len();
    let mut rows = Vec::with_capacity((2 * omegas.len() + 1 + unknowns) * unknowns);
    let mut target = Vec::with_capacity(2 * omegas.len() + 1 + unknowns);
    for &omega in omegas {
        let value = function(omega);
        for real in [true, false] {
            for &pole in poles {
                // dcᵢ·ωᵢ/(jω + ωᵢ) has the real part dcᵢ·ωᵢ²/(ωᵢ² + ω²) and the imaginary part −dcᵢ·ωᵢω/(ωᵢ² + ω²).
                let denominator = pole * pole + omega * omega;
                rows.push(if real {
                    pole * pole / denominator
                } else {
                    -pole * omega / denominator
                });
            }
            target.push(if real { value.re - direct } else { value.im });
        }
    }
    rows.extend(std::iter::repeat_n(DC_WEIGHT, unknowns));
    target.push(DC_WEIGHT * (dc - direct));
    // Nearly dependent columns admit large residues that cancel on the
    // samples: the ridge, scaled to each column, selects the small ones.
    for (i, &pole) in poles.iter().enumerate() {
        let norm: f64 = omegas
            .iter()
            .map(|&omega| {
                let denominator = pole * pole + omega * omega;
                (pole * pole / denominator).abs() + (pole * omega / denominator).abs()
            })
            .sum();
        for j in 0..unknowns {
            rows.push(if i == j { (RIDGE * norm).sqrt() } else { 0.0 });
        }
        target.push(0.0);
    }
    let mut residues = least_squares(&rows, &target, unknowns);
    // Hold the DC value exactly, through the lowest pole.
    let missing = (dc - direct) - residues.iter().sum::<f64>();
    residues[0] += missing;
    residues
}

/// The least-squares solution of `rows · x = target`, with `unknowns`
/// columns, by Householder transformations.
fn least_squares(rows: &[f64], target: &[f64], unknowns: usize) -> Vec<f64> {
    let width = unknowns;
    let count = rows.len() / width;
    let mut a: Vec<f64> = rows.to_vec();
    let mut b: Vec<f64> = target.to_vec();
    for j in 0..width {
        // The Householder vector of column j below the diagonal.
        let mut norm = 0.0_f64;
        for i in j..count {
            norm = norm.hypot(a[i * width + j]);
        }
        if norm == 0.0 {
            continue;
        }
        let head = a[j * width + j];
        let alpha = if head >= 0.0 { -norm } else { norm };
        // v = x − alpha·e₁, with the head replaced to save a vector.
        let mut v = vec![0.0; count - j];
        v[0] = head - alpha;
        for (i, slot) in v.iter_mut().enumerate().skip(1) {
            *slot = a[(j + i) * width + j];
        }
        let square = v.iter().map(|x| x * x).sum::<f64>();
        if square == 0.0 {
            continue;
        }
        let beta = 2.0 / square;
        // Reflect the remaining columns and the target.
        for column in j..width {
            let mut dot = 0.0;
            for (i, &vi) in v.iter().enumerate() {
                dot += vi * a[(j + i) * width + column];
            }
            let factor = beta * dot;
            for (i, &vi) in v.iter().enumerate() {
                a[(j + i) * width + column] -= factor * vi;
            }
        }
        let mut dot = 0.0;
        for (i, &vi) in v.iter().enumerate() {
            dot += vi * b[j + i];
        }
        let factor = beta * dot;
        for (i, &vi) in v.iter().enumerate() {
            b[j + i] -= factor * vi;
        }
    }
    let mut x = vec![0.0; width];
    for i in (0..width).rev() {
        let diagonal = a[i * width + i];
        if diagonal.abs() <= f64::EPSILON {
            continue;
        }
        let mut sum = b[i];
        for j in i + 1..width {
            sum -= a[i * width + j] * x[j];
        }
        x[i] = sum / diagonal;
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unit_pole_integrates_a_rising_ramp() {
        let filter = Rational {
            poles: vec![1.0],
            dc: vec![1.0],
            direct: 0.0,
        };
        for dt in [1.0, 0.001] {
            let (gain, terms) = filter.terms(dt);
            // x' + x = t/dt from rest. Only the new endpoint contributes.
            let expected = 1.0 + (-dt).exp_m1() / dt;
            assert!(
                (gain - expected).abs() < 1e-14,
                "{dt}: {gain} vs {expected}"
            );
            assert!((terms[0].before + gain + (-dt).exp_m1()).abs() < 1e-14);
        }
    }
}
