//! Rational functions fitted on the imaginary axis, and the coefficients
//! of their recursive convolution.
//!
//! A fitted function is `d + Σ cᵢ / (s + ωᵢ)`: a constant and real
//! first-order terms with poles `−ωᵢ` on a logarithmic grid over the
//! frequency band. The residues are the least-squares solution of the
//! function's samples on `s = jω`, with the value at DC held exactly.
//! Both the constant and the DC value are known limits of the functions
//! a line needs, so only the residues are unknown. Each term is a
//! completely monotone kernel `cᵢ·e^{−ωᵢt}`, which keeps the convolution
//! causal; whether the fitted two-port is passive is left to the fit's
//! accuracy, which the caller bounds and reports.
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
//! A = (eᶻ − 1 − z)/z²,   B = (eᶻ − (eᶻ − 1)/z)/z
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
        let magnitude = self.abs();
        Self::new(
            ((magnitude + self.re) / 2.0).sqrt(),
            ((magnitude - self.re) / 2.0).sqrt().copysign(self.im),
        )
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

/// The largest sum of residues a fit may have, relative to its
/// function's peak. Residues that large cancel on the frequency axis
/// but not under a step, whose piecewise-linear shape each pole weighs
/// by its own time constant: the convolution then rings.
pub(super) const RESIDUE_LIMIT: f64 = 100.0;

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
        // Σ zᵐ/(m + 2)! and Σ zᵐ·(m + 1)/(m + 2)!, the series of
        // (eᶻ − 1 − z)/z² and of eᶻ/z − (eᶻ − 1)/z².
        let (mut a, mut b) = (0.0, 0.0);
        let (mut power, mut factorial) = (1.0, 2.0);
        for m in 0..6 {
            a += power / factorial;
            b += power * (m + 1) as f64 / factorial;
            power *= z;
            factorial *= (m + 3) as f64;
        }
        (a, b)
    } else {
        let e = z.exp();
        ((e - 1.0 - z) / (z * z), e / z - (e - 1.0) / (z * z))
    }
}

/// The level below which a fading function is left to the `1/ω` tail of
/// Fit `function` over the band of angular frequencies `band` by the
/// least-squares residues of a logarithmic pole grid of `density` poles
/// per decade, with the constant `direct` and the value `dc` at DC
/// held exactly. The error is the largest distance from the fitted
/// function to the exact one over the band, relative to the exact
/// function's largest magnitude there.
///
pub(super) fn fit(
    band: (f64, f64),
    density: f64,
    function: impl Fn(f64) -> Cx,
    direct: f64,
    dc: f64,
) -> Fit {
    let (low, high) = band;
    let decades = (high / low).log10();
    let checks = ((decades * CHECK_PER_DECADE).ceil() as usize).max(8);
    let mut peak = 0.0_f64;
    for k in 0..=(checks * 4) {
        let omega = low * (high / low).powf(k as f64 / (checks * 4) as f64);
        peak = peak.max(function(omega).abs());
    }
    let samples = ((decades * SAMPLES_PER_DECADE).ceil() as usize).max(4);
    let omegas: Vec<f64> = (0..samples)
        .map(|k| low * (high / low).powf(k as f64 / samples as f64))
        .collect();
    let count = ((decades + BELOW + ABOVE) * density).ceil() as usize + 2;
    let poles: Vec<f64> = (0..count)
        .map(|i| low * 10f64.powf((i as f64 - 0.5) / density - BELOW))
        .collect();
    let (residues, _) = solve_fit(&poles, &omegas, &function, direct, dc);
    let function_fit = Rational {
        poles,
        dc: residues,
        direct,
    };
    // Measured four times as densely as the fit was made, so that a fit
    // swinging between its samples is caught.
    let mut error = 0.0_f64;
    for k in 0..=(checks * 4) {
        let omega = low * (high / low).powf(k as f64 / (checks * 4) as f64);
        error = error.max((function_fit.at(omega) - function(omega)).abs());
    }
    let residues = function_fit.dc.iter().map(|dc| dc.abs()).sum::<f64>();
    Fit {
        function: function_fit,
        error: if peak > 0.0 { error / peak } else { 0.0 },
        residues: if peak > 0.0 { residues / peak } else { 0.0 },
    }
}

/// The residues of `poles` that fit `function` over `omegas` in the
/// least-squares sense, with the constant `direct` and the value `dc`
/// at DC, and the DC they sum to.
fn solve_fit(
    poles: &[f64],
    omegas: &[f64],
    function: impl Fn(f64) -> Cx,
    direct: f64,
    dc: f64,
) -> (Vec<f64>, f64) {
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
    (residues, dc)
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
