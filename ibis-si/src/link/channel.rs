//! An N-port rational admittance between named nodes: its input checks,
//! its passivity certificate, its DC value and its time stepping.
//!
//! # Model
//!
//! Port `k` is the voltage from node `ports[k]` to ground, and the currents
//! into the ports are `I = Y(s)·V` with
//!
//! ```text
//! Y(s) = D + s·E + Σₘ Rₘ/(s − pₘ)
//! ```
//!
//! `D` in siemens and `E` in farads are real symmetric, the residues `Rₘ`
//! in siemens per second are symmetric and the poles `pₘ` are in radians
//! per second with `Re pₘ < 0`. Real poles have real residues, and both
//! members of a conjugate pair are listed. These are the terms, units and
//! conventions of `sparam`'s `RationalAdmittance`: [`Channel::d`] is its
//! `direct()`, [`Channel::e`] its `proportional()`, and pole `m` of
//! [`Channel::poles`] holds `poles()[m]` and `residues()[m]`.
//!
//! # Passivity
//!
//! The model is passive when `E` is positive semidefinite, the poles are
//! stable and the Hermitian part of `Y(jω)`, here `Re Y(jω)`, is positive
//! semidefinite for every `ω ∈ [0, ∞]`. The last is certified over the
//! whole axis, not sampled: frequency is scaled by the geometric mean of
//! the pole magnitudes, and `ω ∈ [0, 1]` and `u = 1/ω ∈ [0, 1]` are each
//! subdivided until every interval is proven. On an interval of centre `c`
//! and half-width `h`, Taylor's theorem gives
//!
//! ```text
//! H(c + t) ⪰ H(c) + t·H′(c) − (h²/2)·sup‖H″‖·I,   |t| ≤ h
//! ```
//!
//! whose right side is affine in `t`, so it is enough to test `t = ±h` by
//! Cholesky factorization; `sup‖H″‖` follows from each pole's distance to
//! the interval. The certificate allows `Re Y(jω) ⪰ −τ·I`, with `τ` equal
//! to 1e-9 of `‖D‖ + Σ‖Rₘ/pₘ‖` (Frobenius norms), so that lossless modes
//! and zeros at DC or infinity pass despite rounding. Directions no term
//! of `Re Y` acts on, such as the common mode of a series element, are
//! removed first. A model with `Re Y` below `−τ` somewhere is refused, and
//! so is one the subdivision cannot prove within its bound on intervals.
//! The latter can happen to a passive model whose `Re Y` is singular at
//! every frequency in a direction that turns with frequency.
//!
//! # Time stepping
//!
//! Each state `x′ = p·x + v` and the capacitance `E` advance by the
//! implicit midpoint rule, as every other element of the link does. Over
//! one step the channel is then the conductance matrix `Y(2/Δt)` beside a
//! current source from its states. That rule maps the right half plane
//! outside the unit circle, so a passive model stays passive at any step.
//! At DC the channel is `Y(0) = D − Σₘ Rₘ/pₘ`, and each state rests at
//! `−v/p`. See B. Gustavsen and A. Semlyen, “Rational approximation of
//! frequency domain responses by vector fitting”, IEEE Trans. Power
//! Delivery 14(3), 1999, for the form of the model, and B. D. O. Anderson
//! and S. Vongpanitlerd, “Network Analysis and Synthesis”, 1973, for
//! positive-real matrices.

use serde::{Deserialize, Serialize};

use super::fit::Cx;
use super::Error;

/// The most ports one [`Channel`] may have.
pub const MAX_CHANNEL_PORTS: usize = 8;

/// The most poles one [`Channel`] may list, counting both members of each
/// conjugate pair.
pub const MAX_CHANNEL_POLES: usize = 64;

/// The most channels in one link.
pub const MAX_CHANNELS: usize = 64;

/// The certificate's tolerance on `Re Y`, relative to the model's size.
const TOLERANCE: f64 = 1e-9;
/// The most frequency intervals one certificate may examine.
const MAX_INTERVALS: usize = 1 << 19;

/// A passive rational-admittance macromodel `Y(s) = D + s·E + Σ R/(s − p)`
/// joining named nodes: see the [`link`](crate::link) module documentation.
///
/// The terms are those of `sparam`'s `RationalAdmittance`, so a fitted
/// model carries over field by field: [`Channel::d`] is its `direct()`,
/// [`Channel::e`] its `proportional()`, and entry `m` of [`Channel::poles`]
/// holds `poles()[m]` and `residues()[m]`, both members of a conjugate pair
/// listed. The port names are this crate's addition, in matrix row order.
#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Channel {
    /// The node of each port, in the order of the matrices' rows: 1 to
    /// [`MAX_CHANNEL_PORTS`] distinct names.
    pub ports: Vec<String>,
    /// The direct term `D` in siemens, row by row.
    pub d: Vec<Vec<f64>>,
    /// The proportional term `E` in farads, row by row.
    pub e: Vec<Vec<f64>>,
    /// At most [`MAX_CHANNEL_POLES`] poles with their residues.
    #[serde(default)]
    pub poles: Vec<Pole>,
}

/// One pole of a [`Channel`] and its residue matrix.
#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Pole {
    /// The real part in radians per second, negative.
    pub re_rad_s: f64,
    /// The imaginary part in radians per second, zero for a real pole.
    #[serde(default)]
    pub im_rad_s: f64,
    /// The real part of the residue matrix in siemens per second.
    pub residue_re: Vec<Vec<f64>>,
    /// Its imaginary part. Empty, the default, for zero.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub residue_im: Vec<Vec<f64>>,
}

/// A square matrix, row by row.
type Matrix = Vec<Vec<f64>>;

/// A checked model: the matrices are exactly symmetric and each conjugate
/// pair is held once, with its residue doubled, so that a sum over the
/// terms at a real `s`, or with a real signal, takes a real part.
struct Model {
    n: usize,
    d: Matrix,
    e: Matrix,
    terms: Vec<(Cx, Vec<Cx>)>,
}

fn matrix(rows: &[Vec<f64>], n: usize, channel: usize) -> Result<Matrix, Error> {
    let bad = |reason| Error::Channel { channel, reason };
    if rows.len() != n || rows.iter().any(|row| row.len() != n) {
        return Err(bad("a matrix is not square with one row per port"));
    }
    if rows.iter().flatten().any(|v| !v.is_finite()) {
        return Err(bad("a matrix entry is not finite"));
    }
    let size = rows.iter().flatten().fold(0.0_f64, |m, v| m.max(v.abs()));
    let mut out = rows.to_vec();
    for i in 0..n {
        for j in 0..i {
            if (rows[i][j] - rows[j][i]).abs() > 1e-12 * size {
                return Err(bad("D, E and every residue must be symmetric"));
            }
            let mean = 0.5 * rows[i][j] + 0.5 * rows[j][i];
            out[i][j] = mean;
            out[j][i] = mean;
        }
    }
    Ok(out)
}

impl Model {
    fn new(channel: &Channel, index: usize) -> Result<Self, Error> {
        let bad = |reason| Error::Channel {
            channel: index,
            reason,
        };
        let n = channel.ports.len();
        if !(1..=MAX_CHANNEL_PORTS).contains(&n) {
            return Err(bad("a channel has 1 to 8 ports"));
        }
        if channel.poles.len() > MAX_CHANNEL_POLES {
            return Err(bad("a channel has at most 64 poles"));
        }
        let d = matrix(&channel.d, n, index)?;
        let e = matrix(&channel.e, n, index)?;
        let mut poles = Vec::with_capacity(channel.poles.len());
        for pole in &channel.poles {
            let p = Cx::new(pole.re_rad_s, pole.im_rad_s);
            if !(p.re.is_finite() && p.im.is_finite()) {
                return Err(bad("a pole is not finite"));
            }
            if p.re >= 0.0 {
                return Err(bad("every pole must have a negative real part"));
            }
            let re = matrix(&pole.residue_re, n, index)?;
            let im = if pole.residue_im.is_empty() {
                vec![vec![0.0; n]; n]
            } else {
                matrix(&pole.residue_im, n, index)?
            };
            let residue: Vec<Cx> = re
                .iter()
                .flatten()
                .zip(im.iter().flatten())
                .map(|(&a, &b)| Cx::new(a, b))
                .collect();
            poles.push((p, residue));
        }
        let size = |r: &[Cx]| r.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
        let mut terms = Vec::new();
        let mut used = vec![false; poles.len()];
        for m in 0..poles.len() {
            if used[m] {
                continue;
            }
            let (p, residue) = &poles[m];
            let slack = 1e-12 * size(residue);
            if p.im == 0.0 {
                if residue.iter().any(|r| r.im.abs() > slack) {
                    return Err(bad("a real pole must have a real residue"));
                }
                terms.push((*p, residue.iter().map(|r| Cx::new(r.re, 0.0)).collect()));
                continue;
            }
            let partner = (m + 1..poles.len()).find(|&k| {
                let (q, other) = &poles[k];
                !used[k]
                    && (q.re - p.re).abs() <= 1e-12 * p.abs()
                    && (q.im + p.im).abs() <= 1e-12 * p.abs()
                    && residue
                        .iter()
                        .zip(other)
                        .all(|(a, b)| (*a - Cx::new(b.re, -b.im)).abs() <= slack)
            });
            let Some(k) = partner else {
                return Err(bad(
                    "a complex pole needs its conjugate, with the conjugate residue",
                ));
            };
            used[k] = true;
            terms.push((*p, residue.iter().map(|&r| r * 2.0).collect()));
        }
        Ok(Self { n, d, e, terms })
    }
}

/// Whether the symmetric matrix `a + shift·I` has a Cholesky factor, every
/// pivot above `floor` times its own diagonal entry.
pub(super) fn positive_definite(a: &[Vec<f64>], shift: f64, floor: f64) -> bool {
    let n = a.len();
    let mut l = vec![vec![0.0; n]; n];
    for i in 0..n {
        for j in 0..=i {
            let mut sum = a[i][j] + if i == j { shift } else { 0.0 };
            for k in 0..j {
                sum -= l[i][k] * l[j][k];
            }
            if i == j {
                if !(sum > floor * (a[i][i] + shift).abs() && sum.is_finite()) {
                    return false;
                }
                l[i][i] = sum.sqrt();
            } else {
                l[i][j] = sum / l[j][j];
            }
        }
    }
    true
}

/// An orthonormal basis of the span of `columns`, taking the largest
/// remainder first and stopping when what is left is rounding.
fn span(mut columns: Vec<Vec<f64>>) -> Vec<Vec<f64>> {
    let norm = |v: &[f64]| v.iter().map(|x| x * x).sum::<f64>().sqrt();
    let mut basis: Vec<Vec<f64>> = Vec::new();
    while let Some(best) =
        (0..columns.len()).max_by(|&a, &b| norm(&columns[a]).total_cmp(&norm(&columns[b])))
    {
        let mut q = columns.swap_remove(best);
        // A second pass removes what the first one's rounding left.
        for previous in &basis {
            let dot: f64 = q.iter().zip(previous).map(|(a, b)| a * b).sum();
            q.iter_mut().zip(previous).for_each(|(a, b)| *a -= dot * b);
        }
        let length = norm(&q);
        if length <= 1e-12 {
            break;
        }
        q.iter_mut().for_each(|x| *x /= length);
        for column in &mut columns {
            let dot: f64 = column.iter().zip(&q).map(|(a, b)| a * b).sum();
            column.iter_mut().zip(&q).for_each(|(a, b)| *a -= dot * b);
        }
        basis.push(q);
        if basis.len() == basis[0].len() {
            break;
        }
    }
    basis
}

/// `Re Y(jω)` on the directions it acts on, with frequency scaled.
struct Real {
    d: Matrix,
    /// Each term's pole, residue and residue norm.
    terms: Vec<(Cx, Vec<Cx>, f64)>,
    tolerance: f64,
    /// The size of `d`, for the rounding of a sum.
    d_norm: f64,
}

impl Real {
    /// `H`, `H′`, a bound on `‖H″‖` over `[a, b]` and the rounding of `H`,
    /// at the midpoint of `[a, b]`, in `ω` or, if `inverse`, in `1/ω`.
    fn at(&self, a: f64, b: f64, inverse: bool) -> (Matrix, Matrix, f64, f64) {
        let c = 0.5 * (a + b);
        let r = self.d.len();
        let mut h = self.d.clone();
        let mut slope = vec![vec![0.0; r]; r];
        let mut curve = 0.0;
        let mut size = self.d_norm;
        let one = Cx::new(1.0, 0.0);
        let j = Cx::new(0.0, 1.0);
        for (p, residue, norm) in &self.terms {
            let (value, derivative) = if inverse {
                // u/(j − p·u) and j/(j − p·u)².
                let g = one / (j - *p * c);
                (g * c, j * g * g)
            } else {
                // 1/(jω − p) and −j/(jω − p)².
                let g = one / (Cx::new(0.0, c) - *p);
                (g, -(j * g * g))
            };
            let distance = if inverse {
                // j − p·u = −p·(u − j/p).
                let square = p.abs() * p.abs();
                let (x, y) = (p.im / square, p.re / square);
                p.abs() * (x - x.clamp(a, b)).hypot(y)
            } else {
                (p.im - p.im.clamp(a, b)).hypot(p.re)
            };
            let factor = if inverse { p.abs() } else { 1.0 };
            curve += 2.0 * norm * factor / (distance * distance * distance);
            size += norm * value.abs();
            for row in 0..r {
                for col in 0..r {
                    let x = residue[row * r + col];
                    h[row][col] += (x * value).re;
                    slope[row][col] += (x * derivative).re;
                }
            }
        }
        (h, slope, curve, 64.0 * f64::EPSILON * size)
    }

    /// Prove `Re Y ⪰ −τ` on the whole axis, or name a frequency, in scaled
    /// radians per second, where it fails or could not be proven.
    fn certify(&self) -> Result<(), (bool, f64)> {
        let mut stack = vec![(0.0, 1.0, false), (0.0, 1.0, true)];
        let frequency = |c: f64, inverse: bool| if inverse { 1.0 / c } else { c };
        let mut examined = 0;
        while let Some((a, b, inverse)) = stack.pop() {
            let c = 0.5 * (a + b);
            let half = 0.5 * (b - a);
            examined += 1;
            let (h, slope, curve, rounding) = self.at(a, b, inverse);
            if !positive_definite(&h, self.tolerance + rounding, 0.0) {
                return Err((true, frequency(c, inverse)));
            }
            let shift = self.tolerance - 0.5 * half * half * curve - rounding;
            let proven = shift.is_finite()
                && [-half, half].into_iter().all(|t| {
                    let end: Matrix = h
                        .iter()
                        .zip(&slope)
                        .map(|(h, s)| h.iter().zip(s).map(|(h, s)| h + t * s).collect())
                        .collect();
                    positive_definite(&end, shift, 0.0)
                });
            if !proven {
                if examined >= MAX_INTERVALS || !(a < c && c < b) {
                    return Err((false, frequency(c, inverse)));
                }
                stack.push((c, b, inverse));
                stack.push((a, c, inverse));
            }
        }
        Ok(())
    }
}

/// Refuse a model that is not passive or cannot be certified.
fn certify(model: &Model, channel: usize) -> Result<(), Error> {
    let n = model.n;
    let largest = |m: &Matrix| m.iter().flatten().fold(0.0_f64, |a, v| a.max(v.abs()));
    let e_size = largest(&model.e);
    if e_size > 0.0 {
        let scaled: Matrix = model
            .e
            .iter()
            .map(|row| row.iter().map(|v| v / e_size).collect())
            .collect();
        if !positive_definite(&scaled, 1e-12, 0.0) {
            return Err(Error::Channel {
                channel,
                reason: "E must be positive semidefinite",
            });
        }
    }
    let w0 = if model.terms.is_empty() {
        1.0
    } else {
        let logs: f64 = model.terms.iter().map(|(p, _)| p.abs().ln()).sum();
        (logs / model.terms.len() as f64).exp()
    };
    let frobenius = |r: &[Cx]| r.iter().map(|v| v.abs() * v.abs()).sum::<f64>().sqrt();
    let d_norm = model.d.iter().flatten().map(|v| v * v).sum::<f64>().sqrt();
    let scale: f64 = d_norm
        + model
            .terms
            .iter()
            .map(|(p, r)| frobenius(r) / p.abs())
            .sum::<f64>();
    if !(scale.is_finite() && w0.is_finite() && w0 > 0.0) {
        return Err(Error::NonFinite);
    }
    if scale == 0.0 {
        // Re Y is zero at every frequency: lossless.
        return Ok(());
    }
    let mut columns: Vec<Vec<f64>> = model
        .d
        .iter()
        .map(|row| row.iter().map(|v| v / scale).collect())
        .collect();
    for (p, residue) in &model.terms {
        let unit = p.abs() * scale;
        for row in residue.chunks(n) {
            columns.push(row.iter().map(|v| v.re / unit).collect());
            columns.push(row.iter().map(|v| v.im / unit).collect());
        }
    }
    let basis = span(columns);
    let project = |m: &dyn Fn(usize, usize) -> f64| -> Matrix {
        basis
            .iter()
            .map(|a| {
                basis
                    .iter()
                    .map(|b| {
                        a.iter()
                            .enumerate()
                            .map(|(i, x)| {
                                let row = b.iter().enumerate().map(|(j, y)| m(i, j) * y);
                                x * row.sum::<f64>()
                            })
                            .sum()
                    })
                    .collect()
            })
            .collect()
    };
    let d = project(&|i, j| model.d[i][j]);
    // On the imaginary axis the two members of a pair are not conjugates of
    // one another, so each is summed in full.
    let members = model.terms.iter().flat_map(|(p, residue)| {
        if p.im == 0.0 {
            vec![(*p, residue.clone())]
        } else {
            let half: Vec<Cx> = residue.iter().map(|&r| r * 0.5).collect();
            let mirror = half.iter().map(|r| Cx::new(r.re, -r.im)).collect();
            vec![(*p, half), (Cx::new(p.re, -p.im), mirror)]
        }
    });
    let terms = members
        .map(|(p, residue)| {
            let re = project(&|i, j| residue[i * n + j].re / w0);
            let im = project(&|i, j| residue[i * n + j].im / w0);
            let reduced: Vec<Cx> = re
                .iter()
                .flatten()
                .zip(im.iter().flatten())
                .map(|(&a, &b)| Cx::new(a, b))
                .collect();
            let norm = frobenius(&reduced);
            (p * (1.0 / w0), reduced, norm)
        })
        .collect();
    let real = Real {
        d,
        terms,
        tolerance: TOLERANCE * scale,
        d_norm,
    };
    real.certify().map_err(|(violated, w)| {
        let f_hz = w * w0 / (2.0 * std::f64::consts::PI);
        if violated {
            Error::ChannelNotPassive { channel, f_hz }
        } else {
            Error::ChannelUncertified { channel, f_hz }
        }
    })
}

struct State {
    p: Cx,
    /// `1/(1 − p·Δt/2)`.
    hold: Cx,
    residue: Vec<Cx>,
    /// Each port's state at the start of the interval.
    x: Vec<Cx>,
}

/// A certified channel discretised at one step.
pub(super) struct Stepper {
    /// The node index of each port.
    pub(super) ports: Vec<usize>,
    /// `Y(2/Δt)`.
    pub(super) g: Matrix,
    /// `Y(0)`.
    pub(super) dc: Matrix,
    /// `2E/Δt`.
    cap: Matrix,
    states: Vec<State>,
    /// The voltage of `E`'s charge at the start of the interval.
    u: Vec<f64>,
    half_step: f64,
}

impl Stepper {
    /// Check, certify and discretise `channel`, its ports at the nodes
    /// `ports`.
    pub(super) fn new(
        channel: &Channel,
        index: usize,
        ports: Vec<usize>,
        dt: f64,
    ) -> Result<Self, Error> {
        let model = Model::new(channel, index)?;
        certify(&model, index)?;
        let n = model.n;
        let h = 0.5 * dt;
        let cap: Matrix = model
            .e
            .iter()
            .map(|row| row.iter().map(|&e| 2.0 * (e / dt)).collect())
            .collect();
        let mut g = model.d.clone();
        let mut dc = model.d.clone();
        let mut size: Matrix = model
            .d
            .iter()
            .map(|row| row.iter().map(|v| v.abs()).collect())
            .collect();
        let states: Vec<State> = model
            .terms
            .into_iter()
            .map(|(p, residue)| {
                let one = Cx::new(1.0, 0.0);
                let hold = one / (one - p * h);
                let inverse = one / p;
                for i in 0..n {
                    for j in 0..n {
                        let r = residue[i * n + j];
                        g[i][j] += (r * hold).re * h;
                        dc[i][j] -= (r * inverse).re;
                        size[i][j] += (r * inverse).abs();
                    }
                }
                State {
                    p,
                    hold,
                    residue,
                    x: vec![Cx::new(0.0, 0.0); n],
                }
            })
            .collect();
        for i in 0..n {
            for j in 0..n {
                g[i][j] += cap[i][j];
                // A DC value that cancels to rounding is zero.
                if dc[i][j].abs() <= 1e-12 * size[i][j] {
                    dc[i][j] = 0.0;
                }
            }
        }
        if g.iter().chain(&dc).flatten().any(|v| !v.is_finite()) {
            return Err(Error::NonFinite);
        }
        Ok(Self {
            ports,
            g,
            dc,
            cap,
            states,
            u: vec![0.0; n],
            half_step: h,
        })
    }

    /// The current into each port at the interval's midpoint is
    /// `g·v + history`. Writes the history into `out`, one entry per port.
    pub(super) fn history(&self, out: &mut [f64]) {
        let n = self.u.len();
        debug_assert_eq!(out.len(), n);
        out.fill(0.0);
        for state in &self.states {
            for (j, &x) in state.x.iter().enumerate() {
                let held = x * state.hold;
                for (i, out) in out.iter_mut().enumerate() {
                    *out += (state.residue[i * n + j] * held).re;
                }
            }
        }
        for (out, row) in out.iter_mut().zip(&self.cap) {
            *out -= row.iter().zip(&self.u).map(|(c, u)| c * u).sum::<f64>();
        }
    }

    /// Advance the states with the port voltages at the midpoint. False if
    /// a state overflowed.
    pub(super) fn advance(&mut self, volts: &[f64]) -> bool {
        let mut finite = true;
        for state in &mut self.states {
            for (x, &v) in state.x.iter_mut().zip(volts) {
                let middle = (*x + Cx::new(self.half_step * v, 0.0)) * state.hold;
                *x = middle * 2.0 - *x;
                finite &= x.re.is_finite() && x.im.is_finite();
            }
        }
        for (u, &v) in self.u.iter_mut().zip(volts) {
            *u += 2.0 * (v - *u);
            finite &= u.is_finite();
        }
        finite
    }

    /// Hold the ports at their operating voltages.
    pub(super) fn rest(&mut self, volts: &[f64]) {
        for state in &mut self.states {
            let inverse = Cx::new(1.0, 0.0) / state.p;
            for (x, &v) in state.x.iter_mut().zip(volts) {
                *x = -(inverse * v);
            }
        }
        self.u.copy_from_slice(volts);
    }
}
