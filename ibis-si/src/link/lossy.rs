//! The frequency-domain model of a lossy line, and the fits of its
//! characteristic admittance and propagation function.
//!
//! A line of `length_m` has a series impedance and a shunt admittance per
//! metre,
//!
//! ```text
//! Z(jω) = R + jωL + ΔR₁·(1 + j)·√(ω/ω₁)
//! Y(jω) = G + jωC·ε*(ω)
//! ```
//!
//! with `γ = √(ZY)` and `Z₀ = √(Z/Y)`. The skin term is the surface
//! impedance of a good conductor, `(1 + j)/(σδ)` with the depth
//! `δ ∝ ω^{−1/2}`: its resistance grows as `√f` and its internal
//! inductance, the matching reactance that keeps it causal, falls as
//! `1/√f`. A resistance alone would not be causal. The dielectric is
//! the causal wideband model of A. R. Djordjevic, R. M. Hilal Sarwar and
//! V. G. Janković, “Wideband frequency-domain characterization of FR-4
//! and time-domain causality”, IEEE Trans. Electromagnetic Compatibility
//! 43(4), 2001, pp. 662–667: a distribution of Debye relaxations uniform
//! in the logarithm of frequency between `f_l` and `f_h`, whose
//! permittivity is
//!
//! ```text
//! ε*(f) = ε_∞·(1 + k·ln((f_h + jf)/(f_l + jf)))
//! ```
//!
//! so that its loss tangent is nearly constant across that band while
//! its permittivity falls logarithmically. With `ε*/ε_∞ = ε' − jε''`,
//! `ε' = 1 + k·a` and `ε'' = k·b`, where
//! `a = ½·ln((f_h² + f²)/(f_l² + f²))` and
//! `b = atan(f/f_l) − atan(f/f_h)`. The stated tangent `t` is `ε''/ε'` at
//! the band's centre `√(f_l·f_h)`, about 31.6 MHz, so
//! `k = t/(b − t·a)` with `a` and `b` there. That has a positive solution
//! only for `t < b/a`, about 0.1516, and a tangent of 0.15 or more is
//! refused. Away from the centre the tangent drifts, rising with
//! frequency: for `t = 0.02` it is 0.0209 at 1 GHz and 0.0214 at 10 GHz,
//! and the drift grows with `t`. `c_f_per_m` is the capacitance at
//! `ε_∞`, which sets the delay `d·√(LC)` of the wavefront. Both loss
//! terms vanish at DC.
//!
//! # Fits and their band
//!
//! The travelling-wave form of the line, as in J. R. Marti, “Accurate
//! modelling of frequency-dependent transmission lines in electromagnetic
//! transient studies”, IEEE Trans. Power Apparatus and Systems 101(1),
//! 1982, pp. 147–157, relates each end to the other through the
//! characteristic admittance `Y₀ = 1/Z₀` and the propagation function
//! `A = e^{−γd}`. The transit delay `T` leaves `A` as `e^{−jωT}·Ã`, and
//! `Y₀` and `Ã` are bounded functions with known limits at DC and at
//! infinite frequency; they are what gets fitted. Fit error is measured
//! from `1/(10·samples·step_s)` to the Nyquist frequency `1/(2·step_s)`.
//! A retry can sample a wider range to constrain the tails seen by the
//! discrete convolution.
//!
//! Only the front delay `d·√(LC)` is extracted, so nothing arrives before
//! the wavefront. The dielectric's permittivity in the band is above
//! `ε_∞`, and the extra delay that gives is left to the poles of `Ã`,
//! which follow it poorly once it spans several steps: the residues grow
//! past the residue limit. Such a line is split into equal sections. `Ã`
//! of one section, `e^{−(d/n)(γ − jω√(LC))}`, is fitted and applied `n`
//! times in series, which is exact in the line equations because the
//! sections' propagation functions multiply and their one `Y₀` reflects
//! nothing between them. The sections run on 16 substeps of each step,
//! since each hands the next its samples, linear between them. The fit
//! error is that of the sections' product against the whole line's `Ã`,
//! and the residue limit applies to the function fitted, that of one
//! section. The counts tried are 2, 3, 4, 6, 8, 12, 16, 24 and 32; the
//! first whose fit is accepted and certified passive is used.
//!
//! The limit that remains: a line too long or finely stepped for 32
//! sections is refused as before. With a tangent of 0.02, 250 nH/m and
//! 100 pF/m, a 25 ps step and a 20 ns run, 3 m simulates and 6 m does
//! not. A longer run fits over lower frequencies, and the passivity bound
//! of a line with no conductor loss, nearly lossless at DC, can then
//! exceed one by roundoff or truncation and refuse it, split or not:
//! 0.2 m at a 5 ps step simulates over 200 ns and is refused over 1 µs.
//! A split line costs up to `16n` times the propagation work of one fit
//! per step, and a refusal comes only after every count has been tried.

use super::fit::{fit, measure, Cx, Fit, DENSITIES};
use super::RESIDUE_LIMIT;
use super::{Error, Rlgc, Skin};

/// The band in hertz over which the dielectric has its loss tangent.
const DIELECTRIC_BAND_HZ: (f64, f64) = (1e3, 1e12);

/// The loss tangents at or above this are refused: the dielectric model
/// cannot reach `b/a ≈ 0.1516` at its band's centre.
const LOSS_TANGENT_LIMIT: f64 = 0.15;

/// The dielectric's `a` and `b` at `f` hertz:
/// `ln((f_h + jf)/(f_l + jf)) = a − jb`.
fn debye_terms(f: f64) -> (f64, f64) {
    let (low, high) = DIELECTRIC_BAND_HZ;
    // log1p and the angle-difference identity retain the small tail for f ≫ high.
    let a = 0.5 * (((high - low) * (high + low)) / (low * low + f * f)).ln_1p();
    let b = ((high - low) * f).atan2(low * high + f * f);
    (a, b)
}

/// The line's parameters, with the limits of its two functions.
pub(super) struct Exact {
    length: f64,
    r: f64,
    l: f64,
    g: f64,
    c: f64,
    /// The skin effect's `(ΔR₁, ω₁)`.
    skin: Option<(f64, f64)>,
    /// The dielectric's `k`.
    dielectric: Option<f64>,
    /// The transit time `d·√(LC)` of the wavefront.
    pub delay: f64,
    /// `Y₀` at infinite frequency, `√(C/L)`.
    y_inf: f64,
    /// `Ã` at infinite frequency.
    a_inf: f64,
    /// `Y₀` in the limit from positive frequencies.
    y_dc: f64,
    /// `Ã` at DC, `e^{−d√(RG)}`.
    a_dc: f64,
    /// The DC two-port as a π network: the series admittance and the
    /// shunt admittance at each end. `None` for a short.
    pub dc: Option<(f64, f64)>,
}

/// The two fits of a line over their band of angular frequencies.
pub(super) struct Fitted {
    pub admittance: Fit,
    /// The propagation function of one of `sections` equal sections; its
    /// error is that of their product against the whole line's.
    pub propagation: Fit,
    pub sections: usize,
    pub band: (f64, f64),
}

impl Fitted {
    /// The larger of the two functions' errors.
    pub fn error(&self) -> f64 {
        self.admittance.error.max(self.propagation.error)
    }

    pub fn validate(&self, line: usize, tolerance: f64) -> Result<(), Error> {
        let functions = [
            ("characteristic admittance", &self.admittance),
            ("propagation function", &self.propagation),
        ];
        for (function, fit) in functions {
            if !fit.residues.is_finite() || fit.residues > RESIDUE_LIMIT {
                return Err(Error::UnreliableFit {
                    line,
                    function,
                    residues: fit.residues,
                });
            }
        }
        for (function, fit) in functions {
            if !fit.error.is_finite() || fit.error > tolerance {
                return Err(Error::Fit {
                    line,
                    function,
                    error: fit.error,
                    tolerance,
                });
            }
        }
        Ok(())
    }
}

impl Exact {
    pub fn new(rlgc: &Rlgc) -> Result<Self, Error> {
        let Rlgc {
            length_m: length,
            r_ohm_per_m: r,
            l_h_per_m: l,
            g_s_per_m: g,
            c_f_per_m: c,
            skin,
            loss_tangent,
            fit_tolerance: _,
        } = *rlgc;
        let finite = [length, r, l, g, c].into_iter().all(|x| x.is_finite());
        if !finite || length <= 0.0 || l <= 0.0 || c <= 0.0 || r < 0.0 || g < 0.0 {
            return Err(Error::Invalid(
                "a lossy line needs a positive length, inductance and capacitance per metre, and a nonnegative resistance and conductance",
            ));
        }
        let skin = skin
            .map(|skin: Skin| {
                if !(skin.r_ohm_per_m.is_finite()
                    && skin.r_ohm_per_m > 0.0
                    && skin.f_hz.is_finite()
                    && skin.f_hz > 0.0)
                {
                    return Err(Error::Invalid(
                        "the skin effect needs a positive r_ohm_per_m and f_hz",
                    ));
                }
                Ok((skin.r_ohm_per_m, 2.0 * std::f64::consts::PI * skin.f_hz))
            })
            .transpose()?;
        let dielectric = loss_tangent
            .map(|tangent| {
                if !(tangent > 0.0 && tangent < LOSS_TANGENT_LIMIT) {
                    return Err(Error::Invalid(
                        "loss_tangent must be positive and below 0.15, the limit of the dielectric model",
                    ));
                }
                let (low, high) = DIELECTRIC_BAND_HZ;
                let (a, b) = debye_terms((low * high).sqrt());
                Ok(tangent / (b - tangent * a))
            })
            .transpose()?;
        if g > 0.0 && r == 0.0 {
            return Err(Error::Invalid(
                "a line with shunt conductance needs series resistance: its characteristic admittance has no bounded fit at DC",
            ));
        }
        let delay = length * (l * c).sqrt();
        let y_inf = (c / l).sqrt();
        let (low, high) = DIELECTRIC_BAND_HZ;
        let k = dielectric.unwrap_or(0.0);
        let y_dc = if r > 0.0 {
            (g / r).sqrt()
        } else if skin.is_some() {
            // G = 0 and Y/Z scales as ω/√ω.
            0.0
        } else {
            // Both the series impedance and shunt admittance scale as jω.
            y_inf * (1.0 + k * (high / low).ln()).sqrt()
        };
        let x = length * (r * g).sqrt();
        let a_dc = (-x).exp();
        let dc = Self::dc_network(length, r, g, x);
        let a_inf = if skin.is_some() {
            0.0
        } else {
            // The finite Debye band adds ωCk·b → 2πCk(f_h − f_l)
            // to the shunt conductance at the wavefront.
            let g_inf = g + c * (std::f64::consts::TAU * k * (high - low));
            let alpha = 0.5 * (r * y_inf + g_inf / y_inf);
            (-alpha * length).exp()
        };
        Ok(Self {
            length,
            r,
            l,
            g,
            c,
            skin,
            dielectric,
            delay,
            y_inf,
            a_inf,
            y_dc,
            a_dc,
            dc,
        })
    }

    /// The DC π network for x = d√(RG), or a short when R = G = 0.
    fn dc_network(length: f64, r: f64, g: f64, x: f64) -> Option<(f64, f64)> {
        if r == 0.0 {
            return None;
        }
        // √(G/R)·csch(x) = (1/Rd)·(x/sinh x) and √(G/R)·tanh(x/2) = (Gd/2)·(tanh(x/2)/(x/2)).
        let (ratio_s, ratio_p) = if x < 1e-3 {
            (
                1.0 - x * x / 6.0 + 7.0 * x.powi(4) / 360.0,
                1.0 - x * x / 12.0 + x.powi(4) / 120.0,
            )
        } else {
            (x / x.sinh(), (x / 2.0).tanh() / (x / 2.0))
        };
        Some((ratio_s / (r * length), g * length / 2.0 * ratio_p))
    }

    /// The series impedance per metre at `ω`.
    fn series(&self, omega: f64) -> Cx {
        let mut z = Cx::new(self.r, omega * self.l);
        if let Some((dr, w1)) = self.skin {
            let k = dr * (omega / w1).sqrt();
            z.re += k;
            z.im += k;
        }
        z
    }

    /// The shunt admittance per metre at `ω`.
    fn shunt(&self, omega: f64) -> Cx {
        let mut y = Cx::new(self.g, omega * self.c);
        if let Some(k) = self.dielectric {
            let (a, b) = debye_terms(omega / (2.0 * std::f64::consts::PI));
            y.re += omega * self.c * k * b;
            y.im *= 1.0 + k * a;
        }
        y
    }

    /// The characteristic admittance `√(Y/Z)` at `ω`.
    fn admittance(&self, omega: f64) -> Cx {
        (self.shunt(omega) / self.series(omega)).sqrt()
    }

    /// The propagation function of one of `sections` equal sections
    /// without its transit delay, `e^{−(d/n)(γ − jω√(LC))}`, at `ω`.
    fn propagation(&self, omega: f64, sections: usize) -> Cx {
        let n = sections as f64;
        let gamma = (self.series(omega) * self.shunt(omega)).sqrt();
        (-gamma * (self.length / n) + Cx::new(0.0, omega * (self.delay / n))).exp()
    }

    /// Sample both functions on `support` and measure their errors on the
    /// run's `band`, keeping the best pole density tried. The propagation
    /// function is fitted for one of `sections` equal sections.
    pub fn fit(
        &self,
        band: (f64, f64),
        support: (f64, f64),
        tolerance: f64,
        sections: usize,
    ) -> Fitted {
        if self.r == 0.0 && self.g == 0.0 && self.skin.is_none() && self.dielectric.is_none() {
            // The two exact constant functions leave just the passive
            // (possibly interpolated) delay. There are no poles to fit.
            return Fitted {
                admittance: Fit::constant(self.y_inf),
                propagation: Fit::constant(1.0),
                sections: 1,
                band,
            };
        }
        let mut best: Option<Fitted> = None;
        let share = 1.0 / sections as f64;
        for density in DENSITIES {
            let mut propagation = fit(
                band,
                support,
                density,
                |omega| self.propagation(omega, sections),
                self.a_inf.powf(share),
                self.a_dc.powf(share),
            );
            if sections > 1 {
                // The line's error is that of the sections' product.
                let product = |omega| {
                    let one = propagation.function.at(omega);
                    (1..sections).fold(one, |product, _| product * one)
                };
                let (peak, error) = measure(band, product, |omega| self.propagation(omega, 1));
                propagation.error = if error == 0.0 { 0.0 } else { error / peak };
            }
            let fitted = Fitted {
                admittance: fit(
                    band,
                    support,
                    density,
                    |omega| self.admittance(omega),
                    self.y_inf,
                    self.y_dc,
                ),
                propagation,
                sections,
                band,
            };
            let better = best
                .as_ref()
                .is_none_or(|previous| fitted.error() < previous.error());
            if better {
                best = Some(fitted);
            }
            if best
                .as_ref()
                .is_some_and(|fitted| fitted.error() <= tolerance)
            {
                break;
            }
        }
        best.expect("a density is tried")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `ε''/ε'` of a line's shunt admittance at `f` hertz, by definition:
    /// with no conductance `Y = jωC·(ε' − jε'')/ε_∞`, so it is `Re Y/Im Y`.
    fn realized(tangent: f64, f: f64) -> f64 {
        let exact = Exact::new(&Rlgc {
            length_m: 0.3,
            r_ohm_per_m: 0.0,
            l_h_per_m: 250e-9,
            g_s_per_m: 0.0,
            c_f_per_m: 100e-12,
            skin: None,
            loss_tangent: Some(tangent),
            fit_tolerance: None,
        })
        .unwrap();
        let y = exact.shunt(2.0 * std::f64::consts::PI * f);
        y.re / y.im
    }

    /// The requested tangent is realized at the centre of the dielectric's
    /// band, and drifts from it elsewhere as the module documents.
    #[test]
    fn loss_tangent_is_realized_at_the_band_centre() {
        let centre = (1e3_f64 * 1e12).sqrt();
        for tangent in [0.002, 0.02, 0.1, 0.149] {
            let got = realized(tangent, centre);
            assert!((got / tangent - 1.0).abs() < 1e-12, "{tangent}: {got}");
        }
        assert!((realized(0.02, 1e9) - 0.0209).abs() < 5e-5);
        assert!((realized(0.02, 1e10) - 0.0214).abs() < 5e-5);
    }

    #[test]
    fn fitted_endpoints_match_the_limits_of_the_line_equations() {
        let mut line = Rlgc {
            length_m: 0.1,
            r_ohm_per_m: 0.0,
            l_h_per_m: 250e-9,
            g_s_per_m: 0.0,
            c_f_per_m: 100e-12,
            skin: None,
            loss_tangent: Some(1e-4),
            fit_tolerance: None,
        };
        let exact = Exact::new(&line).unwrap();
        assert!((exact.a_inf - 0.904774).abs() < 1e-6, "{}", exact.a_inf);
        let omega = std::f64::consts::TAU * 1e16;
        assert!((exact.propagation(omega, 1).abs() - exact.a_inf).abs() < 1e-6);

        line.loss_tangent = Some(0.02);
        let exact = Exact::new(&line).unwrap();
        assert!((exact.y_dc - 0.0228383).abs() < 1e-7, "{}", exact.y_dc);
        assert!((exact.admittance(1e-5).re - exact.y_dc).abs() < 1e-12);

        line.skin = Some(Skin {
            r_ohm_per_m: 1.0,
            f_hz: 1e9,
        });
        let exact = Exact::new(&line).unwrap();
        assert_eq!(exact.y_dc, 0.0);
        // With skin impedance ∝ √ω the admittance vanishes as ω^(1/4).
        let y = exact.admittance(1e-16).abs();
        assert!((exact.admittance(1e-20).abs() / y - 0.1).abs() < 1e-10);
        assert_eq!(exact.a_inf, 0.0);
    }
}
