use super::{Coefficients, Error, Load, Outside, Tables, Transient, MAX_SAMPLES};
use crate::check::curve::VOLTAGE_EPS;
use crate::model::Model;

pub(super) fn drive(
    model: &Model,
    coefficients: &Coefficients,
    load: Load,
    step_s: f64,
    samples: usize,
) -> Result<Transient, Error> {
    if samples > MAX_SAMPLES {
        return Err(Error::SampleLimit);
    }
    let valid_capacitance = load.c_f.is_none_or(|c| c.is_finite() && c >= 0.0);
    if !(load.r_ohm.is_finite() && load.r_ohm > 0.0 && load.volts.is_finite() && valid_capacitance)
    {
        return Err(Error::InvalidLoad);
    }
    let duration = coefficients.start_s + step_s * samples as f64;
    if !(step_s.is_finite() && step_s > 0.0 && samples > 0 && duration.is_finite()) {
        return Err(Error::InvalidStep);
    }
    let tables = Tables::new(model, coefficients.corner)?;
    let grid = tables.grid();
    let c_pad = tables.c_comp + load.c_f.unwrap_or(0.0);
    let g = c_pad / step_s;
    if !g.is_finite() {
        return Err(Error::NonFinite);
    }
    let mut solver = Solver {
        grid: &grid,
        tables: &tables,
        load,
        roots: Vec::new(),
    };
    let mut volts = Vec::with_capacity(samples);
    let (ku, kd) = coefficients.start_state();
    let mut v = solver.solve(ku, kd, 0.0, None, 0)?;
    volts.push(v);
    for step in 0..samples - 1 {
        let time = coefficients.start_s + (step as f64 + 0.5) * step_s;
        let (ku, kd) = coefficients.at(time);
        v = solver.solve(ku, kd, g, Some(v), step + 1)?;
        volts.push(v);
    }
    Ok(Transient {
        start_s: coefficients.start_s,
        step_s,
        volts,
    })
}

/// One load against the tables on their grid.
struct Solver<'a> {
    tables: &'a Tables,
    grid: &'a [f64],
    load: Load,
    roots: Vec<f64>,
}

impl Solver<'_> {
    /// The pad voltage at the end of a step of `g = C / Δt` from `previous`,
    /// or at DC when `previous` is `None`. A failure names the `sample`.
    ///
    /// The equation is `I_tables(v_mid) + g · (v − v_previous) = (V − v_mid) / R`,
    /// with `v_mid = v` at DC and the midpoint of the step otherwise. It is
    /// piecewise linear in `v`, with its breakpoints where `v_mid` meets a
    /// table point, so one pass over the grid finds every root.
    fn solve(
        &mut self,
        ku: f64,
        kd: f64,
        g: f64,
        previous: Option<f64>,
        sample: usize,
    ) -> Result<f64, Error> {
        self.roots.clear();
        let (mut before_v, mut before_r) = (0.0_f64, 0.0_f64);
        for &v_mid in self.grid {
            let v = previous.map_or(v_mid, |p| 2.0 * v_mid - p);
            let currents = self.tables.at(v_mid).map_err(|outside| match outside {
                Outside::Table => Error::NoSolution(sample),
                Outside::NonFinite => Error::NonFinite,
            })?;
            let out = ku * currents.pullup.unwrap_or(0.0)
                + kd * currents.pulldown.unwrap_or(0.0)
                + currents.clamps;
            let source = (self.load.volts - v_mid) / self.load.r_ohm;
            let capacitor = previous.map_or(0.0, |p| g * (v - p));
            let value = out + capacitor - source;
            if !value.is_finite() {
                return Err(Error::NonFinite);
            }
            // A residual within the rounding of its terms is a root.
            let rounding = 4.0 * f64::EPSILON * (out.abs() + capacitor.abs() + source.abs());
            let r = if value.abs() <= rounding { 0.0 } else { value };
            if r == 0.0 {
                self.roots.push(v);
            } else if before_r != 0.0 && (before_r < 0.0) != (r < 0.0) {
                // Scale before subtracting so opposite large residuals still
                // give a well-defined fraction along the segment.
                let scale = before_r.abs().max(r.abs());
                let fraction = (before_r / scale) / (before_r / scale - r / scale);
                self.roots.push(before_v + (v - before_v) * fraction);
            }
            (before_v, before_r) = (v, r);
        }
        self.roots
            .dedup_by(|later, kept| (*later - *kept).abs() <= VOLTAGE_EPS);
        match self.roots[..] {
            [] => Err(Error::NoSolution(sample)),
            [v] => Ok(v),
            _ => Err(Error::AmbiguousSolution(sample)),
        }
    }
}
