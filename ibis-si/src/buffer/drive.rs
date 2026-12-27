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
    if !(step_s.is_finite() && step_s > 0.0 && samples > 0) {
        return Err(Error::InvalidStep);
    }
    let end = coefficients.start_s + step_s * (samples - 1) as f64;
    if !end.is_finite() {
        return Err(Error::InvalidStep);
    }
    let tables = Tables::new(model, coefficients.corner)?;
    let (low, high) = tables.range();
    if low > high {
        return Err(Error::NoSolution(0));
    }
    let grid = tables.grid(low, high);
    let c_pad = tables.c_comp + load.c_f.unwrap_or(0.0);
    let g = c_pad / step_s;
    if !g.is_finite() {
        return Err(Error::NonFinite);
    }
    let mut solver = Solver {
        grid: &grid,
        tables: &tables,
        load,
        low,
        high,
        roots: Vec::new(),
    };
    let mut volts = Vec::with_capacity(samples);
    let (ku, kd) = coefficients.start_state();
    let mut v = solver.solve(ku, kd, 0.0, None, 0)?;
    volts.push(v);
    let capacitive = c_pad > 0.0;
    let offset = if capacitive { 0.5 } else { 0.0 };
    for sample in 1..samples {
        let time = coefficients.start_s + (sample as f64 - offset) * step_s;
        let (ku, kd) = coefficients.at(time);
        v = solver.solve(ku, kd, g, capacitive.then_some(v), sample)?;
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
    low: f64,
    high: f64,
    roots: Vec<f64>,
}

impl Solver<'_> {
    /// The pad voltage at the end of a step of `g = C / Δt` from `previous`,
    /// or at DC when `previous` is `None`. A failure names the `sample`.
    ///
    /// The equation is `I_tables(v_mid) + g · (v − v_previous) = (V − v_mid) / R`,
    /// with `v_mid = v` at DC and the midpoint of the step otherwise. It is
    /// piecewise linear in `v`. Scan the allowed endpoint voltages, with
    /// breakpoints where `v_mid` meets a table point. Restricting `v` itself
    /// to the common table range keeps every returned sample in range.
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
        let breakpoints = self
            .grid
            .iter()
            .map(|&mid| previous.map_or(mid, |p| mid.mul_add(2.0, -p)))
            .filter(|v| self.low < *v && *v < self.high);
        for v in std::iter::once(self.low)
            .chain(breakpoints)
            .chain(std::iter::once(self.high))
        {
            let v_mid = previous.map_or(v, |p| p.midpoint(v));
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
            let rounding = [out, capacitor, source]
                .into_iter()
                .map(|term| term.abs() * (4.0 * f64::EPSILON))
                .sum::<f64>();
            let r = if value.abs() <= rounding { 0.0 } else { value };
            if r == 0.0 {
                self.roots.push(v);
            } else if before_r != 0.0 && (before_r < 0.0) != (r < 0.0) {
                // Scale before subtracting so opposite large residuals still
                // give a well-defined fraction along the segment.
                let scale = before_r.abs().max(r.abs());
                let fraction = (before_r / scale) / (before_r / scale - r / scale);
                let root = before_v * (1.0 - fraction) + v * fraction;
                self.roots.push(root.clamp(before_v, v));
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
