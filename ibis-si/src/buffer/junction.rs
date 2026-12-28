use super::{Currents, Failure, Outside, Tables};

use crate::check::curve::VOLTAGE_EPS;

impl Currents {
    /// The current into the tables under coefficients `(ku, kd)`: the output
    /// tables scaled, the clamps as they are.
    pub(crate) fn scaled(self, ku: f64, kd: f64) -> f64 {
        ku * self.pullup.unwrap_or(0.0) + kd * self.pulldown.unwrap_or(0.0) + self.clamps
    }
}

impl Tables {
    /// The pad voltage in `range` where the tables under `(ku, kd)` balance
    /// the linear parts of the node: a shunt drawing `g · v − i`, and with a
    /// capacitor the current `g_c · (v − v_c)`. The equation is piecewise
    /// linear in `v`, so the scan visits the ends of `range` and the table
    /// points strictly inside it, and interpolates a root along each segment.
    /// A residual within the rounding of its terms is a root. `range` lies
    /// inside the tables' range, which keeps the returned voltage there.
    pub(crate) fn solve(
        &self,
        grid: &[f64],
        range: (f64, f64),
        (ku, kd): (f64, f64),
        capacitor: Option<(f64, f64)>,
        (g, i): (f64, f64),
    ) -> Result<f64, Failure> {
        let (first, last) = range;
        let (mut before_v, mut before_r) = (0.0_f64, 0.0_f64);
        let mut root = None;
        let breakpoints = grid.iter().copied().filter(|v| first < *v && *v < last);
        for v in std::iter::once(first)
            .chain(breakpoints)
            .chain(std::iter::once(last))
        {
            let currents = self.at(v).map_err(|outside| match outside {
                Outside::Table => Failure::NoSolution,
                Outside::NonFinite => Failure::NonFinite,
            })?;
            let out = currents.scaled(ku, kd);
            let shunt = g * v;
            let capacitor = capacitor.map_or(0.0, |(g_c, v_c)| g_c * (v - v_c));
            let value = out + (shunt - i) + capacitor;
            if !value.is_finite() {
                return Err(Failure::NonFinite);
            }
            // A residual within the rounding of its terms is a root.
            let rounding = [out, shunt, i, capacitor]
                .into_iter()
                .map(|term| term.abs() * (4.0 * f64::EPSILON))
                .sum::<f64>();
            let r = if value.abs() <= rounding { 0.0 } else { value };
            let found = if r == 0.0 {
                Some(v)
            } else if before_r != 0.0 && (before_r < 0.0) != (r < 0.0) {
                // Scale before subtracting so opposite large residuals still
                // give a well-defined fraction along the segment.
                let scale = before_r.abs().max(r.abs());
                let fraction = (before_r / scale) / (before_r / scale - r / scale);
                Some((before_v * (1.0 - fraction) + v * fraction).clamp(before_v, v))
            } else {
                None
            };
            if let Some(found) = found {
                match root {
                    None => root = Some(found),
                    Some(kept) if (found - kept).abs() <= VOLTAGE_EPS => {}
                    Some(_) => return Err(Failure::Ambiguous),
                }
            }
            (before_v, before_r) = (v, r);
        }
        root.ok_or(Failure::NoSolution)
    }
}
