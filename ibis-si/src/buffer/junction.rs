use super::{Currents, Failure, Outside, Tables};

use crate::check::curve::VOLTAGE_EPS;

impl Currents {
    /// The current into the tables under coefficients `(ku, kd)`: the output
    /// tables scaled, the clamps as they are.
    pub(crate) fn scaled(self, ku: f64, kd: f64) -> f64 {
        ku * self.pullup.unwrap_or(0.0) + kd * self.pulldown.unwrap_or(0.0) + self.clamps
    }

    /// The clamp tables' current.
    pub(crate) fn clamps(self) -> f64 {
        self.clamps
    }
}

/// Why a pad voltage has no currents, as a failure of the node.
fn outside(outside: Outside) -> Failure {
    match outside {
        Outside::Table => Failure::NoSolution,
        Outside::NonFinite => Failure::NonFinite,
    }
}

/// Whether two roots are the same one.
fn keep(root: &mut Option<f64>, found: f64) -> Result<(), Failure> {
    match root {
        None => {
            *root = Some(found);
            Ok(())
        }
        Some(kept) if (found - *kept).abs() <= VOLTAGE_EPS => Ok(()),
        Some(_) => Err(Failure::Ambiguous),
    }
}

/// The voltage where a residual crosses zero. The residual is affine
/// between consecutive table points and, beyond the outermost one, equal
/// to `slope · v − offset` where the tables hold their end current. The
/// scan visits the finite ends of `range` and the grid points strictly
/// inside it, and records a residual within the rounding of its terms as
/// zero. `range` lies inside the tables' range, which keeps the returned
/// voltage there. One root is returned; none is [`Failure::NoSolution`]
/// and several [`Failure::Ambiguous`]. With no point to scan the
/// residual is `slope · v − offset` everywhere.
pub(crate) fn scan(
    grid: &[f64],
    range: (f64, f64),
    slope: f64,
    offset: f64,
    residual: impl Fn(f64) -> Result<f64, Failure>,
) -> Result<f64, Failure> {
    let (first, last) = range;
    let interior = grid.iter().copied().filter(|v| first < *v && *v < last);
    let points: Vec<f64> = [first]
        .into_iter()
        .chain(interior)
        .chain([last])
        .filter(|v| v.is_finite())
        .collect();
    let (Some(&lowest), Some(&_highest)) = (points.first(), points.last()) else {
        return if slope > 0.0 {
            let v = offset / slope;
            v.is_finite().then_some(v).ok_or(Failure::NonFinite)
        } else if offset == 0.0 {
            Err(Failure::Ambiguous)
        } else {
            Err(Failure::NoSolution)
        };
    };
    let (mut low_end, mut high_end) = ((lowest, 0.0_f64), (lowest, 0.0_f64));
    let mut root = None;
    let mut before: Option<(f64, f64)> = None;
    for v in points {
        let r = residual(v)?;
        if r == 0.0 {
            keep(&mut root, v)?;
        } else if let Some((before_v, before_r)) = before {
            if before_r != 0.0 && (before_r < 0.0) != (r < 0.0) {
                // Scale before subtracting so opposite large residuals
                // still give a well-defined fraction along the segment.
                let scale = before_r.abs().max(r.abs());
                let fraction = (before_r / scale) / (before_r / scale - r / scale);
                let found = (before_v * (1.0 - fraction) + v * fraction).clamp(before_v, v);
                keep(&mut root, found)?;
            }
        }
        if before.is_none() {
            low_end = (v, r);
        }
        high_end = (v, r);
        before = Some((v, r));
    }
    // Beyond an open end the tables are flat and the residual continues
    // with slope `slope` from the outermost point.
    if !first.is_finite() {
        let (v, r) = low_end;
        if r > 0.0 {
            if slope > 0.0 {
                let found = v - r / slope;
                if !found.is_finite() {
                    return Err(Failure::NonFinite);
                }
                keep(&mut root, found)?;
            }
        } else if r == 0.0 && slope == 0.0 {
            return Err(Failure::Ambiguous);
        }
    }
    if !last.is_finite() {
        let (v, r) = high_end;
        if r < 0.0 {
            if slope > 0.0 {
                let found = v - r / slope;
                if !found.is_finite() {
                    return Err(Failure::NonFinite);
                }
                keep(&mut root, found)?;
            }
        } else if r == 0.0 && slope == 0.0 {
            return Err(Failure::Ambiguous);
        }
    }
    root.ok_or(Failure::NoSolution)
}

impl Tables {
    /// The pad voltage in `range` where the tables under `(ku, kd)` balance
    /// the linear parts of the node: a shunt drawing `g · v − i`, and with a
    /// capacitor the current `g_c · (v − v_c)`. With output tables `range`
    /// lies inside their range, which keeps the returned voltage there. A
    /// clamp-only buffer takes an unbounded range: outside its tables the
    /// clamps hold their end current, and the residual there has the slope
    /// `g + g_c` of the shunt and the capacitor.
    pub(crate) fn solve(
        &self,
        grid: &[f64],
        range: (f64, f64),
        (ku, kd): (f64, f64),
        capacitor: Option<(f64, f64)>,
        (g, i): (f64, f64),
    ) -> Result<f64, Failure> {
        let residual = |v: f64| {
            let out = self.at(v).map_err(outside)?.scaled(ku, kd);
            let shunt = g * v;
            let stored = capacitor.map_or(0.0, |(g_c, v_c)| g_c * (v - v_c));
            let value = out + (shunt - i) + stored;
            if !value.is_finite() {
                return Err(Failure::NonFinite);
            }
            // A residual within the rounding of its terms is a root.
            let rounding = [out, shunt, i, stored]
                .into_iter()
                .map(|term| term.abs() * (4.0 * f64::EPSILON))
                .sum::<f64>();
            Ok(if value.abs() <= rounding { 0.0 } else { value })
        };
        let (g_c, v_c) = capacitor.unwrap_or((0.0, 0.0));
        scan(grid, range, g + g_c, i + g_c * v_c, residual)
    }

    /// The die voltage, and the pin voltage behind it, where the tables
    /// under `(ku, kd)` balance the die capacitance `(g_d, v_d)` and the
    /// series branch to the pin that draws `g_s · (v_pin − v) + i_s` from
    /// it, the pin itself drawing `g_pin · v_pin − b`. The branch current is
    /// what the die draws, so the pin voltage follows from the die voltage
    /// and the residual is affine between the table points, as in
    /// [`Self::solve`]. Beyond an open end it has the slope
    /// `g_d + g_pin · (1 + g_d / g_s)`.
    pub(crate) fn solve_through(
        &self,
        grid: &[f64],
        range: (f64, f64),
        (ku, kd): (f64, f64),
        (g_d, v_d): (f64, f64),
        (g_s, i_s): (f64, f64),
        (g_pin, b): (f64, f64),
    ) -> Result<(f64, f64), Failure> {
        let pin = |i_t: f64, stored: f64, v: f64| v + (i_t + stored - i_s) / g_s;
        let residual = |v: f64| {
            let out = self.at(v).map_err(outside)?.scaled(ku, kd);
            let stored = g_d * (v - v_d);
            let v_pin = pin(out, stored, v);
            let drawn = g_pin * v_pin;
            let value = out + stored + drawn - b;
            if !value.is_finite() {
                return Err(Failure::NonFinite);
            }
            let rounding = [out, stored, drawn, b]
                .into_iter()
                .map(|term| term.abs() * (4.0 * f64::EPSILON))
                .sum::<f64>();
            Ok(if value.abs() <= rounding { 0.0 } else { value })
        };
        let v = scan(
            grid,
            range,
            g_d + g_pin * (1.0 + g_d / g_s),
            g_d * v_d + g_pin * (g_d * v_d + i_s) / g_s + b,
            residual,
        )?;
        let out = self.at(v).map_err(outside)?.scaled(ku, kd);
        let stored = g_d * (v - v_d);
        let v_pin = pin(out, stored, v);
        if v_pin.is_finite() {
            Ok((v, v_pin))
        } else {
            Err(Failure::NonFinite)
        }
    }
}
