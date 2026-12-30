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
    let mut points = [first]
        .into_iter()
        .chain(interior)
        .chain([last])
        .filter(|v| v.is_finite());
    let Some(lowest) = points.next() else {
        return if slope > 0.0 {
            let v = offset / slope;
            v.is_finite().then_some(v).ok_or(Failure::NonFinite)
        } else if offset == 0.0 {
            Err(Failure::Ambiguous)
        } else {
            Err(Failure::NoSolution)
        };
    };
    let low_end = (lowest, residual(lowest)?);
    let mut root = (low_end.1 == 0.0).then_some(low_end.0);
    // The last point visited, which ends the scan as its high end.
    let mut high_end = low_end;
    for v in points {
        let r = residual(v)?;
        let (before_v, before_r) = high_end;
        if r == 0.0 {
            keep(&mut root, v)?;
        } else if before_r != 0.0 && (before_r < 0.0) != (r < 0.0) {
            // Scale before subtracting so opposite large residuals
            // still give a well-defined fraction along the segment.
            let scale = before_r.abs().max(r.abs());
            let fraction = (before_r / scale) / (before_r / scale - r / scale);
            let found = (before_v * (1.0 - fraction) + v * fraction).clamp(before_v, v);
            keep(&mut root, found)?;
        }
        high_end = (v, r);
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

#[cfg(test)]
mod tests {
    use super::*;

    const OPEN: (f64, f64) = (f64::NEG_INFINITY, f64::INFINITY);

    #[test]
    fn a_scan_with_no_point_solves_the_linear_part_alone() {
        let unused = |_: f64| -> Result<f64, Failure> { panic!("there is no point to visit") };
        assert_eq!(scan(&[], OPEN, 2.0, 3.0, unused), Ok(1.5));
        assert_eq!(scan(&[], OPEN, 0.0, 0.0, unused), Err(Failure::Ambiguous));
        assert_eq!(scan(&[], OPEN, 0.0, 1.0, unused), Err(Failure::NoSolution));
    }

    #[test]
    fn a_single_point_extends_to_a_root_beyond_either_open_end() {
        for root in [-3.0, 1.0, 3.0] {
            let residual = |v: f64| Ok(v - root);
            assert_eq!(scan(&[1.0], OPEN, 1.0, root, residual), Ok(root));
        }
    }

    #[test]
    fn a_root_on_a_point_is_returned_once_and_two_are_ambiguous() {
        let grid = [0.0, 1.0, 2.0, 3.0];
        for root in grid {
            let residual = |v: f64| Ok(v - root);
            assert_eq!(scan(&grid, (0.0, 3.0), 1.0, root, residual), Ok(root));
        }
        for (a, b) in [(0.0, 2.0), (1.0, 2.0), (1.0, 3.0)] {
            let residual = |v: f64| Ok((v - a) * (v - b));
            assert_eq!(
                scan(&grid, (0.0, 3.0), 1.0, 0.0, residual),
                Err(Failure::Ambiguous)
            );
        }
    }
}
