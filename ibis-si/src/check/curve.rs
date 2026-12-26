//! Piecewise-linear curves of current into the component against
//! ground-referenced pad voltage, and their DC load-line solution.

use super::{FindingKind, CURRENT_EPS};

/// Pad voltages closer than this are one grid point.
pub(super) const VOLTAGE_EPS: f64 = 1e-9;

/// `(pad voltage, current)` points with strictly increasing voltage.
#[derive(Debug)]
pub(super) struct Curve(Vec<(f64, f64)>);

impl Curve {
    /// Sorts by voltage and merges coincident points. `None` if coincident
    /// points disagree on the current, or fewer than two distinct points
    /// remain.
    pub(super) fn new(mut points: Vec<(f64, f64)>) -> Option<Self> {
        points.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut conflict = false;
        points.dedup_by(|later, kept| {
            let same = later.0 - kept.0 <= VOLTAGE_EPS;
            conflict |= same && (later.1 - kept.1).abs() > CURRENT_EPS;
            same
        });
        if conflict {
            return None;
        }
        (points.len() >= 2).then_some(Self(points))
    }

    fn first(&self) -> (f64, f64) {
        self.0[0]
    }

    fn last(&self) -> (f64, f64) {
        self.0[self.0.len() - 1]
    }

    /// Linear interpolation, holding the end current outside the table.
    fn at(&self, v: f64) -> Result<f64, FindingKind> {
        let i = self.0.partition_point(|p| p.0 < v);
        if i == 0 {
            return Ok(self.first().1);
        }
        if i == self.0.len() {
            return Ok(self.last().1);
        }
        let (v0, i0) = self.0[i - 1];
        let (v1, i1) = self.0[i];
        if v == v1 {
            return Ok(i1);
        }
        let width = v1 - v0;
        if !width.is_finite() {
            return Err(FindingKind::NonFinite);
        }
        // Weight the endpoints directly so opposite large currents need
        // not be subtracted and an exact breakpoint keeps its tabulated value.
        let fraction = (v - v0) / width;
        Ok(i0 * (1.0 - fraction) + i1 * fraction)
    }
}

/// An output table (or none) in parallel with the clamp tables that exist.
pub(super) struct State<'a> {
    pub(super) device: Option<Curve>,
    pub(super) clamps: &'a [Curve],
}

impl State<'_> {
    /// The combined curve on the union of the breakpoints of all tables,
    /// limited to the output table's range when there is one. An output table
    /// is never extrapolated; a clamp holds its end current outside its table.
    pub(super) fn combined(&self) -> Result<Vec<(f64, f64)>, FindingKind> {
        let (low, high) = match &self.device {
            Some(d) => (d.first().0, d.last().0),
            None => (f64::NEG_INFINITY, f64::INFINITY),
        };
        let tables = || self.device.iter().chain(self.clamps);
        let mut grid: Vec<f64> = tables()
            .flat_map(|c| c.0.iter().map(|p| p.0))
            .filter(|v| *v >= low - VOLTAGE_EPS && *v <= high + VOLTAGE_EPS)
            .collect();
        grid.sort_by(f64::total_cmp);
        grid.dedup_by(|later, kept| *later - *kept <= VOLTAGE_EPS);
        grid.into_iter()
            .map(|v| {
                let mut current = 0.0;
                for curve in tables() {
                    current += curve.at(v)?;
                }
                if !current.is_finite() {
                    return Err(FindingKind::NonFinite);
                }
                Ok((v, current))
            })
            .collect()
    }

    /// Die voltage where `I(v) = (v_source - v) / resistance`, for
    /// `resistance > 0`.
    pub(super) fn solve(&self, v_source: f64, resistance: f64) -> Result<f64, FindingKind> {
        let grid = self.combined()?;
        let error = |&(v, i): &(f64, f64)| {
            let drop = i * resistance;
            let value = v + drop - v_source;
            if !value.is_finite() {
                return Err(FindingKind::NonFinite);
            }
            // A residual within the rounding of its own terms is an
            // intersection. Scale each term first so the bound cannot overflow.
            let rounding = [v, drop, v_source]
                .map(|term| term.abs() * (4.0 * f64::EPSILON))
                .iter()
                .sum::<f64>();
            Ok(if value.abs() <= rounding { 0.0 } else { value })
        };
        let mut roots: Vec<f64> = Vec::new();
        for pair in grid.windows(2) {
            let (a, b) = (error(&pair[0])?, error(&pair[1])?);
            if a == 0.0 {
                roots.push(pair[0].0);
            }
            if b == 0.0 {
                roots.push(pair[1].0);
            } else if a != 0.0 && (a < 0.0) != (b < 0.0) {
                // Scale before subtracting so even opposite large residuals
                // give a well-defined fraction along the segment.
                let scale = a.abs().max(b.abs());
                let fraction = (a / scale) / (a / scale - b / scale);
                roots.push(pair[0].0 + (pair[1].0 - pair[0].0) * fraction);
            }
        }
        // With no output table the curve continues flat on both sides, and
        // with no table at all it is zero everywhere.
        if self.device.is_none() {
            match (grid.first(), grid.last()) {
                (Some(first), Some(last)) => {
                    if error(first)? > 0.0 {
                        roots.push(v_source - first.1 * resistance);
                    }
                    if error(last)? < 0.0 {
                        roots.push(v_source - last.1 * resistance);
                    }
                }
                _ => roots.push(v_source),
            }
        }
        if roots.iter().any(|v| !v.is_finite()) {
            return Err(FindingKind::NonFinite);
        }
        roots.sort_by(f64::total_cmp);
        roots.dedup_by(|later, kept| *later - *kept <= VOLTAGE_EPS);
        match roots[..] {
            [] => Err(FindingKind::NoDcSolution),
            [v] => Ok(v),
            _ => Err(FindingKind::AmbiguousDcSolution),
        }
    }
}
