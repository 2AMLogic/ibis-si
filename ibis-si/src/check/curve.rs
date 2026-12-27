//! Piecewise-linear curves of current into the component against
//! ground-referenced pad voltage, and their DC load-line solution.

use super::{FindingKind, CURRENT_EPS};

/// Pad voltages closer than this are one grid point.
pub(crate) const VOLTAGE_EPS: f64 = 1e-9;

/// `(pad voltage, current)` points with strictly increasing voltage.
#[derive(Debug)]
pub(crate) struct Curve(Vec<(f64, f64)>);

impl Curve {
    /// Sorts by voltage and merges coincident points. `None` if coincident
    /// points disagree on the current, or fewer than two distinct points
    /// remain.
    pub(crate) fn new(mut points: Vec<(f64, f64)>) -> Option<Self> {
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

    pub(crate) fn first(&self) -> (f64, f64) {
        self.0[0]
    }

    pub(crate) fn last(&self) -> (f64, f64) {
        self.0[self.0.len() - 1]
    }

    /// The points, in ascending voltage.
    pub(crate) fn points(&self) -> &[(f64, f64)] {
        &self.0
    }

    /// Linear interpolation, holding the end current outside the table.
    pub(crate) fn at(&self, v: f64) -> Result<f64, FindingKind> {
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

/// A driven state: an output table (or none) in parallel with the clamp
/// tables that exist, summed once on the union of their breakpoints.
#[derive(Debug)]
pub(super) struct Combined {
    points: Vec<(f64, f64)>,
    /// No output table, so the clamps continue flat on both sides.
    released: bool,
}

impl Combined {
    /// The combined curve on the union of the breakpoints of all tables,
    /// limited to the output table's range when there is one. An output table
    /// is never extrapolated; a clamp holds its end current outside its table.
    /// `Err` if the currents at a breakpoint do not sum to a finite value.
    pub(super) fn new(device: Option<Curve>, clamps: &[Curve]) -> Result<Self, FindingKind> {
        let (low, high) = match &device {
            Some(d) => (d.first().0, d.last().0),
            None => (f64::NEG_INFINITY, f64::INFINITY),
        };
        let tables = || device.iter().chain(clamps);
        let mut grid: Vec<f64> = tables()
            .flat_map(|c| c.0.iter().map(|p| p.0))
            .filter(|v| *v >= low - VOLTAGE_EPS && *v <= high + VOLTAGE_EPS)
            .collect();
        grid.sort_by(f64::total_cmp);
        grid.dedup_by(|later, kept| *later - *kept <= VOLTAGE_EPS);
        let points = grid
            .into_iter()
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
            .collect::<Result<Vec<_>, _>>()?;
        Ok(Self {
            points,
            released: device.is_none(),
        })
    }

    /// The combined grid, in ascending voltage.
    pub(super) fn points(&self) -> &[(f64, f64)] {
        &self.points
    }

    /// Die voltage where `I(v) = (v_source - v) / resistance`, for
    /// `resistance > 0`.
    pub(super) fn solve(&self, v_source: f64, resistance: f64) -> Result<f64, FindingKind> {
        let grid = self.points();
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
        // With no table at all the curve is zero everywhere.
        let [first, .., last] = grid[..] else {
            return v_source
                .is_finite()
                .then_some(v_source)
                .ok_or(FindingKind::NonFinite);
        };
        // With no output table the curve continues flat on both sides.
        let released = self.released;
        // Each residual is evaluated once: a segment's left end reuses the
        // residual of the segment before it, and a zero grid point is
        // recorded where it is first evaluated.
        let mut a = error(&first)?;
        if a == 0.0 {
            roots.push(first.0);
        } else if released && a > 0.0 {
            roots.push(v_source - first.1 * resistance);
        }
        for pair in grid.windows(2) {
            let b = error(&pair[1])?;
            if b == 0.0 {
                roots.push(pair[1].0);
            } else if a != 0.0 && (a < 0.0) != (b < 0.0) {
                // Scale before subtracting so even opposite large residuals
                // give a well-defined fraction along the segment.
                let scale = a.abs().max(b.abs());
                let fraction = (a / scale) / (a / scale - b / scale);
                roots.push(pair[0].0 + (pair[1].0 - pair[0].0) * fraction);
            }
            a = b;
        }
        if released && a < 0.0 {
            roots.push(v_source - last.1 * resistance);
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
