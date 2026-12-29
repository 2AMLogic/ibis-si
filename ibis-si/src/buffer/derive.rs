use super::{
    interval_fraction, Coefficients, Currents, Error, Load, Method, Outside, Tables, CONDITION_EPS,
    MAX_SAMPLES,
};
use crate::check::Edge;
use crate::model::{Corner, Fixture, Model, Waveform};
use std::ops::RangeInclusive;

/// One waveform of the edge in the corner's column, with its fixture; or
/// the swing a `[Ramp]` assumes, with its load.
pub(super) struct Sampled {
    pub(super) times: Vec<f64>,
    pub(super) volts: Vec<f64>,
    pub(super) load: Load,
    /// The fixture's capacitance at the pad together with the die capacitance.
    pub(super) c_pad: f64,
}

impl Sampled {
    /// The voltage at `time`, which lies within the waveform's range.
    fn at(&self, time: f64) -> f64 {
        let last = self.times.len() - 1;
        if time <= self.times[0] {
            return self.volts[0];
        }
        if time >= self.times[last] {
            return self.volts[last];
        }
        let i = self.times.partition_point(|t| *t <= time) - 1;
        let fraction = interval_fraction(time, self.times[i], self.times[i + 1]);
        let (a, b) = (self.volts[i], self.volts[i + 1]);
        (a * (1.0 - fraction) + b * fraction).clamp(a.min(b), a.max(b))
    }
}

/// The waveform's numeric rows in the corner, checked and with its fixture.
fn sample(
    waveform: &Waveform,
    index: usize,
    corner: Corner,
    c_comp: f64,
    range: &RangeInclusive<f64>,
) -> Result<Sampled, Error> {
    let load = fixture_load(&waveform.fixture, corner, index)?;
    let mut times = Vec::with_capacity(waveform.points.len());
    let mut volts = Vec::with_capacity(waveform.points.len());
    for point in &waveform.points {
        if !point.time.is_finite() {
            return Err(Error::InvalidWaveform(index));
        }
        if let Some(voltage) = point.voltage.get(corner) {
            if !voltage.is_finite() {
                return Err(Error::InvalidWaveform(index));
            }
            if !range.contains(&voltage) {
                return Err(Error::TableRange(index));
            }
            times.push(point.time);
            volts.push(voltage);
        }
    }
    if waveform.points.is_empty() {
        return Err(Error::InvalidWaveform(index));
    }
    if times.is_empty() {
        return Err(Error::Missing(super::Missing::Waveform));
    }
    if times.len() < 2 || times.windows(2).any(|w| w[1] <= w[0]) {
        return Err(Error::InvalidWaveform(index));
    }
    let c_pad = c_comp + load.c_f.unwrap_or(0.0);
    if !c_pad.is_finite() {
        return Err(Error::NonFinite);
    }
    Ok(Sampled {
        times,
        volts,
        load,
        c_pad,
    })
}

/// The fixture as a load: `V_fixture` behind `R_fixture`, with `C_fixture`
/// and `C_dut` at the pad. `V_fixture_min` and `V_fixture_max` fall back to
/// `V_fixture`. A fixture that states an element the module cannot solve is
/// refused, not solved as if it did not.
fn fixture_load(fixture: &Fixture, corner: Corner, index: usize) -> Result<Load, Error> {
    let stated = |value: Option<f64>| value.unwrap_or(0.0) != 0.0;
    if [fixture.r_dut, fixture.l_fixture, fixture.l_dut]
        .into_iter()
        .any(stated)
    {
        return Err(Error::UnsupportedFixture(index));
    }
    let volts = match corner {
        Corner::Typ => None,
        Corner::Min => fixture.v_fixture_min,
        Corner::Max => fixture.v_fixture_max,
    }
    .unwrap_or(fixture.v_fixture);
    let (c_fixture, c_dut) = (
        fixture.c_fixture.unwrap_or(0.0),
        fixture.c_dut.unwrap_or(0.0),
    );
    let c_f = c_fixture + c_dut;
    let valid = volts.is_finite()
        && fixture.r_fixture.is_finite()
        && fixture.r_fixture > 0.0
        && c_f.is_finite()
        && c_fixture >= 0.0
        && c_dut >= 0.0;
    if !valid {
        return Err(Error::InvalidFixture(index));
    }
    Ok(Load {
        volts,
        r_ohm: fixture.r_fixture,
        c_f: Some(c_f),
    })
}

/// Which equations the coefficients of an interval solve.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum System {
    TwoWaveforms,
    Complementary,
    OneTable,
}

impl System {
    /// The [`Method`] that states this system when waveforms give it.
    fn method(self) -> Method {
        match self {
            Self::TwoWaveforms => Method::TwoWaveforms,
            Self::Complementary => Method::Complementary,
            Self::OneTable => Method::OneTable,
        }
    }
}

/// The coefficients at one interval, or `None` where the system is singular
/// or badly conditioned.
fn solve(system: System, currents: &[Currents], rhs: &[f64]) -> Option<(f64, f64)> {
    let eps = CONDITION_EPS;
    // A 2x2 determinant counts when it is not the rounding of its own
    // terms and the two rows are not nearly parallel: |det| against the
    // product of the rows' largest entries bounds the sine of their angle
    // from below.
    let determined =
        |det: f64, scale: f64| det.is_finite() && scale.is_finite() && det.abs() > eps * scale;
    // One table current must be large enough that a coefficient of at most
    // 1 / eps can supply the measured current.
    let scaled = |current: f64, measured: f64| {
        (current.abs() > eps * measured.abs())
            .then_some(measured / current)
            .filter(|k| k.is_finite())
    };
    let c = &currents[0];
    match system {
        System::TwoWaveforms => {
            let [[a11, a12], [a21, a22]] = [
                [c.pullup?, c.pulldown?],
                [currents[1].pullup?, currents[1].pulldown?],
            ];
            if a11.abs().max(a12.abs()) <= eps * rhs[0].abs()
                || a21.abs().max(a22.abs()) <= eps * rhs[1].abs()
            {
                return None;
            }
            let det = a11 * a22 - a12 * a21;
            let scale = a11.abs().max(a12.abs()) * a21.abs().max(a22.abs());
            if !determined(det, scale) {
                return None;
            }
            let pullup = (rhs[0] * a22 - rhs[1] * a12) / det;
            let pulldown = (a11 * rhs[1] - a21 * rhs[0]) / det;
            (pullup.is_finite() && pulldown.is_finite()).then_some((pullup, pulldown))
        }
        System::Complementary => {
            let (pullup_table, pulldown_table) = (c.pullup?, c.pulldown?);
            let denominator = pullup_table - pulldown_table;
            let numerator = rhs[0] - pulldown_table;
            let scale = pullup_table.abs().max(pulldown_table.abs());
            if !determined(denominator, scale) || denominator.abs() <= eps * numerator.abs() {
                return None;
            }
            let pullup = numerator / denominator;
            (pullup.is_finite() && (1.0 - pullup).is_finite()).then_some((pullup, 1.0 - pullup))
        }
        System::OneTable => match (c.pullup, c.pulldown) {
            (Some(current), _) => scaled(current, rhs[0]).map(|pullup| (pullup, 0.0)),
            (None, Some(current)) => scaled(current, rhs[0]).map(|pulldown| (0.0, pulldown)),
            (None, None) => None,
        },
    }
}

/// Fills the undetermined intervals and returns how many there are. `Err` if
/// none is determined.
fn interpolate(
    times: &[f64],
    pullup: &mut [f64],
    pulldown: &mut [f64],
    solved: &[bool],
) -> Result<usize, Error> {
    let (Some(first), Some(last)) = (
        solved.iter().position(|&s| s),
        solved.iter().rposition(|&s| s),
    ) else {
        return Err(Error::Underdetermined);
    };
    let mut count = 0;
    for i in 0..first {
        pullup[i] = pullup[first];
        pulldown[i] = pulldown[first];
        count += 1;
    }
    for i in last + 1..times.len() {
        pullup[i] = pullup[last];
        pulldown[i] = pulldown[last];
        count += 1;
    }
    let mut k = first;
    while k <= last {
        if solved[k] {
            k += 1;
            continue;
        }
        let gap = k;
        while !solved[k] {
            k += 1;
        }
        for i in gap..k {
            let fraction = interval_fraction(times[i], times[gap - 1], times[k]);
            pullup[i] = pullup[gap - 1] + (pullup[k] - pullup[gap - 1]) * fraction;
            pulldown[i] = pulldown[gap - 1] + (pulldown[k] - pulldown[gap - 1]) * fraction;
            count += 1;
        }
    }
    Ok(count)
}

pub(super) fn derive(
    model: &Model,
    tables: &Tables,
    corner: Corner,
    edge: Edge,
) -> Result<Coefficients, Error> {
    let waveforms = match edge {
        Edge::Rising => &model.rising,
        Edge::Falling => &model.falling,
    };
    if waveforms.is_empty() {
        return Err(Error::NoWaveform);
    }
    let system = match (
        tables.pullup.is_some() && tables.pulldown.is_some(),
        waveforms.len() >= 2,
    ) {
        (true, true) => System::TwoWaveforms,
        (true, false) => System::Complementary,
        (false, _) => System::OneTable,
    };
    let used = if system == System::TwoWaveforms { 2 } else { 1 };
    let waveforms = &waveforms[..used];
    if waveforms
        .iter()
        .try_fold(MAX_SAMPLES, |remaining, wave| {
            remaining.checked_sub(wave.points.len())
        })
        .is_none()
    {
        return Err(Error::SampleLimit);
    }
    let (low, high) = tables.range();
    let range = low..=high;
    let sources = waveforms
        .iter()
        .enumerate()
        .map(|(index, waveform)| sample(waveform, index, corner, tables.c_comp, &range))
        .collect::<Result<Vec<_>, _>>()?;
    // Resampling one fixture on two grids cannot give independent equations.
    if matches!(sources.as_slice(), [first, second] if first.load == second.load) {
        return Err(Error::Underdetermined);
    }
    trace(tables, &sources, system, system.method(), corner, edge)
}

/// The coefficients of the `system` at the midpoints of the union of the
/// `sources`' time grids, within the time they share, reporting `method`.
/// See the module documentation for the grid, the equations and the
/// undetermined intervals.
pub(super) fn trace(
    tables: &Tables,
    sources: &[Sampled],
    system: System,
    method: Method,
    corner: Corner,
    edge: Edge,
) -> Result<Coefficients, Error> {
    // The union of the time grids, within the time the sources share.
    let start = sources
        .iter()
        .map(|s| s.times[0])
        .fold(f64::NEG_INFINITY, f64::max);
    let stop = sources
        .iter()
        .map(|s| s.times[s.times.len() - 1])
        .fold(f64::INFINITY, f64::min);
    if start >= stop {
        return Err(Error::Underdetermined);
    }
    let mut times: Vec<f64> = sources
        .iter()
        .flat_map(|s| s.times.iter().copied())
        .filter(|t| *t >= start && *t <= stop)
        .collect();
    times.sort_by(f64::total_cmp);
    times.dedup();

    let count = times.len() - 1;
    let mut midpoints = Vec::with_capacity(count);
    let mut pullup = vec![0.0; count];
    let mut pulldown = vec![0.0; count];
    let mut solved = vec![false; count];
    let mut rhs = [0.0; 2];
    let mut currents: Vec<Currents> = Vec::with_capacity(sources.len());
    for (k, pair) in times.windows(2).enumerate() {
        let (t0, t1) = (pair[0], pair[1]);
        let time = t0.midpoint(t1);
        if !time.is_finite() || midpoints.last().is_some_and(|&last| last >= time) {
            return Err(Error::InvalidTimeGrid);
        }
        midpoints.push(time);
        // Keep the capacitor term finite when opposite-signed times would
        // overflow the duration. Scale its numerator and denominator alike.
        let duration = t1 - t0;
        let (duration, charge_scale) = if duration.is_finite() {
            (duration, 1.0)
        } else {
            (t1 * 0.5 - t0 * 0.5, 0.5)
        };
        currents.clear();
        for (i, source) in sources.iter().enumerate() {
            let (a, b) = (source.at(t0), source.at(t1));
            let v = a.midpoint(b);
            let c = tables.at(v).map_err(|outside| match outside {
                Outside::Table => Error::TableRange(i),
                Outside::NonFinite => Error::NonFinite,
            })?;
            rhs[i] = (source.load.volts - v) / source.load.r_ohm
                - source.c_pad * (charge_scale * b - charge_scale * a) / duration
                - c.clamps;
            if !rhs[i].is_finite() {
                return Err(Error::NonFinite);
            }
            currents.push(c);
        }
        if let Some((ku, kd)) = solve(system, &currents, &rhs) {
            pullup[k] = ku;
            pulldown[k] = kd;
            solved[k] = true;
        }
    }
    let interpolated = interpolate(&midpoints, &mut pullup, &mut pulldown, &solved)?;
    Ok(Coefficients {
        corner,
        edge,
        method,
        start_s: start,
        times: midpoints,
        pullup,
        pulldown,
        interpolated,
    })
}
