use super::derive::{trace, Sampled, System};
use super::{
    Coefficients, Error, Failure, Load, Method, Missing, Outside, RampField, Tables,
    ECL_RETURN_DROP, RAMP_CURRENT_FRACTION, RAMP_LOAD_OHM, RAMP_STEPS,
};
use crate::check::curve::VOLTAGE_EPS;
use crate::check::{DrivenState, Edge, TableKind};
use crate::model::{Corner, Model, ModelType};

/// The voltage behind the `[Ramp]` load for `edge`. IBIS 7.2 §9, "Ramp
/// Rates", implies it from `Model_type`; a type that drives nothing, or
/// none stated, is read from the output tables present. A vendor's
/// suggested termination voltage is not in `[Ramp]`, so it cannot be read.
fn return_voltage(model: &Model, corner: Corner, edge: Edge) -> Result<f64, Error> {
    let reference = |kind: TableKind| {
        kind.reference(model, corner)
            .ok_or(Error::Missing(Missing::Reference(kind)))
    };
    let (pullup, pulldown) = (model.pullup.is_some(), model.pulldown.is_some());
    let kind = match model.model_type {
        ModelType::Unstated | ModelType::Passive if pullup != pulldown => {
            if pullup {
                ModelType::OpenSource
            } else {
                ModelType::OpenDrain
            }
        }
        kind => kind,
    };
    match kind {
        ModelType::Ecl => reference(TableKind::Pullup).map(|vcc| vcc - ECL_RETURN_DROP),
        ModelType::OpenDrain => reference(TableKind::Pullup),
        ModelType::OpenSource => reference(TableKind::Pulldown),
        _ => reference(match edge {
            Edge::Rising => TableKind::Pulldown,
            Edge::Falling => TableKind::Pullup,
        }),
    }
}

/// The coefficients of `edge` from the model's `[Ramp]`. The module
/// documentation gives the shape assumed, the load and the errors.
pub(super) fn derive(
    model: &Model,
    tables: &Tables,
    corner: Corner,
    edge: Edge,
) -> Result<Coefficients, Error> {
    let ramp = model.ramp.as_ref().ok_or(Error::NoRamp)?;
    let field = match edge {
        Edge::Rising => RampField::RisingRate,
        Edge::Falling => RampField::FallingRate,
    };
    let rate = match edge {
        Edge::Rising => ramp.dv_dt_r,
        Edge::Falling => ramp.dv_dt_f,
    }
    .get(corner)
    .ok_or(Error::Missing(Missing::Ramp(field)))?;
    if !(rate.is_finite() && rate > 0.0) {
        return Err(Error::InvalidRamp(field));
    }
    let r_load = ramp.r_load.unwrap_or(RAMP_LOAD_OHM);
    if !(r_load.is_finite() && r_load > 0.0) {
        return Err(Error::InvalidRamp(RampField::Load));
    }
    let load = Load {
        volts: return_voltage(model, corner, edge)?,
        r_ohm: r_load,
        c_f: None,
    };
    // The load draws (v − volts) / r_ohm from the pad.
    let shunt = (1.0 / r_load, load.volts / r_load);
    let (low, high) = tables.range();
    let grid = tables.grid(low, high);
    let level = |state: DrivenState, coefficients: (f64, f64)| {
        tables
            .solve(&grid, (low, high), coefficients, None, shunt)
            .map_err(|failure| match failure {
                Failure::NoSolution | Failure::Ambiguous => Error::RampLevel(state),
                Failure::NonFinite => Error::NonFinite,
            })
    };
    let low_level = level(DrivenState::Low, (0.0, 1.0))?;
    let high_level = level(DrivenState::High, (1.0, 0.0))?;
    let (start, end) = match edge {
        Edge::Rising => (low_level, high_level),
        Edge::Falling => (high_level, low_level),
    };
    let swing = end - start;
    if swing.abs() <= VOLTAGE_EPS {
        return Err(Error::RampSwing);
    }
    let duration = swing.abs() / rate;
    if !duration.is_finite() {
        return Err(Error::NonFinite);
    }
    let step = duration / RAMP_STEPS as f64;

    // The swing's grid in pad volts and in time from its start: equal
    // intervals, and the tables' breakpoints where the pad crosses them.
    // A breakpoint within `VOLTAGE_EPS` of an interval's end is that end,
    // not an interval of its own with a slope of rounding.
    let (lowest, highest) = (start.min(end), start.max(end));
    let mut points: Vec<(f64, f64)> = (0..=RAMP_STEPS)
        .map(|k| {
            let fraction = k as f64 / RAMP_STEPS as f64;
            let volts = if k == 0 {
                start
            } else if k == RAMP_STEPS {
                end
            } else {
                start + swing * fraction
            };
            (volts, fraction * duration)
        })
        .collect();
    points.extend(
        grid.iter()
            .filter(|&&v| lowest < v && v < highest)
            .map(|&v| (v, (v - start) / swing * duration)),
    );
    points.sort_by(|a, b| a.1.total_cmp(&b.1));
    points.dedup_by(|later, kept| (later.0 - kept.0).abs() <= VOLTAGE_EPS);

    // The given rate already includes the current into the die
    // capacitance, and the swing is taken linear to its end level, so the
    // coefficients leave the end states by that current over the output
    // tables' current span. A swing needing more of it than the tables can
    // switch is refused rather than driven.
    let capacitive = tables.c_comp * rate;
    for &(volts, _) in &points {
        let currents = tables.at(volts).map_err(|outside| match outside {
            Outside::Table => Error::TableRange(0),
            Outside::NonFinite => Error::NonFinite,
        })?;
        let span = match (currents.pullup, currents.pulldown) {
            (Some(pullup), Some(pulldown)) => (pullup - pulldown).abs(),
            (Some(only), None) | (None, Some(only)) => only.abs(),
            (None, None) => return Err(Error::NoOutputTable),
        };
        if capacitive > RAMP_CURRENT_FRACTION * span {
            return Err(Error::ImplausibleRamp);
        }
    }

    // The start level for one interval, the swing, then the end level for
    // one interval, so that the trace rests in both states.
    let mut source = Sampled {
        times: Vec::with_capacity(points.len() + 2),
        volts: Vec::with_capacity(points.len() + 2),
        load,
        c_pad: tables.c_comp,
    };
    source.times.push(0.0);
    source.volts.push(start);
    for (volts, time) in points {
        source.times.push(step + time);
        source.volts.push(volts);
    }
    source.times.push(2.0 * step + duration);
    source.volts.push(end);
    let system = if tables.pullup.is_some() && tables.pulldown.is_some() {
        System::Complementary
    } else {
        System::OneTable
    };
    trace(tables, &[source], system, Method::Ramp, corner, edge)
}
