use super::{Coefficients, Error, Failure, Load, Tables, Transient, MAX_SAMPLES};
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
    // Every submodel that applies to a driving buffer is left out of these
    // tables, so the model that declares one is refused by its name.
    let unresolved = model.unresolved_submodel(true).map(|added| &added.name);
    let unsimulated = model.unsimulated_submodel(true);
    if let Some(name) = unresolved.or(unsimulated.map(|added| &added.submodel.name)) {
        return Err(Error::Submodel(name.clone()));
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
    // The load draws (v − volts) / r_ohm from the pad.
    let shunt = (1.0 / load.r_ohm, load.volts / load.r_ohm);
    let at = |failure: Failure, sample: usize| match failure {
        Failure::NoSolution => Error::NoSolution(sample),
        Failure::Ambiguous => Error::AmbiguousSolution(sample),
        Failure::NonFinite => Error::NonFinite,
    };
    let mut volts = Vec::with_capacity(samples);
    let (ku, kd) = coefficients.start_state();
    let mut v = tables
        .solve(&grid, (low, high), (ku, kd), None, shunt)
        .map_err(|f| at(f, 0))?;
    volts.push(v);
    let capacitive = c_pad > 0.0;
    let offset = if capacitive { 0.5 } else { 0.0 };
    for sample in 1..samples {
        let time = coefficients.start_s + (sample as f64 - offset) * step_s;
        // With a capacitor the unknown is the step's midpoint voltage, which
        // moves half as fast as the endpoint `2m − v`. Restricting that
        // endpoint to the common table range narrows the scan to the
        // midpoints it allows.
        let (range, capacitor) = if capacitive {
            ((low.midpoint(v), high.midpoint(v)), Some((2.0 * g, v)))
        } else {
            ((low, high), None)
        };
        let midpoint = tables
            .solve(&grid, range, coefficients.at(time), capacitor, shunt)
            .map_err(|f| at(f, sample))?;
        v = if capacitive {
            (2.0 * midpoint - v).clamp(low, high)
        } else {
            midpoint
        };
        volts.push(v);
    }
    Ok(Transient {
        start_s: coefficients.start_s,
        step_s,
        volts,
    })
}
