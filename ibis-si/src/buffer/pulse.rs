//! The dynamic clamp of a `[Submodel]` (IBIS 7.2 §6.2): a clamp table whose
//! voltages shift along the axis by a pulse table's offset, from the moment
//! the die voltage crosses a trigger voltage.
//!
//! Both pulse tables move their clamp the same way in pad volts. The `[GND
//! Pulse Table]` offset is added to the `[GND Clamp]` voltages, which are
//! ground-referenced, and the `[POWER Pulse Table]` offset is subtracted
//! from the `[POWER Clamp]` voltages, which the specification measures down
//! from the pullup reference; so a positive ground offset and a negative
//! power offset each move their clamp towards the middle of the swing and
//! make it conduct sooner. With `p(t)` the offset this long after the
//! trigger, the clamp's current is `I_clamp(v − p(t))`: before any trigger,
//! and once the pulse has returned, `p` is zero and the submodel's clamp
//! stands where §6.2's static mode puts it.

use super::{Error, Missing};
use crate::check::curve::Curve;
use crate::check::{FindingKind, TableKind};
use crate::model::{Corner, Model, Submodel, WaveformPoint};

/// One dynamic clamp: a submodel's clamp table and the pulse that shifts it.
pub(super) struct Pulse {
    /// The clamp table, in pad volts, unshifted.
    pub(super) curve: Curve,
    /// The pulse table in the corner: the offset in pad volts against the
    /// time since the trigger, linear between its points and held at its
    /// ends. `None` for the static form, which is never shifted.
    table: Option<Vec<(f64, f64)>>,
    /// The die voltage whose passage starts the pulse: upward for a
    /// `[POWER Pulse Table]` with `V_trigger_r`, downward for a `[GND Pulse
    /// Table]` with `V_trigger_f`. `None` for the static form.
    trigger: Option<f64>,
    rising: bool,
    /// The offset in force, in pad volts.
    offset: f64,
    /// The simulation time of the last trigger, `None` until one occurs.
    since: Option<f64>,
    /// Whether the trigger can still fire in the interval being solved.
    armed: bool,
}

impl Pulse {
    /// The dynamic clamps `submodel` adds in `corner`, reading its clamp
    /// tables against the top-level model's references, which §6.2 has the
    /// submodel inherit: a `[GND Clamp]` and a `[POWER Clamp]`, each used
    /// directly (the static form) or shifted by its pulse table from the
    /// die voltage's crossing of the trigger. A pulse table with no clamp
    /// table of its own shifts nothing.
    pub(super) fn new(
        model: &Model,
        submodel: &Submodel,
        corner: Corner,
    ) -> Result<Vec<Self>, Error> {
        let mut pulses = Vec::new();
        for (kind, clamp, pulse, trigger, rising) in [
            (
                TableKind::GndClamp,
                &submodel.gnd_clamp,
                &submodel.gnd_pulse,
                &submodel.v_trigger_f,
                false,
            ),
            (
                TableKind::PowerClamp,
                &submodel.power_clamp,
                &submodel.power_pulse,
                &submodel.v_trigger_r,
                true,
            ),
        ] {
            let Some(clamp) = clamp else {
                continue;
            };
            let curve = super::curve(model, kind, clamp, kind.reference(model, corner), corner)?;
            // A pulse table is started by its trigger, where `NA` in the min
            // or max column stands for the typ value (§6.2); a clamp with
            // no pulse table is never shifted.
            let (table, trigger) = match pulse {
                Some(pulse) => {
                    let trigger = trigger
                        .and_then(|corners| corners.get(corner).or(corners.typ))
                        .ok_or(Error::Missing(Missing::Pulse(kind)))?;
                    if !trigger.is_finite() {
                        return Err(Error::NonFinite);
                    }
                    (Some(offsets(pulse, kind, corner)?), Some(trigger))
                }
                None => (None, None),
            };
            pulses.push(Self {
                curve,
                table,
                trigger,
                rising,
                offset: 0.0,
                since: None,
                armed: false,
            });
        }
        Ok(pulses)
    }

    /// The current at pad voltage `v`, the clamp shifted by the offset in force.
    pub(super) fn at(&self, v: f64) -> Result<f64, FindingKind> {
        self.curve.at(v - self.offset)
    }

    /// The clamp's table points, shifted by the offset in force.
    pub(super) fn points(&self) -> impl Iterator<Item = f64> + '_ {
        self.curve.points().iter().map(move |p| p.0 + self.offset)
    }

    /// Bring the pulse into the interval whose midpoint is `time_s`, with
    /// its trigger armed. True if the offset moved, so the grid of table
    /// points is stale.
    pub(super) fn retime(&mut self, time_s: f64) -> bool {
        self.armed = true;
        self.shift(time_s)
    }

    /// Set the offset at `time_s`: the pulse table this long since the
    /// trigger, zero without one. True if it moved.
    fn shift(&mut self, time_s: f64) -> bool {
        let offset = self.since.map_or(0.0, |since| self.at_time(time_s - since));
        let moved = offset != self.offset;
        self.offset = offset;
        moved
    }

    /// The pulse table's offset this long after its trigger.
    fn at_time(&self, elapsed: f64) -> f64 {
        let table = self.table.as_deref().unwrap_or(&[]);
        let i = table.partition_point(|&(time, _)| time <= elapsed);
        if i == 0 {
            return table[0].1;
        }
        if i >= table.len() {
            return table[table.len() - 1].1;
        }
        let (t0, v0) = table[i - 1];
        let (t1, v1) = table[i];
        if elapsed == t1 {
            return v1;
        }
        v0 + (v1 - v0) * ((elapsed - t0) / (t1 - t0))
    }

    /// Start the pulse if the die voltage reached or passed its trigger
    /// between the midpoints of two consecutive intervals, `step` apart,
    /// where it was `before` and then `after` at `time_s`: the pulse restarts
    /// from the crossing, which a straight segment between the two puts at
    /// the trigger's fraction of the step. Reaching the trigger counts and
    /// leaving it does not, so an edge that rests on it fires once. It fires
    /// at most once in an interval. True if the offset at `time_s` moved, so
    /// the interval must be solved again.
    pub(super) fn trigger(&mut self, time_s: f64, step: f64, before: f64, after: f64) -> bool {
        let Some(trigger) = self.trigger else {
            return false;
        };
        let crossed = if self.rising {
            before < trigger && trigger <= after
        } else {
            after <= trigger && trigger < before
        };
        if !(self.armed && crossed) {
            return false;
        }
        self.armed = false;
        self.since = Some(time_s - step + (trigger - before) / (after - before) * step);
        self.shift(time_s)
    }
}

/// The pulse table in `corner`: the rows whose voltage the corner states,
/// as time against offset in pad volts.
fn offsets(
    pulse: &[WaveformPoint],
    kind: TableKind,
    corner: Corner,
) -> Result<Vec<(f64, f64)>, Error> {
    let points: Vec<_> = pulse
        .iter()
        .filter_map(|point| Some((point.time, point.voltage.get(corner)?)))
        .collect();
    if points.is_empty() {
        return Err(if pulse.is_empty() {
            Error::InvalidPulse(kind)
        } else {
            Error::Missing(Missing::Pulse(kind))
        });
    }
    let valid = points.len() >= 2
        && points.iter().all(|p| p.0.is_finite() && p.1.is_finite())
        && points.windows(2).all(|w| w[0].0 < w[1].0);
    if valid {
        Ok(points)
    } else {
        Err(Error::InvalidPulse(kind))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_trigger_reached_exactly_fires_once() {
        for (rising, wave) in [(true, [0.0, 2.0, 2.0, 4.0]), (false, [4.0, 2.0, 2.0, 0.0])] {
            let curve = Curve::new(vec![(-1.0, -1.0), (0.0, 0.0)]).expect("two rows");
            let mut pulse = Pulse {
                curve,
                table: Some(vec![(0.0, 0.0), (1.0, 1.0)]),
                trigger: Some(2.0),
                rising,
                offset: 0.0,
                since: None,
                armed: false,
            };
            for (i, pair) in wave.windows(2).enumerate() {
                let time = (i + 1) as f64;
                pulse.retime(time);
                pulse.trigger(time, 1.0, pair[0], pair[1]);
            }
            // Reached at the end of the first interval, and not again.
            assert_eq!(pulse.since, Some(1.0), "rising {rising}");
        }
    }
}
