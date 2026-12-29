//! A buffer whose `[Ramp]` is its only edge data: the coefficients the
//! rate gives, the load it is read into, the replay into that load, the
//! errors, and a link against an `ngspice` deck of the same coefficients.

use ibis_si::buffer::{
    derive, derive_with_ramp, drive, Coefficients, Error, Load, Method, Missing, RampField,
    RAMP_CURRENT_FRACTION, RAMP_LOAD_OHM, RAMP_STEPS,
};
use ibis_si::check::{DrivenState, Edge, TableKind};
use ibis_si::link::{Driver, Line, Netlist, Node};
use ibis_si::model::{
    Corner, Corners, Fixture, IvPoint, Model, ModelType, Ramp, Waveform, WaveformPoint,
};

mod common;

use common::{measured, ngspice};

const R_UP: f64 = 40.0;
const R_DOWN: f64 = 25.0;
const RISING_RATE: f64 = 1.5e9;
const FALLING_RATE: f64 = 1.2e9;
/// The replay grid of the ramp tests.
const STEP: f64 = 1e-12;
/// The samples of a replay through 5 ns.
const SAMPLES: usize = 5000;
/// Between its grid midpoints a trace interpolates the coefficients
/// linearly, where the true ones are a ratio of linear functions, and a
/// corner of the assumed swing spreads over one interval. On `RAMP_STEPS`
/// intervals the replayed 20%-to-80% rate is within this of the stated
/// one; the measured worst is 6e-4, for the ECL buffer whose die current
/// is a third of its tables' current span, and 4e-4 for the others.
const RATE_TOL: f64 = 2e-3;
/// The same interpolation against two waveforms of a linear edge; the
/// measured worst is 3e-4, the ramp's own, where the waveforms' is 5e-7.
const AGREEMENT_TOL: f64 = 1e-3;
/// ngspice prints six significant digits, so its reference is itself within
/// 5e-6 V; the measured worst disagreement is 4e-5 V over both edges.
const NGSPICE_TOL: f64 = 2e-4;

fn vcc(corner: Corner) -> f64 {
    match corner {
        Corner::Typ => 3.3,
        Corner::Min => 3.0,
        Corner::Max => 3.6,
    }
}

fn c_comp(corner: Corner) -> f64 {
    match corner {
        Corner::Typ => 3e-12,
        Corner::Min => 2.5e-12,
        Corner::Max => 3.5e-12,
    }
}

/// The ramp every synthetic buffer states: both rates in every corner, and
/// no `R_load`, so the load is `RAMP_LOAD_OHM`.
fn ramp() -> Ramp {
    Ramp {
        dv_dt_r: Corners::new(RISING_RATE, 1.2e9, 1.8e9),
        dv_dt_f: Corners::new(FALLING_RATE, 1.0e9, 1.4e9),
        r_load: None,
    }
}

fn stated(ramp: &Ramp, corner: Corner, edge: Edge) -> f64 {
    match edge {
        Edge::Rising => ramp.dv_dt_r,
        Edge::Falling => ramp.dv_dt_f,
    }
    .get(corner)
    .unwrap()
}

fn table(voltages: &[f64], current: fn(f64) -> f64) -> Vec<IvPoint> {
    voltages
        .iter()
        .map(|&v| IvPoint {
            voltage: v,
            current: Corners::uniform(current(v)),
        })
        .collect()
}

/// A synthetic buffer with linear output tables and no clamps. With both
/// tables it is a push-pull buffer: a 40 ohm pull-up to the supply and a
/// 25 ohm pull-down to ground, each spanning far past the rails.
fn buffer(model_type: ModelType, pullup: bool, pulldown: bool) -> Model {
    let table = |current: fn(f64) -> f64| table(&[-3.6, 0.0, 1.8, 3.6, 7.2], current);
    Model {
        model_type,
        voltage_range: Some(Corners::new(3.3, 3.0, 3.6)),
        c_comp: Some(Corners::new(3e-12, 2.5e-12, 3.5e-12)),
        pullup: pullup.then(|| table(|v| -v / R_UP)),
        pulldown: pulldown.then(|| table(|v| v / R_DOWN)),
        ramp: Some(ramp()),
        ..Model::default()
    }
}

/// The push-pull buffer's tables, supply-relative as ECL reads them: both
/// span 2.2 V below the supply, the pull-up to `vcc − 0.8 V` through 40
/// ohms and the pull-down to `vcc − 1.5 V` through 25 ohms.
fn ecl_buffer() -> Model {
    let voltages = [0.0, 0.5, 1.5, 2.2];
    let mut model = buffer(ModelType::Ecl, true, true);
    model.pullup = Some(table(&voltages, |v| (0.8 - v) / R_UP));
    model.pulldown = Some(table(&voltages, |v| (1.5 - v) / R_DOWN));
    model
}

/// Where each output table of a buffer in `corner` pulls to: the supply
/// and ground for a push-pull buffer, and `vcc − 0.8 V` and `vcc − 1.5 V`
/// for the ECL one.
fn rails(model: &Model, corner: Corner) -> (f64, f64) {
    if model.ecl() {
        (vcc(corner) - 0.8, vcc(corner) - 1.5)
    } else {
        (vcc(corner), 0.0)
    }
}

/// The DC pad voltage of the linear buffer under `(ku, kd)` into `r` ohms
/// to `volts`: `Ku · (v − a) / R_UP + Kd · (v − b) / R_DOWN + (v − volts) / r = 0`.
fn level(model: &Model, corner: Corner, (ku, kd): (f64, f64), r: f64, volts: f64) -> f64 {
    let (a, b) = rails(model, corner);
    (ku * a / R_UP + kd * b / R_DOWN + volts / r) / (ku / R_UP + kd / R_DOWN + 1.0 / r)
}

/// The low and high DC levels of `model` into `r` ohms to `volts`: the
/// pull-down alone is on, then the pull-up alone, each where it exists.
fn levels(model: &Model, corner: Corner, r: f64, volts: f64) -> (f64, f64) {
    let (pullup, pulldown) = (
        f64::from(model.pullup.is_some()),
        f64::from(model.pulldown.is_some()),
    );
    (
        level(model, corner, (0.0, pulldown), r, volts),
        level(model, corner, (pullup, 0.0), r, volts),
    )
}

/// The ramp's load for `model` on `edge` in the typ corner: the voltage
/// the model type sends it to, behind `RAMP_LOAD_OHM`. A type that drives
/// nothing, or none stated, is read from the output tables present.
fn ramp_load(model: &Model, edge: Edge) -> Load {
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
    let volts = match kind {
        ModelType::Ecl => 3.3 - 2.0,
        ModelType::OpenDrain => 3.3,
        ModelType::OpenSource => 0.0,
        _ => match edge {
            Edge::Rising => 0.0,
            Edge::Falling => 3.3,
        },
    };
    Load {
        volts,
        r_ohm: RAMP_LOAD_OHM,
        c_f: None,
    }
}

/// The first time a trace sampled every `step` from zero crosses `level`,
/// interpolated between its samples; `None` if it never does.
fn crossing(volts: &[f64], step: f64, level: f64) -> Option<f64> {
    volts.windows(2).enumerate().find_map(|(k, w)| {
        let (a, b) = (w[0], w[1]);
        ((a < level && b >= level) || (a > level && b <= level))
            .then_some((k as f64 + (level - a) / (b - a)) * step)
    })
}

/// The 20%-to-80% rate of a replay from `low` to `high`, or back: a
/// falling edge crosses its 80% level first.
fn rate(volts: &[f64], step: f64, low: f64, high: f64, context: &str) -> f64 {
    let (v20, v80) = (low + 0.2 * (high - low), low + 0.8 * (high - low));
    let (t20, t80) = (
        crossing(volts, step, v20).unwrap_or_else(|| panic!("{context}: never crosses {v20}")),
        crossing(volts, step, v80).unwrap_or_else(|| panic!("{context}: never crosses {v80}")),
    );
    ((v80 - v20) / (t80 - t20)).abs()
}

/// Replays `k` into `load` from its own reference time on `STEP`.
fn replay(model: &Model, k: &Coefficients, load: Load) -> Vec<f64> {
    drive(model, k, load, STEP, SAMPLES).unwrap().volts
}

#[test]
fn the_ramp_gives_coefficients_for_both_edges_and_all_corners() {
    let model = buffer(ModelType::PushPull, true, true);
    assert_eq!(model.ramp.as_ref().unwrap().r_load, None);
    for edge in [Edge::Rising, Edge::Falling] {
        // Without permission the edge has no waveform.
        assert_eq!(derive(&model, Corner::Typ, edge), Err(Error::NoWaveform));
        for corner in Corner::ALL {
            let k = derive_with_ramp(&model, corner, edge).unwrap();
            assert_eq!(k.method, Method::Ramp, "{edge:?} {corner:?}");
            assert_eq!((k.corner, k.edge), (corner, edge));
            assert_eq!(k.interpolated, 0, "{edge:?} {corner:?}");
            assert_eq!(k, derive_with_ramp(&model, corner, edge).unwrap());
            assert!(k.pullup().iter().chain(k.pulldown()).all(|c| c.is_finite()));
            // The grid is the equal intervals, a lead-in and a tail, and
            // the tables' breakpoints inside the swing: at typ both the
            // 1.5 V and the 1.8 V table points of each rising swing.
            assert!(k.times().len() >= RAMP_STEPS + 2, "{edge:?} {corner:?}");
            if corner == Corner::Typ {
                assert_eq!(k.times().len(), RAMP_STEPS + 4, "{edge:?}");
            }
            // The time origin: the trace starts at zero, rests in the
            // start state through its first interval, and ends in the end state.
            assert_eq!(k.start_s, 0.0);
            let (ku, kd) = k.start_state();
            assert!((k.at(0.0).0 - ku).abs() < 1e-9 && (k.at(0.0).1 - kd).abs() < 1e-9);
            let (end_up, end_down) = match edge {
                Edge::Rising => (1.0, 0.0),
                Edge::Falling => (0.0, 1.0),
            };
            let (last_up, last_down) = k.at(k.end_s());
            assert!((last_up - end_up).abs() < 1e-9 && (last_down - end_down).abs() < 1e-9);
            // The coefficients move from one state to the other, complementary.
            for (&up, &down) in k.pullup().iter().zip(k.pulldown()) {
                assert!((up + down - 1.0).abs() < 1e-9, "{edge:?}: {up} + {down}");
            }
        }
    }
}

#[test]
fn the_ramp_load_follows_the_model_type() {
    // IBIS 7.2 §9 implies the load's voltage from Model_type: ground for
    // a rising edge and the supply for a falling one of a push-pull buffer;
    // the supply for open-drain and ground for open-source on either edge.
    // A type that drives nothing, or none stated, is read from the tables.
    let cases = [
        (buffer(ModelType::PushPull, true, true), Edge::Rising),
        (buffer(ModelType::PushPull, true, true), Edge::Falling),
        (buffer(ModelType::OpenDrain, false, true), Edge::Rising),
        (buffer(ModelType::OpenDrain, false, true), Edge::Falling),
        (buffer(ModelType::OpenSource, true, false), Edge::Rising),
        (buffer(ModelType::OpenSource, true, false), Edge::Falling),
        (buffer(ModelType::Unstated, false, true), Edge::Rising),
        (buffer(ModelType::Unstated, true, false), Edge::Falling),
        (buffer(ModelType::Unstated, true, true), Edge::Falling),
        (buffer(ModelType::Passive, false, true), Edge::Falling),
        (buffer(ModelType::Passive, true, true), Edge::Rising),
        (ecl_buffer(), Edge::Rising),
        (ecl_buffer(), Edge::Falling),
    ];
    for (model, edge) in cases {
        let k = derive_with_ramp(&model, Corner::Typ, edge).unwrap();
        assert_eq!(k.method, Method::Ramp, "{:?} {edge:?}", model.model_type);
        // Replayed into the load the type sends the ramp to, the edge
        // starts and ends at the I-V tables' DC levels and crosses its
        // 20% and 80% points at the stated rate.
        let load = ramp_load(&model, edge);
        let (low, high) = levels(&model, Corner::Typ, load.r_ohm, load.volts);
        let (start, end) = match edge {
            Edge::Rising => (low, high),
            Edge::Falling => (high, low),
        };
        assert!(start.abs() < 10.0 && end.abs() < 10.0);
        let volts = replay(&model, &k, load);
        assert!(
            (volts[0] - start).abs() < 1e-9,
            "{:?} {edge:?}: {}",
            model.model_type,
            volts[0]
        );
        assert!(
            (volts[SAMPLES - 1] - end).abs() < 1e-9,
            "{:?} {edge:?}: {}",
            model.model_type,
            volts[SAMPLES - 1]
        );
        let stated = stated(model.ramp.as_ref().unwrap(), Corner::Typ, edge);
        let context = format!("{:?} {edge:?} into {:?}", model.model_type, load);
        let measured = rate(&volts, STEP, low, high, &context);
        assert!(
            ((measured - stated) / stated).abs() < RATE_TOL,
            "{context}: {measured:e} against {stated:e}"
        );
    }

    // The load is the type's to choose: an open-drain buffer has nothing
    // to pull its pad up, so into ground its rising edge never rises.
    let model = buffer(ModelType::OpenDrain, false, true);
    let k = derive_with_ramp(&model, Corner::Typ, Edge::Rising).unwrap();
    let volts = replay(
        &model,
        &k,
        Load {
            volts: 0.0,
            r_ohm: RAMP_LOAD_OHM,
            c_f: None,
        },
    );
    assert!(volts.iter().all(|&v| v.abs() < 1e-9));
    let (_, high) = levels(&model, Corner::Typ, RAMP_LOAD_OHM, 0.0);
    assert!(crossing(&volts, STEP, 0.2 * high).is_none());

    // A model type measured into a suggested termination voltage states
    // it nowhere in [Ramp]: the supply is used instead, which differs.
    let model = buffer(ModelType::OpenDrain, false, true);
    let k = derive_with_ramp(&model, Corner::Typ, Edge::Rising).unwrap();
    let volts = replay(
        &model,
        &k,
        Load {
            volts: 1.8,
            r_ohm: RAMP_LOAD_OHM,
            c_f: None,
        },
    );
    let (low, high) = levels(&model, Corner::Typ, RAMP_LOAD_OHM, 1.8);
    let stated = RISING_RATE;
    let measured = rate(&volts, STEP, low, high, "replay");
    assert!(((measured - stated) / stated).abs() > 0.1);
}

#[test]
fn an_ecl_ramp_returns_to_two_volts_below_the_supply() {
    // For ECL the load returns to Vcc − 2 V on either edge.
    let model = ecl_buffer();
    let k = derive_with_ramp(&model, Corner::Typ, Edge::Rising).unwrap();
    let volts = replay(
        &model,
        &k,
        Load {
            volts: 1.3,
            r_ohm: RAMP_LOAD_OHM,
            c_f: None,
        },
    );
    let (low, high) = levels(&model, Corner::Typ, RAMP_LOAD_OHM, 1.3);
    assert!((volts[0] - low).abs() < 1e-9 && (volts[SAMPLES - 1] - high).abs() < 1e-9);
    assert!(
        ((rate(&volts, STEP, low, high, "replay") - RISING_RATE) / RISING_RATE).abs() < RATE_TOL
    );
}

#[test]
fn waveforms_are_preferred_and_an_unusable_one_is_an_error() {
    let mut model = buffer(ModelType::PushPull, true, true);
    // A waveform on one edge leaves the ramp to the other.
    let fixture = Fixture {
        r_fixture: 50.0,
        ..Fixture::default()
    };
    model.rising = vec![Waveform {
        fixture,
        points: [(0.0, 0.0), (2e-9, 1.8333), (4e-9, 1.8333)]
            .map(|(time, voltage)| WaveformPoint {
                time,
                voltage: Corners::uniform(voltage),
            })
            .to_vec(),
    }];
    assert_eq!(
        derive_with_ramp(&model, Corner::Typ, Edge::Rising)
            .unwrap()
            .method,
        Method::Complementary
    );
    assert_eq!(
        derive_with_ramp(&model, Corner::Typ, Edge::Falling)
            .unwrap()
            .method,
        Method::Ramp
    );

    // A waveform whose corner column is entirely NA is present: it is an
    // error, not an edge without a waveform, and the ramp is not used.
    for point in &mut model.rising[0].points {
        point.voltage.max = None;
    }
    assert_eq!(
        derive_with_ramp(&model, Corner::Max, Edge::Rising),
        Err(Error::Missing(Missing::Waveform))
    );
    assert_eq!(
        derive_with_ramp(&model, Corner::Typ, Edge::Rising)
            .unwrap()
            .method,
        Method::Complementary
    );
    // Nor is one that is malformed.
    model.rising[0].points[1].time = 0.0;
    assert_eq!(
        derive_with_ramp(&model, Corner::Typ, Edge::Rising),
        Err(Error::InvalidWaveform(0))
    );
}

#[test]
fn replay_into_the_ramp_load_reproduces_the_rate_and_the_levels() {
    let model = buffer(ModelType::PushPull, true, true);
    for edge in [Edge::Rising, Edge::Falling] {
        for corner in Corner::ALL {
            let k = derive_with_ramp(&model, corner, edge).unwrap();
            let load = ramp_load(&model, edge);
            let load = Load {
                volts: if load.volts > 0.0 { vcc(corner) } else { 0.0 },
                ..load
            };
            let (low, high) = levels(&model, corner, load.r_ohm, load.volts);
            let (start, end) = match edge {
                Edge::Rising => (low, high),
                Edge::Falling => (high, low),
            };
            // With the die capacitance the model states.
            let volts = replay(&model, &k, load);
            assert!((volts[0] - start).abs() < 1e-9);
            assert!((volts[SAMPLES - 1] - end).abs() < 1e-9);
            let stated = stated(model.ramp.as_ref().unwrap(), corner, edge);
            let measured = rate(&volts, STEP, low, high, "replay");
            assert!(
                ((measured - stated) / stated).abs() < RATE_TOL,
                "{edge:?} {corner:?}: {measured:e} against {stated:e}"
            );
            // Without it, the same rate, as the tables then give it.
            let mut bare = model.clone();
            bare.c_comp = Some(Corners::uniform(0.0));
            let k0 = derive_with_ramp(&bare, corner, edge).unwrap();
            let volts = replay(&bare, &k0, load);
            let measured = rate(&volts, STEP, low, high, "replay");
            assert!(
                ((measured - stated) / stated).abs() < RATE_TOL,
                "{edge:?} {corner:?}: {measured:e} against {stated:e}"
            );
        }
    }
}

#[test]
fn the_die_capacitance_is_counted_once() {
    // The stated rate already includes the current into C_comp. Deriving
    // with the capacitance and replaying with it gives the rate; deriving
    // as if there were none and replaying with it leaves the capacitance
    // to slow the edge a second time. With 10 pF at the die, the current
    // into it is a sixth of the tables' current span, and the second
    // counting costs 6% of the rate.
    let mut model = buffer(ModelType::PushPull, true, true);
    model.c_comp = Some(Corners::uniform(10e-12));
    let load = ramp_load(&model, Edge::Rising);
    let (low, high) = levels(&model, Corner::Typ, load.r_ohm, load.volts);
    let k = derive_with_ramp(&model, Corner::Typ, Edge::Rising).unwrap();
    let once = rate(&replay(&model, &k, load), STEP, low, high, "once");
    assert!(
        ((once - RISING_RATE) / RISING_RATE).abs() < RATE_TOL,
        "{once:e}"
    );

    let mut bare = model.clone();
    bare.c_comp = Some(Corners::uniform(0.0));
    let k0 = derive_with_ramp(&bare, Corner::Typ, Edge::Rising).unwrap();
    let twice = rate(&replay(&model, &k0, load), STEP, low, high, "twice");
    assert!((RISING_RATE - twice) / RISING_RATE > 0.02, "{twice:e}");

    // How the capacitance enters: a linear swing needs the current into it
    // on top of the DC current, so each coefficient leaves the DC one by
    // C · rate over the tables' current span, 14% to 18% of it here. The
    // trace rests in the end state one interval after the swing.
    let duration = (high - low) / RISING_RATE;
    let last = k.times()[k.times().len() - 2];
    let v = low + (high - low) * (last - duration / RAMP_STEPS as f64) / duration;
    let expected =
        complementary(&model, v, load.r_ohm, load.volts) + 10e-12 * RISING_RATE / span(v);
    assert!((k.pullup()[k.pullup().len() - 2] - expected).abs() < 1e-9);
    assert!((k.pullup()[k.pullup().len() - 1] - 1.0).abs() < 1e-9);
}

/// The push-pull buffer's output tables' current span at pad voltage `v`.
fn span(v: f64) -> f64 {
    ((v - 3.3) / R_UP - v / R_DOWN).abs()
}

#[test]
fn a_rate_the_die_capacitance_cannot_produce_is_refused() {
    let mut model = buffer(ModelType::PushPull, true, true);
    // Over a rising swing the tables' current span is least at ground, its
    // low level; over a falling one, at its low level of 1.1 V. With 3 pF
    // at the die, a rate needing more current into the capacitance than
    // that span is refused; one needing less is not.
    let falling_low = level(&model, Corner::Typ, (0.0, 1.0), RAMP_LOAD_OHM, 3.3);
    assert!((falling_low - 1.1).abs() < 1e-9);
    for (edge, lowest) in [(Edge::Rising, 0.0), (Edge::Falling, falling_low)] {
        let limit = span(lowest) / c_comp(Corner::Typ) * RAMP_CURRENT_FRACTION;
        for (rate, refused) in [(limit * 0.9, false), (limit * 1.1, true), (1e11, true)] {
            model.ramp = Some(Ramp {
                dv_dt_r: Corners::uniform(rate),
                dv_dt_f: Corners::uniform(rate),
                r_load: None,
            });
            let result = derive_with_ramp(&model, Corner::Typ, edge);
            assert_eq!(result.is_err(), refused, "{edge:?} at {rate:e}");
            if refused {
                assert_eq!(result, Err(Error::ImplausibleRamp), "{edge:?} at {rate:e}");
            }
        }
    }
    // Without a die capacitance no rate needs current into it.
    model.ramp = Some(Ramp {
        dv_dt_r: Corners::uniform(1e11),
        ..ramp()
    });
    model.c_comp = Some(Corners::uniform(0.0));
    assert_eq!(
        derive_with_ramp(&model, Corner::Typ, Edge::Rising)
            .unwrap()
            .method,
        Method::Ramp
    );
}

#[test]
fn ramp_errors_name_their_field() {
    let (typ, rising) = (Corner::Typ, Edge::Rising);
    let valid = Ramp {
        dv_dt_r: Corners::uniform(RISING_RATE),
        dv_dt_f: Corners::uniform(FALLING_RATE),
        r_load: None,
    };
    fn reject(change: impl Fn(&mut Model), expected: Error, corner: Corner, edge: Edge) {
        let mut model = buffer(ModelType::PushPull, true, true);
        change(&mut model);
        assert_eq!(
            derive_with_ramp(&model, corner, edge),
            Err(expected),
            "{corner:?} {edge:?}"
        );
    }
    reject(|m| m.ramp = None, Error::NoRamp, typ, rising);
    // A rate that is NA in the corner.
    reject(
        |m| {
            m.ramp = Some(Ramp {
                dv_dt_r: Corners {
                    typ: Some(RISING_RATE),
                    min: None,
                    max: None,
                },
                ..valid
            })
        },
        Error::Missing(Missing::Ramp(RampField::RisingRate)),
        Corner::Min,
        rising,
    );
    reject(
        |m| {
            m.ramp = Some(Ramp {
                dv_dt_f: Corners {
                    typ: Some(FALLING_RATE),
                    min: Some(FALLING_RATE),
                    max: None,
                },
                ..valid
            })
        },
        Error::Missing(Missing::Ramp(RampField::FallingRate)),
        Corner::Max,
        Edge::Falling,
    );
    // A rate that is zero, negative or not finite.
    for rate in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        reject(
            |m| {
                m.ramp = Some(Ramp {
                    dv_dt_r: Corners::new(RISING_RATE, rate, RISING_RATE),
                    ..valid
                })
            },
            Error::InvalidRamp(RampField::RisingRate),
            Corner::Min,
            rising,
        );
        reject(
            |m| {
                m.ramp = Some(Ramp {
                    dv_dt_f: Corners::new(FALLING_RATE, FALLING_RATE, rate),
                    ..valid
                })
            },
            Error::InvalidRamp(RampField::FallingRate),
            Corner::Max,
            Edge::Falling,
        );
    }
    // A load that is zero, negative or not finite.
    for r_load in [0.0, -50.0, f64::NAN] {
        reject(
            |m| {
                m.ramp = Some(Ramp {
                    r_load: Some(r_load),
                    ..valid
                })
            },
            Error::InvalidRamp(RampField::Load),
            typ,
            rising,
        );
    }
    // A model with neither output table stays an error.
    reject(
        |m| {
            m.pullup = None;
            m.pulldown = None;
        },
        Error::NoOutputTable,
        typ,
        rising,
    );
    // The load's voltage needs its reference.
    reject(
        |m| {
            m.model_type = ModelType::OpenDrain;
            m.pullup = None;
            m.voltage_range = None;
            m.pulldown_reference = Some(Corners::uniform(0.0));
        },
        Error::Missing(Missing::Reference(TableKind::Pullup)),
        typ,
        rising,
    );
    // A load line that meets the low state twice has no single level.
    reject(
        |m| {
            m.pulldown = Some(table(&[-3.6, 0.0, 1.0, 2.0, 3.6, 7.2], |v| match v {
                v if v <= 1.0 => v / R_DOWN,
                v if v <= 2.0 => (2.0 - v) * 0.04,
                _ => -(v - 2.0) * 0.09,
            }));
        },
        Error::RampLevel(DrivenState::Low),
        typ,
        rising,
    );
    // A pull-up that carries no current leaves the edge no swing.
    reject(
        |m| m.pullup = Some(table(&[-3.6, 0.0, 1.8, 3.6, 7.2], |_| 0.0)),
        Error::RampSwing,
        typ,
        rising,
    );
}

/// The closed-form `Ku` of the complementary buffer whose pad into `r`
/// ohms to `volts` sits at `v`: `Ku · I_pullup(v) + (1 − Ku) · I_pulldown(v) = I_load(v)`.
fn complementary(model: &Model, v: f64, r: f64, volts: f64) -> f64 {
    let (a, b) = rails(model, Corner::Typ);
    let (pullup, pulldown) = ((v - a) / R_UP, (v - b) / R_DOWN);
    ((volts - v) / r - pulldown) / (pullup - pulldown)
}

/// The pad voltage of the complementary buffer under `ku` into `r` ohms
/// to `volts`, the inverse of `complementary`.
fn pad(model: &Model, ku: f64, r: f64, volts: f64) -> f64 {
    level(model, Corner::Typ, (ku, 1.0 - ku), r, volts)
}

#[test]
fn the_ramp_agrees_with_two_waveforms_of_a_linear_edge() {
    // A push-pull buffer with no die capacitance whose coefficients are
    // complementary and swing the pad linearly into 50 ohms to ground
    // from `low` to `high` over `span`. Two fixtures see that edge, which
    // the two-waveform method solves without assuming they are
    // complementary; the ramp states its rate into the first fixture.
    let mut model = buffer(ModelType::PushPull, true, true);
    model.c_comp = Some(Corners::uniform(0.0));
    let (t0, span, end, step) = (1e-9, 1e-9, 4e-9, 1e-12);
    let fixture = |r: f64, volts: f64| Fixture {
        r_fixture: r,
        v_fixture: volts,
        ..Fixture::default()
    };
    let a = (50.0, 0.0);
    let b = (500.0, 3.3);
    let (low, high) = levels(&model, Corner::Typ, a.0, a.1);
    let edge = |first: bool| Waveform {
        fixture: fixture(if first { a.0 } else { b.0 }, if first { a.1 } else { b.1 }),
        points: (0..=(end / step) as usize)
            .map(|k| {
                let time = k as f64 * step;
                let fraction = ((time - t0) / span).clamp(0.0, 1.0);
                let ku = complementary(&model, low + (high - low) * fraction, a.0, a.1);
                let voltage = if first {
                    low + (high - low) * fraction
                } else {
                    pad(&model, ku, b.0, b.1)
                };
                WaveformPoint {
                    time,
                    voltage: Corners::uniform(voltage),
                }
            })
            .collect(),
    };
    model.rising = vec![edge(true), edge(false)];
    let two = derive(&model, Corner::Typ, Edge::Rising).unwrap();
    assert_eq!((two.method, two.interpolated), (Method::TwoWaveforms, 0));

    let mut ramp_only = buffer(ModelType::PushPull, true, true);
    ramp_only.c_comp = Some(Corners::uniform(0.0));
    ramp_only.ramp = Some(Ramp {
        dv_dt_r: Corners::uniform((high - low) / span),
        dv_dt_f: Corners::uniform(FALLING_RATE),
        r_load: Some(a.0),
    });
    let from_ramp = derive_with_ramp(&ramp_only, Corner::Typ, Edge::Rising).unwrap();
    assert_eq!(from_ramp.method, Method::Ramp);
    // The ramp's swing takes `span` too, after its one grid interval of
    // the start level, where the waveforms' takes `span` after `t0`.
    let lead = span / RAMP_STEPS as f64;
    assert!((from_ramp.times()[0] - lead / 2.0).abs() < 1e-15);

    // With no die capacitance the ramp solves the DC coefficients, so at
    // each of its own swing midpoints it gives the closed form exactly.
    let midpoints = from_ramp.times();
    for &t in &midpoints[1..midpoints.len() - 1] {
        let v = low + (high - low) * (t - lead) / span;
        let expected = complementary(&model, v, a.0, a.1);
        let (ku, kd) = from_ramp.at(t);
        assert!(
            (ku - expected).abs() < 1e-9 && (kd - (1.0 - expected)).abs() < 1e-9,
            "at {t:e}: {ku} {kd}"
        );
    }
    // Between their midpoints both traces interpolate. Over the interior
    // of the swing, clear of the ramp's one corner interval at each end,
    // the two agree, and the two-waveform one is complementary too.
    let mut worst = [0.0_f64; 2];
    for k in 1..400 {
        let fraction = k as f64 / 400.0;
        if !(0.06..0.94).contains(&fraction) {
            continue;
        }
        let expected = complementary(&model, low + (high - low) * fraction, a.0, a.1);
        let traces = [
            two.at(t0 + fraction * span),
            from_ramp.at(lead + fraction * span),
        ];
        for (worst, &(ku, kd)) in worst.iter_mut().zip(&traces) {
            *worst = (*worst)
                .max((ku - expected).abs())
                .max((kd - (1.0 - expected)).abs());
        }
    }
    assert!(worst.iter().all(|&w| w < AGREEMENT_TOL), "{worst:?}");
}

/// One coefficient trace as an ngspice source at `node`: held at its first
/// midpoint's value from `start_s` and at its last's through `end_s`, and
/// linear between, as [`Coefficients::at`] reads it.
fn coefficient_source(
    name: &str,
    node: &str,
    k: &Coefficients,
    values: &[f64],
    end_s: f64,
) -> String {
    let mut points = format!(" {:e} {:e}", k.start_s, values[0]);
    for (time, &value) in k.times().iter().zip(values) {
        points.push_str(&format!(" {time:e} {value:e}"));
    }
    points.push_str(&format!(" {end_s:e} {:e}", values[values.len() - 1]));
    format!("V{name} {node} 0 PWL({points})\n")
}

/// A link of `tx` and `rx` on one 50 ohm line of 1 ns into 150 ohms.
fn mismatched_line(samples: usize) -> Netlist {
    Netlist {
        step_s: 5e-12,
        samples,
        nodes: vec![
            Node {
                name: "tx".into(),
                ..Node::default()
            },
            Node {
                name: "rx".into(),
                r_ohm: Some(150.0),
                ..Node::default()
            },
        ],
        pair: None,
        lines: vec![Line {
            from: "tx".into(),
            to: "rx".into(),
            z_ohm: Some(50.0),
            delay_s: Some(1e-9),
            rlgc: None,
        }],
    }
}

#[test]
fn ngspice_agrees_on_a_ramp_only_buffer_driving_a_mismatched_line() {
    // The push-pull buffer from its [Ramp] alone drives a 50 ohm, 1 ns line
    // into 150 ohms. The deck is the same buffer: the linear output tables
    // under the derived coefficients, each as a piecewise-linear source.
    let (model, corner) = (buffer(ModelType::PushPull, true, true), Corner::Typ);
    let end = 4e-9;
    let net = mismatched_line((end / 5e-12) as usize);
    for edge in [Edge::Rising, Edge::Falling] {
        let k = derive_with_ramp(&model, corner, edge).unwrap();
        let mut deck = String::from("Ramp-only buffer into a mismatched line\n");
        deck.push_str(&coefficient_source("ku", "ku", &k, k.pullup(), end));
        deck.push_str(&coefficient_source("kd", "kd", &k, k.pulldown(), end));
        deck.push_str(
            "Bbuf tx 0 I = v(ku)*(v(tx) - 3.3)/40 + v(kd)*v(tx)/25\n\
             Ccomp tx 0 3p\n\
             Tlink tx 0 rx 0 Z0=50 TD=1n\n\
             Rload rx 0 150\n\
             .options reltol=1e-7 abstol=1e-15 vntol=1e-10\n\
             .tran 0.25p 4n 0 0.25p\n",
        );
        // Every 0.1 ns at the link's sample midpoints, through 3.9 ns.
        let points = 40;
        for i in 0..points {
            let time = i as f64 * 1e-10 + 0.5 * 5e-12;
            for name in ["tx", "rx"] {
                deck.push_str(&format!(
                    ".measure tran {name}{i} find v({name}) at={time:e}\n"
                ));
            }
        }
        deck.push_str(".end\n");
        let Some(stdout) = ngspice(
            &deck,
            "ngspice_agrees_on_a_ramp_only_buffer_driving_a_mismatched_line",
        ) else {
            return;
        };

        let wave = net
            .drive(Driver {
                node: "tx",
                model: &model,
                coefficients: &k,
                start_s: 0.0,
                package: None,
            })
            .unwrap();
        let mut worst = 0.0_f64;
        for i in 0..points {
            for name in ["tx", "rx"] {
                let reference = measured(&stdout, &format!("{name}{i}"));
                let sample = wave.volts[name][i * 20];
                worst = worst.max((sample - reference).abs());
            }
        }
        assert!(worst < NGSPICE_TOL, "{edge:?}: {worst:e} V");
    }
}
