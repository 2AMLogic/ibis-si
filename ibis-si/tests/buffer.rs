//! Behavioural buffer against closed-form coefficients, its own fixtures,
//! an `ngspice` deck and a transmission line.
//!
//! The synthetic buffer has linear tables, so its current into the output
//! tables is `a(t) - b(t) · v`. Each source waveform is the C² smoothstep
//! from the fixture's low DC level to its high one, with a flat lead-in and
//! tail, and the die capacitance is nonzero. The two-waveform equations then
//! give the coefficients in closed form at every instant.

use ibis_si::buffer::{derive, drive, Coefficients, Error, Load, Method, Missing, MAX_SAMPLES};
use ibis_si::check::{check_model, Edge, TableKind};
use ibis_si::link::{
    Driver, Error as LinkError, Line, Netlist, Node, PatternDriver, Waveform as LinkWaveform,
    MAX_BITS,
};
use ibis_si::model::{Corner, Corners, Fixture, IvPoint, Model, Waveform, WaveformPoint};
use ibis_si::pattern::{Polynomial, Prbs};
use std::{
    io::{self, Write},
    process::{Command, Stdio},
};

const R_UP: f64 = 40.0;
const R_DOWN: f64 = 25.0;
/// The waveforms' end.
const END: f64 = 4e-9;
const STEP: f64 = 5e-12;
/// The midpoint scheme is second order in the grid. On a 5 ps grid its
/// coefficients are within this of the continuous-time ones. The measured
/// error is at most 1.6e-5 over both edges and all three corners.
const COEFFICIENT_TOL: f64 = 1e-4;
/// Replay on the derivation grid agrees to rounding for determined intervals
/// with a unique solution.
const REPLAY_TOL: f64 = 1e-9;
/// ngspice prints six significant digits, so its reference is itself within
/// 5e-6 V; the measured worst disagreement on the derivation's grid is
/// 9e-6 V.
const NGSPICE_TOL: f64 = 2e-5;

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

/// Which supply each output table pulls toward, and so how the tables are
/// written: a CMOS push-pull buffer, or an ECL buffer whose both tables are
/// supply-relative.
#[derive(Clone, Copy, Debug)]
enum Kind {
    PushPull,
    Ecl,
}

/// Table voltages and each output table's current as a function of them.
type Tables = (&'static [f64], fn(f64) -> f64, fn(f64) -> f64);

impl Kind {
    fn pullup(self, corner: Corner) -> f64 {
        match self {
            Self::PushPull => vcc(corner),
            Self::Ecl => vcc(corner) - 0.8,
        }
    }

    fn pulldown(self, corner: Corner) -> f64 {
        match self {
            Self::PushPull => 0.0,
            Self::Ecl => vcc(corner) - 1.5,
        }
    }

    /// The buffer with `sources` per edge, sampled every `step`.
    fn model(self, sources: &[Source], step: f64) -> Model {
        let (voltages, pullup, pulldown): Tables = match self {
            // Supply-relative [Pullup], ground-relative [Pulldown].
            Self::PushPull => (&[-3.6, 0.0, 1.8, 3.6, 7.2], |v| -v / R_UP, |v| v / R_DOWN),
            // Both supply-relative, spanning the supply down 2.2 V.
            Self::Ecl => (
                &[0.0, 0.5, 1.5, 2.2],
                |v| (0.8 - v) / R_UP,
                |v| (1.5 - v) / R_DOWN,
            ),
        };
        let table = |f: fn(f64) -> f64| {
            voltages
                .iter()
                .map(|&v| IvPoint {
                    voltage: v,
                    current: Corners::uniform(f(v)),
                })
                .collect()
        };
        Model {
            name: "synthetic".into(),
            ecl: matches!(self, Self::Ecl),
            voltage_range: Some(Corners::new(3.3, 3.0, 3.6)),
            c_comp: Some(Corners::new(3e-12, 2.5e-12, 3.5e-12)),
            pullup: Some(table(pullup)),
            pulldown: Some(table(pulldown)),
            rising: sources
                .iter()
                .map(|s| s.waveform(self, Edge::Rising, step))
                .collect(),
            falling: sources
                .iter()
                .map(|s| s.waveform(self, Edge::Falling, step))
                .collect(),
            ..Model::default()
        }
    }
}

/// A fixture: `r` ohms to a voltage that tracks the supply by ±0.3 V when
/// `tracked`, with `c` at the pad. The pad crosses from `t0` over `span`.
#[derive(Clone, Copy, Debug)]
struct Source {
    r: f64,
    v: f64,
    tracked: bool,
    c: f64,
    t0: f64,
    span: f64,
}

/// 50 ohms to ground.
const A: Source = Source {
    r: 50.0,
    v: 0.0,
    tracked: false,
    c: 0.0,
    t0: 1e-9,
    span: 1.5e-9,
};
/// 50 ohms to the supply, with 1 pF at the pad and a slower edge.
const B: Source = Source {
    r: 50.0,
    v: 3.3,
    tracked: true,
    c: 1e-12,
    t0: 0.8e-9,
    span: 2e-9,
};
/// 500 ohms to the supply, with the ground fixture's edge.
const C: Source = Source {
    r: 500.0,
    v: 3.3,
    tracked: true,
    c: 0.0,
    t0: A.t0,
    span: A.span,
};
/// 50 ohms to halfway up the supply, for the ECL buffer.
const D: Source = Source {
    r: 50.0,
    v: 1.65,
    tracked: true,
    c: 0.0,
    t0: A.t0,
    span: A.span,
};
/// 500 ohms to halfway up the supply, with the slower edge.
const E: Source = Source {
    r: 500.0,
    v: 1.65,
    tracked: true,
    c: 0.0,
    t0: B.t0,
    span: B.span,
};
/// 500 ohms to ground, with the ground fixture's edge: both waveforms then
/// rest at the same voltage before it, which leaves their coefficients
/// undetermined there.
const F: Source = Source {
    r: 500.0,
    v: 0.0,
    tracked: false,
    c: 0.0,
    t0: A.t0,
    span: A.span,
};

/// The C² smoothstep from 0 at `t0` to 1 at `t0 + span`, and its slope.
fn smooth(t0: f64, span: f64, time: f64) -> f64 {
    let x = ((time - t0) / span).clamp(0.0, 1.0);
    x * x * x * (10.0 - 15.0 * x + 6.0 * x * x)
}

fn smooth_slope(t0: f64, span: f64, time: f64) -> f64 {
    let x = ((time - t0) / span).clamp(0.0, 1.0);
    30.0 * x * x * (1.0 - x) * (1.0 - x) / span
}

impl Source {
    fn volts(self, corner: Corner) -> f64 {
        match (self.tracked, corner) {
            (false, _) | (true, Corner::Typ) => self.v,
            (true, Corner::Min) => self.v - 0.3,
            (true, Corner::Max) => self.v + 0.3,
        }
    }

    /// The low and high DC levels at the pad, from the output tables.
    fn low(self, kind: Kind, corner: Corner) -> f64 {
        (self.volts(corner) * R_DOWN + kind.pulldown(corner) * self.r) / (self.r + R_DOWN)
    }

    fn high(self, kind: Kind, corner: Corner) -> f64 {
        (self.volts(corner) * R_UP + kind.pullup(corner) * self.r) / (self.r + R_UP)
    }

    /// The pad voltage of the edge at `time`.
    fn voltage(self, kind: Kind, corner: Corner, edge: Edge, time: f64) -> f64 {
        let (low, high) = (self.low(kind, corner), self.high(kind, corner));
        let fraction = smooth(self.t0, self.span, time);
        match edge {
            Edge::Rising => low + (high - low) * fraction,
            Edge::Falling => high + (low - high) * fraction,
        }
    }

    fn fixture(self) -> Fixture {
        Fixture {
            r_fixture: self.r,
            v_fixture: self.v,
            v_fixture_min: self.tracked.then_some(self.v - 0.3),
            v_fixture_max: self.tracked.then_some(self.v + 0.3),
            c_fixture: (self.c > 0.0).then_some(self.c),
            ..Fixture::default()
        }
    }

    fn load(self, corner: Corner) -> Load {
        Load {
            volts: self.volts(corner),
            r_ohm: self.r,
            c_f: (self.c > 0.0).then_some(self.c),
        }
    }

    /// The current the output tables must carry at `time`, in continuous
    /// time: what the fixture draws, less the current into the capacitances.
    fn table_current(self, kind: Kind, corner: Corner, edge: Edge, time: f64) -> f64 {
        let voltage = self.voltage(kind, corner, edge, time);
        let (low, high) = (self.low(kind, corner), self.high(kind, corner));
        let span = match edge {
            Edge::Rising => high - low,
            Edge::Falling => low - high,
        };
        (self.volts(corner) - voltage) / self.r
            - (c_comp(corner) + self.c) * span * smooth_slope(self.t0, self.span, time)
    }

    fn waveform(self, kind: Kind, edge: Edge, step: f64) -> Waveform {
        Waveform {
            fixture: self.fixture(),
            points: (0..=(END / step) as usize)
                .map(|k| {
                    let time = k as f64 * step;
                    WaveformPoint {
                        time,
                        voltage: Corners::new(
                            self.voltage(kind, Corner::Typ, edge, time),
                            self.voltage(kind, Corner::Min, edge, time),
                            self.voltage(kind, Corner::Max, edge, time),
                        ),
                    }
                })
                .collect(),
        }
    }
}

fn pullup_current(kind: Kind, corner: Corner, v: f64) -> f64 {
    (v - kind.pullup(corner)) / R_UP
}

fn pulldown_current(kind: Kind, corner: Corner, v: f64) -> f64 {
    (v - kind.pulldown(corner)) / R_DOWN
}

/// `Ku`, `Kd` from two waveforms in continuous time.
fn two_waveforms(
    kind: Kind,
    a: Source,
    b: Source,
    corner: Corner,
    edge: Edge,
    time: f64,
) -> (f64, f64) {
    let v = |s: Source| s.voltage(kind, corner, edge, time);
    let [[pua, pda], [pub_, pdb]] = [
        [
            pullup_current(kind, corner, v(a)),
            pulldown_current(kind, corner, v(a)),
        ],
        [
            pullup_current(kind, corner, v(b)),
            pulldown_current(kind, corner, v(b)),
        ],
    ];
    let (ra, rb) = (
        a.table_current(kind, corner, edge, time),
        b.table_current(kind, corner, edge, time),
    );
    let det = pua * pdb - pda * pub_;
    ((ra * pdb - rb * pda) / det, (pua * rb - pub_ * ra) / det)
}

/// `Ku` from one waveform of a push-pull buffer under `Kd = 1 - Ku`.
fn complementary(kind: Kind, a: Source, corner: Corner, edge: Edge, time: f64) -> (f64, f64) {
    let v = a.voltage(kind, corner, edge, time);
    let (pu, pd) = (
        pullup_current(kind, corner, v),
        pulldown_current(kind, corner, v),
    );
    let ku = (a.table_current(kind, corner, edge, time) - pd) / (pu - pd);
    (ku, 1.0 - ku)
}

/// `Kd` from one waveform of an open-drain buffer with no pull-up table.
fn open_drain(kind: Kind, a: Source, corner: Corner, edge: Edge, time: f64) -> (f64, f64) {
    let v = a.voltage(kind, corner, edge, time);
    (
        0.0,
        a.table_current(kind, corner, edge, time) / pulldown_current(kind, corner, v),
    )
}

/// The largest distance from the continuous-time coefficients over the
/// intervals whose midpoints lie in `range`.
fn worst(
    k: &Coefficients,
    expected: impl Fn(f64) -> (f64, f64),
    range: std::ops::Range<f64>,
) -> f64 {
    k.times()
        .iter()
        .zip(k.pullup())
        .zip(k.pulldown())
        .filter(|((&t, _), _)| range.contains(&t))
        .map(|((&t, &ku), &kd)| {
            let (eu, ed) = expected(t);
            (ku - eu).abs().max((kd - ed).abs())
        })
        .fold(0.0, f64::max)
}

const ALL: std::ops::Range<f64> = f64::NEG_INFINITY..f64::INFINITY;

/// The largest distance of a replay of `source` on its own grid from the
/// closed-form waveform.
fn replay_error(kind: Kind, model: &Model, k: &Coefficients, source: Source) -> f64 {
    let corner = k.corner;
    let wave = drive(
        model,
        k,
        source.load(corner),
        STEP,
        (END / STEP) as usize + 1,
    )
    .unwrap();
    wave.volts
        .iter()
        .enumerate()
        .map(|(i, &v)| (v - source.voltage(kind, corner, k.edge, i as f64 * STEP)).abs())
        .fold(0.0, f64::max)
}

#[test]
fn two_waveforms_recover_closed_form_coefficients() {
    let kind = Kind::PushPull;
    let model = kind.model(&[A, B], STEP);
    for edge in [Edge::Rising, Edge::Falling] {
        for corner in Corner::ALL {
            let k = derive(&model, corner, edge).unwrap();
            assert_eq!(k.method, Method::TwoWaveforms);
            assert_eq!(k.interpolated, 0);
            assert_eq!(k.times().len(), (END / STEP) as usize);
            assert_eq!((k.corner, k.edge), (corner, edge));
            assert_eq!(k, derive(&model, corner, edge).unwrap());
            let expected = |t| two_waveforms(kind, A, B, corner, edge, t);
            let error = worst(&k, expected, ALL);
            assert!(error < COEFFICIENT_TOL, "{edge:?} {corner:?}: {error:e}");
            let slack = k
                .times()
                .iter()
                .map(|&t| {
                    let (ku, kd) = expected(t);
                    (ku + kd - 1.0).abs()
                })
                .fold(0.0, f64::max);
            assert!(slack > 0.1, "the two coefficients are not complementary");
        }
    }
}

#[test]
fn coefficients_converge_at_second_order() {
    let kind = Kind::PushPull;
    let errors = [20e-12, 10e-12, 5e-12].map(|step| {
        let model = kind.model(&[A, B], step);
        let k = derive(&model, Corner::Typ, Edge::Rising).unwrap();
        worst(
            &k,
            |t| two_waveforms(kind, A, B, Corner::Typ, Edge::Rising, t),
            ALL,
        )
    });
    let ratios = [errors[0] / errors[1], errors[1] / errors[2]];
    assert!(
        ratios.iter().all(|&r| (3.0..6.0).contains(&r)),
        "{ratios:?}"
    );
}

#[test]
fn source_fixtures_are_reproduced_on_their_own_grid() {
    let kind = Kind::PushPull;
    let model = kind.model(&[A, B], STEP);
    for edge in [Edge::Rising, Edge::Falling] {
        for corner in Corner::ALL {
            let k = derive(&model, corner, edge).unwrap();
            for source in [A, B] {
                let error = replay_error(kind, &model, &k, source);
                assert!(
                    error < REPLAY_TOL,
                    "{edge:?} {corner:?} {source:?}: {error:e}"
                );
            }
        }
    }
}

#[test]
fn ecl_tables_share_the_supply_reference() {
    let kind = Kind::Ecl;
    let model = kind.model(&[D, E], STEP);
    assert!(check_model(&model).is_clean());
    for edge in [Edge::Rising, Edge::Falling] {
        for corner in Corner::ALL {
            let k = derive(&model, corner, edge).unwrap();
            assert_eq!(k.method, Method::TwoWaveforms);
            assert_eq!(k.interpolated, 0);
            let error = worst(&k, |t| two_waveforms(kind, D, E, corner, edge, t), ALL);
            assert!(error < COEFFICIENT_TOL, "{edge:?} {corner:?}: {error:e}");
            let error = replay_error(kind, &model, &k, E);
            assert!(error < REPLAY_TOL, "{edge:?} {corner:?}: {error:e}");
        }
    }
}

#[test]
fn one_waveform_per_edge_states_the_complementary_assumption() {
    let kind = Kind::PushPull;
    let model = kind.model(&[A], STEP);
    for edge in [Edge::Rising, Edge::Falling] {
        for corner in Corner::ALL {
            let k = derive(&model, corner, edge).unwrap();
            assert_eq!(k.method, Method::Complementary);
            assert_eq!(k.interpolated, 0);
            let error = worst(&k, |t| complementary(kind, A, corner, edge, t), ALL);
            assert!(error < COEFFICIENT_TOL, "{edge:?} {corner:?}: {error:e}");
            let error = replay_error(kind, &model, &k, A);
            assert!(error < REPLAY_TOL, "{edge:?} {corner:?}: {error:e}");
        }
    }
}

#[test]
fn one_output_table_needs_one_coefficient() {
    let kind = Kind::PushPull;
    let mut model = kind.model(&[B], STEP);
    model.pullup = None;
    for edge in [Edge::Rising, Edge::Falling] {
        for corner in Corner::ALL {
            let k = derive(&model, corner, edge).unwrap();
            assert_eq!(k.method, Method::OneTable);
            assert_eq!(k.interpolated, 0);
            assert!(k.pullup().iter().all(|&ku| ku == 0.0));
            let error = worst(&k, |t| open_drain(kind, B, corner, edge, t), ALL);
            assert!(error < COEFFICIENT_TOL, "{edge:?} {corner:?}: {error:e}");
            let error = replay_error(kind, &model, &k, B);
            assert!(error < REPLAY_TOL, "{edge:?} {corner:?}: {error:e}");
        }
    }
}

#[test]
fn identical_fixtures_are_underdetermined() {
    let mut model = Kind::PushPull.model(&[A, A], STEP);
    for edge in [Edge::Rising, Edge::Falling] {
        assert_eq!(
            derive(&model, Corner::Typ, edge),
            Err(Error::Underdetermined)
        );
    }
    // The min-corner load is the same with an explicit 0 V override and
    // with the same capacitance split differently between the fixture and DUT.
    // The second waveform's coarser grid does not make it independent.
    model.rising[0].fixture.c_fixture = Some(2e-12);
    let duplicate = &mut model.rising[1];
    duplicate.fixture.v_fixture_min = Some(0.0);
    duplicate.fixture.c_fixture = Some(1e-12);
    duplicate.fixture.c_dut = Some(1e-12);
    duplicate.points = duplicate.points.iter().step_by(20).copied().collect();
    assert_eq!(
        derive(&model, Corner::Min, Edge::Rising),
        Err(Error::Underdetermined)
    );
}

#[test]
fn resting_waveforms_leave_undetermined_intervals() {
    // Both supply fixtures end at the supply, where the pull-up carries no
    // current. Once the faster one has arrived the two rows are nearly
    // parallel, and the continuous-time solution of the same equations
    // diverges. The module reports those intervals instead of solving them.
    let kind = Kind::PushPull;
    let model = kind.model(&[B, C], STEP);
    let k = derive(&model, Corner::Typ, Edge::Rising).unwrap();
    let expected = |t| two_waveforms(kind, B, C, Corner::Typ, Edge::Rising, t);
    let resting = ((END - B.t0 - B.span) / STEP) as usize;
    assert!(k.interpolated >= resting, "{}", k.interpolated);
    assert!(k.interpolated < 2 * resting, "{}", k.interpolated);
    assert!(worst(&k, expected, 0.0..C.t0 + C.span / 2.0) < COEFFICIENT_TOL);
    assert!(k.pullup().iter().chain(k.pulldown()).all(|c| c.is_finite()));
    for list in [k.pullup(), k.pulldown()] {
        let held = list[list.len() - 1];
        assert!(list[list.len() - resting..].iter().all(|&c| c == held));
    }
    for source in [B, C] {
        assert!(matches!(
            drive(
                &model,
                &k,
                source.load(Corner::Typ),
                STEP,
                (END / STEP) as usize + 1
            ),
            Err(Error::NoSolution(_))
        ));
    }
}

#[test]
fn waveforms_on_different_grids_share_the_union() {
    let kind = Kind::PushPull;
    let mut model = kind.model(&[A], STEP);
    model
        .rising
        .push(B.waveform(kind, Edge::Rising, 2.0 * STEP));
    model
        .falling
        .push(B.waveform(kind, Edge::Falling, 2.0 * STEP));
    let k = derive(&model, Corner::Typ, Edge::Rising).unwrap();
    assert_eq!(k.method, Method::TwoWaveforms);
    assert_eq!(k.times().len(), (END / STEP) as usize);
    assert_eq!(k.interpolated, 0);
    let error = worst(
        &k,
        |t| two_waveforms(kind, A, B, Corner::Typ, Edge::Rising, t),
        ALL,
    );
    // Between its own points the 10 ps waveform is a chord, so the union's
    // extra midpoints see it with a second-order error of their own. The
    // measured error is 6.9e-4, where the 5 ps grid alone gives 1.6e-5.
    assert!(error < 2e-3, "{error:e}");
    let b = B.waveform(kind, Edge::Rising, 2.0 * STEP);
    let wave = drive(
        &model,
        &k,
        B.load(Corner::Typ),
        STEP,
        (END / STEP) as usize + 1,
    )
    .unwrap();
    let error = wave
        .volts
        .iter()
        .enumerate()
        .filter(|(i, _)| i % 2 == 0)
        .map(|(i, &v)| (v - b.points[i / 2].voltage.typ.unwrap()).abs())
        .fold(0.0, f64::max);
    assert!(error < REPLAY_TOL, "{error:e}");

    // Replaying at the coarser fixture's own step interpolates coefficients
    // between the derivation midpoints. Its error is about 5.52 µV.
    let wave = drive(&model, &k, B.load(Corner::Typ), 2.0 * STEP, b.points.len()).unwrap();
    let error = wave
        .volts
        .iter()
        .zip(&b.points)
        .map(|(&v, point)| (v - point.voltage.typ.unwrap()).abs())
        .fold(0.0, f64::max);
    assert!(error < 1e-5, "{error:e}");
}

#[test]
fn oversized_inputs_return_the_sample_limit() {
    let kind = Kind::PushPull;
    let model = kind.model(&[A, B], STEP);
    let k = derive(&model, Corner::Typ, Edge::Rising).unwrap();
    let load = A.load(Corner::Typ);
    assert_eq!(
        drive(&model, &k, load, STEP, MAX_SAMPLES + 1),
        Err(Error::SampleLimit)
    );

    // Two waveforms with one point more than the limit between them.
    let points = MAX_SAMPLES / 2 + 1;
    let big = Waveform {
        fixture: A.fixture(),
        points: (0..points)
            .map(|i| WaveformPoint {
                time: i as f64 * 1e-15,
                voltage: Corners::uniform(0.0),
            })
            .collect(),
    };
    let mut model = kind.model(&[], STEP);
    model.rising = vec![big.clone(), big];
    assert_eq!(
        derive(&model, Corner::Typ, Edge::Rising),
        Err(Error::SampleLimit)
    );

    // Every consumed row counts, including rows without a voltage in min.
    let mut model = kind.model(&[A], STEP);
    let points = &mut model.rising[0].points;
    points.clear();
    points.extend((0..=MAX_SAMPLES).map(|i| WaveformPoint {
        time: i as f64 * STEP,
        voltage: Corners {
            typ: Some(0.0),
            min: (i == 0 || i == MAX_SAMPLES).then_some(0.0),
            max: None,
        },
    }));
    assert_eq!(
        derive(&model, Corner::Min, Edge::Rising),
        Err(Error::SampleLimit)
    );
}

#[test]
fn coefficient_midpoints_are_finite_and_increasing() {
    let first = 1e308_f64;
    let mut model = Kind::PushPull.model(&[A], STEP);
    model.rising[0].points = [(first, 0.0), (1.1e308, 1.0)]
        .map(|(time, voltage)| WaveformPoint {
            time,
            voltage: Corners::uniform(voltage),
        })
        .to_vec();
    let k = derive(&model, Corner::Typ, Edge::Rising).unwrap();
    let [time] = k.times() else {
        panic!("expected one interval")
    };
    assert!((*time / 1e308 - 1.05).abs() < 1e-15);
    let coefficients = (k.pullup()[0], k.pulldown()[0]);
    for time in [first, *time, 1.1e308] {
        assert_eq!(k.at(time), coefficients);
    }

    // The span from the first midpoint to the last exceeds the largest finite f64.
    model.rising[0].points = [
        (-1.6e308, 0.0),
        (-1.5e308, 0.0),
        (1.5e308, 0.5),
        (1.6e308, 1.0),
    ]
    .map(|(time, voltage)| WaveformPoint {
        time,
        voltage: Corners::uniform(voltage),
    })
    .to_vec();
    let k = derive(&model, Corner::Typ, Edge::Rising).unwrap();
    assert_eq!(k.times().len(), 3);
    assert!(k.times().windows(2).all(|pair| pair[0] < pair[1]));
    assert_eq!(k.times()[1], 0.0);
    assert_eq!(k.at(0.0), (k.pullup()[1], k.pulldown()[1]));

    // These neighboring intervals round to the same representable midpoint.
    let center = 1.0_f64;
    model.rising[0].points = [center.next_down(), center, center.next_up()]
        .map(|time| WaveformPoint {
            time,
            voltage: Corners::uniform(0.0),
        })
        .to_vec();
    assert_eq!(
        derive(&model, Corner::Typ, Edge::Rising),
        Err(Error::InvalidTimeGrid)
    );
}

#[test]
fn resistive_replay_solves_at_each_sample_time() {
    let mut model = Kind::PushPull.model(&[A], STEP);
    model.c_comp = Some(Corners::uniform(0.0));
    let k = derive(&model, Corner::Typ, Edge::Rising).unwrap();
    let load = Load {
        volts: 1.5,
        r_ohm: 75.0,
        c_f: None,
    };
    let step = 1e-9;
    let wave = drive(&model, &k, load, step, 8).unwrap();
    let dc = |ku: f64, kd: f64| {
        (ku * vcc(Corner::Typ) / R_UP + load.volts / load.r_ohm)
            / (ku / R_UP + kd / R_DOWN + 1.0 / load.r_ohm)
    };
    assert!((wave.volts[0] - dc(0.0, 1.0)).abs() < REPLAY_TOL);
    for (sample, &v) in wave.volts.iter().enumerate().skip(1) {
        let (ku, kd) = k.at(sample as f64 * step);
        assert!((v - dc(ku, kd)).abs() < REPLAY_TOL, "sample {sample}: {v}");
    }
    assert!(wave.volts[3..]
        .iter()
        .all(|&v| (v - dc(1.0, 0.0)).abs() < REPLAY_TOL));
}

#[test]
fn derivation_and_replay_check_endpoint_voltages() {
    let mut model = Kind::PushPull.model(&[A], STEP);
    let step = 1e-9;
    model.rising[0].points = [(0.0, 0.0), (step, 8.0)]
        .map(|(time, voltage)| WaveformPoint {
            time,
            voltage: Corners::uniform(voltage),
        })
        .to_vec();
    assert_eq!(
        derive(&model, Corner::Typ, Edge::Rising),
        Err(Error::TableRange(0))
    );

    // Limit the pulldown table to 1 V. The source step lands on the boundary,
    // while the slower replay would cross it with a valid midpoint.
    model.pulldown = Some(
        [-1.0, 0.0, 1.0]
            .map(|v| IvPoint {
                voltage: v,
                current: Corners::uniform(v / R_DOWN),
            })
            .to_vec(),
    );
    model.rising[0].points[1].voltage = Corners::uniform(1.0);
    let k = derive(&model, Corner::Typ, Edge::Rising).unwrap();
    let load = A.load(Corner::Typ);
    let wave = drive(&model, &k, load, step, 2).unwrap();
    assert!((wave.volts[1] - 1.0).abs() < REPLAY_TOL);
    assert_eq!(
        drive(&model, &k, load, 10.0 * step, 2),
        Err(Error::NoSolution(1))
    );
}

#[test]
fn unusable_inputs_return_typed_errors() {
    fn pullup(model: &mut Model) -> &mut Vec<IvPoint> {
        model.pullup.as_mut().unwrap()
    }
    fn points(model: &mut Model) -> &mut Vec<WaveformPoint> {
        &mut model.rising[0].points
    }
    fn fixture(model: &mut Model) -> &mut Fixture {
        &mut model.rising[0].fixture
    }
    let reject = |change: fn(&mut Model), expected: Error, corner: Corner, edge: Edge| {
        let mut model = Kind::PushPull.model(&[A, B], STEP);
        change(&mut model);
        assert_eq!(derive(&model, corner, edge), Err(expected));
    };
    let (typ, rising) = (Corner::Typ, Edge::Rising);
    reject(|m| m.rising.clear(), Error::NoWaveform, typ, rising);
    reject(
        |m| {
            m.pullup = None;
            m.pulldown = None;
        },
        Error::NoOutputTable,
        typ,
        rising,
    );
    reject(
        |m| m.c_comp = None,
        Error::Missing(Missing::Capacitance),
        typ,
        rising,
    );
    reject(
        |m| {
            m.c_comp = None;
            m.c_comp_pulldown = Some(Corners {
                typ: Some(3e-12),
                min: Some(2.5e-12),
                max: None,
            });
        },
        Error::Missing(Missing::Capacitance),
        Corner::Max,
        rising,
    );
    reject(
        |m| m.c_comp = Some(Corners::uniform(-1e-12)),
        Error::InvalidCapacitance,
        typ,
        rising,
    );
    reject(
        |m| {
            for row in pullup(m) {
                row.current.max = None;
            }
        },
        Error::Missing(Missing::Table(TableKind::Pullup)),
        Corner::Max,
        rising,
    );
    reject(
        |m| {
            for row in points(m) {
                row.voltage.max = None;
            }
        },
        Error::Missing(Missing::Waveform),
        Corner::Max,
        rising,
    );
    reject(
        |m| {
            m.voltage_range = Some(Corners {
                typ: Some(3.3),
                min: Some(3.0),
                max: None,
            });
        },
        Error::Missing(Missing::Reference(TableKind::Pullup)),
        Corner::Max,
        rising,
    );
    reject(
        |m| m.voltage_range = None,
        Error::Missing(Missing::Reference(TableKind::Pullup)),
        typ,
        rising,
    );
    reject(
        |m| m.rising[1].fixture = Fixture::default(),
        Error::InvalidFixture(1),
        typ,
        rising,
    );
    reject(
        |m| fixture(m).r_fixture = 0.0,
        Error::InvalidFixture(0),
        typ,
        rising,
    );
    reject(
        |m| fixture(m).v_fixture_min = Some(f64::NAN),
        Error::InvalidFixture(0),
        Corner::Min,
        rising,
    );
    reject(
        |m| fixture(m).c_fixture = Some(-1e-12),
        Error::InvalidFixture(0),
        typ,
        rising,
    );
    reject(
        |m| fixture(m).r_dut = Some(1.0),
        Error::UnsupportedFixture(0),
        typ,
        rising,
    );
    reject(
        |m| fixture(m).l_fixture = Some(1e-9),
        Error::UnsupportedFixture(0),
        typ,
        rising,
    );
    reject(
        |m| fixture(m).l_dut = Some(1e-9),
        Error::UnsupportedFixture(0),
        typ,
        rising,
    );
    reject(
        |m| m.rising[1].fixture.r_dut = Some(1.0),
        Error::UnsupportedFixture(1),
        typ,
        rising,
    );
    reject(
        |m| points(m)[3].time = points(m)[2].time,
        Error::InvalidWaveform(0),
        typ,
        rising,
    );
    reject(
        |m| points(m).swap(1, 2),
        Error::InvalidWaveform(0),
        typ,
        rising,
    );
    reject(
        |m| points(m)[3].time = f64::NAN,
        Error::InvalidWaveform(0),
        typ,
        rising,
    );
    reject(
        |m| points(m)[3].voltage.typ = Some(f64::NAN),
        Error::InvalidWaveform(0),
        typ,
        rising,
    );
    reject(
        |m| m.rising[1].points.truncate(1),
        Error::InvalidWaveform(1),
        typ,
        rising,
    );
    reject(
        |m| m.rising[1].points.clear(),
        Error::InvalidWaveform(1),
        typ,
        rising,
    );
    reject(
        |m| m.pulldown = Some(vec![]),
        Error::InvalidTable(TableKind::Pulldown),
        typ,
        rising,
    );
    reject(
        |m| {
            m.pulldown = Some(vec![IvPoint {
                voltage: 0.0,
                current: Corners::uniform(0.0),
            }]);
        },
        Error::InvalidTable(TableKind::Pulldown),
        typ,
        rising,
    );
    reject(
        |m| {
            m.pullup = Some(vec![
                IvPoint {
                    voltage: 0.0,
                    current: Corners::uniform(0.0),
                };
                2
            ])
        },
        Error::InvalidTable(TableKind::Pullup),
        typ,
        rising,
    );
    reject(
        |m| {
            for row in pullup(m) {
                row.current.typ = Some(f64::INFINITY);
            }
        },
        Error::NonFinite,
        typ,
        rising,
    );
    reject(
        |m| pullup(m)[2].voltage = f64::NAN,
        Error::NonFinite,
        typ,
        rising,
    );
    // The ground fixture starts at 0 V, below a pull-up that stops at 2.3 V.
    reject(
        |m| {
            m.pullup = Some(
                [-3.6, 0.0, 1.0]
                    .iter()
                    .map(|&v| IvPoint {
                        voltage: v,
                        current: Corners::uniform(-v / R_UP),
                    })
                    .collect(),
            );
        },
        Error::TableRange(0),
        typ,
        rising,
    );
    // The two waveforms share no time interval.
    reject(
        |m| {
            for row in &mut m.rising[1].points {
                row.time += 10.0 * END;
            }
        },
        Error::Underdetermined,
        typ,
        rising,
    );
}

#[test]
fn replay_refuses_what_it_cannot_solve() {
    let model = Kind::PushPull.model(&[A, B], STEP);
    let k = derive(&model, Corner::Typ, Edge::Rising).unwrap();
    let bad_loads = [
        Load {
            volts: 0.0,
            r_ohm: 0.0,
            c_f: None,
        },
        Load {
            volts: 0.0,
            r_ohm: -1.0,
            c_f: None,
        },
        Load {
            volts: f64::NAN,
            r_ohm: 50.0,
            c_f: None,
        },
        Load {
            volts: 0.0,
            r_ohm: 50.0,
            c_f: Some(-1e-12),
        },
    ];
    for load in bad_loads {
        assert_eq!(drive(&model, &k, load, STEP, 10), Err(Error::InvalidLoad));
    }
    let load = A.load(Corner::Typ);
    for (step, samples) in [(0.0, 10), (-1.0, 10), (f64::NAN, 10), (STEP, 0)] {
        assert_eq!(
            drive(&model, &k, load, step, samples),
            Err(Error::InvalidStep)
        );
    }
    // A source far beyond the tables' range has no solution inside them.
    let beyond = Load {
        volts: 1e300,
        r_ohm: 50.0,
        c_f: None,
    };
    assert_eq!(
        drive(&model, &k, beyond, STEP, 10),
        Err(Error::NoSolution(0))
    );
    // A model without C_comp still refuses to replay.
    let mut model = Kind::PushPull.model(&[A, B], STEP);
    model.c_comp = None;
    assert_eq!(
        drive(&model, &k, load, STEP, 10),
        Err(Error::Missing(Missing::Capacitance))
    );
}

// The buffer on a link. The link reports each interval's midpoint voltage,
// at `(k + 1/2) · step_s` into the run: the time at which `drive` reads the
// coefficients and tables for its sample `k + 1`, whose midpoint voltage is
// the mean of its two endpoints.

fn node(name: &str) -> Node {
    Node {
        name: name.into(),
        ..Node::default()
    }
}

/// A link of `tx` and `rx` on one 50 ohm line of `delay_s`.
fn link_net(step: f64, samples: usize, delay_s: f64, rx: Node) -> Netlist {
    Netlist {
        step_s: step,
        samples,
        nodes: vec![node("tx"), rx],
        lines: vec![Line {
            from: "tx".into(),
            to: "rx".into(),
            z_ohm: 50.0,
            delay_s,
        }],
    }
}

fn driven(
    net: &Netlist,
    model: &Model,
    k: &Coefficients,
    start_s: f64,
) -> Result<LinkWaveform, LinkError> {
    net.drive(Driver {
        node: "tx",
        model,
        coefficients: k,
        start_s,
    })
}

/// The voltage at each step's midpoint, which is what the link reports.
fn midpoints(volts: &[f64]) -> Vec<f64> {
    volts.windows(2).map(|w| w[0].midpoint(w[1])).collect()
}

/// The largest distance between two traces.
fn gap(a: &[f64], b: &[f64]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(x, y)| (x - y).abs())
        .fold(0.0, f64::max)
}

/// The push-pull buffer's DC level when its start state drives a load of
/// `g` siemens to ground: `Ku · (v − vcc) / R_UP + Kd · v / R_DOWN + g · v = 0`.
fn dc_level(k: &Coefficients, corner: Corner, g: f64) -> f64 {
    let (ku, kd) = k.start_state();
    (ku * vcc(corner) / R_UP) / (ku / R_UP + kd / R_DOWN + g)
}

#[test]
fn driven_node_is_the_lumped_replay_into_the_same_load() {
    let kind = Kind::PushPull;
    let model = kind.model(&[A, B], STEP);
    // The buffer and its load alone: a link of one node, with 75 ohms to
    // ground, and the same with 1 pF beside the die capacitance.
    for (r_ohm, c_f) in [(75.0, None), (75.0, Some(1e-12))] {
        let net = Netlist {
            step_s: STEP,
            samples: (END / STEP) as usize,
            nodes: vec![Node {
                r_ohm: Some(r_ohm),
                c_f,
                ..node("tx")
            }],
            lines: vec![],
        };
        let load = Load {
            volts: 0.0,
            r_ohm,
            c_f,
        };
        for edge in [Edge::Rising, Edge::Falling] {
            for corner in Corner::ALL {
                let k = derive(&model, corner, edge).unwrap();
                let wave = driven(&net, &model, &k, 0.0).unwrap();
                let replay = drive(&model, &k, load, STEP, net.samples + 1).unwrap();
                let error = gap(&wave.volts["tx"], &midpoints(&replay.volts));
                assert!(error < 1e-6, "{edge:?} {corner:?} {c_f:?}: {error:e}");
            }
        }
    }
}

#[test]
fn driven_link_rests_until_the_edge_reaches_each_end() {
    // An open receiver on a line the buffer mismatches draws no DC current,
    // so the link rests at the start state's open-circuit level: ground for
    // a rising edge, the supply for a falling one.
    let kind = Kind::PushPull;
    let model = kind.model(&[A, B], STEP);
    let (delay, start, samples) = (1e-9, 2e-9, 1200);
    let net = link_net(STEP, samples, delay, node("rx"));
    // The trace begins at `start`; the coefficients first move when B's
    // waveform does, 0.8 ns in, and that wave lands at the receiver a delay later.
    let (begins, moves, lands) = (
        (start / STEP) as usize,
        ((start + B.t0) / STEP) as usize,
        ((start + B.t0 + delay) / STEP) as usize,
    );
    for edge in [Edge::Rising, Edge::Falling] {
        for corner in Corner::ALL {
            let k = derive(&model, corner, edge).unwrap();
            let wave = driven(&net, &model, &k, start).unwrap();
            let (tx, rx) = (&wave.volts["tx"], &wave.volts["rx"]);
            let dc = match edge {
                Edge::Rising => 0.0,
                Edge::Falling => vcc(corner),
            };
            assert!(tx[..begins].iter().all(|&v| v == dc), "{edge:?} {corner:?}");
            assert!(tx[..moves].iter().all(|&v| (v - dc).abs() < 1e-12));
            assert!(rx[..lands].iter().all(|&v| (v - dc).abs() < 1e-9));
            assert!((tx[samples - 1] - dc).abs() > 0.5);
            assert!((rx[samples - 1] - dc).abs() > 0.5);
            // Beginning at `start` only shifts the whole run in time.
            let plain = driven(&net, &model, &k, 0.0).unwrap();
            for name in ["tx", "rx"] {
                let error = gap(&wave.volts[name][begins..], &plain.volts[name]);
                assert!(error < 1e-9, "{edge:?} {corner:?} {name}: {error:e}");
            }
        }
    }
}

#[test]
fn matched_line_delays_the_edge_and_reflects_nothing() {
    let kind = Kind::PushPull;
    let model = kind.model(&[A, B], STEP);
    // The line is a short at DC, so the transmitter starts at its level into
    // 50 ohms, with the line carrying that current, and then sees 50 ohms to
    // ground for every change: the same as a 50 ohm resistor alone.
    let (delay, samples) = (1e-9, 5 * 200);
    let steps = (delay / STEP) as usize;
    let net = link_net(
        STEP,
        samples,
        delay,
        Node {
            r_ohm: Some(50.0),
            ..node("rx")
        },
    );
    let alone = Netlist {
        step_s: STEP,
        samples,
        nodes: vec![Node {
            r_ohm: Some(50.0),
            ..node("tx")
        }],
        lines: vec![],
    };
    for edge in [Edge::Rising, Edge::Falling] {
        let k = derive(&model, Corner::Typ, edge).unwrap();
        let wave = driven(&net, &model, &k, 0.0).unwrap();
        let (tx, rx) = (&wave.volts["tx"], &wave.volts["rx"]);
        let dc = dc_level(&k, Corner::Typ, 1.0 / 50.0);
        assert!((rx[0] - dc).abs() < 1e-9);
        assert!(rx[..steps].iter().all(|&v| (v - dc).abs() < 1e-9));
        // The receiver's change is the transmitter's, one delay later.
        for i in steps..samples {
            assert!((rx[i] - tx[i - steps]).abs() < 1e-6, "{edge:?} sample {i}");
        }
        // Through 2.5 round trips the transmitter sees nothing return.
        let lone = driven(&alone, &model, &k, 0.0).unwrap();
        let error = gap(tx, &lone.volts["tx"]);
        assert!(error < 1e-6, "{edge:?}: {error:e}");
    }
}

#[test]
fn short_mismatched_line_converges_to_the_lumped_load() {
    let kind = Kind::PushPull;
    let model = kind.model(&[A, B], STEP);
    let k = derive(&model, Corner::Typ, Edge::Falling).unwrap();
    // 150 ohms on a 50 ohm line: the transmitter sees the line's impedance
    // until each reflection returns, so it lags the lumped load by a time of
    // the order of the delay. The step follows the delay down.
    let mut errors = Vec::new();
    for delay in [4e-12, 2e-12, 1e-12, 0.5e-12] {
        let net = link_net(
            delay,
            (END / delay) as usize,
            delay,
            Node {
                r_ohm: Some(150.0),
                ..node("rx")
            },
        );
        let wave = driven(&net, &model, &k, 0.0).unwrap();
        let replay = drive(
            &model,
            &k,
            Load {
                volts: 0.0,
                r_ohm: 150.0,
                c_f: None,
            },
            delay,
            net.samples + 1,
        )
        .unwrap();
        let lumped = midpoints(&replay.volts);
        // The receiver shows the lumped voltage one delay later.
        errors.push((
            gap(&wave.volts["tx"], &lumped),
            gap(&wave.volts["rx"][1..], &lumped[..net.samples - 1]),
        ));
    }
    for pair in errors.windows(2) {
        assert!(pair[0].0 > pair[1].0 && pair[0].1 > pair[1].1, "{errors:?}");
    }
    // 7.5e-4 V and 3.3e-4 V measured at the half-picosecond delay.
    assert!(errors[3].0 <= 1e-3 && errors[3].1 <= 1e-3, "{errors:?}");
}

#[test]
fn driven_links_start_from_their_dc_operating_point() {
    let kind = Kind::PushPull;
    let model = kind.model(&[A, B], STEP);
    let k = derive(&model, Corner::Typ, Edge::Falling).unwrap();
    // Two lines in series are one line of twice the delay, whichever way the
    // netlist lists the nodes and lines, and every node rests at the level
    // of the 150 ohm load, each line carrying its current.
    let (samples, delay) = (1000, 1e-9);
    let load = || Node {
        r_ohm: Some(150.0),
        ..node("rx")
    };
    let segment = |from: &str, to: &str| Line {
        from: from.into(),
        to: to.into(),
        z_ohm: 50.0,
        delay_s: delay,
    };
    let single = driven(
        &link_net(STEP, samples, 2.0 * delay, load()),
        &model,
        &k,
        0.0,
    )
    .unwrap();
    for reversed in [false, true] {
        let (mut names, mut lines) = (
            vec![node("tx"), node("tap"), load()],
            vec![segment("tx", "tap"), segment("tap", "rx")],
        );
        if reversed {
            names.swap(0, 2);
            lines.swap(0, 1);
        }
        let cascade = Netlist {
            step_s: STEP,
            samples,
            nodes: names,
            lines,
        };
        let wave = driven(&cascade, &model, &k, 0.0).unwrap();
        let dc = dc_level(&k, Corner::Typ, 1.0 / 150.0);
        assert!((wave.volts["rx"][0] - dc).abs() < 1e-9);
        assert!((wave.volts["tap"][0] - dc).abs() < 1e-9);
        for name in ["tx", "rx"] {
            let error = gap(&wave.volts[name], &single.volts[name]);
            assert!(error < 1e-9, "{name}: {error:e}");
        }
    }
    // An inductor at the receiver is a short at DC: it takes the buffer's
    // current, every node starts at zero, and the link rests there.
    let net = link_net(
        STEP,
        samples,
        delay,
        Node {
            l_h: Some(50e-9),
            ..node("rx")
        },
    );
    let wave = driven(&net, &model, &k, 0.0).unwrap();
    for name in ["tx", "rx"] {
        assert!(
            wave.volts[name][..80].iter().all(|&v| v.abs() < 1e-9),
            "{name}"
        );
    }
}

#[test]
fn driven_links_refuse_what_they_cannot_solve() {
    let kind = Kind::PushPull;
    let mut model = kind.model(&[A], STEP);
    // A pull-up that stops 2.0 V above ground at the pad: the fixture's edge
    // to 1.8 V still derives, but the open-circuit high state does not.
    model.pullup = Some(
        [1.3, 1.8, 3.6, 7.2]
            .iter()
            .map(|&v| IvPoint {
                voltage: v,
                current: Corners::uniform(-v / R_UP),
            })
            .collect(),
    );
    let (step, samples) = (1e-11, 400);
    let net = link_net(step, samples, 1e-9, node("rx"));
    // Rising into the open line, the pad climbs past 2.0 V once the first
    // reflection returns: the sample is named with its midpoint time.
    let k = derive(&model, Corner::Typ, Edge::Rising).unwrap();
    match driven(&net, &model, &k, 0.0) {
        Err(LinkError::NoSolution { sample, time_s }) => {
            assert_eq!(time_s, (sample as f64 + 0.5) * step);
            assert!((200..samples).contains(&sample), "{sample}");
        }
        other => panic!("{other:?}"),
    }
    // The falling edge starts in that high state.
    let k = derive(&model, Corner::Typ, Edge::Falling).unwrap();
    assert!(matches!(
        driven(&net, &model, &k, 0.0),
        Err(LinkError::NoOperatingPoint)
    ));

    let full = kind.model(&[A, B], STEP);
    let k = derive(&full, Corner::Typ, Edge::Rising).unwrap();
    let mut uncompensated = full.clone();
    uncompensated.c_comp = None;
    let reject = |net: Netlist, model: &Model, name: &str, start_s: f64, expected: &str| {
        let error = net
            .drive(Driver {
                node: name,
                model,
                coefficients: &k,
                start_s,
            })
            .unwrap_err()
            .to_string();
        assert!(error.contains(expected), "{error}");
    };
    reject(
        link_net(STEP, 10, 1e-9, node("rx")),
        &full,
        "pad",
        0.0,
        "unknown driver node",
    );
    for start_s in [-1.0, f64::NAN] {
        reject(
            link_net(STEP, 10, 1e-9, node("rx")),
            &full,
            "tx",
            start_s,
            "start_s must be finite",
        );
    }
    reject(
        link_net(
            STEP,
            10,
            1e-9,
            Node {
                r_ohm: Some(0.0),
                ..node("rx")
            },
        ),
        &full,
        "rx",
        0.0,
        "short or an ideal source",
    );
    let mut ideal = link_net(STEP, 10, 1e-9, node("rx"));
    ideal.nodes[1].source = Some(ibis_si::link::Source {
        volts: 1.0,
        r_ohm: 0.0,
        start: 0,
        stop: None,
    });
    reject(ideal, &full, "rx", 0.0, "short or an ideal source");
    reject(
        link_net(STEP, 10, 1e-9, node("rx")),
        &uncompensated,
        "tx",
        0.0,
        "die capacitance is NA or absent",
    );
    // An inductor here and a short there are two shorts at DC, and the
    // current between them would be undetermined.
    let mut clamped = link_net(
        STEP,
        10,
        1e-9,
        Node {
            r_ohm: Some(0.0),
            ..node("rx")
        },
    );
    clamped.nodes[0].l_h = Some(50e-9);
    reject(
        clamped,
        &full,
        "tx",
        0.0,
        "at most one short, ideal source or inductor",
    );
    // Without a buffer a lone node is still not a link.
    let lone = Netlist {
        step_s: STEP,
        samples: 10,
        nodes: vec![node("tx")],
        lines: vec![],
    };
    assert!(lone.simulate().is_err());
    assert!(driven(&lone, &full, &k, 0.0).is_ok());
}

/// Run `deck` in ngspice and return its output, or `None` after a named
/// skip when the program is missing outside CI.
fn ngspice(deck: &str, test: &str) -> Option<String> {
    let mut child = match Command::new("ngspice")
        .args(["-n", "-b"])
        .env("LC_ALL", "C")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
    {
        Ok(child) => child,
        Err(err) if err.kind() == io::ErrorKind::NotFound && std::env::var_os("CI").is_none() => {
            // Write directly so libtest shows the skip even without --nocapture.
            writeln!(io::stderr().lock(), "SKIP {test} (ngspice missing)").unwrap();
            return None;
        }
        Err(err) => panic!("could not run ngspice: {err}"),
    };
    child
        .stdin
        .take()
        .unwrap()
        .write_all(deck.as_bytes())
        .unwrap();
    let output = child.wait_with_output().unwrap();
    let stdout = String::from_utf8_lossy(&output.stdout).to_string();
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        output.status.success(),
        "ngspice failed: {stderr}\n{stdout}"
    );
    Some(stdout)
}

/// The value of the `.measure` named `key` in ngspice's output.
fn measured(stdout: &str, key: &str) -> f64 {
    stdout
        .lines()
        .filter_map(|line| line.split_once('='))
        .find(|(name, _)| name.trim() == key)
        .unwrap_or_else(|| panic!("missing {key}: {stdout}"))
        .1
        .trim()
        .parse()
        .unwrap()
}

/// The buffer's parameters, and each fixture's smoothstep as a function of
/// time, with its slope: `x` is the ramp-clamped argument, `f` the step
/// and `d` the slope.
fn fixture_params(corner: Corner) -> String {
    let kind = Kind::PushPull;
    let p = |name: &str, value: f64| format!(".param {name}={value:e}\n");
    let mut deck = String::new();
    for (name, value) in [
        ("vcc", vcc(corner)),
        ("rup", R_UP),
        ("rdown", R_DOWN),
        ("ccomp", c_comp(corner)),
    ] {
        deck.push_str(&p(name, value));
    }
    for (source, name) in [(A, "a"), (B, "b")] {
        for (key, value) in [
            ("r", source.r),
            ("c", source.c),
            ("v", source.volts(corner)),
            ("l", source.low(kind, corner)),
            ("h", source.high(kind, corner)),
            ("s", source.t0),
            ("w", source.span),
        ] {
            deck.push_str(&p(&format!("{key}{name}"), value));
        }
    }
    for name in ["a", "b"] {
        deck.push_str(&format!(
            ".func x{name}(t) {{ uramp((t-s{name})/w{name}) - uramp((t-s{name}-w{name})/w{name}) }}\n\
             .func f{name}(t) {{ x{name}(t)*x{name}(t)*x{name}(t)*(10 - 15*x{name}(t) + 6*x{name}(t)*x{name}(t)) }}\n\
             .func d{name}(t) {{ 30*x{name}(t)*x{name}(t)*(1-x{name}(t))*(1-x{name}(t))/w{name} }}\n"
        ));
    }
    deck
}

/// The `edge` functions with names ending in `tag`: each fixture's edge as a
/// function, the current the output tables must carry, and `aa{tag}` and
/// `bb{tag}` with `I_tables(v, t) = aa(t) − bb(t)·v` from the two
/// continuous-time equations. The die capacitance is `ccomp`.
fn edge_functions(edge: Edge, tag: &str) -> String {
    let (from, to) = match edge {
        Edge::Rising => ("l", "h"),
        Edge::Falling => ("h", "l"),
    };
    let mut deck = String::new();
    for name in ["a", "b"] {
        deck.push_str(&format!(
            ".func w{tag}{name}(t) {{ {from}{name} + ({to}{name} - {from}{name})*f{name}(t) }}\n\
             .func i{tag}{name}(t) {{ (v{name} - w{tag}{name}(t))/r{name} - (ccomp + c{name})*({to}{name} - {from}{name})*d{name}(t) }}\n"
        ));
    }
    deck.push_str(&format!(
        ".func bb{tag}(t) {{ (i{tag}a(t) - i{tag}b(t))/(w{tag}b(t) - w{tag}a(t)) }}\n\
         .func aa{tag}(t) {{ i{tag}a(t) + bb{tag}(t)*w{tag}a(t) }}\n"
    ));
    deck
}

/// The synthetic push-pull buffer in `corner` on `edge` as an ngspice
/// behavioural source.
fn buffer_deck(corner: Corner, edge: Edge) -> String {
    let mut deck = fixture_params(corner);
    deck.push_str(&edge_functions(edge, ""));
    deck
}

/// The same buffer driven by `bits`, one every `ui_s`, under the pattern
/// rule of `link::PatternDriver`: the first bit's ideal state, plus every
/// transition's whole coefficient trace counted from the ideal state its
/// edge starts in. A trace rests at that state before its lead-in, so an
/// edge contributes nothing until it is triggered, and nothing is dropped
/// when the next one starts. The ideal states are table currents as the
/// low state's pull-down alone and the high state's pull-up alone.
fn pattern_deck(corner: Corner, bits: &[bool], ui_s: f64) -> String {
    let mut deck = fixture_params(corner);
    deck.push_str(&edge_functions(Edge::Rising, "r"));
    deck.push_str(&edge_functions(Edge::Falling, "f"));
    let p = |name: &str, value: f64| format!(".param {name}={value:e}\n");
    for (name, value) in [
        ("aal", 0.0),
        ("bbl", -1.0 / R_DOWN),
        ("aah", -vcc(corner) / R_UP),
        ("bbh", -1.0 / R_UP),
    ] {
        deck.push_str(&p(name, value));
    }
    let low = if bits[0] { "h" } else { "l" };
    let (mut aa, mut bb) = (format!("aa{low}"), format!("bb{low}"));
    for (k, pair) in bits.windows(2).enumerate() {
        if pair[0] == pair[1] {
            continue;
        }
        let (tag, from) = if pair[1] { ("r", "l") } else { ("f", "h") };
        let at = format!("t-{:e}", (k + 1) as f64 * ui_s);
        aa.push_str(&format!(" + aa{tag}({at}) - aa{from}"));
        bb.push_str(&format!(" + bb{tag}({at}) - bb{from}"));
    }
    deck.push_str(&format!(".func aa(t) {{ {aa} }}\n.func bb(t) {{ {bb} }}\n"));
    deck
}

#[test]
fn ngspice_agrees_on_a_load_never_used_in_the_derivation() {
    // The same synthetic push-pull buffer into 75 ohms to 1.5 V with 10 pF at
    // the pad, which is neither fixture.
    let (kind, corner, edge) = (Kind::PushPull, Corner::Typ, Edge::Rising);
    let load = Load {
        volts: 1.5,
        r_ohm: 75.0,
        c_f: Some(10e-12),
    };
    let mut deck = buffer_deck(corner, edge);
    deck.push_str(
        "Bbuf pad 0 I = aa(time) - bb(time)*v(pad)\n\
         Ccomp pad 0 {ccomp}\n\
         Cload pad 0 10p\n\
         Rload pad n1 75\n\
         Vload n1 0 1.5\n\
         .options reltol=1e-7 abstol=1e-15 vntol=1e-10\n\
         .tran 0.25p 4n 0 0.25p\n",
    );
    // Compare every 0.1 ns, clear of the 0.25 ps grid.
    let points = 39;
    for i in 1..=points {
        deck.push_str(&format!(
            ".measure tran v{i} find v(pad) at={:e}\n",
            i as f64 * 1e-10
        ));
    }
    deck.push_str(".end\n");
    let Some(stdout) = ngspice(
        &deck,
        "ngspice_agrees_on_a_load_never_used_in_the_derivation",
    ) else {
        return;
    };

    let model = kind.model(&[A, B], STEP);
    let k = derive(&model, corner, edge).unwrap();
    // On the derivation's own grid, and at twice the step, which interpolates
    // the coefficients in time and is second-order worse: 8.8e-6 V and
    // 1.6e-5 V measured.
    for (step, tolerance) in [(STEP, NGSPICE_TOL), (2.0 * STEP, 4.0 * NGSPICE_TOL)] {
        let wave = drive(&model, &k, load, step, (END / step) as usize + 1).unwrap();
        let every = (1e-10 / step) as usize;
        for i in 1..=points {
            let reference = measured(&stdout, &format!("v{i}"));
            let sample = wave.volts[i * every];
            assert!(
                (sample - reference).abs() < tolerance,
                "{step:e} s: {sample} V vs {reference} V"
            );
        }
    }
}

#[test]
fn ngspice_agrees_on_a_buffer_driving_a_mismatched_line() {
    // The buffer drives a 50 ohm, 1 ns line into 150 ohms. The edge is still
    // running when the first reflection comes back at 2 ns, and both ends
    // start from the charged line's DC state.
    let (kind, corner) = (Kind::PushPull, Corner::Typ);
    let model = kind.model(&[A, B], STEP);
    let net = link_net(
        STEP,
        (END / STEP) as usize,
        1e-9,
        Node {
            r_ohm: Some(150.0),
            ..node("rx")
        },
    );
    for edge in [Edge::Rising, Edge::Falling] {
        let mut deck = buffer_deck(corner, edge);
        deck.push_str(
            "Bbuf tx 0 I = aa(time) - bb(time)*v(tx)\n\
             Ccomp tx 0 {ccomp}\n\
             Tlink tx 0 rx 0 Z0=50 TD=1n\n\
             Rload rx 0 150\n\
             .options reltol=1e-7 abstol=1e-15 vntol=1e-10\n\
             .tran 0.25p 4n 0 0.25p\n",
        );
        // Every 0.1 ns at the link's sample midpoints, through 3.9 ns. The
        // measured worst disagreement is 2.4e-5 V over both edges and ends.
        let points = ((END - 1e-10) / 1e-10) as usize + 1;
        for i in 0..points {
            let time = i as f64 * 1e-10 + 0.5 * STEP;
            for name in ["tx", "rx"] {
                deck.push_str(&format!(
                    ".measure tran {name}{i} find v({name}) at={time:e}\n"
                ));
            }
        }
        deck.push_str(".end\n");
        let Some(stdout) = ngspice(
            &deck,
            "ngspice_agrees_on_a_buffer_driving_a_mismatched_line",
        ) else {
            return;
        };

        let k = derive(&model, corner, edge).unwrap();
        let wave = driven(&net, &model, &k, 0.0).unwrap();
        let every = (1e-10 / STEP) as usize;
        for i in 0..points {
            for name in ["tx", "rx"] {
                let reference = measured(&stdout, &format!("{name}{i}"));
                let sample = wave.volts[name][i * every];
                assert!(
                    (sample - reference).abs() < 1e-4,
                    "{edge:?} {name} at {} s: {sample} V vs {reference} V",
                    i as f64 * 1e-10 + 0.5 * STEP
                );
            }
        }
    }
}

// A bit pattern. Each transition plays its edge's trace from its bit
// boundary, and an edge that starts before the previous one has ended adds
// its trace to what is still running. See `link::PatternDriver`.

fn patterned(
    net: &Netlist,
    model: &Model,
    rising: &Coefficients,
    falling: &Coefficients,
    bits: &[bool],
    ui_s: f64,
) -> Result<LinkWaveform, LinkError> {
    net.drive_pattern(PatternDriver {
        node: "tx",
        model,
        rising,
        falling,
        bits,
        ui_s,
    })
}

/// The transitions of `bits`: when each starts and the edge it plays.
fn transitions<'a>(
    rising: &'a Coefficients,
    falling: &'a Coefficients,
    bits: &[bool],
    ui_s: f64,
) -> Vec<(f64, &'a Coefficients)> {
    bits.windows(2)
        .enumerate()
        .filter(|(_, w)| w[0] != w[1])
        .map(|(k, w)| ((k + 1) as f64 * ui_s, if w[1] { rising } else { falling }))
        .collect()
}

/// The coefficients at `time` under the documented rule, read straight off
/// the traces: the first transition's trace as the single-edge call plays
/// it, then each later transition's trace counted from the ideal state its
/// edge starts in. Before any transition, the ideal state of the first bit.
fn schedule(
    rising: &Coefficients,
    falling: &Coefficients,
    bits: &[bool],
    ui_s: f64,
    time: f64,
) -> (f64, f64) {
    let mut state = None;
    for (at, k) in transitions(rising, falling, bits, ui_s) {
        if at > time {
            break;
        }
        let (ku, kd) = k.at(time - at + k.start_s);
        let (iu, id) = k.start_state();
        state = Some(match state {
            None => (ku, kd),
            Some((a, b)) => (a + ku - iu, b + kd - id),
        });
    }
    state.unwrap_or_else(|| {
        if bits[0] {
            falling.start_state()
        } else {
            rising.start_state()
        }
    })
}

/// The pad voltage of the push-pull buffer at coefficients `(ku, kd)` into
/// `r` ohms to ground, with no capacitance:
/// `ku·(v − vcc)/R_UP + kd·v/R_DOWN + v/r = 0`.
fn resistive(corner: Corner, (ku, kd): (f64, f64), r: f64) -> f64 {
    (ku * vcc(corner) / R_UP) / (ku / R_UP + kd / R_DOWN + 1.0 / r)
}

#[test]
fn one_transition_is_the_single_edge_call() {
    let kind = Kind::PushPull;
    let model = kind.model(&[A, B], STEP);
    let net = link_net(
        STEP,
        1500,
        1e-9,
        Node {
            r_ohm: Some(150.0),
            ..node("rx")
        },
    );
    let ui_s = 300.0 * STEP;
    for corner in Corner::ALL {
        let rising = derive(&model, corner, Edge::Rising).unwrap();
        let falling = derive(&model, corner, Edge::Falling).unwrap();
        for (bits, k) in [
            (&[false, true][..], &rising),
            (&[true, false][..], &falling),
            (&[false, false, true][..], &rising),
            (&[true, true, false][..], &falling),
        ] {
            let wave = patterned(&net, &model, &rising, &falling, bits, ui_s).unwrap();
            let single = driven(&net, &model, k, (bits.len() - 1) as f64 * ui_s).unwrap();
            for name in ["tx", "rx"] {
                assert_eq!(
                    wave.volts[name], single.volts[name],
                    "{corner:?} {bits:?} {name}"
                );
            }
        }
    }
}

#[test]
fn a_constant_pattern_stays_at_its_dc_operating_point() {
    let kind = Kind::PushPull;
    let model = kind.model(&[A, B], STEP);
    let net = link_net(
        STEP,
        800,
        1e-9,
        Node {
            r_ohm: Some(150.0),
            ..node("rx")
        },
    );
    for corner in Corner::ALL {
        let rising = derive(&model, corner, Edge::Rising).unwrap();
        let falling = derive(&model, corner, Edge::Falling).unwrap();
        for (bit, k) in [(false, &rising), (true, &falling)] {
            let wave = patterned(&net, &model, &rising, &falling, &[bit; 9], 2e-9).unwrap();
            let dc = dc_level(k, corner, 1.0 / 150.0);
            for name in ["tx", "rx"] {
                let volts = &wave.volts[name];
                assert!(
                    (volts[0] - dc).abs() < 1e-9,
                    "{corner:?} {bit} {name}: {}",
                    volts[0]
                );
                assert!(
                    volts.iter().all(|v| (v - volts[0]).abs() < 1e-12),
                    "{corner:?} {bit} {name}"
                );
            }
        }
    }
}

#[test]
fn a_settled_pattern_is_the_shifted_single_edges() {
    let kind = Kind::PushPull;
    let model = kind.model(&[A, B], STEP);
    let bits = [
        false, true, true, true, true, false, false, false, false, true, true, true, true, false,
        false, false,
    ];
    // Eight nanoseconds a bit: the trace ends at 4 ns and the matched
    // line's round trip is 2 ns, so each edge ends and the link settles
    // before the next transition.
    let per_bit = 1600;
    let ui_s = per_bit as f64 * STEP;
    let net = link_net(
        STEP,
        bits.len() * per_bit,
        1e-9,
        Node {
            r_ohm: Some(50.0),
            ..node("rx")
        },
    );
    let rising = derive(&model, Corner::Typ, Edge::Rising).unwrap();
    let falling = derive(&model, Corner::Typ, Edge::Falling).unwrap();
    let wave = patterned(&net, &model, &rising, &falling, &bits, ui_s).unwrap();
    assert_eq!(transitions(&rising, &falling, &bits, ui_s).len(), 4);
    for (at, k) in transitions(&rising, &falling, &bits, ui_s) {
        let single = driven(&net, &model, k, 0.0).unwrap();
        // The transition's sample, counted in whole bits.
        let first = (at / ui_s).round() as usize * per_bit;
        for name in ["tx", "rx"] {
            let error = gap(
                &wave.volts[name][first..first + per_bit],
                &single.volts[name][..per_bit],
            );
            assert!(error < 1e-9, "{:?} {name}: {error:e}", k.edge);
        }
    }
}

#[test]
fn overlapping_edges_add_their_traces() {
    let kind = Kind::PushPull;
    let mut model = kind.model(&[A, B], STEP);
    // No die capacitance and a 50 ohm resistor alone: each sample is the
    // resistive solution at the coefficients the rule gives, so the samples
    // pin the coefficients at every overlap.
    model.c_comp = Some(Corners::uniform(0.0));
    let net = Netlist {
        step_s: STEP,
        samples: 2400,
        nodes: vec![Node {
            r_ohm: Some(50.0),
            ..node("tx")
        }],
        lines: vec![],
    };
    let rising = derive(&model, Corner::Typ, Edge::Rising).unwrap();
    let falling = derive(&model, Corner::Typ, Edge::Falling).unwrap();
    let bits = [
        false, true, false, true, true, false, true, false, false, true, false, true, true, true,
        false, true,
    ];
    // 3 ns a bit overlaps each edge with the next, as the trace runs to
    // 4 ns; 0.5 ns is shorter than either lead-in, 0.8 and 1 ns, so every
    // edge starts before the one before it has moved. Both traces begin at
    // their ideal state, so no boundary jumps. Every sample stays inside
    // the output tables' common range, -3.6 to 6.9 V at the pad.
    let first = |k: &Coefficients| (k.pullup()[0], k.pulldown()[0]);
    assert!((first(&rising).0).abs() < 1e-9 && (first(&rising).1 - 1.0).abs() < 1e-9);
    assert!((first(&falling).0 - 1.0).abs() < 1e-9 && first(&falling).1.abs() < 1e-9);
    for ui_s in [3.0e-9, 0.5e-9] {
        let wave = patterned(&net, &model, &rising, &falling, &bits, ui_s).unwrap();
        for (k, &v) in wave.volts["tx"].iter().enumerate() {
            let time = (k as f64 + 0.5) * STEP;
            let expected = resistive(
                Corner::Typ,
                schedule(&rising, &falling, &bits, ui_s, time),
                50.0,
            );
            assert!(
                (v - expected).abs() < 1e-12,
                "{ui_s:e} s: sample {k}: {v} vs {expected}"
            );
            assert!(
                v.is_finite() && (-3.6..=6.9).contains(&v),
                "{ui_s:e} s: sample {k} leaves the output tables: {v}"
            );
        }
    }
    // Both traces run to 4 ns, past the next transition at 3 ns, and past
    // several at 0.5 ns. Neither has moved 0.5 ns in, so at that unit
    // interval every edge starts before the one before it has moved.
    for k in [&rising, &falling] {
        assert!(k.end_s() - k.start_s > 3.0e-9, "{:?}", k.edge);
        let first = (k.pullup()[0], k.pulldown()[0]);
        let moved = k
            .times()
            .iter()
            .enumerate()
            .find(|&(i, _)| {
                (k.pullup()[i] - first.0).abs() > 1e-9 || (k.pulldown()[i] - first.1).abs() > 1e-9
            })
            .map_or(f64::INFINITY, |(_, &t)| t);
        assert!(moved > 0.5e-9, "{:?}: {moved:e}", k.edge);
    }
    assert_eq!(transitions(&rising, &falling, &bits, 0.5e-9).len(), 11);
}

#[test]
fn a_trace_that_does_not_start_at_its_ideal_state_jumps_by_the_difference() {
    let kind = Kind::PushPull;
    let mut model = kind.model(&[A, F], STEP);
    model.c_comp = Some(Corners::uniform(0.0));
    // Both waveforms of the rising edge rest at ground, so its coefficients
    // are undetermined until it moves and held from the first determined
    // interval: the trace does not start at the low state.
    let rising = derive(&model, Corner::Typ, Edge::Rising).unwrap();
    let falling = derive(&model, Corner::Typ, Edge::Falling).unwrap();
    let first = (
        *rising.pullup().first().unwrap(),
        *rising.pulldown().first().unwrap(),
    );
    assert!(rising.interpolated > 0, "{}", rising.interpolated);
    assert_ne!(first, rising.start_state());
    assert!((first.0 - 0.0).abs() > 1e-9, "{first:?}");

    // Six nanoseconds a bit: every edge rests before the next, so across
    // a boundary the coefficients change by the new trace's seam alone.
    let bits = [false, true, false, true, false, true];
    let ui_s = 6.0e-9;
    let net = Netlist {
        step_s: STEP,
        samples: (bits.len() as f64 * ui_s / STEP) as usize,
        nodes: vec![Node {
            r_ohm: Some(50.0),
            ..node("tx")
        }],
        lines: vec![],
    };
    let wave = patterned(&net, &model, &rising, &falling, &bits, ui_s).unwrap();
    for (k, &v) in wave.volts["tx"].iter().enumerate() {
        let time = (k as f64 + 0.5) * STEP;
        let expected = resistive(
            Corner::Typ,
            schedule(&rising, &falling, &bits, ui_s, time),
            50.0,
        );
        assert!(
            (v - expected).abs() < 1e-12,
            "sample {k}: {v} vs {expected}"
        );
    }
    // At a rising boundary the pad moves by the seam alone: the trace's
    // first value, less the low state it is counted from. The falling
    // trace starts at the high state, so its boundary has no jump.
    for (at, k) in transitions(&rising, &falling, &bits, ui_s) {
        let before = schedule(&rising, &falling, &bits, ui_s, at - STEP);
        let after = schedule(&rising, &falling, &bits, ui_s, at + STEP);
        let seam = (
            k.pullup()[0] - k.start_state().0,
            k.pulldown()[0] - k.start_state().1,
        );
        let change = (after.0 - before.0, after.1 - before.1);
        assert!(
            (change.0 - seam.0).abs() < 1e-12 && (change.1 - seam.1).abs() < 1e-12,
            "{:?} at {at:e}: {change:?} vs {seam:?}",
            k.edge
        );
        let jump =
            (resistive(Corner::Typ, after, 50.0) - resistive(Corner::Typ, before, 50.0)).abs();
        if k.edge == Edge::Rising {
            // Measured: the seam is (0.0018, -0.376), a pad jump of 3 to
            // 20 mV that grows with the number of edges behind it.
            assert!(seam.1 < -0.3, "{seam:?}");
            assert!(jump > 1e-9, "{at:e}: {jump:e}");
        } else {
            assert!(jump < 1e-9, "{at:e}: {jump:e}");
        }
    }
}

#[test]
fn pattern_drivers_refuse_what_they_cannot_solve() {
    let kind = Kind::PushPull;
    let model = kind.model(&[A, B], STEP);
    let net = link_net(STEP, 600, 1e-9, node("rx"));
    let rising = derive(&model, Corner::Typ, Edge::Rising).unwrap();
    let falling = derive(&model, Corner::Typ, Edge::Falling).unwrap();
    let other = derive(&model, Corner::Min, Edge::Falling).unwrap();
    let bits = [false, true, false];
    let reject = |rising: &Coefficients,
                  falling: &Coefficients,
                  bits: &[bool],
                  ui_s: f64,
                  expected: &str| {
        let error = net
            .drive_pattern(PatternDriver {
                node: "tx",
                model: &model,
                rising,
                falling,
                bits,
                ui_s,
            })
            .unwrap_err()
            .to_string();
        assert!(error.contains(expected), "{error}");
    };
    reject(&rising, &other, &bits, 1e-9, "same corner");
    reject(
        &falling,
        &rising,
        &bits,
        1e-9,
        "the rising and the falling edge",
    );
    reject(
        &rising,
        &rising,
        &bits,
        1e-9,
        "the rising and the falling edge",
    );
    for ui_s in [0.0, -1e-9, f64::NAN, f64::INFINITY] {
        reject(
            &rising,
            &falling,
            &bits,
            ui_s,
            "ui_s must be finite and positive",
        );
    }
    reject(&rising, &falling, &[], 1e-9, "at least one bit");
    reject(
        &rising,
        &falling,
        &vec![false; MAX_BITS + 1],
        1e-9,
        "more than",
    );
    let error = net
        .drive_pattern(PatternDriver {
            node: "pad",
            model: &model,
            rising: &rising,
            falling: &falling,
            bits: &bits,
            ui_s: 1e-9,
        })
        .unwrap_err()
        .to_string();
    assert!(error.contains("unknown driver node"), "{error}");

    // A pull-up that stops 2.0 V above ground at the pad: the edge into the
    // open line still derives, but the pad leaves the tables once the first
    // reflection returns. The sample is named with its midpoint time.
    let mut short = kind.model(&[A], STEP);
    short.pullup = Some(
        [1.3, 1.8, 3.6, 7.2]
            .iter()
            .map(|&v| IvPoint {
                voltage: v,
                current: Corners::uniform(-v / R_UP),
            })
            .collect(),
    );
    let (step, samples) = (1e-11, 600);
    let net = link_net(step, samples, 1e-9, node("rx"));
    let rising = derive(&short, Corner::Typ, Edge::Rising).unwrap();
    let falling = derive(&short, Corner::Typ, Edge::Falling).unwrap();
    match net.drive_pattern(PatternDriver {
        node: "tx",
        model: &short,
        rising: &rising,
        falling: &falling,
        bits: &[false, true],
        ui_s: 1e-9,
    }) {
        Err(LinkError::NoSolution { sample, time_s }) => {
            assert_eq!(time_s, (sample as f64 + 0.5) * step);
            assert!((300..samples).contains(&sample), "{sample}");
        }
        other => panic!("{other:?}"),
    }
}

#[test]
fn ngspice_agrees_on_a_fast_pattern_into_a_mismatched_line() {
    // Twenty pseudo-random bits 0.5 ns apart, shorter than either lead-in,
    // 0.8 and 1 ns, so every edge starts before the one before it has
    // moved, into a 50 ohm, 1 ns line with 150 ohms at the far end.
    let corner = Corner::Typ;
    let model = Kind::PushPull.model(&[A, B], STEP);
    let bits: Vec<bool> = Prbs::new(Polynomial::Prbs7, 1).unwrap().take(20).collect();
    assert_eq!(
        bits.iter().map(|&b| u8::from(b)).collect::<Vec<_>>(),
        [0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 0, 1, 0, 1, 0, 1, 0]
    );
    let ui_s = 0.5e-9;
    let end = bits.len() as f64 * ui_s;
    let net = link_net(
        STEP,
        (end / STEP) as usize,
        1e-9,
        Node {
            r_ohm: Some(150.0),
            ..node("rx")
        },
    );
    let mut deck = pattern_deck(corner, &bits, ui_s);
    deck.push_str(&format!(
        "Bbuf tx 0 I = aa(time) - bb(time)*v(tx)\n\
         Ccomp tx 0 {{ccomp}}\n\
         Tlink tx 0 rx 0 Z0=50 TD=1n\n\
         Rload rx 0 150\n\
         .options reltol=1e-7 abstol=1e-15 vntol=1e-10\n\
         .tran 0.25p {end:e} 0 0.25p\n"
    ));
    // Every 0.1 ns at the link's sample midpoints, clear of the 0.25 ps
    // grid, through the run's last whole sample.
    let points = ((end - 1e-10) / 1e-10) as usize + 1;
    for i in 0..points {
        let time = i as f64 * 1e-10 + 0.5 * STEP;
        for name in ["tx", "rx"] {
            deck.push_str(&format!(
                ".measure tran {name}{i} find v({name}) at={time:e}\n"
            ));
        }
    }
    deck.push_str(".end\n");
    let Some(stdout) = ngspice(
        &deck,
        "ngspice_agrees_on_a_fast_pattern_into_a_mismatched_line",
    ) else {
        return;
    };

    let rising = derive(&model, corner, Edge::Rising).unwrap();
    let falling = derive(&model, corner, Edge::Falling).unwrap();
    let wave = patterned(&net, &model, &rising, &falling, &bits, ui_s).unwrap();
    let every = (1e-10 / STEP) as usize;
    let mut worst = 0.0_f64;
    for i in 0..points {
        for name in ["tx", "rx"] {
            let reference = measured(&stdout, &format!("{name}{i}"));
            let sample = wave.volts[name][i * every];
            worst = worst.max((sample - reference).abs());
        }
    }
    // The measured worst disagreement is 2.4e-5 V at both ends, the same
    // as the single edge's on this line.
    assert!(worst < 1e-4, "{worst:e} V");
}
