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
    Driver, Error as LinkError, Line, Netlist, Node, Package, PatternDriver, Receiver,
    Waveform as LinkWaveform, MAX_BITS,
};
use ibis_si::model::{
    Corner, Corners, Fixture, IvPoint, Model, ModelType, Waveform, WaveformPoint,
};
use ibis_si::pattern::{Polynomial, Prbs};

mod common;

use common::{measured, ngspice};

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
            model_type: match self {
                Self::PushPull => ModelType::PushPull,
                Self::Ecl => ModelType::Ecl,
            },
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
        pair: None,
        lines: vec![Line {
            from: "tx".into(),
            to: "rx".into(),
            z_ohm: Some(50.0),
            delay_s: Some(delay_s),
            rlgc: None,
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
        package: None,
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
            pair: None,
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
        pair: None,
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
        z_ohm: Some(50.0),
        delay_s: Some(delay),
        rlgc: None,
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
            pair: None,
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
                package: None,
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
        pair: None,
    };
    assert!(lone.simulate().is_err());
    assert!(driven(&lone, &full, &k, 0.0).is_ok());
}

/// The synthetic push-pull buffer in `corner` on `edge` as an ngspice
/// behavioural source: the parameters, each fixture's closed-form edge as
/// functions, and `aa` and `bb` with `I_tables(v, t) = aa(t) − bb(t)·v` from
/// the two continuous-time equations. The die capacitance is `ccomp`.
fn buffer_deck(corner: Corner, edge: Edge) -> String {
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
    // Each fixture's edge: the smoothstep, clamped by two ramps, from `l`
    // to `h` or back, and the current the output tables must carry.
    let (from, to) = match edge {
        Edge::Rising => ("l", "h"),
        Edge::Falling => ("h", "l"),
    };
    for name in ["a", "b"] {
        deck.push_str(&format!(
            ".func x{name}(t) {{ uramp((t-s{name})/w{name}) - uramp((t-s{name}-w{name})/w{name}) }}\n\
             .func f{name}(t) {{ x{name}(t)*x{name}(t)*x{name}(t)*(10 - 15*x{name}(t) + 6*x{name}(t)*x{name}(t)) }}\n\
             .func d{name}(t) {{ 30*x{name}(t)*x{name}(t)*(1-x{name}(t))*(1-x{name}(t))/w{name} }}\n\
             .func w{name}(t) {{ {from}{name} + ({to}{name} - {from}{name})*f{name}(t) }}\n\
             .func i{name}(t) {{ (v{name} - w{name}(t))/r{name} - (ccomp + c{name})*({to}{name} - {from}{name})*d{name}(t) }}\n"
        ));
    }
    deck.push_str(
        ".func bb(t) { (ia(t) - ib(t))/(wb(t) - wa(t)) }\n\
         .func aa(t) { ia(t) + bb(t)*wa(t) }\n",
    );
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

#[test]
fn ngspice_agrees_on_a_driver_behind_a_package() {
    // The buffer's die sits behind 0.5 ohm and 3 nH, with 2 pF at the pin,
    // and drives the 50 ohm, 1 ns line into 150 ohms. The pin and the die
    // both ring with the package as the edge runs.
    let (kind, corner) = (Kind::PushPull, Corner::Typ);
    let model = kind.model(&[A, B], STEP);
    let package = Some(Package {
        r_ohm: 0.5,
        l_h: 3e-9,
        c_f: 2e-12,
    });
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
            "Bbuf die 0 I = aa(time) - bb(time)*v(die)\n\
             Ccomp die 0 {ccomp}\n\
             Rpkg die p 0.5\n\
             Lpkg p tx 3n\n\
             Cpkg tx 0 2p\n\
             Tlink tx 0 rx 0 Z0=50 TD=1n\n\
             Rload rx 0 150\n\
             .options reltol=1e-7 abstol=1e-15 vntol=1e-10\n\
             .tran 0.25p 4n 0 0.25p\n",
        );
        // Every 0.1 ns at the link's sample midpoints, through 3.9 ns, at
        // the pin, the die and the far end.
        let points = ((END - 1e-10) / 1e-10) as usize + 1;
        for i in 0..points {
            let time = i as f64 * 1e-10 + 0.5 * STEP;
            for name in ["tx", "die", "rx"] {
                deck.push_str(&format!(
                    ".measure tran {name}{i} find v({name}) at={time:e}\n"
                ));
            }
        }
        deck.push_str(".end\n");
        let Some(stdout) = ngspice(&deck, "ngspice_agrees_on_a_driver_behind_a_package") else {
            return;
        };

        let k = derive(&model, corner, edge).unwrap();
        let wave = net
            .drive(Driver {
                node: "tx",
                model: &model,
                coefficients: &k,
                start_s: 0.0,
                package,
            })
            .unwrap();
        let every = (1e-10 / STEP) as usize;
        let mut worst = [0.0_f64; 3];
        for i in 0..points {
            for (j, (name, trace)) in [
                ("tx", &wave.volts["tx"]),
                ("die", &wave.die_volts["tx"]),
                ("rx", &wave.volts["rx"]),
            ]
            .into_iter()
            .enumerate()
            {
                let reference = measured(&stdout, &format!("{name}{i}"));
                worst[j] = worst[j].max((trace[i * every] - reference).abs());
            }
        }
        // The measured worst disagreement is 2.4e-5 V over both edges, the
        // pin, the die and the far end, as without the package.
        assert!(
            worst[0] < 1e-4 && worst[1] < 1e-4 && worst[2] < 1e-4,
            "{edge:?}: {worst:?}"
        );
    }
    // A receiver cannot join the driver at its node.
    let model = Kind::PushPull.model(&[A, B], STEP);
    let k = derive(&model, Corner::Typ, Edge::Rising).unwrap();
    let receiver = Receiver {
        node: "tx",
        model: &model,
        corner: Corner::Typ,
        package: None,
        vinl: None,
        vinh: None,
    };
    let driver = Driver {
        node: "tx",
        model: &model,
        coefficients: &k,
        start_s: 0.0,
        package: None,
    };
    let error = net
        .simulate_with(Some(&driver), &[receiver])
        .unwrap_err()
        .to_string();
    assert!(error.contains("at most one buffer"), "{error}");
}

// A bit pattern through the link solver.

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
fn packaged_pattern_matches_the_single_edge_at_both_dies() {
    let corner = Corner::Typ;
    let model = Kind::PushPull.model(&[A, B], STEP);
    let rising = derive(&model, corner, Edge::Rising).unwrap();
    let falling = derive(&model, corner, Edge::Falling).unwrap();
    let package = Package {
        r_ohm: 5.0,
        l_h: 1e-9,
        c_f: 2e-12,
    };
    // Reuse the linear pulldown as a ground clamp of R_DOWN ohms.
    let input = Model {
        voltage_range: model.voltage_range,
        c_comp: model.c_comp,
        gnd_clamp: model.pulldown.clone(),
        ..Model::default()
    };
    let receiver = Receiver {
        node: "rx",
        model: &input,
        corner,
        package: Some(package),
        vinl: Some(0.5),
        vinh: None,
    };
    let net = link_net(STEP, 1600, 1e-9, node("rx"));
    let ui_s = 1e-9;
    let pattern = PatternDriver {
        node: "tx",
        model: &model,
        rising: &rising,
        falling: &falling,
        bits: &[true, false],
        ui_s,
    };
    let wave = net
        .drive_pattern_with(pattern, Some(package), &[receiver])
        .unwrap();
    let driver = Driver {
        node: "tx",
        model: &model,
        coefficients: &falling,
        start_s: ui_s,
        package: Some(package),
    };
    let single = net.simulate_with(Some(&driver), &[receiver]).unwrap();

    // At DC the line is a short. The supply drives both package resistors
    // and the receiver clamp in series through the pullup.
    let current = vcc(corner) / (R_UP + 2.0 * package.r_ohm + R_DOWN);
    let pin = current * (R_DOWN + package.r_ohm);
    assert!((wave.volts["tx"][0] - pin).abs() < 1e-12);
    assert!((wave.volts["rx"][0] - pin).abs() < 1e-12);
    assert!((wave.die_volts["tx"][0] - (vcc(corner) - current * R_UP)).abs() < 1e-12);
    assert!((wave.die_volts["rx"][0] - current * R_DOWN).abs() < 1e-12);
    assert_eq!(wave.volts, single.volts);
    assert_eq!(wave.die_volts, single.die_volts);
    let crossings = wave.receivers["rx"].vinl.as_ref().unwrap();
    assert_eq!(crossings.total, 1);
    assert!(!crossings.times_s[0].rising);
    assert!(crossings.times_s[0].time_s > ui_s + net.lines[0].delay_s.unwrap());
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
    let bits: Vec<_> = (0..32).map(|k| k % 2 == 1).collect();
    // Eight nanoseconds a bit: the trace ends at 4 ns and the matched
    // line's round trip is 2 ns, so each edge ends and the link settles
    // before the next transition.
    let per_bit = 1600;
    let ui_s = per_bit as f64 * STEP;
    let delay_steps = 200;
    let mut net = link_net(
        STEP,
        bits.len() * per_bit,
        delay_steps as f64 * STEP,
        Node {
            r_ohm: Some(50.0),
            ..node("rx")
        },
    );
    for second_fixture in [B, F] {
        let mut model = kind.model(&[A, second_fixture], STEP);
        if second_fixture.r == F.r {
            model.c_comp = Some(Corners::uniform(0.0));
        }
        let rising = derive(&model, Corner::Typ, Edge::Rising).unwrap();
        let falling = derive(&model, Corner::Typ, Edge::Falling).unwrap();
        net.samples = bits.len() * per_bit;
        let wave = patterned(&net, &model, &rising, &falling, &bits, ui_s).unwrap();
        net.samples = per_bit;
        let singles = [
            driven(&net, &model, &falling, 0.0).unwrap(),
            driven(&net, &model, &rising, 0.0).unwrap(),
        ];
        for (index, &bit) in bits.iter().enumerate().skip(1) {
            let first = index * per_bit;
            for name in ["tx", "rx"] {
                let volts = &wave.volts[name];
                // Until the edge crosses the line, the far end still holds
                // the previous trace's measured level. With [A, F] that
                // can differ from the isolated edge's ideal starting DC.
                let skip = if name == "rx" { delay_steps } else { 0 };
                assert!(volts[first..first + skip]
                    .iter()
                    .all(|v| (v - volts[first - 1]).abs() < 1e-9));
                let error = gap(
                    &volts[first + skip..first + per_bit],
                    &singles[usize::from(bit)].volts[name][skip..],
                );
                assert!(error < 1e-9, "bit {index}, {name}: {error:e}");
            }
        }
    }
}

const RAMP_DELAY: f64 = 0.5e-9;
const RAMP_SPAN: f64 = 2e-9;

/// A single fixture determines complementary coefficients. Equal output
/// resistances into the 50 ohm fixture put the pad at `1.65 * Ku`.
fn linear_ramp_buffer() -> Model {
    const KINK_STEP: f64 = STEP / 100.0;
    let mut model = Kind::PushPull.model(&[], STEP);
    model.c_comp = Some(Corners::uniform(0.0));
    for (table, scale) in [(&mut model.pullup, R_UP), (&mut model.pulldown, R_DOWN)] {
        for point in table.as_mut().unwrap() {
            point.current = Corners::uniform(point.current.typ.unwrap() * scale / 50.0);
        }
    }
    let waveform = |rising| {
        let reference = if rising { 2e-9 } else { 3e-9 };
        let end = RAMP_DELAY + RAMP_SPAN;
        Waveform {
            fixture: A.fixture(),
            points: [
                0.0,
                RAMP_DELAY - KINK_STEP,
                RAMP_DELAY,
                RAMP_DELAY + KINK_STEP,
                end - KINK_STEP,
                end,
                end + KINK_STEP,
                END,
            ]
            .into_iter()
            .map(|elapsed| {
                let fraction = ((elapsed - RAMP_DELAY) / RAMP_SPAN).clamp(0.0, 1.0);
                let ku = if rising { fraction } else { 1.0 - fraction };
                WaveformPoint {
                    time: reference + elapsed,
                    voltage: Corners::uniform(1.65 * ku),
                }
            })
            .collect(),
        }
    };
    model.rising = vec![waveform(true)];
    model.falling = vec![waveform(false)];
    model
}

#[test]
fn overlapping_linear_ramps_reverse_at_the_reached_level() {
    let model = linear_ramp_buffer();
    let rising = derive(&model, Corner::Typ, Edge::Rising).unwrap();
    let falling = derive(&model, Corner::Typ, Edge::Falling).unwrap();
    let net = Netlist {
        step_s: STEP,
        samples: 800,
        nodes: vec![Node {
            r_ohm: Some(50.0),
            ..node("tx")
        }],
        lines: vec![],
        pair: None,
    };
    // For a 0.5 ns UI, the first edge moves at 1 ns. The opposite edge
    // starts from the reached level at 1.5 ns and returns to the initial
    // state at 2 ns. The shorter UI tests a bit inside the first lead-in.
    for ui_s in [0.5e-9, 0.25e-9] {
        for initial in [false, true] {
            let bits = [initial, !initial, initial];
            let wave = patterned(&net, &model, &rising, &falling, &bits, ui_s).unwrap();
            for (k, &v) in wave.volts["tx"].iter().enumerate() {
                let time = (k as f64 + 0.5) * STEP;
                let elapsed = time - (ui_s + RAMP_DELAY);
                let pulse = elapsed.min(2.0 * ui_s - elapsed).max(0.0) / RAMP_SPAN;
                let expected = 1.65 * if initial { 1.0 - pulse } else { pulse };
                // The two V-T kinks are resolved on the 0.05 ps fixture
                // grid, equivalent to at most 4.125e-5 V of this ramp.
                assert!(
                    (v - expected).abs() < 5e-5,
                    "{ui_s:e} {initial} sample {k}: {v} vs {expected}"
                );
            }
        }
    }
}

#[test]
fn an_overlapping_edge_keeps_the_old_trace_moving_through_its_lead_in() {
    let mut model = Kind::PushPull.model(&[A, B], STEP);
    model.c_comp = Some(Corners::uniform(0.0));
    let net = Netlist {
        step_s: STEP,
        samples: 2400,
        nodes: vec![Node {
            r_ohm: Some(50.0),
            ..node("tx")
        }],
        lines: vec![],
        pair: None,
    };
    let rising = derive(&model, Corner::Typ, Edge::Rising).unwrap();
    let falling = derive(&model, Corner::Typ, Edge::Falling).unwrap();
    let bits = [
        false, true, false, true, true, false, true, false, false, true, false, true, true, true,
        false, true,
    ];
    assert!(rising.end_s() - rising.start_s > 3.0e-9);
    for ui_s in [3.0e-9, 0.5e-9] {
        let wave = patterned(&net, &model, &rising, &falling, &bits, ui_s).unwrap();
        let single = driven(&net, &model, &rising, ui_s).unwrap();
        // The second bit boundary is at 2 UI. The derived falling trace
        // still has its ideal coefficients 0.75 ns into its lead-in.
        let before_switch = ((2.0 * ui_s + 0.75e-9) / STEP).floor() as usize;
        let volts = &wave.volts["tx"];
        assert_eq!(volts[..before_switch], single.volts["tx"][..before_switch]);
        assert!(volts[before_switch - 1] > 0.0, "the first pulse was lost");
        assert!(
            gap(
                &volts[before_switch..],
                &single.volts["tx"][before_switch..]
            ) > 0.01
        );
        assert!(volts.iter().all(|v| (-3.6..=6.9).contains(v)));
    }
}

#[test]
fn a_separated_edge_uses_the_measured_seam_between_traces() {
    let mut model = Kind::PushPull.model(&[A, F], STEP);
    model.c_comp = Some(Corners::uniform(0.0));
    // The two rising waveforms rest at ground. The fill of their
    // undetermined intervals gives the rising trace a nonideal start.
    let rising = derive(&model, Corner::Typ, Edge::Rising).unwrap();
    let falling = derive(&model, Corner::Typ, Edge::Falling).unwrap();
    let start = rising.at(rising.start_s);
    let end = falling.at(falling.end_s());
    assert!(rising.interpolated > 0);
    assert!(falling.interpolated > 0);
    assert!(start.0 > 1e-9 && start.1 < 0.7, "{start:?}");
    assert!((end.0 - start.0).abs() < 1e-12 && (end.1 - start.1).abs() < 1e-12);

    let per_bit = 1200;
    let bits = [false, true, false, true];
    let ui_s = per_bit as f64 * STEP;
    let net = Netlist {
        step_s: STEP,
        samples: bits.len() * per_bit,
        nodes: vec![Node {
            r_ohm: Some(50.0),
            ..node("tx")
        }],
        lines: vec![],
        pair: None,
    };
    let wave = patterned(&net, &model, &rising, &falling, &bits, ui_s).unwrap();
    let volts = &wave.volts["tx"];
    // The first edge has a seam from ideal low. The later rising edge
    // follows the measured falling endpoint, which matches its start.
    let start_v = resistive(Corner::Typ, start, 50.0);
    assert!(start_v > 1e-3);
    assert_eq!(volts[per_bit - 1], 0.0);
    for k in [per_bit, 3 * per_bit - 1, 3 * per_bit] {
        assert!(
            (volts[k] - start_v).abs() < 1e-12,
            "sample {k}: {}",
            volts[k]
        );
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
fn a_pattern_reports_the_sample_and_time_of_numerical_failure() {
    let model = Kind::PushPull.model(&[A, B], STEP);
    let rising = derive(&model, Corner::Typ, Edge::Rising).unwrap();
    let falling = derive(&model, Corner::Typ, Edge::Falling).unwrap();
    let mut net = Netlist {
        step_s: STEP,
        samples: 2,
        nodes: vec![Node {
            source: Some(ibis_si::link::Source {
                volts: 1e200,
                r_ohm: 1e-150,
                start: 2,
                stop: None,
            }),
            ..node("tx")
        }],
        lines: vec![],
        pair: None,
    };
    let driver = PatternDriver {
        node: "tx",
        model: &model,
        rising: &rising,
        falling: &falling,
        bits: &[false, true],
        ui_s: 1e-9,
    };
    assert_eq!(net.drive_pattern(driver).unwrap().volts["tx"], [0.0, 0.0]);
    net.samples += 1;
    for package in [
        None,
        Some(Package {
            r_ohm: 5.0,
            ..Package::default()
        }),
    ] {
        let error = net.drive_pattern_with(driver, package, &[]).unwrap_err();
        assert!(
            matches!(
                error,
                LinkError::NumericalFailure { sample: 2, time_s, reason: "buffer node equation is not finite" }
                    if time_s == 2.5 * STEP
            ),
            "{package:?}: {error}"
        );
        assert!(error
            .to_string()
            .contains(&format!("sample 2, time {} s", 2.5 * STEP)));
    }
}

/// Independent ngspice stimulus for the complementary linear ramps. After
/// each delayed toggle, slew Ku toward the new bit at a fixed slope until
/// it reaches that bit or the next toggle arrives.
fn ramp_pattern_deck(bits: &[bool], ui_s: f64) -> String {
    let mut at = 0.0;
    let mut ku = f64::from(bits[0]);
    let mut target = ku;
    let mut deck = format!("Delayed linear ramp driver\nVswitch control 0 PWL(0 {ku}");
    for (k, pair) in bits
        .windows(2)
        .enumerate()
        .filter(|(_, pair)| pair[0] != pair[1])
    {
        let next = (k + 1) as f64 * ui_s + RAMP_DELAY;
        let finish = at + (target - ku).abs() * RAMP_SPAN;
        if at < finish && finish < next {
            deck.push_str(&format!(" {finish:e} {target}"));
        }
        ku = if finish <= next {
            target
        } else {
            ku + (target - ku).signum() * (next - at) / RAMP_SPAN
        };
        deck.push_str(&format!(" {next:e} {ku:e}"));
        at = next;
        target = f64::from(pair[1]);
    }
    if ku != target {
        let finish = at + (target - ku).abs() * RAMP_SPAN;
        deck.push_str(&format!(" {finish:e} {target}"));
    }
    deck.push_str(")\nBbuf tx 0 I = (v(tx) - 3.3*v(control))/50\n");
    deck
}

#[test]
fn ngspice_agrees_on_a_fast_pattern_into_a_mismatched_line() {
    // Twenty pseudo-random bits 0.25 ns apart, inside the buffer's 0.5 ns
    // delay, into a 50 ohm, 1 ns line with 150 ohms at the far end.
    let corner = Corner::Typ;
    let model = linear_ramp_buffer();
    let bits: Vec<bool> = Prbs::new(Polynomial::Prbs7, 1).unwrap().take(20).collect();
    assert_eq!(
        bits.iter().map(|&b| u8::from(b)).collect::<Vec<_>>(),
        [0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 0, 1, 0, 1, 0, 1, 0]
    );
    let ui_s = 0.25e-9;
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
    let mut deck = ramp_pattern_deck(&bits, ui_s);
    deck.push_str(&format!(
        "Tlink tx 0 rx 0 Z0=50 TD=1n\n\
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
    assert!(worst < 1e-4, "{worst:e} V");
}

#[test]
fn clamped_receiver_pattern_eye_compared_with_its_isolated_pulse() {
    use ibis_si::eye::{Request, WaveformRequest};
    use ibis_si::parse::parse;

    let corner = Corner::Typ;
    let driver = linear_ramp_buffer();
    let rising = derive(&driver, corner, Edge::Rising).unwrap();
    let falling = derive(&driver, corner, Edge::Falling).unwrap();
    let file = parse(include_bytes!("fixtures/tables.ibs")).unwrap();
    let component = &file.components[0];
    let input = file.models[0].model(&file.submodels);
    let receiver = Receiver {
        node: "rx",
        model: &input,
        corner,
        package: Some(
            file.package(component, &component.pins[0], corner)
                .unwrap()
                .values,
        ),
        vinl: file.models[0].vinl,
        vinh: file.models[0].vinh,
    };

    let steps_per_ui = 320;
    let ui_s = steps_per_ui as f64 * STEP;
    let simulate = |bits: &[bool], samples| {
        let mut link = link_net(STEP, samples, 1.5e-9, node("rx"));
        link.lines[0].z_ohm = Some(90.);
        link.drive_pattern_with(
            PatternDriver {
                node: "tx",
                model: &driver,
                rising: &rising,
                falling: &falling,
                bits,
                ui_s,
            },
            None,
            &[receiver],
        )
        .unwrap()
    };

    // One high UI from low DC, followed by enough zeros to settle.
    let isolated = simulate(&[false, true, false], 36 * steps_per_ui);
    let rx = &isolated.die_volts["rx"];
    let low_v = rx[0];
    let high_v = simulate(&[true], 1).die_volts["rx"][0];
    assert!((rx.last().unwrap() - low_v).abs() < 1e-9);
    let pulse: Vec<_> = rx[steps_per_ui..]
        .iter()
        .map(|v| (v - low_v) / (high_v - low_v))
        .collect();
    let threshold_v = (low_v + high_v) / 2.;
    let worst = Request {
        samples: &pulse,
        step_s: STEP,
        ui_s,
        low_v,
        high_v,
        threshold_v,
    }
    .analyse()
    .unwrap();

    let bits: Vec<_> = Prbs::new(Polynomial::Prbs7, 1).unwrap().take(64).collect();
    let pattern = simulate(&bits, (bits.len() + 4) * steps_per_ui);
    let clamp_a = pattern.receivers["rx"].clamp_peak_a;
    assert!((clamp_a - 0.009898588).abs() < 1e-8, "{clamp_a} A");
    // Pulse element zero is the first receiver midpoint after launch.
    // Translate the pulse's zero-based peak index back to receiver time.
    let measured = WaveformRequest {
        samples: &pattern.die_volts["rx"],
        bits: &bits,
        ui_s,
        step_s: STEP,
        first_sample_s: STEP / 2.,
        alignment_delay_s: worst.peak_time_s + STEP / 2. - ui_s / 2.,
        skip_bits: 8,
        threshold_v,
    }
    .analyse()
    .unwrap();
    assert_eq!(measured.ones + measured.zeros, bits.len() - 8);
    let pattern_height = measured.phases[measured.best].height_v;
    let pulse_height = worst.phases[worst.best].height_v;
    let pattern_width = measured.width.width_s;
    let pulse_width = worst.width.width_s;
    // Widths are integer sample spacings. The last row is pattern minus pulse.
    for (height, width, expected_v, steps) in [
        (pattern_height, pattern_width, 1.643187382, 200.0),
        (pulse_height, pulse_width, 2.744553290, 296.0),
        (
            pattern_height - pulse_height,
            pattern_width - pulse_width,
            -1.101365907,
            -96.0,
        ),
    ] {
        assert!((height - expected_v).abs() < 1e-8, "{height} V");
        assert!((width - steps * STEP).abs() < 1e-18, "{width} s");
    }
}
