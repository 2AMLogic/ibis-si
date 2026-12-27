//! Behavioural buffer against closed-form coefficients, its own fixtures and
//! an `ngspice` deck.
//!
//! The synthetic buffer has linear tables, so its current into the output
//! tables is `a(t) - b(t) · v`. Each source waveform is the C² smoothstep
//! from the fixture's low DC level to its high one, with a flat lead-in and
//! tail, and the die capacitance is nonzero. The two-waveform equations then
//! give the coefficients in closed form at every instant.

use ibis_si::buffer::{derive, drive, Coefficients, Error, Load, Method, Missing, MAX_SAMPLES};
use ibis_si::check::{check_model, Edge, TableKind};
use ibis_si::model::{Corner, Corners, Fixture, IvPoint, Model, Waveform, WaveformPoint};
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

#[test]
fn ngspice_agrees_on_a_load_never_used_in_the_derivation() {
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
            writeln!(
                io::stderr().lock(),
                "SKIP ngspice_agrees_on_a_load_never_used_in_the_derivation (ngspice missing)"
            )
            .unwrap();
            return;
        }
        Err(err) => panic!("could not run ngspice: {err}"),
    };

    // The same synthetic push-pull buffer into 75 ohms to 1.5 V with 10 pF at
    // the pad, which is neither fixture.
    let (kind, corner, edge) = (Kind::PushPull, Corner::Typ, Edge::Rising);
    let load = Load {
        volts: 1.5,
        r_ohm: 75.0,
        c_f: Some(10e-12),
    };
    let p = |name: &str, value: f64| format!(".param {name}={value:e}\n");
    let mut deck = String::from("Synthetic buffer into a new load\n");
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
    // Each fixture's closed-form edge: the smoothstep, clamped by two ramps.
    for name in ["a", "b"] {
        deck.push_str(&format!(
            ".func x{name}(t) {{ uramp((t-s{name})/w{name}) - uramp((t-s{name}-w{name})/w{name}) }}\n\
             .func f{name}(t) {{ x{name}(t)*x{name}(t)*x{name}(t)*(10 - 15*x{name}(t) + 6*x{name}(t)*x{name}(t)) }}\n\
             .func d{name}(t) {{ 30*x{name}(t)*x{name}(t)*(1-x{name}(t))*(1-x{name}(t))/w{name} }}\n\
             .func w{name}(t) {{ l{name} + (h{name} - l{name})*f{name}(t) }}\n\
             .func i{name}(t) {{ (v{name} - w{name}(t))/r{name} - (ccomp + c{name})*(h{name} - l{name})*d{name}(t) }}\n"
        ));
    }
    // I_tables(v, t) = a(t) - b(t) v from the two continuous-time equations.
    deck.push_str(
        ".func bb(t) { (ia(t) - ib(t))/(wb(t) - wa(t)) }\n\
         .func aa(t) { ia(t) + bb(t)*wa(t) }\n\
         Bbuf pad 0 I = aa(time) - bb(time)*v(pad)\n\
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
    child
        .stdin
        .take()
        .unwrap()
        .write_all(deck.as_bytes())
        .unwrap();
    let output = child.wait_with_output().unwrap();
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        output.status.success(),
        "ngspice failed: {stderr}\n{stdout}"
    );

    let model = kind.model(&[A, B], STEP);
    let k = derive(&model, corner, edge).unwrap();
    // On the derivation's own grid, and at twice the step, which interpolates
    // the coefficients in time and is second-order worse: 8.8e-6 V and
    // 1.6e-5 V measured.
    for (step, tolerance) in [(STEP, NGSPICE_TOL), (2.0 * STEP, 4.0 * NGSPICE_TOL)] {
        let wave = drive(&model, &k, load, step, (END / step) as usize + 1).unwrap();
        let every = (1e-10 / step) as usize;
        for i in 1..=points {
            let key = format!("v{i}");
            let reference: f64 = stdout
                .lines()
                .filter_map(|line| line.split_once('='))
                .find(|(name, _)| name.trim() == key)
                .unwrap_or_else(|| panic!("missing {key}: {stderr}\n{stdout}"))
                .1
                .trim()
                .parse()
                .unwrap();
            let sample = wave.volts[i * every];
            assert!(
                (sample - reference).abs() < tolerance,
                "{step:e} s: {sample} V vs {reference} V"
            );
        }
    }
}
