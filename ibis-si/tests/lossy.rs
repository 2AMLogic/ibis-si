use ibis_si::buffer::derive;
use ibis_si::check::Edge;
use ibis_si::link::{
    simulate_json, Driver, Error, Line, Netlist, Node, Receiver, Rlgc, Skin, Source,
    DEFAULT_FIT_TOLERANCE, MAX_SAMPLES,
};
use ibis_si::model::{
    Corner, Corners, Fixture, IvPoint, Model, Waveform as VtWaveform, WaveformPoint,
};

mod common;

use common::{measured, ngspice};

const PI: f64 = std::f64::consts::PI;

/// A node with nothing but a name.
fn node(name: &str) -> Node {
    Node {
        name: name.into(),
        ..Node::default()
    }
}

/// An ideal line.
fn ideal(from: &str, to: &str, z_ohm: f64, delay_s: f64) -> Line {
    Line {
        from: from.into(),
        to: to.into(),
        z_ohm: Some(z_ohm),
        delay_s: Some(delay_s),
        rlgc: None,
    }
}

/// A lossy line by its per-length R, L, G and C and its length.
fn rlgc(length_m: f64, r_ohm_per_m: f64, l_h_per_m: f64, g_s_per_m: f64, c_f_per_m: f64) -> Rlgc {
    Rlgc {
        length_m,
        r_ohm_per_m,
        l_h_per_m,
        g_s_per_m,
        c_f_per_m,
        skin: None,
        loss_tangent: None,
        fit_tolerance: None,
    }
}

fn lossy(from: &str, to: &str, rlgc: Rlgc) -> Line {
    Line {
        from: from.into(),
        to: to.into(),
        z_ohm: None,
        delay_s: None,
        rlgc: Some(rlgc),
    }
}

/// A step of `volts` through `rs` from `tx` down `line` into `load`, with
/// a step of `dt` and `samples` intervals.
fn stepped(rs: f64, volts: f64, load: Node, line: Line, dt: f64, samples: usize) -> Netlist {
    Netlist {
        step_s: dt,
        samples,
        nodes: vec![
            Node {
                source: Some(Source {
                    r_ohm: rs,
                    volts,
                    start: 0,
                    stop: None,
                }),
                ..node("tx")
            },
            load,
        ],
        lines: vec![line],
        pair: None,
    }
}

/// The largest distance between two traces.
fn gap(a: &[f64], b: &[f64]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(x, y)| (x - y).abs())
        .fold(0.0, f64::max)
}

/// L per metre of a 50 ohm line with a delay of 5 ns per metre.
const L_PER_M: f64 = 250e-9;
/// C per metre of the same line.
const C_PER_M: f64 = 100e-12;

fn table(points: &[(f64, f64)]) -> Vec<IvPoint> {
    points
        .iter()
        .map(|&(v, i)| IvPoint {
            voltage: v,
            current: Corners::uniform(i),
        })
        .collect()
}

fn bare(voltage_range: f64) -> Model {
    Model {
        voltage_range: Some(Corners::uniform(voltage_range)),
        c_comp: Some(Corners::uniform(0.0)),
        ..Model::default()
    }
}

fn receiver<'a>(node: &'a str, model: &'a Model) -> Receiver<'a> {
    Receiver {
        node,
        model,
        corner: Corner::Typ,
        package: None,
        vinl: None,
        vinh: None,
    }
}

/// The push-pull buffer of the link module's documentation: a 25 ohm
/// pulldown and a 40 ohm pullup, 2 pF at the die, and one rising edge.
fn push_pull() -> Model {
    let edge = |points: [(f64, f64); 3]| VtWaveform {
        fixture: Fixture {
            r_fixture: 50.0,
            ..Fixture::default()
        },
        points: points
            .map(|(time, voltage)| WaveformPoint {
                time,
                voltage: Corners::uniform(voltage),
            })
            .to_vec(),
    };
    let iv = |f: fn(f64) -> f64| {
        [-3.3, 0.0, 6.6]
            .iter()
            .map(|&v| IvPoint {
                voltage: v,
                current: Corners::uniform(f(v)),
            })
            .collect()
    };
    Model {
        voltage_range: Some(Corners::uniform(3.3)),
        c_comp: Some(Corners::uniform(2e-12)),
        pullup: Some(iv(|v| -v / 40.0)),
        pulldown: Some(iv(|v| v / 25.0)),
        rising: vec![edge([(0.0, 0.0), (2e-9, 1.2), (4e-9, 3.3 * 50.0 / 90.0)])],
        falling: vec![edge([(0.0, 3.3 * 50.0 / 90.0), (2e-9, 1.2), (4e-9, 0.0)])],
        ..Model::default()
    }
}

/// With R, G, skin effect and loss tangent all zero, a line by its
/// per-length parameters is the ideal line of `z_ohm = √(L/C)` and
/// `delay_s = length·√(LC)`: 50 ohm and 1 ns over 0.2 m. A 1 V step
/// through 25 ohms into 150 ohms rings six round trips; both solvers
/// agree within 1e-9 V over 2 ns at a 10 ps step.
#[test]
fn lossless_rlgc_line_is_the_ideal_line() {
    let dt = 1e-11;
    let load = || Node {
        r_ohm: Some(150.0),
        ..node("rx")
    };
    let expected = stepped(25.0, 1.0, load(), ideal("tx", "rx", 50.0, 1e-9), dt, 200)
        .simulate()
        .unwrap();
    assert!(expected.lines.is_empty());
    let wave = stepped(
        25.0,
        1.0,
        load(),
        lossy("tx", "rx", rlgc(0.2, 0.0, L_PER_M, 0.0, C_PER_M)),
        dt,
        200,
    )
    .simulate()
    .unwrap();
    for name in ["tx", "rx"] {
        let error = gap(&wave.volts[name], &expected.volts[name]);
        assert!(error < 1e-9, "{name}: {error:e}");
    }
    // The report names the band of the run, a tenth of its reciprocal to
    // its Nyquist frequency, 50 MHz to 50 GHz here, and an error far
    // inside the tolerance.
    let fit = &wave.lines[0];
    assert_eq!((fit.from.as_str(), fit.to.as_str()), ("tx", "rx"));
    assert!((fit.f_lo_hz / 5e7 - 1.0).abs() < 1e-9);
    assert!((fit.f_hi_hz / 5e10 - 1.0).abs() < 1e-9);
    assert!(fit.error < 1e-7, "{fit:?}");
    assert_eq!(fit.poles, 0);
}

/// The settled DC voltage at both ends of a line with 10 ohms of series
/// resistance follows Ohm's law: 1 V through 50 ohms, the line and a
/// 50 ohm load draws 1/110 A, leaving 6/11 V at tx and 5/11 V at rx.
/// Tolerance 1e-7 V, after 20 ns at a 10 ps step: the fit's error at the
/// band's low edge and the step's discretization leave 1e-8 V.
#[test]
fn series_resistance_settles_by_ohms_law() {
    let net = stepped(
        50.0,
        1.0,
        Node {
            r_ohm: Some(50.0),
            ..node("rx")
        },
        lossy("tx", "rx", rlgc(0.1, 100.0, L_PER_M, 0.0, C_PER_M)),
        1e-11,
        2000,
    );
    let wave = net.simulate().unwrap();
    let last = net.samples - 1;
    assert!(
        (wave.volts["tx"][last] - 6.0 / 11.0).abs() < 1e-7,
        "{:?}",
        wave.lines[0]
    );
    assert!((wave.volts["rx"][last] - 5.0 / 11.0).abs() < 1e-7);
}

/// A receiver whose model has no clamp tables draws no current. Behind a
/// lossy line's 10 ohms into 1 kohm, a driver's 40 ohm pullup to 3.3 V puts
/// 1000·3.3/1050 V on rx before its falling edge, and an unloaded rx sits
/// at 3.3 V, both to 1e-9 V: the line then carries little or no current
/// between two large voltages, which the DC search must still settle. Without a driver, a 1 V step from 50 ohms
/// settles at 1000/1060 V within 1e-6 V.
#[test]
fn receiver_without_tables_behind_a_lossy_line_draws_nothing() {
    let model = push_pull();
    let coefficients = derive(&model, Corner::Typ, Edge::Falling).unwrap();
    let rx = bare(3.3);
    let line = || lossy("tx", "rx", rlgc(0.1, 100.0, L_PER_M, 0.0, C_PER_M));
    for (r_ohm, expected) in [(Some(1000.0), 3300.0 / 1050.0), (None, 3.3)] {
        let load = Node {
            r_ohm,
            ..node("rx")
        };
        let mut net = stepped(50.0, 0.0, load, line(), 1e-11, 200);
        net.nodes[0].source = None;
        let driver = Driver {
            node: "tx",
            model: &model,
            coefficients: &coefficients,
            start_s: 1e-8,
            package: None,
        };
        let wave = net
            .simulate_with(Some(&driver), &[receiver("rx", &rx)])
            .unwrap();
        let volts = wave.volts["rx"][0];
        assert!((volts - expected).abs() < 1e-9, "{volts} {expected}");
    }

    let load = Node {
        r_ohm: Some(1000.0),
        ..node("rx")
    };
    let wave = stepped(50.0, 1.0, load, line(), 1e-11, 2000)
        .simulate_with(None, &[receiver("rx", &rx)])
        .unwrap();
    let volts = wave.volts["rx"][1999];
    assert!((volts - 1000.0 / 1060.0).abs() < 1e-6, "{volts}");
}

/// A driven link starts from the same operating point, buffer included.
/// Before a falling edge the buffer is its 40 ohm pullup to 3.3 V, which
/// drives 3.3/100 A through the line's 10 ohms into 50 ohms: 1.98 V at
/// the pad and 1.65 V at rx. With 0.01 S/m of shunt conductance the DC
/// chain matrix sets both port voltages. Each holds to 1e-9 V until
/// the edge. Two clamps then draw 1 mA and 2 mA through the same line
/// from a 50 ohm source: tx sits at −0.15 V, rx a 20 mV drop lower, and
/// the die behind 10 ohms 20 mV below that, to 1e-12 V.
#[test]
fn driven_link_starts_at_ohms_law_through_a_resistive_line() {
    let model = push_pull();
    let coefficients = derive(&model, Corner::Typ, Edge::Falling).unwrap();
    let mut net = stepped(
        50.0,
        0.0,
        Node {
            r_ohm: Some(50.0),
            ..node("rx")
        },
        lossy("tx", "rx", rlgc(0.1, 100.0, L_PER_M, 0.0, C_PER_M)),
        1e-11,
        2000,
    );
    net.nodes[0].source = None;
    for g in [0.0_f64, 0.01] {
        net.lines[0].rlgc.as_mut().unwrap().g_s_per_m = g;
        let wave = net
            .drive(Driver {
                node: "tx",
                model: &model,
                coefficients: &coefficients,
                start_s: 1e-8,
                package: None,
            })
            .unwrap();
        // DC chain matrix with Vrx across 50 Ω and a 40 Ω driver to 3.3 V.
        let (a, b, c) = if g == 0.0 {
            (1.0, 10.0, 0.0)
        } else {
            let x = 0.1 * (100.0 * g).sqrt();
            let z = (100.0 / g).sqrt();
            (x.cosh(), z * x.sinh(), x.sinh() / z)
        };
        let rx = 3.3 / (a + b / 50.0 + 40.0 * (c + a / 50.0));
        let tx = (a + b / 50.0) * rx;
        for k in 0..1000 {
            assert!((wave.volts["tx"][k] - tx).abs() < 1e-9, "g={g} tx[{k}]");
            assert!((wave.volts["rx"][k] - rx).abs() < 1e-9, "g={g} rx[{k}]");
        }
    }
    let net = stepped(
        50.0,
        0.0,
        node("rx"),
        lossy("tx", "rx", rlgc(0.1, 100.0, L_PER_M, 0.0, C_PER_M)),
        1e-11,
        200,
    );
    let mut tx = bare(3.3);
    tx.gnd_clamp = Some(table(&[(-3.3, 1e-3), (3.3, 1e-3)]));
    let mut rx = bare(3.3);
    rx.gnd_clamp = Some(table(&[(-3.3, 2e-3), (3.3, 2e-3)]));
    let package = Some(ibis_si::link::Package {
        r_ohm: 10.0,
        l_h: 0.0,
        c_f: 0.0,
    });
    let wave = net
        .simulate_with(
            None,
            &[
                receiver("tx", &tx),
                Receiver {
                    package,
                    ..receiver("rx", &rx)
                },
            ],
        )
        .unwrap();
    for k in [0, net.samples - 1] {
        assert!((wave.volts["tx"][k] + 0.15).abs() < 1e-12, "{k}");
        assert!((wave.volts["rx"][k] + 0.17).abs() < 1e-12, "{k}");
        assert!((wave.die_volts["rx"][k] + 0.19).abs() < 1e-12, "{k}");
    }
}

/// A line with shunt conductance settles to the DC solution of the line
/// equations: with `γ₀ = √(RG)` and `Y₀ = √(G/R)`, the line is the
/// two-port of `Y₀·coth(γ₀d)` and `−Y₀·csch(γ₀d)`, here 50 ohm per
/// metre, 1 mS per metre and 0.1 m between a 1 V source through 50 ohms
/// and a 50 ohm load. Tolerance 1e-7 V after 20 ns at a 10 ps step. Skin
/// effect and a loss tangent vanish at DC but their internal inductance
/// and dispersion approach it as `1/√t`: within 1e-3 V at 20 ns, and
/// the error at 80 ns is 60% of it, where `1/√4` would be 50%.
#[test]
fn shunt_conductance_settles_to_the_line_equations() {
    let (r, g, length): (f64, f64, f64) = (50.0, 1e-3, 0.1);
    let y0 = (g / r).sqrt();
    let x = length * (r * g).sqrt();
    let (y11, y12) = (y0 / x.tanh(), -y0 / x.sinh());
    let (rs, rl, volts) = (50.0, 50.0, 1.0);
    // (1/rs + y11)·v_tx + y12·v_rx = volts/rs, and y12·v_tx + (1/rl + y11)·v_rx = 0.
    let a = 1.0 / rs + y11;
    let (b, d) = (1.0 / rl + y11, volts / rs);
    let v_tx = d * b / (a * b - y12 * y12);
    let v_rx = -y12 * d / (a * b - y12 * y12);
    assert!((1.0 / (rs + rl) - v_tx).abs() > 1e-4, "the drop must show");
    for (skin, tangent, tolerance) in [(None, None, 1e-7), (Some(20.0), Some(0.02), 1e-3)] {
        let mut line = rlgc(length, r, L_PER_M, g, C_PER_M);
        line.skin = skin.map(|r_ohm_per_m| Skin {
            r_ohm_per_m,
            f_hz: 1e9,
        });
        line.loss_tangent = tangent;
        let mut errors = Vec::new();
        for samples in [2000, 8000] {
            let net = stepped(
                rs,
                volts,
                Node {
                    r_ohm: Some(rl),
                    ..node("rx")
                },
                lossy("tx", "rx", line),
                1e-11,
                samples,
            );
            let wave = net.simulate().unwrap();
            let last = net.samples - 1;
            errors.push([
                (wave.volts["tx"][last] - v_tx).abs(),
                (wave.volts["rx"][last] - v_rx).abs(),
            ]);
        }
        for error in &errors[0] {
            assert!(error < &tolerance, "skin {skin:?}: {errors:?}");
        }
        if skin.is_some() {
            for (late, early) in errors[1].iter().zip(&errors[0]) {
                assert!(*late < 0.6 * *early, "{errors:?}");
            }
        }
    }
}

/// The step response of an RC-dominated line at its open far end is
/// that of the diffusion equation. For `L = G = 0` and an ideal step,
/// `V(d)/V(0) = 1/(s·cosh(√(s·RCd²)))`: expanding the hyperbolic
/// secant, or the eigenfunctions of the line with its open end, gives
/// `v(d,t)/V = 2·Σ(−1)ⁿ·erfc((2n+1)√(RCd²)/(2√t))`, which is
/// `1 − (4/π)·Σ(−1)ⁿ/(2n+1)·exp(−(2n+1)²π²t/(4RCd²))`. Here
/// `RCd² = 1 ns` over 0.1 m of 1 kΩ/m and 100 pF/m, with 0.4 nH/m of
/// inductance for a 20 ps transit time. From 0.5 ns on, where the
/// series converges in three terms, the simulated response agrees
/// within 2e-4 V at the interval midpoints of a 10 ps step; the
/// inductance is what is left, and before 0.5 ns the two differ most,
/// as a wavefront cannot arrive before 20 ps where the diffusion
/// solution starts at once.
#[test]
fn rc_dominated_line_follows_the_diffusion_solution() {
    let (dt, samples) = (1e-11, 3000);
    let net = stepped(
        0.0,
        1.0,
        node("rx"),
        lossy("tx", "rx", rlgc(0.1, 1000.0, 4e-10, 0.0, 100e-12)),
        dt,
        samples,
    );
    let wave = net.simulate().unwrap();
    let t_rc = 1000.0 * 100e-12 * 0.01;
    assert!(wave.volts["tx"].iter().all(|&v| v == 1.0));
    assert_eq!(wave.volts["rx"][0], 0.0);
    for (k, &rx) in wave.volts["rx"].iter().enumerate().take(samples).skip(50) {
        let t = (k as f64 + 0.5) * dt;
        let mut expected = 1.0;
        for n in 0..3 {
            let odd = 2 * n + 1;
            expected -= 4.0 / PI * (-1.0_f64).powi(n) / odd as f64
                * (-(odd * odd) as f64 * PI * PI * t / (4.0 * t_rc)).exp();
        }
        let error = (rx - expected).abs();
        assert!(error < 2e-4, "{k}: {rx} vs {expected}");
    }
}

/// A low-loss line attenuates a wavefront by `e^{−αd}` with
/// `α = R/(2Z₀) + GZ₀/2` and delays it by `d·√(LC)` (the low-loss
/// approximation of D. M. Pozar, Microwave Engineering, 4th ed., Wiley,
/// 2012, ch. 2). For a resistance that stays at its DC value that
/// wavefront amplitude is exact: it is the limit of the propagation
/// function at infinite frequency. A 0.2 m line of 25 Ω/m, 250 nH/m and
/// 100 pF/m between matched 50 ohm ends takes 1 V to
/// `e^{−0.05}/2 = 0.475615 V` at its first arrival, sample 100 at a
/// 10 ps step, to 1e-5 V, and nothing arrives before. The step's
/// piecewise-linear interpolation leaves 3e-6 V there and 2.5e-4 V at
/// tx's first sample, half the step; the far end then settles to the DC
/// value `50/105 V`, to 1e-6 V after 100 ns, 10 times the line's `L/R`.
#[test]
fn low_loss_line_attenuates_the_wavefront_by_the_low_loss_alpha() {
    let (dt, samples) = (1e-11, 10_000);
    let net = stepped(
        50.0,
        1.0,
        Node {
            r_ohm: Some(50.0),
            ..node("rx")
        },
        lossy("tx", "rx", rlgc(0.2, 25.0, L_PER_M, 0.0, C_PER_M)),
        dt,
        samples,
    );
    let wave = net.simulate().unwrap();
    assert!(wave.volts["rx"][..100].iter().all(|&v| v == 0.0));
    assert!((wave.volts["rx"][100] - 0.5 * (-0.05f64).exp()).abs() < 1e-5);
    let last = samples - 1;
    assert!(
        (wave.volts["rx"][last] - 50.0 / 105.0).abs() < 1e-6,
        "{:?}",
        wave.volts["rx"][last]
    );
    assert!((wave.volts["tx"][0] - 0.5).abs() < 1e-3);
}

/// Shunt conductance needs series resistance, and a line states either
/// its ideal or its lossy parameters.
#[test]
fn inconsistent_lines_are_refused() {
    let base = || {
        stepped(
            50.0,
            1.0,
            node("rx"),
            lossy("tx", "rx", rlgc(0.1, 1.0, L_PER_M, 0.0, C_PER_M)),
            1e-11,
            20,
        )
    };
    let mut net = base();
    let line = net.lines[0].rlgc.as_mut().unwrap();
    line.r_ohm_per_m = 0.0;
    line.g_s_per_m = 1e-3;
    let error = net.simulate().unwrap_err().to_string();
    assert!(error.contains("needs series resistance"), "{error}");
    let mut net = base();
    net.lines[0].z_ohm = Some(50.0);
    let error = net.simulate().unwrap_err().to_string();
    assert!(error.contains("a line is ideal"), "{error}");
    let mut net = base();
    net.lines[0].rlgc = None;
    assert!(net.simulate().is_err());
    type Change<'a> = (fn(&mut Rlgc), &'a str);
    let changes: [Change; 14] = [
        (|l: &mut Rlgc| l.l_h_per_m = 0.0, "positive length"),
        (|l: &mut Rlgc| l.c_f_per_m = -1e-12, "positive length"),
        (|l: &mut Rlgc| l.r_ohm_per_m = -1.0, "positive length"),
        (|l: &mut Rlgc| l.g_s_per_m = -1.0, "positive length"),
        (|l: &mut Rlgc| l.length_m = 0.0, "positive length"),
        (|l: &mut Rlgc| l.length_m = f64::NAN, "positive length"),
        (
            |l: &mut Rlgc| {
                l.skin = Some(Skin {
                    r_ohm_per_m: 0.0,
                    f_hz: 1e9,
                })
            },
            "skin effect",
        ),
        (
            |l: &mut Rlgc| {
                l.skin = Some(Skin {
                    r_ohm_per_m: 1.0,
                    f_hz: 0.0,
                })
            },
            "skin effect",
        ),
        (|l: &mut Rlgc| l.loss_tangent = Some(0.0), "loss_tangent"),
        (|l: &mut Rlgc| l.loss_tangent = Some(1.5), "loss_tangent"),
        (|l: &mut Rlgc| l.loss_tangent = Some(0.15), "loss_tangent"),
        (|l: &mut Rlgc| l.fit_tolerance = Some(0.0), "fit_tolerance"),
        (
            |l: &mut Rlgc| l.fit_tolerance = Some(f64::NAN),
            "fit_tolerance",
        ),
        (|l: &mut Rlgc| l.length_m = 1e-3, "at least one step"),
    ];
    for (change, expected) in changes {
        let mut net = base();
        change(net.lines[0].rlgc.as_mut().unwrap());
        let error = net.simulate().unwrap_err().to_string();
        assert!(error.contains(expected), "{error}");
    }
    // In JSON the per-length resistance and conductance default to zero.
    let json = r#"{
        "step_s": 1e-11, "samples": 20,
        "nodes": [{"name":"tx","source":{"volts":1,"r_ohm":50}},{"name":"rx"}],
        "lines": [{"from":"tx","to":"rx","rlgc":{"length_m":0.2,"l_h_per_m":2.5e-7,"c_f_per_m":1e-10}}]
    }"#;
    let wave: serde_json::Value = serde_json::from_slice(&simulate_json(json).unwrap()).unwrap();
    assert!(wave["lines"][0]["error"].as_f64().unwrap() < DEFAULT_FIT_TOLERANCE);
    for invalid in [
        r#"{"from":"tx","to":"rx"}"#,
        r#"{"from":"tx","to":"rx","z_ohm":50}"#,
        r#"{"from":"tx","to":"rx","rlgc":{"length_m":0.2,"l_h_per_m":2.5e-7,"c_f_per_m":1e-10},"z_ohm":50,"delay_s":1e-9}"#,
        r#"{"from":"tx","to":"rx","rlgc":{"length_m":0.2,"l_h_per_m":2.5e-7,"c_f_per_m":1e-10,"r_ohms_per_m":1}}"#,
    ] {
        let net = format!(
            r#"{{"step_s": 1e-11, "samples": 20, "nodes": [{{"name":"tx","source":{{"volts":1,"r_ohm":50}}}},{{"name":"rx"}}], "lines": [{invalid}]}}"#
        );
        assert!(simulate_json(&net).is_err(), "{invalid}");
    }
}

/// The report names a fit that misses its tolerance and produces no
/// waveform. A tolerance of 1e-15 is below what the fit achieves; the
/// error names the line, the function and both numbers.
#[test]
fn a_fit_that_misses_its_tolerance_is_refused() {
    let mut line = rlgc(0.1, 100.0, L_PER_M, 0.0, C_PER_M);
    line.fit_tolerance = Some(1e-15);
    let net = stepped(50.0, 1.0, node("rx"), lossy("tx", "rx", line), 1e-11, 200);
    let error = net.simulate().unwrap_err();
    let text = error.to_string();
    let Error::Fit {
        line,
        function,
        error: fit_error,
        tolerance,
    } = &error
    else {
        panic!("{error:?}")
    };
    assert_eq!(*line, 0);
    assert!(matches!(
        *function,
        "characteristic admittance" | "propagation function"
    ));
    assert!(fit_error > tolerance);
    assert!(text.contains("misses its tolerance"), "{text}");
    assert!(text.contains("line 0"), "{text}");
    // The same line with a tolerance it meets reports an error inside it.
    let wave = stepped(
        50.0,
        1.0,
        node("rx"),
        lossy("tx", "rx", rlgc(0.1, 100.0, L_PER_M, 0.0, C_PER_M)),
        1e-11,
        200,
    )
    .simulate()
    .unwrap();
    assert!(wave.lines[0].error <= DEFAULT_FIT_TOLERANCE);
}

/// A line with constant R, L and C (G = 0) agrees with ngspice's `LTRA`
/// element at both ends, for a matched and a mismatched load: 0.2 m of
/// 25 Ω/m, 250 nH/m and 100 pF/m, a 1 ns delay and 0.05 nepers, from a
/// 1 V step at 1 ns. Both ends are read every 0.5 ns from 1.505 ns to
/// 12.505 ns, the solver's interval midpoints and clear of the
/// arrivals, with a 10 ps step and ngspice's maximum step. Absolute
/// tolerance 2e-4 V: the two discretize the step's front differently.
#[test]
fn ngspice_ltra_agrees_at_both_ends() {
    let (dt, first, every, count) = (1e-11, 150usize, 100, 12);
    for (rs, rl, name) in [(50.0, 50.0, "matched"), (25.0, 150.0, "mismatched")] {
        let mut deck = format!(
            "Lossy line {name}
Vstep in 0 PULSE(0 1 1n 1p 1p 100n 200n)
Rs in tx {rs}
O1 tx 0 rx 0 ltra
Rl rx 0 {rl}
.model ltra LTRA(R=25 L=250n G=0 C=100p LEN=0.2)
.tran 10p 13n 0 10p
"
        );
        for i in 0..count {
            for end in ["tx", "rx"] {
                deck.push_str(&format!(
                    ".measure tran {end}{i} find v({end}) at={:e}\n",
                    (first + i * every) as f64 * dt + 0.5 * dt
                ));
            }
        }
        deck.push_str(".end\n");
        let Some(stdout) = ngspice(&deck, "ngspice_ltra_agrees_at_both_ends") else {
            return;
        };
        let mut net = stepped(
            rs,
            1.0,
            Node {
                r_ohm: Some(rl),
                ..node("rx")
            },
            lossy("tx", "rx", rlgc(0.2, 25.0, L_PER_M, 0.0, C_PER_M)),
            dt,
            first + count * every,
        );
        net.nodes[0].source.as_mut().unwrap().start = 100;
        let wave = net.simulate().unwrap();
        let mut worst = 0.0_f64;
        for i in 0..count {
            for end in ["tx", "rx"] {
                let reference = measured(&stdout, &format!("{end}{i}"));
                let sample = wave.volts[end][first + i * every];
                let error = (sample - reference).abs();
                worst = worst.max(error);
                assert!(
                    error < 2e-4,
                    "{name} {end} at {} ns: {sample} V vs {reference} V",
                    (first + i * every) as f64 * dt * 1e9
                );
            }
        }
        eprintln!("{name}: worst {worst:e}");
    }
}

/// The discrete Fourier transform of `trace` at bin `k`.
fn dft(trace: &[f64], k: usize) -> (f64, f64) {
    let n = trace.len() as f64;
    trace
        .iter()
        .enumerate()
        .map(|(j, &v)| {
            let angle = -2.0 * PI * k as f64 * j as f64 / n;
            (v * angle.cos(), v * angle.sin())
        })
        .fold((0.0, 0.0), |(a, b), (c, d)| (a + c, b + d))
}

/// A complex number for the reference model.
#[derive(Clone, Copy, Debug)]
struct Z(f64, f64);

impl Z {
    fn sqrt(self) -> Self {
        Self(
            ((self.0.hypot(self.1) + self.0) / 2.0).sqrt(),
            ((self.0.hypot(self.1) - self.0) / 2.0)
                .sqrt()
                .copysign(self.1),
        )
    }

    fn exp(self) -> Self {
        Self(self.1.cos(), self.1.sin()) * self.0.exp()
    }

    fn abs(self) -> f64 {
        self.0.hypot(self.1)
    }

    fn arg(self) -> f64 {
        self.1.atan2(self.0)
    }
}

impl std::ops::Add for Z {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self(self.0 + rhs.0, self.1 + rhs.1)
    }
}

impl std::ops::Sub for Z {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        Self(self.0 - rhs.0, self.1 - rhs.1)
    }
}

impl std::ops::Mul for Z {
    type Output = Self;
    fn mul(self, rhs: Self) -> Self {
        Self(
            self.0 * rhs.0 - self.1 * rhs.1,
            self.0 * rhs.1 + self.1 * rhs.0,
        )
    }
}

impl std::ops::Mul<f64> for Z {
    type Output = Self;
    fn mul(self, rhs: f64) -> Self {
        Self(self.0 * rhs, self.1 * rhs)
    }
}

impl std::ops::Div for Z {
    type Output = Self;
    fn div(self, rhs: Self) -> Self {
        let denominator = rhs.0 * rhs.0 + rhs.1 * rhs.1;
        Self(
            (self.0 * rhs.0 + self.1 * rhs.1) / denominator,
            (self.1 * rhs.0 - self.0 * rhs.1) / denominator,
        )
    }
}

/// The line equations at `ω` for 250 nH/m and 100 pF/m line with a loss
/// tangent of 0.02, and with `full` 0.05 Ω/m of series and 20 Ω/m of skin
/// resistance at 1 GHz, written out from the module's definitions: `Z`,
/// `Y`, `γ = √(ZY)`, `Y₀ = √(Y/Z)`, and the two-port's admittances
/// `Y₀·coth(γd)` and `−Y₀·csch(γd)`, with `csch(x) = 2e^{−x}/(1 − e^{−2x})`
/// and `coth(x) = (1 + e^{−2x})/(1 − e^{−2x})`.
fn line_admittances(omega: f64, length: f64, full: bool) -> (Z, Z) {
    let (r, dr) = if full { (0.05, 20.0) } else { (0.0, 0.0) };
    let (l, c, w1) = (250e-9, 100e-12, 2.0 * PI * 1e9);
    let (tangent, low, high) = (0.02, 1e3, 1e12);
    // The tangent is ε″/ε′ = k·b/(1 + k·a) at the band's centre.
    let terms = |f: f64| {
        let a = ((high * high + f * f) / (low * low + f * f)).sqrt().ln();
        (a, (f / low).atan() - (f / high).atan())
    };
    let (a, b) = terms(f64::sqrt(low * high));
    let k = tangent / (b - tangent * a);
    let skin = dr * (omega / w1).sqrt();
    let z = Z(r + skin, omega * l + skin);
    let f = omega / (2.0 * PI);
    let (a, b) = terms(f);
    let y = Z(omega * c * k * b, omega * c * (1.0 + k * a));
    let gamma = (z * y).sqrt() * length;
    let y0 = (y / z).sqrt();
    let q = (gamma * -2.0).exp();
    let csch = (gamma * -1.0).exp() * 2.0 / (Z(1.0, 0.0) - q);
    let coth = (Z(1.0, 0.0) + q) / (Z(1.0, 0.0) - q);
    (y0 * coth, y0 * csch * -1.0)
}

/// The voltage transfer from the near end of the 0.2 m line of the test
/// below to a 50 ohm load at its far end.
fn loaded_end_response(omega: f64) -> Z {
    let (y11, y12) = line_admittances(omega, 0.2, true);
    y12 * -1.0 / (y11 + Z(1.0 / 50.0, 0.0))
}

/// A pulse through a line with skin effect and dielectric loss has the
/// frequency response of the line equations. A 1 ns pulse from an ideal
/// source travels 0.2 m of 0.05 Ω/m, 250 nH/m and 100 pF/m with 20 Ω/m
/// of skin resistance at 1 GHz and a loss tangent of 0.02 into 50 ohms,
/// for 20 ns at a 25 ps step. The ratio of the far and near ends'
/// transforms is read at the first 13 bins, 50 MHz to 650 MHz, inside
/// the pulse's main lobe where its own spectrum is strong. Magnitude
/// agrees within 3e-3 and phase within 3e-3 rad with the exact
/// transfer, whose 0.9 at 1 GHz shows both losses; the fit's own error
/// is inside the default tolerance.
#[test]
fn pulse_response_matches_the_line_equations_in_frequency() {
    let (dt, samples, pulse) = (2.5e-11, 800, 40);
    let mut line = rlgc(0.2, 0.05, L_PER_M, 0.0, C_PER_M);
    line.skin = Some(Skin {
        r_ohm_per_m: 20.0,
        f_hz: 1e9,
    });
    line.loss_tangent = Some(0.02);
    let mut net = stepped(
        0.0,
        1.0,
        Node {
            r_ohm: Some(50.0),
            ..node("rx")
        },
        lossy("tx", "rx", line),
        dt,
        samples,
    );
    net.nodes[0].source.as_mut().unwrap().stop = Some(pulse);
    let wave = net.simulate().unwrap();
    assert!(
        wave.lines[0].error < DEFAULT_FIT_TOLERANCE,
        "{:?}",
        wave.lines[0]
    );
    let at = |omega: f64| loaded_end_response(omega);
    // Skin effect and the dielectric each lower the response by a few percent at 1 GHz.
    let one_ghz = at(2.0 * PI * 1e9).abs();
    assert!(one_ghz < 0.95 && one_ghz > 0.5, "{one_ghz}");
    let (mut worst_m, mut worst_p): (f64, f64) = (0.0, 0.0);
    for k in 1..=13 {
        let omega = 2.0 * PI * k as f64 / (samples as f64 * dt);
        let (xi, ii) = dft(&wave.volts["tx"], k);
        let (xo, io) = dft(&wave.volts["rx"], k);
        let sim = Z(xo, io) / Z(xi, ii);
        let exact = at(omega);
        let magnitude = (sim.abs() / exact.abs() - 1.0).abs();
        let phase = (sim.arg() - exact.arg()).abs();
        worst_m = worst_m.max(magnitude);
        worst_p = worst_p.max(phase);
    }
    assert!(worst_m < 3e-3, "{worst_m:e}");
    assert!(worst_p < 3e-3, "{worst_p:e}");
}

/// With an open receiver the source pin gives the complete port-energy
/// balance. The 1 ns pulse tests series R. The single 25 ps pulse
/// deposits 0.500 pJ in the weak-skin line, which used to return more
/// than that into 0.01 Ω over the following 400 ns.
#[test]
fn open_lines_cannot_return_more_energy_than_the_pulse_supplied() {
    let mut weak_skin = rlgc(0.01, 0.001, L_PER_M, 0.0, C_PER_M);
    weak_skin.skin = Some(Skin {
        r_ohm_per_m: 0.01,
        f_hz: 1e9,
    });
    let series_r = rlgc(0.1, 100.0, L_PER_M, 0.0, C_PER_M);
    for (line, rs, dt, samples, stop) in [
        (weak_skin, 0.01, 25e-12, 16000, 1),
        (series_r, 50.0, 10e-12, 4000, 100),
    ] {
        let mut net = stepped(rs, 1.0, node("rx"), lossy("tx", "rx", line), dt, samples);
        net.nodes[0].source.as_mut().unwrap().stop = Some(stop);
        let wave = net.simulate().unwrap();
        assert!(wave.lines[0].error <= DEFAULT_FIT_TOLERANCE);
        let mut energy = 0.0;
        let mut supplied = 0.0;
        for (k, &v) in wave.volts["tx"].iter().enumerate() {
            let source = if k < stop { 1.0 } else { 0.0 };
            energy += dt * v * (source - v) / rs;
            assert!(energy >= -1e-21, "sample {k}: {energy:e} J");
            if k + 1 == stop {
                supplied = energy;
            }
        }
        if stop == 1 {
            assert!((supplied - 0.5e-12).abs() < 1e-15, "{supplied:e}");
        }
        assert!(
            0.0 < energy && energy < supplied,
            "{energy:e} of {supplied:e} J"
        );
    }
}

/// Certification is independent of the excitation. Even a quiet source
/// cannot hide the gain of this short, dispersive fit.
#[test]
fn uncertified_discrete_two_port_is_refused_before_the_run() {
    let mut line = rlgc(0.05, 0.0, L_PER_M, 0.0, C_PER_M);
    line.loss_tangent = Some(0.02);
    let net = stepped(50.0, 0.0, node("rx"), lossy("tx", "rx", line), 25e-12, 20);
    let err = net.simulate().unwrap_err();
    assert!(
        matches!(err, Error::Passivity { line: 0, gain } if gain.is_finite() && gain > 1.0),
        "{err}"
    );
}

/// The voltages at both ends of a line of the issue's kind between 50 ohm
/// ends, for a source that is piecewise linear through `samples` values:
/// 1 V from sample `start` to sample `stop`. This inverts the line
/// equations numerically and uses no part of the solver. The source's
/// spectrum is its samples' times that of the linear interpolation,
/// `dt·sinc²(f·dt)`; the integral runs over a period of four runs, to 8
/// times the sample rate, past which the sinc and the line's loss leave
/// under 1e-5 V.
fn inverted_line_equations(
    (length, full): (f64, bool),
    dt: f64,
    samples: usize,
    (start, stop): (usize, usize),
) -> Vec<[f64; 2]> {
    let period = 4.0 * samples as f64 * dt;
    let bins = (8.0 / dt * period) as usize;
    let mut volts = vec![[0.0; 2]; samples];
    // At DC the line is its series resistance.
    let r = if full { 0.05 * length } else { 0.0 };
    for k in 0..=bins {
        let f = k as f64 / period;
        let (ends, weight) = if k == 0 {
            let through = 50.0 / (100.0 + r);
            ([Z(1.0 - through, 0.0), Z(through, 0.0)], 1.0)
        } else {
            let (y11, y12) = line_admittances(2.0 * PI * f, length, full);
            let (rs, load) = (50.0, Z(1.0 / 50.0, 0.0));
            // The load's current balance gives the near end per volt at the far.
            let near = (y11 + load) / y12 * -1.0;
            let source = near * (Z(1.0, 0.0) + y11 * rs) + y12 * rs;
            ([near / source, Z(1.0, 0.0) / source], 2.0)
        };
        let x = PI * f * dt;
        let sinc = if k == 0 { 1.0 } else { x.sin() / x };
        // The sum of e^{−jωn·dt} over the samples at 1 V.
        let step = Z(0.0, -2.0 * PI * f * dt);
        let pulse = (start..stop).fold(Z(0.0, 0.0), |sum, n| sum + (step * n as f64).exp());
        let spectrum = pulse * (weight * dt * sinc * sinc / period);
        let [near, far] = ends.map(|h| h * spectrum);
        let turn = Z(0.0, 2.0 * PI * f * dt).exp();
        let mut phase = Z(1.0, 0.0);
        for sample in &mut volts {
            sample[0] += (near * phase).0;
            sample[1] += (far * phase).0;
            phase = phase * turn;
        }
    }
    volts
}

/// Lines whose dielectric delay one fit cannot follow, with series and
/// skin resistance or with the dielectric's loss alone, simulate at the
/// default tolerance and agree with the line equations at both ends at
/// every sample: before the wavefront, through it and after it. A 1 ns
/// pulse starts at sample 40 from 50 ohms into 50 ohms. Nothing may reach
/// the far end before the front's `d·√(LC)`, to 1e-9 V. The far end is
/// within 1e-3 V of the reference, whose pulse is under 0.5 V. The near
/// end is within 4e-3 V: at its own edges, one step long, it holds the
/// line's current linear between samples, which leaves 3.3e-3 V however
/// long the line.
#[test]
fn long_dielectric_lines_match_the_line_equations_in_time() {
    for (length, dt) in [(0.3_f64, 2.5e-11_f64), (1.0, 2.5e-11), (0.2, 5e-12)] {
        for full in [true, false] {
            let pulse = (1e-9 / dt).round() as usize;
            let front = (length * (L_PER_M * C_PER_M).sqrt() / dt).round() as usize;
            let (start, stop) = (40, 40 + pulse);
            let samples = stop + front + 3 * pulse;
            let mut line = rlgc(length, 0.0, L_PER_M, 0.0, C_PER_M);
            if full {
                line.r_ohm_per_m = 0.05;
                line.skin = Some(Skin {
                    r_ohm_per_m: 20.0,
                    f_hz: 1e9,
                });
            }
            line.loss_tangent = Some(0.02);
            let load = Node {
                r_ohm: Some(50.0),
                ..node("rx")
            };
            let mut net = stepped(50.0, 1.0, load, lossy("tx", "rx", line), dt, samples);
            let source = net.nodes[0].source.as_mut().unwrap();
            (source.start, source.stop) = (start, Some(stop));
            let wave = net.simulate().unwrap();
            assert!(wave.lines[0].error <= DEFAULT_FIT_TOLERANCE);
            let expected = inverted_line_equations((length, full), dt, samples, (start, stop));
            // The source starts to rise one step before sample `start`.
            let arrival = start - 1 + front;
            let early = &wave.volts["rx"][..=arrival];
            assert!(early.iter().all(|v| v.abs() < 1e-9), "{length} {dt:e}");
            for (end, name) in ["tx", "rx"].into_iter().enumerate() {
                let reference: Vec<f64> = expected.iter().map(|v| v[end]).collect();
                let error = gap(&wave.volts[name], &reference);
                let tolerance = [4e-3, 1e-3][end];
                assert!(
                    error < tolerance,
                    "{length} {dt:e} {full} {name}: {error:e}"
                );
            }
            // The comparison sees the pulse arrive.
            assert!(expected.iter().any(|v| v[1] > 0.2), "{expected:?}");
        }
    }
}

/// A line split into sections starts at its DC operating point too: the
/// 40 ohm pullup to 3.3 V drives 1 m of line, 10 ohms of series
/// resistance with a loss tangent of 0.02, into 50 ohms, for 1.98 V at
/// the pad and 1.65 V at rx until the falling edge, to 1e-9 V. One fit
/// cannot follow this line's delay at a 25 ps step.
#[test]
fn split_line_starts_at_its_operating_point() {
    let model = push_pull();
    let coefficients = derive(&model, Corner::Typ, Edge::Falling).unwrap();
    let mut line = rlgc(1.0, 10.0, L_PER_M, 0.0, C_PER_M);
    line.loss_tangent = Some(0.02);
    let load = Node {
        r_ohm: Some(50.0),
        ..node("rx")
    };
    let mut net = stepped(50.0, 0.0, load, lossy("tx", "rx", line), 2.5e-11, 800);
    net.nodes[0].source = None;
    let wave = net
        .drive(Driver {
            node: "tx",
            model: &model,
            coefficients: &coefficients,
            start_s: 1e-8,
            package: None,
        })
        .unwrap();
    for k in 0..400 {
        assert!((wave.volts["tx"][k] - 1.98).abs() < 1e-9, "tx[{k}]");
        assert!((wave.volts["rx"][k] - 1.65).abs() < 1e-9, "rx[{k}]");
    }
}

/// Splitting has a limit: the most sections tried still leave 6 m of this
/// line, 1200 steps of delay, with too much dielectric delay each.
#[test]
fn very_long_dielectric_line_is_refused_as_unreliable() {
    let mut line = rlgc(6.0, 0.0, L_PER_M, 0.0, C_PER_M);
    line.loss_tangent = Some(0.02);
    let load = Node {
        r_ohm: Some(50.0),
        ..node("rx")
    };
    let net = stepped(50.0, 1.0, load, lossy("tx", "rx", line), 2.5e-11, 800);
    let error = net.simulate().unwrap_err();
    assert!(matches!(error, Error::UnreliableFit { .. }), "{error}");
}

/// The same input gives the same bytes, the report lists one fit per
/// lossy line and so stays at 63 of them, and `MAX_SAMPLES` bounds a
/// lossy link's report as it does an ideal one's.
#[test]
fn lossy_reports_are_deterministic_and_bounded() {
    let json = r#"{
        "step_s": 1e-10, "samples": 12,
        "nodes": [
            {"name":"tx", "source":{"volts":1, "r_ohm":50}},
            {"name":"rx", "r_ohm":50}
        ],
        "lines": [{"from":"tx","to":"rx","rlgc":{
            "length_m":0.2, "r_ohm_per_m":25, "l_h_per_m":2.5e-7, "c_f_per_m":1e-10,
            "skin":{"r_ohm_per_m":20, "f_hz":1e9}, "loss_tangent":0.02}}]
    }"#;
    let bytes = simulate_json(json).unwrap_or_else(|e| panic!("{e}"));
    assert_eq!(bytes, simulate_json(json).unwrap());
    let wave: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
    let fit = &wave["lines"][0];
    assert_eq!(fit["from"], "tx");
    assert_eq!(fit["to"], "rx");
    for key in ["f_lo_hz", "f_hi_hz", "error", "poles"] {
        assert!(fit.get(key).is_some(), "{key}");
    }
    assert_eq!(fit.as_object().unwrap().len(), 6);
    assert!(fit["poles"].as_u64().unwrap() > 0);
    // A chain of 64 nodes has 63 lines, and the report lists each one's fit.
    let mut net: Netlist = serde_json::from_str(
        r#"{"step_s": 1e-10, "samples": 2, "nodes": [{"name":"n0","source":{"volts":1,"r_ohm":50}}], "lines": []}"#,
    )
    .unwrap();
    for i in 1..64 {
        net.nodes.push(node(&format!("n{i}")));
        net.lines.push(lossy(
            &format!("n{}", i - 1),
            &format!("n{i}"),
            rlgc(0.2, 0.0, L_PER_M, 0.0, C_PER_M),
        ));
    }
    assert_eq!(net.lines.len(), 63);
    let wave = net.simulate().unwrap();
    assert_eq!(wave.lines.len(), 63);
    let count = |value: &serde_json::Value| {
        serde_json::to_string_pretty(value)
            .unwrap()
            .lines()
            .filter(|line| {
                ["from", "to", "f_lo_hz", "f_hi_hz", "error", "poles"]
                    .iter()
                    .any(|key| line.trim_start().starts_with(&format!("\"{key}\"")))
            })
            .count()
    };
    // One entry per line, each of a fixed six fields.
    let single: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
    assert_eq!(count(&single), 6);
    assert_eq!(
        count(&serde_json::to_value(&wave).unwrap()),
        63 * count(&single)
    );
    // The sample budget is checked before any line is fitted or run.
    net.samples = MAX_SAMPLES / 64;
    net.simulate().unwrap();
    net.samples += 1;
    assert!(matches!(net.simulate(), Err(Error::SampleLimit)));
}
