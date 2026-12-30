//! The rational-admittance channel, against closed forms, energy balance
//! and `ngspice`.

use std::f64::consts::PI;
use std::fmt::Write as _;

use ibis_si::buffer::{derive, Coefficients};
use ibis_si::check::Edge;
use ibis_si::equalize::{Ctle, Dfe, Ffe};
use ibis_si::eye::WaveformRequest;
use ibis_si::link::{
    simulate_json, Channel, Driver, Error, Line, Netlist, Node, Package, Pair, PatternDriver, Pole,
    Receiver, Source, Waveform, MAX_SAMPLES,
};
use ibis_si::model::{
    Corner, Corners, Fixture, IvPoint, Model, Waveform as VtWaveform, WaveformPoint,
};
use ibis_si::pattern::{Polynomial, Prbs};

mod common;

use common::{measured, ngspice};

/// One two-terminal element, between ports or from a port to ground. Each
/// is a term of the pole-residue model and, for `ngspice`, the same
/// positive elements.
#[derive(Clone, Copy)]
enum Element {
    R(f64),
    C(f64),
    /// Series resistance and inductance.
    Rl(f64, f64),
    /// Series resistance and capacitance.
    Rc(f64, f64),
    /// Underdamped series resistance, inductance and capacitance.
    Rlc(f64, f64, f64),
}

use Element::{Rc, Rl, Rlc, C, R};

type Branch = (usize, Option<usize>, Element);

fn zeros(n: usize) -> Vec<Vec<f64>> {
    vec![vec![0.0; n]; n]
}

/// `value` times the incidence matrix of a branch from `a` to `b`.
fn stamp(n: usize, a: usize, b: Option<usize>, value: f64) -> Vec<Vec<f64>> {
    let mut m = zeros(n);
    m[a][a] = value;
    if let Some(b) = b {
        m[b][b] = value;
        m[a][b] = -value;
        m[b][a] = -value;
    }
    m
}

fn add(into: &mut [Vec<f64>], from: &[Vec<f64>]) {
    for (a, b) in into.iter_mut().flatten().zip(from.iter().flatten()) {
        *a += b;
    }
}

fn channel(ports: &[&str], branches: &[Branch]) -> Channel {
    let n = ports.len();
    let (mut d, mut e, mut poles) = (zeros(n), zeros(n), Vec::new());
    for &(a, b, element) in branches {
        let real = |p: f64, residue: f64| Pole {
            re_rad_s: p,
            im_rad_s: 0.0,
            residue_re: stamp(n, a, b, residue),
            residue_im: Vec::new(),
        };
        match element {
            R(r) => add(&mut d, &stamp(n, a, b, 1.0 / r)),
            C(c) => add(&mut e, &stamp(n, a, b, c)),
            Rl(r, l) => poles.push(real(-r / l, 1.0 / l)),
            Rc(r, c) => {
                add(&mut d, &stamp(n, a, b, 1.0 / r));
                poles.push(real(-1.0 / (r * c), -1.0 / (r * r * c)));
            }
            Rlc(r, l, c) => {
                let alpha = r / (2.0 * l);
                let omega = (1.0 / (l * c) - alpha * alpha).sqrt();
                for sign in [1.0, -1.0] {
                    poles.push(Pole {
                        re_rad_s: -alpha,
                        im_rad_s: sign * omega,
                        residue_re: stamp(n, a, b, 0.5 / l),
                        residue_im: stamp(n, a, b, sign * alpha / (2.0 * omega * l)),
                    });
                }
            }
        }
    }
    Channel {
        ports: ports.iter().map(|p| (*p).to_owned()).collect(),
        d,
        e,
        poles,
    }
}

/// The same branches as `ngspice` elements between the nodes `ports`.
fn spice(ports: &[&str], branches: &[Branch]) -> String {
    let mut deck = String::new();
    for (k, &(a, b, element)) in branches.iter().enumerate() {
        let (a, b) = (ports[a], b.map_or("0", |b| ports[b]));
        match element {
            R(r) => writeln!(deck, "R{k} {a} {b} {r:e}"),
            C(c) => writeln!(deck, "C{k} {a} {b} {c:e}"),
            Rl(r, l) => writeln!(deck, "R{k} {a} x{k} {r:e}\nL{k} x{k} {b} {l:e}"),
            Rc(r, c) => writeln!(deck, "R{k} {a} x{k} {r:e}\nC{k} x{k} {b} {c:e}"),
            Rlc(r, l, c) => writeln!(
                deck,
                "R{k} {a} x{k} {r:e}\nL{k} x{k} y{k} {l:e}\nC{k} y{k} {b} {c:e}"
            ),
        }
        .unwrap();
    }
    deck
}

fn node(name: &str) -> Node {
    Node {
        name: name.into(),
        ..Node::default()
    }
}

fn load(name: &str, r_ohm: f64) -> Node {
    Node {
        r_ohm: Some(r_ohm),
        ..node(name)
    }
}

fn driven(name: &str, volts: f64, r_ohm: f64, start: usize, stop: Option<usize>) -> Node {
    Node {
        source: Some(Source {
            volts,
            r_ohm,
            start,
            stop,
        }),
        ..node(name)
    }
}

fn net(step_s: f64, samples: usize, nodes: Vec<Node>) -> Netlist {
    Netlist {
        step_s,
        samples,
        nodes,
        lines: Vec::new(),
        pair: None,
    }
}

fn run(net: &Netlist, channel: &Channel) -> Result<Waveform, Error> {
    net.with_channels(std::slice::from_ref(channel)).simulate()
}

const PAIR: [&str; 2] = ["tx", "rx"];

#[test]
fn two_port_link_runs_from_rust_and_json() {
    let link = channel(&PAIR, &[(0, Some(1), Rl(10.0, 1e-8))]);
    let net = net(
        1e-11,
        3000,
        vec![driven("tx", 1.0, 50.0, 0, None), load("rx", 50.0)],
    );
    let wave = run(&net, &link).unwrap();
    assert!((wave.volts["rx"][2999] - 50.0 / 110.0).abs() < 1e-9);
    assert!((wave.volts["tx"][2999] - 60.0 / 110.0).abs() < 1e-9);

    let mut json = serde_json::to_value(&net).unwrap();
    json["channels"] = serde_json::to_value([&link]).unwrap();
    let bytes = simulate_json(&json.to_string()).unwrap();
    assert_eq!(bytes, serde_json::to_vec(&wave).unwrap());
    // Repeated runs give the same bytes.
    assert_eq!(bytes, simulate_json(&json.to_string()).unwrap());
    // Unknown fields are refused at every level.
    for path in ["/channels/0", "/channels/0/poles/0", ""] {
        let mut bad = json.clone();
        bad.pointer_mut(path).unwrap()["typo"] = 1.into();
        assert!(
            matches!(simulate_json(&bad.to_string()), Err(Error::Json(_))),
            "{path}"
        );
    }
}

#[test]
fn channels_of_three_and_four_ports_run() {
    // A star of resistive-inductive arms from tx, and a lone load channel.
    let names = ["tx", "a", "b", "c"];
    for ports in [3, 4] {
        let branches: Vec<Branch> = (1..ports)
            .map(|k| (0, Some(k), Rl(10.0, 1e-9 * k as f64)))
            .chain((1..ports).map(|k| (k, None, C(1e-12))))
            .collect();
        let link = channel(&names[..ports], &branches);
        let mut nodes = vec![driven("tx", 1.0, 25.0, 0, None)];
        nodes.extend(names[1..ports].iter().map(|n| load(n, 90.0)));
        let wave = run(&net(1e-11, 4000, nodes), &link).unwrap();
        // Arms of 100 ohms in parallel behind the 25 ohm source.
        let arms = 100.0 / (ports - 1) as f64;
        let tx = arms / (25.0 + arms);
        for name in &names[1..ports] {
            assert!((wave.volts[*name][3999] - 0.9 * tx).abs() < 1e-9);
        }
    }
}

#[test]
fn channels_mix_with_lines_and_with_each_other() {
    // Source, series arm, ideal line, series arm, load: all shorts at DC.
    let first = channel(&["tx", "a"], &[(0, Some(1), Rl(5.0, 1e-9))]);
    let second = channel(&["b", "rx"], &[(0, Some(1), R(5.0))]);
    let mut link = net(
        1e-11,
        5000,
        vec![
            driven("tx", 1.0, 50.0, 0, None),
            node("a"),
            node("b"),
            load("rx", 50.0),
        ],
    );
    link.lines.push(Line {
        from: "a".into(),
        to: "b".into(),
        z_ohm: Some(50.0),
        delay_s: Some(5e-10),
        rlgc: None,
    });
    let wave = link.with_channels(&[first, second]).simulate().unwrap();
    assert!((wave.volts["rx"][4999] - 50.0 / 110.0).abs() < 1e-9);
    assert!(wave.volts["rx"][..50].iter().all(|&v| v == 0.0));
}

#[test]
fn channels_of_different_widths_share_a_node() {
    // Eight ports and then one, both at "tx", against the same elements in
    // one channel.
    let names = ["tx", "a", "b", "c", "d", "e", "f", "g"];
    let wide: Vec<Branch> = (1..8)
        .map(|k| (0, Some(k), Rl(10.0, 1e-9 * k as f64)))
        .collect();
    let shunt: Branch = (0, None, C(2e-12));
    let mut nodes = vec![driven("tx", 1.0, 25.0, 0, Some(100))];
    nodes.extend(names[1..].iter().map(|n| load(n, 90.0)));
    let net = net(1e-11, 400, nodes);

    let merged: Vec<Branch> = wide.iter().copied().chain([shunt]).collect();
    let expected = run(&net, &channel(&names, &merged)).unwrap();
    let split = [channel(&names, &wide), channel(&names[..1], &[shunt])];
    let reversed = [split[1].clone(), split[0].clone()];
    for channels in [split, reversed] {
        let wave = net.with_channels(&channels).simulate().unwrap();
        for name in names {
            for (a, b) in wave.volts[name].iter().zip(&expected.volts[name]) {
                assert!((a - b).abs() < 1e-12, "{name}: {a} vs {b}");
            }
        }
    }
}

#[test]
fn invalid_models_and_topologies_are_typed_errors() {
    let good = channel(
        &PAIR,
        &[(0, Some(1), Rlc(10.0, 1e-9, 1e-12)), (1, None, C(1e-12))],
    );
    let base = net(1e-11, 10, vec![load("tx", 50.0), load("rx", 50.0)]);
    run(&base, &good).unwrap();
    type Change = fn(&mut Channel);
    let changes: [(Change, &str); 16] = [
        (|c| c.d.truncate(1), "not square"),
        (|c| c.e[0].push(0.0), "not square"),
        (|c| c.poles[0].residue_re.truncate(1), "not square"),
        (|c| c.poles[0].residue_im[1].truncate(1), "not square"),
        (|c| c.d[0][1] = 1.0, "symmetric"),
        (|c| c.e[1][0] = 1e-12, "symmetric"),
        (|c| c.poles[0].residue_re[0][1] = 0.0, "symmetric"),
        (|c| c.d[0][0] = f64::NAN, "not finite"),
        (|c| c.poles[0].re_rad_s = f64::INFINITY, "not finite"),
        (|c| c.poles[0].re_rad_s = 0.0, "negative real part"),
        (|c| c.poles[0].re_rad_s = 1.0, "negative real part"),
        (
            |c| c.e = vec![vec![1e-12, 2e-12], vec![2e-12, 1e-12]],
            "semidefinite",
        ),
        (|c| c.poles.truncate(1), "conjugate"),
        (
            |c| c.poles = vec![c.poles[0].clone(); 65],
            "at most 64 poles",
        ),
        (|c| c.ports[1] = "nowhere".into(), "unknown port node"),
        (|c| c.ports[1] = "tx".into(), "repeated port node"),
    ];
    for (change, expected) in changes {
        let mut bad = good.clone();
        change(&mut bad);
        let error = run(&base, &bad).unwrap_err();
        assert!(
            matches!(error, Error::Channel { channel: 0, .. }),
            "{expected}: {error}"
        );
        assert!(error.to_string().contains(expected), "{expected}: {error}");
    }
    let mut real = channel(&PAIR, &[(0, Some(1), Rl(1.0, 1e-9))]);
    real.poles[0].residue_im = stamp(2, 0, Some(1), 1.0);
    assert!(run(&base, &real)
        .unwrap_err()
        .to_string()
        .contains("real residue"));

    let names: Vec<String> = (0..9).map(|k| format!("n{k}")).collect();
    let nodes = names.iter().map(|n| load(n, 50.0)).collect();
    let nine = Channel {
        ports: names.clone(),
        d: zeros(9),
        e: zeros(9),
        poles: Vec::new(),
    };
    let error = run(&net(1e-11, 10, nodes), &nine).unwrap_err();
    assert!(error.to_string().contains("1 to 8 ports"), "{error}");

    // Two elements across the same two nodes are a cycle.
    let mut looped = net(
        1e-11,
        10,
        vec![load("tx", 50.0), load("rx", 50.0), load("x", 50.0)],
    );
    looped.lines.push(Line {
        from: "tx".into(),
        to: "rx".into(),
        z_ohm: Some(50.0),
        delay_s: Some(1e-10),
        rlgc: None,
    });
    assert!(run(&looped, &good)
        .unwrap_err()
        .to_string()
        .contains("cycle"));
    // A node left out of the tree.
    looped.lines.clear();
    assert!(run(&looped, &good)
        .unwrap_err()
        .to_string()
        .contains("tree"));
    // Two open ends joined by a series element have no voltage.
    let floating = net(1e-11, 10, vec![node("tx"), node("rx")]);
    let series = channel(&PAIR, &[(0, Some(1), Rl(1.0, 1e-9))]);
    let error = run(&floating, &series).unwrap_err();
    assert!(error.to_string().contains("undetermined"), "{error}");
    // A coupled pair is the whole link, so it takes no channels.
    let mut coupled = net(
        1e-11,
        10,
        ["tx", "rx", "txn", "rxn"].map(|n| load(n, 50.0)).into(),
    );
    coupled.pair = Some(Pair {
        from: ["tx".into(), "txn".into()],
        to: ["rx".into(), "rxn".into()],
        z_even_ohm: 60.0,
        z_odd_ohm: 40.0,
        delay_even_s: 1e-10,
        delay_odd_s: 1e-10,
        r_cross_ohm: None,
    });
    coupled.simulate().unwrap();
    let error = run(&coupled, &good).unwrap_err();
    assert!(error.to_string().contains("coupled pair"), "{error}");
}

/// `Re Y(jω)` of a one-port, directly from its terms.
fn conductance(c: &Channel, omega: f64) -> f64 {
    c.poles.iter().fold(c.d[0][0], |sum, p| {
        let (x, y) = (-p.re_rad_s, omega - p.im_rad_s);
        let im = p.residue_im.first().map_or(0.0, |r| r[0]);
        sum + (p.residue_re[0][0] * x + im * y) / (x * x + y * y)
    })
}

/// A conductance `g` less a series RLC of quality 2000 whose peak is
/// `1/r`: `Re Y` dips below zero only in a narrow band at 1.59 GHz.
fn notch(g: f64, r: f64) -> Channel {
    let l = 2000.0 * r / 1e10;
    let mut c = channel(&["tx"], &[(0, None, Rlc(r, l, 1.0 / (1e20 * l)))]);
    for pole in &mut c.poles {
        pole.residue_re[0][0] *= -1.0;
        pole.residue_im[0][0] *= -1.0;
    }
    c.d[0][0] = g;
    c
}

#[test]
fn passivity_is_certified_over_the_whole_axis() {
    let one = net(1e-11, 10, vec![driven("tx", 1.0, 50.0, 0, None)]);
    let refused = |c: &Channel| match run(&one, c) {
        Err(Error::ChannelNotPassive { channel: 0, f_hz }) => f_hz,
        other => panic!("{:?}", other.map(|w| w.volts)),
    };
    let narrow = notch(0.01, 90.0);
    // A logarithmic sweep of a thousand points from 1 kHz to 1 THz, and the
    // two ends, all find a passive conductance.
    for k in 0..1000 {
        let f = 1e3 * 10f64.powf(9.0 * f64::from(k) / 999.0);
        assert!(conductance(&narrow, 2.0 * PI * f) > 0.0, "{f}");
    }
    assert!(conductance(&narrow, 0.0) > 0.0 && conductance(&narrow, 1e18) > 0.0);
    let f = refused(&narrow);
    assert!((f / (1e10 / (2.0 * PI)) - 1.0).abs() < 1e-3, "{f}");
    assert!(
        conductance(&narrow, 2.0 * PI * f) < 0.0,
        "{f:e} {:e}",
        conductance(&narrow, 2.0 * PI * f)
    );
    // The same notch, shallow enough, is passive.
    run(&one, &notch(0.01, 101.0)).unwrap();
    // Indefinite at infinity, and at DC only.
    let mut negative = channel(&["tx"], &[(0, None, R(100.0))]);
    negative.d[0][0] = -0.01;
    refused(&negative);
    let mut at_dc = channel(&["tx"], &[(0, None, Rl(10.0, 1e-9))]);
    at_dc.poles[0].residue_re[0][0] *= -1.0;
    at_dc.d[0][0] = 0.05;
    refused(&at_dc);
    // A two-port whose diagonal is positive everywhere but which is not
    // positive semidefinite.
    let coupled = Channel {
        ports: vec!["tx".into(), "rx".into()],
        d: vec![vec![0.01, 0.02], vec![0.02, 0.01]],
        e: zeros(2),
        poles: Vec::new(),
    };
    let pair = net(1e-11, 10, vec![load("tx", 50.0), load("rx", 50.0)]);
    assert!(matches!(
        run(&pair, &coupled),
        Err(Error::ChannelNotPassive { .. })
    ));
}

#[test]
fn passive_boundary_cases_are_accepted() {
    let one = net(1e-11, 50, vec![driven("tx", 1.0, 50.0, 0, None)]);
    let pair = net(
        1e-11,
        50,
        vec![driven("tx", 1.0, 50.0, 0, None), load("rx", 50.0)],
    );
    // Lossless: Re Y = 0 at every frequency.
    run(&one, &channel(&["tx"], &[(0, None, C(1e-12))])).unwrap();
    let pi_c = [
        (0, None, C(1e-12)),
        (0, Some(1), C(2e-12)),
        (1, None, C(1e-12)),
    ];
    run(&pair, &channel(&PAIR, &pi_c)).unwrap();
    // Zero at DC, at infinity, at both, and singular in the common mode.
    for element in [Rc(10.0, 1e-12), Rl(10.0, 1e-9), Rlc(10.0, 5e-9, 1e-12)] {
        run(&one, &channel(&["tx"], &[(0, None, element)])).unwrap();
        run(&pair, &channel(&PAIR, &[(0, Some(1), element)])).unwrap();
    }
    // A high-quality resonator.
    run(
        &one,
        &channel(&["tx"], &[(0, None, Rlc(0.01, 5e-9, 1e-12))]),
    )
    .unwrap();
}

/// The largest difference from `exact` at the interval midpoints.
fn error_from(trace: &[f64], step_s: f64, exact: impl Fn(f64) -> f64) -> f64 {
    trace
        .iter()
        .enumerate()
        .map(|(k, v)| (v - exact((k as f64 + 0.5) * step_s)).abs())
        .fold(0.0, f64::max)
}

/// The step response at rx, at a 10 ps step over 8 ns and at half that
/// step. The error is within `tolerance` and second order in the step.
fn converges(nodes: fn() -> Vec<Node>, link: &Channel, tolerance: f64, exact: impl Fn(f64) -> f64) {
    let errors: Vec<f64> = [(1e-11, 800), (5e-12, 1600)]
        .iter()
        .map(|&(step, samples)| {
            let wave = run(&net(step, samples, nodes()), link).unwrap();
            let name = if wave.volts.contains_key("rx") {
                "rx"
            } else {
                "tx"
            };
            error_from(&wave.volts[name], step, &exact)
        })
        .collect();
    assert!(errors[0] < tolerance, "{errors:?}");
    assert!(errors[1] < errors[0] / 3.0, "{errors:?}");
}

#[test]
fn real_poles_follow_the_rl_and_rc_step_responses() {
    let nodes = || vec![driven("tx", 1.0, 50.0, 0, None), load("rx", 50.0)];
    // A series RL: one loop of 110 ohms and 100 nH.
    let link = channel(&PAIR, &[(0, Some(1), Rl(10.0, 1e-7))]);
    converges(nodes, &link, 1e-5, |t| {
        50.0 / 110.0 * (1.0 - (-t * 110.0 / 1e-7).exp())
    });
    // A series RC: a high-pass, singular at DC.
    let link = channel(&PAIR, &[(0, Some(1), Rc(10.0, 1e-11))]);
    converges(nodes, &link, 2e-5, |t| {
        50.0 / 110.0 * (-t / (110.0 * 1e-11)).exp()
    });
}

#[test]
fn a_complex_pair_follows_the_resonator_and_notch_responses() {
    // The current of a series RLC after a step v, underdamped.
    let current = |v: f64, r: f64, l: f64, c: f64, t: f64| {
        let alpha = r / (2.0 * l);
        let omega = (1.0 / (l * c) - alpha * alpha).sqrt();
        v / (omega * l) * (-alpha * t).exp() * (omega * t).sin()
    };
    let (r, l, c) = (10.0, 2e-8, 2e-12);
    // In series between the ports: a resonator.
    let link = channel(&PAIR, &[(0, Some(1), Rlc(r, l, c))]);
    converges(
        || vec![driven("tx", 1.0, 50.0, 0, None), load("rx", 50.0)],
        &link,
        2e-4,
        move |t| 50.0 * current(1.0, r + 100.0, l, c, t),
    );
    // To ground on a source and load: a notch. Their Thévenin equivalent is
    // half a volt through 25 ohms.
    let shunt = channel(&["tx"], &[(0, None, Rlc(r, l, c))]);
    converges(
        || {
            let mut tx = driven("tx", 1.0, 50.0, 0, None);
            tx.r_ohm = Some(50.0);
            vec![tx]
        },
        &shunt,
        2e-4,
        move |t| 0.5 - 25.0 * current(0.5, r + 25.0, l, c, t),
    );
}

#[test]
fn no_termination_returns_more_energy_than_it_was_given() {
    let link = channel(
        &PAIR,
        &[
            (0, Some(1), Rlc(2.0, 5e-9, 2e-12)),
            (0, Some(1), Rl(200.0, 1e-8)),
            (0, None, C(1e-12)),
            (1, None, Rlc(5.0, 2e-9, 1e-12)),
        ],
    );
    let (rs, step) = (50.0, 1e-11);
    for rl in [None, Some(0.0), Some(5.0), Some(1000.0)] {
        let mut rx = node("rx");
        rx.r_ohm = rl;
        let nodes = vec![driven("tx", 1.0, rs, 0, Some(30)), rx];
        let wave = run(&net(step, 20_000, nodes), &link).unwrap();
        let mut absorbed = 0.0;
        for k in 0..20_000 {
            let (tx, far) = (wave.volts["tx"][k], wave.volts["rx"][k]);
            let source = if k < 30 { 1.0 } else { 0.0 };
            let into_far = match rl {
                Some(r) if r > 0.0 => -far / r,
                // Open: no current. Short: no voltage.
                _ => 0.0,
            };
            absorbed += step * (tx * (source - tx) / rs + far * into_far);
            assert!(absorbed >= -1e-22, "{rl:?} at {k}: {absorbed}");
        }
    }
}

fn iv(points: &[(f64, f64)]) -> Vec<IvPoint> {
    points
        .iter()
        .map(|&(v, i)| IvPoint {
            voltage: v,
            current: Corners::uniform(i),
        })
        .collect()
}

/// Clamps that turn on at the rails with 20 ohms, and 2 pF at the die.
fn receiver_model() -> Model {
    Model {
        voltage_range: Some(Corners::uniform(3.3)),
        c_comp: Some(Corners::uniform(2e-12)),
        gnd_clamp: Some(iv(&[(-1.0, -0.05), (0.0, 0.0), (3.3, 0.0)])),
        power_clamp: Some(iv(&[(-1.0, 0.05), (0.0, 0.0), (3.3, 0.0)])),
        ..Model::default()
    }
}

/// A 25 ohm pulldown and a 40 ohm pullup with 1 pF at the die, and edges
/// of 1 ns.
fn driver_model() -> Model {
    let high = 3.3 * 50.0 / 90.0;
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
    Model {
        voltage_range: Some(Corners::uniform(3.3)),
        c_comp: Some(Corners::uniform(1e-12)),
        pullup: Some(iv(&[(-3.3, 0.0825), (0.0, 0.0), (6.6, -0.165)])),
        pulldown: Some(iv(&[(-3.3, -0.132), (0.0, 0.0), (6.6, 0.264)])),
        rising: vec![edge([(0.0, 0.0), (5e-10, 1.0), (1e-9, high)])],
        falling: vec![edge([(0.0, high), (5e-10, 0.8), (1e-9, 0.0)])],
        ..Model::default()
    }
}

fn receiver<'a>(node: &'a str, model: &'a Model, package: Option<Package>) -> Receiver<'a> {
    Receiver {
        node,
        model,
        corner: Corner::Typ,
        package,
        vinl: None,
        vinh: None,
    }
}

const PACKAGE: Package = Package {
    r_ohm: 0.2,
    l_h: 2e-9,
    c_f: 5e-13,
};

#[test]
fn a_driven_run_starts_in_steady_state() {
    let (driver, clamps) = (driver_model(), receiver_model());
    // The falling edge starts high, so the DC state is not zero.
    let falling = derive(&driver, Corner::Typ, Edge::Falling).unwrap();
    // Real poles and complex pairs, and a resistive path to ground at rx.
    let link = channel(
        &["tx", "rx", "tap"],
        &[
            (0, Some(1), Rl(5.0, 4e-9)),
            (0, Some(1), Rlc(20.0, 3e-9, 5e-13)),
            (1, None, R(120.0)),
            (1, None, Rc(60.0, 1e-12)),
            (1, Some(2), Rl(30.0, 1e-9)),
            (2, None, Rlc(15.0, 2e-9, 1e-12)),
            (0, None, C(5e-13)),
        ],
    );
    let drive = Driver {
        node: "tx",
        model: &driver,
        coefficients: &falling,
        start_s: 1.0,
        package: Some(PACKAGE),
    };
    let receivers = [
        receiver("rx", &clamps, Some(PACKAGE)),
        receiver("tap", &clamps, None),
    ];
    let wave = net(1e-11, 2000, vec![node("tx"), node("rx"), node("tap")])
        .with_channels(std::slice::from_ref(&link))
        .simulate_with(Some(&drive), &receivers)
        .unwrap();
    assert!(wave.volts["rx"][0] > 2.0);
    for (name, trace) in wave.volts.iter().chain(&wave.die_volts) {
        for &v in trace {
            assert!((v - trace[0]).abs() < 1e-11, "{name}: {v} vs {}", trace[0]);
        }
    }
}

#[test]
fn a_singular_dc_value_is_solved_or_refused() {
    // Series capacitor, open far end: Y(0) = 0 and the far pin rests at zero.
    let series = channel(&PAIR, &[(0, Some(1), Rc(10.0, 1e-12)), (1, None, C(1e-12))]);
    let open = net(
        1e-11,
        500,
        vec![driven("tx", 1.0, 50.0, 0, None), node("rx")],
    );
    let wave = run(&open, &series).unwrap();
    assert!((wave.volts["rx"][499] - 0.5).abs() < 1e-9);
    assert!(wave.volts.values().flatten().all(|v| v.is_finite()));

    // Two pins joined by a resistor with no path to ground float together:
    // with a clamp drawing current elsewhere, the link has a DC solve to do
    // and their voltage is undetermined.
    let clamps = Model {
        // A power clamp that draws current with the pin at 0 V.
        power_clamp: Some(iv(&[(-1.0, 0.05), (0.0, 0.04), (4.0, 0.0)])),
        ..receiver_model()
    };
    let link = channel(
        &["tx", "a", "b"],
        &[
            (0, None, R(100.0)),
            (1, Some(2), R(10.0)),
            (1, None, C(1e-12)),
            (2, None, C(1e-12)),
        ],
    );
    let nodes = net(1e-11, 10, vec![node("tx"), node("a"), node("b")]);
    let error = nodes
        .with_channels(std::slice::from_ref(&link))
        .simulate_with(None, &[receiver("tx", &clamps, None)])
        .unwrap_err();
    assert!(matches!(error, Error::NoOperatingPoint), "{error}");
}

#[test]
fn the_sample_limit_still_bounds_the_run() {
    let link = channel(&PAIR, &[(0, Some(1), R(10.0))]);
    let nodes = vec![load("tx", 50.0), load("rx", 50.0)];
    assert!(matches!(
        run(&net(1e-11, MAX_SAMPLES / 2 + 1, nodes), &link),
        Err(Error::SampleLimit)
    ));
}

#[test]
fn ngspice_linear_link() {
    let branches = [
        (0, Some(1), Rl(3.0, 4e-9)),
        (0, Some(1), Rlc(30.0, 3e-9, 4e-13)),
        (0, None, C(8e-13)),
        (1, None, C(8e-13)),
        (1, None, Rc(60.0, 2e-12)),
        (1, None, Rlc(8.0, 2e-9, 6e-13)),
    ];
    let (step, samples, every) = (5e-12, 1600, 10);
    let mut deck = String::from(
        "Multi-pole channel
Vstep in 0 PULSE(0 1 0.5n 1p 1p 100n 200n)
Rs in tx 25
Rl rx 0 75
.options reltol=1e-7 abstol=1e-15 vntol=1e-10
.tran 1p 8n 0 1p
",
    );
    deck.push_str(&spice(&PAIR, &branches));
    // From 0.1 ns after the step, clear of its 1 ps rise.
    let first = 120;
    for k in (first..samples).step_by(every) {
        for name in PAIR {
            writeln!(
                deck,
                ".measure tran {name}{k} find v({name}) at={:e}",
                (k as f64 + 0.5) * step
            )
            .unwrap();
        }
    }
    deck.push_str(".end\n");
    let Some(stdout) = ngspice(&deck, "ngspice_linear_link") else {
        return;
    };
    let nodes = vec![driven("tx", 1.0, 25.0, 100, None), load("rx", 75.0)];
    let wave = run(&net(step, samples, nodes), &channel(&PAIR, &branches)).unwrap();
    let mut worst = 0.0_f64;
    for k in (first..samples).step_by(every) {
        for name in PAIR {
            let reference = measured(&stdout, &format!("{name}{k}"));
            worst = worst.max((wave.volts[name][k] - reference).abs());
        }
    }
    eprintln!("linear: worst {worst:e}");
    // Volts, ngspice at 1 ps and the link at 5 ps. The measured worst with
    // ngspice 47 is 1.2e-3 V.
    assert!(worst < 2e-3, "worst {worst:e}");
}

/// `name`'s PWL source: a coefficient of the pattern's playback, each edge
/// from its bit boundary and held between edges.
fn pwl(name: &str, bits: &[bool], ui: f64, edges: [&Coefficients; 2], pullup: bool) -> String {
    let pick = |c: &Coefficients, k: usize| {
        if pullup {
            c.pullup()[k]
        } else {
            c.pulldown()[k]
        }
    };
    let start = edges[usize::from(!bits[0])].start_state();
    let mut held = if pullup { start.0 } else { start.1 };
    let mut deck = format!("V{name} {name} 0 PWL(0 {held:e}");
    for (k, pair) in bits.windows(2).enumerate() {
        if pair[0] == pair[1] {
            continue;
        }
        let c = edges[usize::from(pair[1])];
        let at = (k + 1) as f64 * ui;
        // The trace holds its first value up to its first time.
        write!(deck, "\n+ {at:e} {held:e}").unwrap();
        held = pick(c, 0);
        let mut last = at + 1e-15;
        write!(deck, "\n+ {last:e} {held:e}").unwrap();
        for (i, &time) in c.times().iter().enumerate() {
            let t = (at + time - c.start_s).max(last + 1e-15);
            held = pick(c, i);
            write!(deck, "\n+ {t:e} {held:e}").unwrap();
            last = t;
        }
    }
    deck.push_str(")\n");
    deck
}

/// The value of an ascending `(time, value)` record at `time`.
fn interpolate(record: &[(f64, f64)], time: f64) -> f64 {
    let i = record
        .partition_point(|p| p.0 < time)
        .clamp(1, record.len() - 1);
    let ((t0, v0), (t1, v1)) = (record[i - 1], record[i]);
    v0 + (v1 - v0) * (time - t0) / (t1 - t0)
}

#[test]
fn ngspice_prbs_through_packaged_buffers_and_its_eye() {
    let (driver, clamps) = (driver_model(), receiver_model());
    let rising = derive(&driver, Corner::Typ, Edge::Rising).unwrap();
    let falling = derive(&driver, Corner::Typ, Edge::Falling).unwrap();
    let bits: Vec<bool> = Prbs::new(Polynomial::Prbs7, 0x5a)
        .unwrap()
        .take(40)
        .collect();
    let (ui, step) = (2e-9, 1e-11);
    let samples = 8000;
    let branches = [
        (0, Some(1), Rl(4.0, 3e-9)),
        (0, Some(1), Rlc(40.0, 2e-9, 3e-13)),
        (0, None, C(5e-13)),
        (1, None, C(5e-13)),
        (1, None, R(200.0)),
        (1, None, Rc(50.0, 1e-12)),
        (1, None, Rlc(20.0, 3e-9, 3e-13)),
    ];
    let wave = net(step, samples, vec![node("tx"), node("rx")])
        .with_channels(&[channel(&PAIR, &branches)])
        .drive_pattern_with(
            PatternDriver {
                node: "tx",
                model: &driver,
                rising: &rising,
                falling: &falling,
                bits: &bits,
                ui_s: ui,
            },
            Some(PACKAGE),
            &[receiver("rx", &clamps, Some(PACKAGE))],
        )
        .unwrap();

    let file = format!("{}/channel_prbs.dat", env!("CARGO_TARGET_TMPDIR"));
    let _ = std::fs::remove_file(&file);
    let mut deck = String::from("PRBS through packaged buffers\n");
    let edges = [&falling, &rising];
    deck.push_str(&pwl("ku", &bits, ui, edges, true));
    deck.push_str(&pwl("kd", &bits, ui, edges, false));
    for (pin, die, c_die) in [("tx", "dtx", "1p"), ("rx", "drx", "2p")] {
        writeln!(
            deck,
            "Rp{pin} {pin} m{pin} {:e}\nLp{pin} m{pin} {die} {:e}\nCp{pin} {pin} 0 {:e}\nCc{pin} {die} 0 {c_die}",
            PACKAGE.r_ohm, PACKAGE.l_h, PACKAGE.c_f
        )
        .unwrap();
    }
    deck.push_str("Bdrv dtx 0 I = v(ku)*(v(dtx)-3.3)/40 + v(kd)*v(dtx)/25\n");
    deck.push_str("Bclamp drx 0 I = -0.05*uramp(-v(drx)) + 0.05*uramp(v(drx)-3.3)\n");
    deck.push_str(&spice(&PAIR, &branches));
    write!(
        deck,
        ".options reltol=1e-6 abstol=1e-12 vntol=1e-9
.tran 2.5p {:e} 0 2.5p
.control
set numdgt=10
run
wrdata {file} v(tx) v(dtx) v(rx) v(drx)
.endc
.end
",
        samples as f64 * step
    )
    .unwrap();
    if ngspice(&deck, "ngspice_prbs_through_packaged_buffers_and_its_eye").is_none() {
        return;
    }
    let data = std::fs::read_to_string(&file).unwrap();
    // wrdata writes a time and a value for each vector.
    let rows: Vec<Vec<f64>> = data
        .lines()
        .map(|l| l.split_whitespace().map(|v| v.parse().unwrap()).collect())
        .collect();
    let ours = [
        &wave.volts["tx"],
        &wave.die_volts["tx"],
        &wave.volts["rx"],
        &wave.die_volts["rx"],
    ];
    let mut reference = Vec::new();
    for (j, trace) in ours.iter().enumerate() {
        let record: Vec<(f64, f64)> = rows.iter().map(|r| (r[2 * j], r[2 * j + 1])).collect();
        let sampled: Vec<f64> = (0..samples)
            .map(|k| interpolate(&record, (k as f64 + 0.5) * step))
            .collect();
        let worst = trace
            .iter()
            .zip(&sampled)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max);
        eprintln!("prbs trace {j}: worst {worst:e}");
        // Volts, on swings near 2 V. ngspice 47 steps 2.5 ps and the link
        // 10 ps; the measured worst is 1e-2 V, at the driver's die.
        assert!(worst < 2e-2, "trace {j}: {worst:e}");
        reference = sampled;
    }

    let measure = |trace: &[f64]| {
        let eye = WaveformRequest {
            samples: trace,
            bits: &bits,
            step_s: step,
            ui_s: ui,
            first_sample_s: 0.5 * step,
            alignment_delay_s: 1e-9,
            skip_bits: 2,
            threshold_v: 0.9,
        }
        .analyse()
        .unwrap();
        (eye.phases[eye.best].height_v, eye.width.width_s)
    };
    let (height, width) = measure(&wave.die_volts["rx"]);
    let (spice_height, spice_width) = measure(&reference);
    eprintln!("eye: {height} V {width} s, ngspice {spice_height} V {spice_width} s");
    assert!(height > 0.2 && width > 0.5 * ui, "the eye is open");
    assert!((height - spice_height).abs() < 1e-2);
    assert!((width - spice_width).abs() <= 2.0 * step);
}

#[test]
fn a_channel_pulse_response_feeds_equalize() {
    let (step, ui) = (1e-11, 2e-10);
    let link = channel(&PAIR, &[(0, Some(1), Rl(10.0, 2e-8))]);
    // One unit pulse of one UI into 50 ohms at each end.
    let nodes = vec![driven("tx", 1.0, 50.0, 0, Some(20)), load("rx", 50.0)];
    let wave = run(&net(step, 600, nodes), &link).unwrap();
    let none = Ffe {
        pre: Vec::new(),
        main: 1.0,
        post: Vec::new(),
    };
    let taps = Ffe {
        pre: Vec::new(),
        main: 0.8,
        post: vec![-0.2],
    };
    let flat = Ctle {
        dc_gain: 1.0,
        zeros: Vec::new(),
        poles: Vec::new(),
    };
    let dfe = Dfe {
        post_cursors: 0,
        tap_limit: 0.0,
    };
    let height = |transmit: &Ffe| {
        let report = ibis_si::equalize::Request {
            samples: &wave.volts["rx"],
            step_s: step,
            ui_s: ui,
            low_v: 0.0,
            high_v: 1.0,
            threshold_v: 0.25,
            transmit,
            receive: &flat,
            feedback: &dfe,
            peak_swing: 1.0,
        }
        .analyse()
        .unwrap();
        report.eye.phases[report.eye.best].height_v
    };
    assert!(height(&taps) > height(&none));
}
