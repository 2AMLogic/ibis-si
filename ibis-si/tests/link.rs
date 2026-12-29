use ibis_si::buffer::{derive_with_ramp, drive, Error as BufferError, Load, Missing};
use ibis_si::check::{Edge, TableKind};
use ibis_si::link::{
    simulate_json, Driver, Error, Line, Netlist, Node, Package, Pair, Receiver, Source, Waveform,
    MAX_CROSSINGS, MAX_SAMPLES,
};
use ibis_si::model::{
    AddedSubmodel, Corner, Corners, IvPoint, Model, Submodel, SubmodelMode, SubmodelType,
    WaveformPoint,
};
use ibis_si::parse::{
    parse, Component, DiffPin, IbisFile, Located, PackageError, PackageOrigin, Pin, PinPackage,
    Severity,
};

fn node(name: &str) -> Node {
    Node {
        name: name.into(),
        ..Node::default()
    }
}

fn line(from: &str, to: &str, z_ohm: f64, delay_s: f64) -> Line {
    Line {
        from: from.into(),
        to: to.into(),
        z_ohm: Some(z_ohm),
        delay_s: Some(delay_s),
        rlgc: None,
    }
}

fn single_line(rs: f64, load: Node) -> Netlist {
    Netlist {
        step_s: 1e-10,
        samples: 121,
        nodes: vec![
            Node {
                source: Some(Source {
                    r_ohm: rs,
                    volts: 1.0,
                    start: 0,
                    stop: None,
                }),
                ..node("tx")
            },
            load,
        ],
        lines: vec![line("tx", "rx", 50.0, 1e-9)],
        pair: None,
    }
}

fn check(w: &Waveform, name: &str, sample: usize, expected: f64, tolerance: f64) {
    let actual = w.volts[name][sample];
    assert!(
        (expected - actual).abs() <= tolerance,
        "{name}[{sample}] = {actual} V, expected {expected} ± {tolerance} V"
    );
}

#[test]
fn numerical_link_errors_report_the_failing_sample() {
    let step = 5e-12;
    let mut net = Netlist {
        step_s: step,
        samples: 2,
        nodes: vec![
            Node {
                source: Some(Source {
                    volts: 1e308,
                    r_ohm: 0.0,
                    start: 0,
                    stop: None,
                }),
                ..node("tx")
            },
            Node {
                source: Some(Source {
                    volts: -1e308,
                    r_ohm: 0.0,
                    start: 1,
                    stop: None,
                }),
                ..node("rx")
            },
        ],
        lines: vec![line("tx", "rx", 50.0, step)],
        pair: None,
    };
    // The incident voltage reaches rx just as its ideal source drives
    // the opposite voltage. Both node voltages are finite, but v - a is not.
    assert!(matches!(
        net.simulate(),
        Err(Error::NumericalFailure { sample: 1, time_s, reason: "travelling wave overflow" })
            if time_s == 1.5 * step
    ));
    // A finite voltage and resistance can still produce a source current
    // too large to represent when the pulse begins in the second sample.
    net.nodes[0].source = None;
    net.nodes[1].source = Some(Source {
        volts: 1e200,
        r_ohm: 1e-150,
        start: 1,
        stop: None,
    });
    assert!(matches!(
        net.simulate(),
        Err(Error::NumericalFailure { sample: 1, time_s, reason: "node solution overflow" })
            if time_s == 1.5 * step
    ));
}

#[test]
fn resistive_lattice_at_both_ends_for_six_round_trips() {
    // Z0 = 50, Rs = 25. A 1 V step launches 2/3 V, gamma_s = -1/3.
    for (r_ohm, gamma_l) in [
        (Some(50.0), 0.0),
        (None, 1.0),
        (Some(0.0), -1.0),
        (Some(150.0), 0.5),
    ] {
        let net = single_line(
            25.0,
            Node {
                r_ohm,
                ..node("rx")
            },
        );
        let w = net.simulate().unwrap();
        let mut incident = 2.0 / 3.0;
        let (mut near, mut far) = (incident, 0.0);
        for k in 0..net.samples {
            if k % 20 == 10 {
                far += (1.0 + gamma_l) * incident;
            } else if k > 0 && k % 20 == 0 {
                let reflected = gamma_l * incident;
                near += (2.0 / 3.0) * reflected;
                incident = -reflected / 3.0;
            }
            check(&w, "tx", k, near, 1e-12);
            check(&w, "rx", k, far, 1e-12);
        }
    }
}

#[test]
fn two_drivers_and_a_parallel_load() {
    // The tx driver and shunt reduce to 1.5 V through 50 ohms. The two
    // matched ends launch +0.75 V and -0.5 V, then absorb one another.
    let mut net = single_line(100.0, node("rx"));
    net.nodes[0].r_ohm = Some(100.0);
    net.nodes[0].source.as_mut().unwrap().volts = 3.0;
    net.nodes[1].source = Some(Source {
        r_ohm: 50.0,
        volts: -1.0,
        start: 0,
        stop: None,
    });
    let w = net.simulate().unwrap();
    for k in 0..net.samples {
        check(&w, "tx", k, if k < 10 { 0.75 } else { 0.25 }, 1e-12);
        check(&w, "rx", k, if k < 10 { -0.5 } else { 0.25 }, 1e-12);
    }
}

#[test]
fn reactive_ends_follow_rc_and_lr_exponentials() {
    // Matched source. The load sees 1 V through 50 ohms, tau = 1 ns in both cases.
    for capacitive in [true, false] {
        let mut load = node("rx");
        if capacitive {
            load.c_f = Some(20e-12);
        } else {
            load.l_h = Some(50e-9);
        }
        let mut net = single_line(50.0, load);
        net.step_s = 1e-11;
        net.samples = 1100;
        let w = net.simulate().unwrap();
        for k in 0..net.samples {
            let expected = if k < 100 {
                0.0
            } else {
                let decay = (-((k - 100) as f64 + 0.5) / 100.0).exp();
                if capacitive {
                    1.0 - decay
                } else {
                    decay
                }
            };
            check(&w, "rx", k, expected, 1.3e-5);
        }
    }
}

#[test]
fn fractional_delay_half_height_arrival_error() {
    let delay = (10.0 + 1.0 / 3.0) * 1e-9;
    for (step, first, level) in [
        (1e-9, 10, 2.0 / 3.0),
        (5e-10, 20, 1.0 / 3.0),
        (2.5e-10, 41, 2.0 / 3.0),
    ] {
        let mut net = single_line(50.0, node("rx"));
        net.step_s = step;
        net.lines[0].delay_s = Some(delay);
        let w = net.simulate().unwrap();
        check(&w, "rx", first - 1, 0.0, 1e-12);
        check(&w, "rx", first, level, 1e-12);
        check(&w, "rx", first + 1, 1.0, 1e-12);
        // The first interval with at least half the final voltage marks arrival.
        let arrival = w.volts["rx"].iter().position(|v| *v >= 0.5).unwrap();
        let error = (arrival as f64 * step - delay).abs();
        assert!(
            (error / step - 1.0 / 3.0).abs() < 1e-12,
            "step {step} s, error {error} s"
        );
    }
}

#[test]
fn cascade_with_an_open_far_end() {
    let mut net = single_line(50.0, node("tap"));
    net.lines[0].to = "tap".into();
    net.nodes.push(node("rx"));
    net.lines.push(line("tap", "rx", 100.0, 1e-9));
    let w = net.simulate().unwrap();
    // The 50 -> 100 step reflects +1/3 of 1/2 V and passes 2/3 V.
    // Each return from the open passes 2/3 of that wave and reflects -1/3.
    for (k, tx, tap, rx) in [
        (9, 0.5, 0.0, 0.0),
        (10, 0.5, 2. / 3., 0.0),
        (20, 2. / 3., 2. / 3., 4. / 3.),
        (30, 2. / 3., 10. / 9., 4. / 3.),
        (40, 10. / 9., 10. / 9., 8. / 9.),
        (50, 10. / 9., 26. / 27., 8. / 9.),
        (60, 26. / 27., 26. / 27., 28. / 27.),
    ] {
        check(&w, "tx", k, tx, 1e-12);
        check(&w, "tap", k, tap, 1e-12);
        check(&w, "rx", k, rx, 1e-12);
    }
}

#[test]
fn matched_through_line_with_an_open_stub() {
    let mut net = single_line(
        50.0,
        Node {
            r_ohm: Some(50.0),
            ..node("rx")
        },
    );
    net.nodes.extend([node("tap"), node("stub")]);
    net.lines = vec![
        line("tx", "tap", 50.0, 1e-9),
        line("tap", "rx", 50.0, 1e-9),
        line("stub", "tap", 50.0, 5e-10),
    ];
    let w = net.simulate().unwrap();
    // Each incoming wave at the tee sees 25 ohms. It reflects -1/3 and
    // sends 2/3 down each other arm. Only the stub returns waves to the tee.
    for (k, tx, tap, rx, stub) in [
        (10, 0.5, 1. / 3., 0.0, 0.0),
        (15, 0.5, 1. / 3., 0.0, 2. / 3.),
        (20, 1. / 3., 5. / 9., 1. / 3., 2. / 3.),
        (25, 1. / 3., 5. / 9., 1. / 3., 4. / 9.),
        (30, 5. / 9., 13. / 27., 5. / 9., 4. / 9.),
        (35, 5. / 9., 13. / 27., 5. / 9., 14. / 27.),
        (40, 13. / 27., 41. / 81., 13. / 27., 14. / 27.),
    ] {
        check(&w, "tx", k, tx, 1e-12);
        check(&w, "tap", k, tap, 1e-12);
        check(&w, "rx", k, rx, 1e-12);
        check(&w, "stub", k, stub, 1e-12);
    }
}

#[test]
fn deterministic_json_pulse_on_a_one_step_line() {
    let json = r#"{
        "step_s": 1e-10, "samples": 6,
        "nodes": [
            {"name":"tx", "source":{"volts":2, "r_ohm":50, "start":1, "stop":3}},
            {"name":"rx"}
        ],
        "lines": [{"from":"tx", "to":"rx", "z_ohm":50, "delay_s":1e-10}]
    }"#;
    let bytes = simulate_json(json).unwrap();
    assert_eq!(bytes, simulate_json(json).unwrap());
    let wave: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
    assert_eq!(
        wave,
        serde_json::json!({
            "step_s": 1e-10,
            "volts": {
                "tx": [0.0, 1.0, 1.0, 1.0, 1.0, 0.0],
                "rx": [0.0, 0.0, 2.0, 2.0, 0.0, 0.0]
            }
        })
    );
}

#[test]
fn sample_budget_is_inclusive_and_never_truncates() {
    let mut net = single_line(50.0, node("rx"));
    net.samples = MAX_SAMPLES / 2;
    net.lines[0].delay_s = Some(1e100); // Neither allocation nor indexing depends on an unbounded delay.
    let wave = net.simulate().unwrap();
    assert_eq!(wave.volts["tx"].len() + wave.volts["rx"].len(), MAX_SAMPLES);
    assert!(wave.volts["rx"].iter().all(|&v| v == 0.0));
    net.samples += 1;
    let json = serde_json::to_string(&net).unwrap();
    assert!(matches!(simulate_json(&json), Err(Error::SampleLimit)));
    net.samples = usize::MAX;
    assert!(matches!(net.simulate(), Err(Error::SampleLimit)));
}

#[test]
fn malformed_or_nonphysical_input_returns_errors() {
    for invalid in ["{", "{}", "null"] {
        assert!(simulate_json(invalid).is_err());
    }
    let valid = || single_line(50.0, node("rx"));
    let mut typo = serde_json::to_value(valid()).unwrap();
    typo["nodes"][1]["r_ohms"] = 50.into();
    assert!(simulate_json(&typo.to_string()).is_err());
    let reject = |change: fn(&mut Netlist)| {
        let mut net = valid();
        change(&mut net);
        assert!(net.simulate().is_err(), "accepted {net:?}");
    };
    reject(|n| n.step_s = 0.0);
    reject(|n| n.step_s = -1.0);
    reject(|n| n.step_s = f64::NAN);
    reject(|n| n.samples = 0);
    reject(|n| n.lines[0].from = "missing".into());
    reject(|n| n.lines[0].to = "tx".into());
    reject(|n| n.nodes[1].name = "tx".into());
    reject(|n| n.lines[0].delay_s = Some(n.step_s * 0.99));
    reject(|n| n.lines[0].delay_s = Some(f64::INFINITY));
    reject(|n| n.lines[0].z_ohm = Some(0.0));
    reject(|n| n.lines[0].z_ohm = Some(f64::NAN));
    reject(|n| n.nodes[1].c_f = Some(-1.0));
    reject(|n| n.nodes[1].l_h = Some(0.0));
    reject(|n| n.nodes[1].r_ohm = Some(-50.0));
    reject(|n| n.nodes[0].source.as_mut().unwrap().volts = f64::NEG_INFINITY);
    reject(|n| n.nodes[0].source.as_mut().unwrap().stop = Some(0));
    reject(|n| n.nodes[0].source.as_mut().unwrap().r_ohm = -1.0);
    reject(|n| {
        // An open end doubles the incident step. Reject overflow in the
        // solution even when the individual inputs are representable.
        let s = n.nodes[0].source.as_mut().unwrap();
        s.r_ohm = 0.0;
        s.volts = f64::MAX;
    });
    reject(|n| {
        n.nodes[0].source.as_mut().unwrap().r_ohm = 0.0;
        n.nodes[0].r_ohm = Some(0.0);
    });
    reject(|n| {
        n.nodes.push(node("isolated"));
        n.lines.push(line("rx", "tx", 50.0, 1e-9));
    });
    reject(|n| {
        for name in ["a", "b", "c"] {
            n.nodes.push(node(name));
            n.lines.push(line("tx", name, 50.0, 1e-9));
        }
    });
}

// A buffer in its non-driving state at a node, with its package.

/// A table of `(pad voltage, current)` rows with one current in every
/// corner.
fn table(points: &[(f64, f64)]) -> Vec<IvPoint> {
    points
        .iter()
        .map(|&(v, i)| IvPoint {
            voltage: v,
            current: Corners::uniform(i),
        })
        .collect()
}

/// A receiver that holds nothing: no clamps, no die capacitance, with the
/// given rails.
fn bare(voltage_range: f64) -> Model {
    Model {
        voltage_range: Some(Corners::uniform(voltage_range)),
        c_comp: Some(Corners::uniform(0.0)),
        ..Model::default()
    }
}

/// A receiver whose ground clamp is a resistor of `r_ohm` to ground over
/// the rails, with `c_f` at the die and a power clamp that conducts
/// nothing.
fn resistive(r_ohm: f64, c_f: f64) -> Model {
    let conductance = 1.0 / r_ohm;
    Model {
        voltage_range: Some(Corners::uniform(3.3)),
        c_comp: Some(Corners::uniform(c_f)),
        // Supply-relative, as [POWER Clamp] is.
        power_clamp: Some(table(&[(-3.6, 0.0), (0.0, 0.0)])),
        gnd_clamp: Some(table(&[
            (-3.3, -3.3 * conductance),
            (0.0, 0.0),
            (3.3, 3.3 * conductance),
        ])),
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

/// The largest distance between two traces.
fn gap(a: &[f64], b: &[f64]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(x, y)| (x - y).abs())
        .fold(0.0, f64::max)
}

#[test]
fn receiver_without_tables_is_an_open_end() {
    // No clamps, no capacitance and no package: the receiver loads nothing,
    // and the samples are those of the plain netlist.
    let net = single_line(50.0, node("rx"));
    let open = net.simulate().unwrap();
    let model = bare(3.3);
    let mut wave = None;
    for package in [None, Some(Package::default())] {
        wave = Some(
            net.simulate_with(None, &[receiver("rx", &model, package)])
                .unwrap(),
        );
        assert_eq!(wave.as_ref().unwrap().volts, open.volts);
        assert!(wave.as_ref().unwrap().die_volts.is_empty());
    }
    let wave = wave.unwrap();
    let report = &wave.receivers["rx"];
    assert_eq!(report.overshoot.above_high_rail, 0.0);
    assert_eq!(report.overshoot.below_low_rail, 0.0);
    assert_eq!(report.clamp_peak_a, 0.0);
    assert!(report.vinl.is_none() && report.vinh.is_none());
    // The plain netlist's report gains no key for them.
    let json = serde_json::to_value(&open).unwrap();
    assert!(json.get("die_volts").is_none() && json.get("receivers").is_none());
    // A die capacitance alone is a capacitor at the pin, within rounding of
    // the two ways of adding the conductances.
    let with_capacitor = single_line(50.0, node("rx"));
    let model = Model {
        c_comp: Some(Corners::uniform(2e-12)),
        ..bare(3.3)
    };
    let wave = with_capacitor
        .simulate_with(None, &[receiver("rx", &model, None)])
        .unwrap();
    let plain = single_line(
        50.0,
        Node {
            c_f: Some(2e-12),
            ..node("rx")
        },
    )
    .simulate()
    .unwrap();
    for name in ["tx", "rx"] {
        let error = gap(&wave.volts[name], &plain.volts[name]);
        assert!(error < 1e-12, "{name}: {error:e}");
    }
}

#[test]
fn linear_clamps_are_resistors_through_their_package() {
    // A linear ground clamp is a resistor at the die. Without a package it
    // is a resistor at the pin; behind a series resistance the pin sees the
    // two in series and the die takes its share of the pin voltage.
    let net = single_line(25.0, node("rx"));
    let model = resistive(150.0, 2e-12);
    let expected = single_line(
        25.0,
        Node {
            r_ohm: Some(150.0),
            c_f: Some(2e-12),
            ..node("rx")
        },
    )
    .simulate()
    .unwrap();
    let wave = net
        .simulate_with(None, &[receiver("rx", &model, None)])
        .unwrap();
    for name in ["tx", "rx"] {
        let error = gap(&wave.volts[name], &expected.volts[name]);
        assert!(error < 1e-9, "{name}: {error:e}");
    }
    assert!(wave.die_volts.is_empty());

    // Behind a series resistance with no capacitance anywhere, the pin
    // sees the two resistances in series and the die takes its share.
    let package = Some(Package {
        r_ohm: 50.0,
        l_h: 0.0,
        c_f: 0.0,
    });
    let model = resistive(150.0, 0.0);
    let wave = net
        .simulate_with(None, &[receiver("rx", &model, package)])
        .unwrap();
    let expected = single_line(
        25.0,
        Node {
            r_ohm: Some(200.0),
            ..node("rx")
        },
    )
    .simulate()
    .unwrap();
    let (pin, die) = (&wave.volts["rx"], &wave.die_volts["rx"]);
    assert_eq!(die.len(), net.samples);
    for k in 0..net.samples {
        assert!((pin[k] - expected.volts["rx"][k]).abs() < 1e-9, "{k}");
        assert!((die[k] - pin[k] * 150.0 / 200.0).abs() < 1e-9, "{k}");
        assert!(
            (wave.volts["tx"][k] - expected.volts["tx"][k]).abs() < 1e-9,
            "{k}"
        );
    }
}

#[test]
fn link_rests_where_its_clamps_draw_nothing_more() {
    // No driver. Two ends hold tables and the source's resistance is the
    // only path to ground: the clamps draw 1 mA and 2 mA at any voltage,
    // so every pin sits where the 50 ohms return 3 mA, at −0.15 V. The
    // receiver behind 10 ohms has its die 20 mV lower, where its clamp
    // draws its 2 mA through them. Nothing moves, so the run shows the
    // operating point throughout.
    let (mut net, mut model) = (single_line(50.0, node("rx")), bare(3.3));
    net.nodes[0].source.as_mut().unwrap().volts = 0.0;
    model.gnd_clamp = Some(table(&[(-3.3, 1e-3), (3.3, 1e-3)]));
    let mut die = bare(3.3);
    die.gnd_clamp = Some(table(&[(-3.3, 2e-3), (3.3, 2e-3)]));
    let package = Some(Package {
        r_ohm: 10.0,
        l_h: 0.0,
        c_f: 0.0,
    });
    let wave = net
        .simulate_with(
            None,
            &[receiver("tx", &model, None), receiver("rx", &die, package)],
        )
        .unwrap();
    for k in 0..net.samples {
        assert!((wave.volts["tx"][k] + 0.15).abs() < 1e-12, "{k}");
        assert!((wave.volts["rx"][k] + 0.15).abs() < 1e-12, "{k}");
        assert!((wave.die_volts["rx"][k] + 0.17).abs() < 1e-12, "{k}");
    }
    // The die's clamp current at rest is its 2 mA.
    assert!((wave.receivers["rx"].clamp_peak_a - 2e-3).abs() < 1e-15);
    // An inductance behind the resistance changes nothing at DC, and the
    // series inductor starts biased with the clamp's current.
    let package = Some(Package {
        r_ohm: 10.0,
        l_h: 3e-9,
        c_f: 1e-12,
    });
    let wave = net
        .simulate_with(
            None,
            &[receiver("tx", &model, None), receiver("rx", &die, package)],
        )
        .unwrap();
    assert!((wave.volts["tx"][0] + 0.15).abs() < 1e-12);
    assert!((wave.die_volts["rx"][0] + 0.17).abs() < 1e-12);
    assert!((wave.die_volts["rx"][net.samples - 1] + 0.17).abs() < 1e-12);
}

#[test]
fn link_with_no_or_several_operating_points_fails() {
    // Clamps that draw current at 0 V with no resistive path: no voltage
    // balances them. A clamp with a flat stretch at zero current on both
    // sides of a crossing: several do. A flat stretch that holds 0 V, as an
    // open end does, rests at zero as before.
    let mut net = single_line(50.0, node("rx"));
    net.nodes[0].source = None;
    net.nodes[0].r_ohm = None;
    let mut model = bare(3.3);
    model.gnd_clamp = Some(table(&[(-3.3, 1e-3), (3.3, 1e-3)]));
    let error = net.simulate_with(None, &[receiver("rx", &model, None)]);
    assert!(matches!(error, Err(Error::NoOperatingPoint)), "{error:?}");
    model.gnd_clamp = Some(table(&[(0.0, 1e-3), (1.0, 0.0), (2.0, 0.0), (3.0, 1e-3)]));
    let error = net.simulate_with(None, &[receiver("rx", &model, None)]);
    assert!(matches!(error, Err(Error::NoOperatingPoint)), "{error:?}");
    model.gnd_clamp = Some(table(&[(-3.3, 0.0), (3.3, 0.0)]));
    let wave = net
        .simulate_with(None, &[receiver("rx", &model, None)])
        .unwrap();
    assert!(wave.volts["rx"].iter().all(|&v| v == 0.0));
    // Behind a resistance, tables that fall faster than it allows give the
    // die several voltages at some pin voltage.
    model.gnd_clamp = Some(table(&[(-1.0, 1.0), (0.0, 0.0), (1.0, 0.0), (3.3, 1e-3)]));
    let package = Some(Package {
        r_ohm: 1.0,
        l_h: 0.0,
        c_f: 0.0,
    });
    net.nodes[0].r_ohm = Some(50.0);
    let error = net.simulate_with(None, &[receiver("rx", &model, package)]);
    assert!(matches!(error, Err(Error::NoOperatingPoint)), "{error:?}");
}

#[test]
fn receiver_report_matches_hand_computed_values() {
    // A matched source launches half a 1 V pulse, which an open receiver
    // doubles: the pin is 0 V through sample 9, 1 V from 10 to 14 and 0 V
    // from 15. Linear interpolation puts the crossings of 0.4 V and 0.6 V
    // at 0.99, 1.01, 1.49 and 1.51 ns. The high rail is 0.5 V here, so the
    // pin overshoots it by 0.5 V; the clamps never conduct.
    let mut net = single_line(50.0, node("rx"));
    net.nodes[0].source.as_mut().unwrap().stop = Some(5);
    let model = bare(0.5);
    let wave = net
        .simulate_with(
            None,
            &[Receiver {
                vinl: Some(0.4),
                vinh: Some(0.6),
                ..receiver("rx", &model, None)
            }],
        )
        .unwrap();
    let report = &wave.receivers["rx"];
    for (crossings, threshold, expected) in [
        (&report.vinl, 0.4, [(0.99e-9, true), (1.51e-9, false)]),
        (&report.vinh, 0.6, [(1.01e-9, true), (1.49e-9, false)]),
    ] {
        let crossings = crossings.as_ref().unwrap();
        assert_eq!(crossings.threshold_v, threshold);
        assert_eq!(crossings.total, expected.len());
        assert_eq!(crossings.times_s.len(), expected.len());
        assert_eq!(crossings.limit, MAX_CROSSINGS);
        for (actual, (time_s, rising)) in crossings.times_s.iter().zip(expected) {
            assert_eq!(actual.rising, rising);
            assert!(
                (actual.time_s - time_s).abs() < 1e-15,
                "{threshold} V crossing at {} s, expected {time_s} s",
                actual.time_s
            );
        }
    }
    assert_eq!(report.overshoot.above_high_rail, 0.5);
    assert_eq!(report.overshoot.below_low_rail, 0.0);
    assert_eq!(report.clamp_peak_a, 0.0);
    // A model without thresholds reports none.
    let bare = net
        .simulate_with(None, &[receiver("rx", &model, None)])
        .unwrap();
    let report = &bare.receivers["rx"];
    assert!(report.vinl.is_none() && report.vinh.is_none());
}

#[test]
fn crossings_are_bounded_and_counted() {
    // Reflections between the ideal source and the open end take the receiver
    // between 0 V and 2 V. Both thresholds are crossed twice every four samples.
    let mut net = single_line(0.0, node("rx"));
    net.step_s = 1e-10;
    net.samples = 20_000;
    net.lines[0].delay_s = Some(1e-10);
    let model = bare(3.3);
    let wave = net
        .simulate_with(
            None,
            &[Receiver {
                vinl: Some(0.5),
                vinh: Some(1.5),
                ..receiver("rx", &model, None)
            }],
        )
        .unwrap();
    let report = &wave.receivers["rx"];
    for crossings in [report.vinl.as_ref().unwrap(), report.vinh.as_ref().unwrap()] {
        assert_eq!(crossings.total, net.samples / 2);
        assert_eq!(crossings.times_s.len(), MAX_CROSSINGS);
        assert_eq!(crossings.limit, MAX_CROSSINGS);
        let times = &crossings.times_s;
        assert!(times.windows(2).all(|w| w[0].time_s < w[1].time_s));
        assert!(times.iter().any(|c| c.rising) && times.iter().any(|c| !c.rising));
    }
    let json = serde_json::to_value(&wave).unwrap();
    assert_eq!(json["receivers"]["rx"]["vinh"]["limit"], MAX_CROSSINGS);
    assert_eq!(
        json["receivers"]["rx"]["vinh"]["times_s"]
            .as_array()
            .unwrap()
            .len(),
        MAX_CROSSINGS
    );
}

#[test]
fn sample_limit_counts_the_die_traces() {
    let net = single_line(50.0, node("rx"));
    let model = resistive(150.0, 2e-12);
    let package = Some(Package {
        r_ohm: 50.0,
        l_h: 0.0,
        c_f: 0.0,
    });
    let mut net = net;
    net.samples = MAX_SAMPLES / 3;
    let wave = net
        .simulate_with(None, &[receiver("rx", &model, package)])
        .unwrap();
    let total = wave.volts["tx"].len() + wave.volts["rx"].len() + wave.die_volts["rx"].len();
    assert_eq!(total, 3 * (MAX_SAMPLES / 3));
    net.samples += 1;
    assert!(matches!(
        net.simulate_with(None, &[receiver("rx", &model, package)]),
        Err(Error::SampleLimit)
    ));
}

#[test]
fn receivers_refuse_what_they_cannot_solve() {
    let net = single_line(50.0, node("rx"));
    let mut short = single_line(50.0, node("rx"));
    short.nodes[1].r_ohm = Some(0.0);
    let mut ideal = single_line(50.0, node("rx"));
    ideal.nodes[1].source = Some(Source {
        volts: 1.0,
        r_ohm: 0.0,
        start: 0,
        stop: None,
    });
    let model = resistive(150.0, 2e-12);
    let error =
        |receivers: &[Receiver<'_>]| net.simulate_with(None, receivers).unwrap_err().to_string();
    assert!(error(&[receiver("pad", &model, None)]).contains("unknown receiver node"));
    // A second buffer at a node, receiver or driver, is refused there.
    assert!(
        error(&[receiver("rx", &model, None), receiver("rx", &model, None)])
            .contains("at most one buffer")
    );
    assert!(short
        .simulate_with(None, &[receiver("rx", &model, None)])
        .unwrap_err()
        .to_string()
        .contains("a receiver cannot be at a short or an ideal source"));
    assert!(ideal
        .simulate_with(None, &[receiver("rx", &model, None)])
        .unwrap_err()
        .to_string()
        .contains("short or an ideal source"));
    // The die capacitance and the rails are needed; an NA column is not
    // read as zero.
    let mut model = resistive(150.0, 2e-12);
    model.c_comp = None;
    assert!(matches!(
        net.simulate_with(None, &[receiver("rx", &model, None)]),
        Err(Error::Buffer(BufferError::Missing(Missing::Capacitance)))
    ));
    let mut model = resistive(150.0, 2e-12);
    model.voltage_range = None;
    model.power_clamp_reference = None;
    model.gnd_clamp_reference = Some(Corners::uniform(0.0));
    model.power_clamp = None;
    assert!(matches!(
        net.simulate_with(None, &[receiver("rx", &model, None)]),
        Err(Error::Buffer(BufferError::Missing(Missing::Reference(
            ibis_si::check::TableKind::PowerClamp
        ))))
    ));
    let mut model = resistive(150.0, 2e-12);
    for point in model.gnd_clamp.as_mut().unwrap() {
        point.current.typ = None;
    }
    assert!(matches!(
        net.simulate_with(None, &[receiver("rx", &model, None)]),
        Err(Error::Buffer(BufferError::Missing(Missing::Table(
            ibis_si::check::TableKind::GndClamp
        ))))
    ));
    let mut model = bare(3.3);
    model.c_comp = Some(Corners::uniform(-1e-12));
    assert!(matches!(
        net.simulate_with(None, &[receiver("rx", &model, None)]),
        Err(Error::Buffer(BufferError::InvalidCapacitance))
    ));
    let model = resistive(150.0, 2e-12);
    assert!(error(&[Receiver {
        vinl: Some(f64::NAN),
        ..receiver("rx", &model, None)
    }])
    .contains("thresholds must be finite"));
    for package in [
        Package {
            r_ohm: -1.0,
            l_h: 0.0,
            c_f: 0.0,
        },
        Package {
            r_ohm: 0.0,
            l_h: f64::INFINITY,
            c_f: 0.0,
        },
    ] {
        assert!(error(&[receiver("rx", &model, Some(package))])
            .contains("package values must be finite and nonnegative"));
    }
}

#[test]
fn pin_values_override_the_package_and_fall_back_to_it() {
    let input = b"[IBIS Ver] 7.2
[Component] U1
[Manufacturer] Example Lab
[Package]
R_pkg 1m 0.5m 2m
L_pkg 1n NA 2n
C_pkg 1p 0.5p NA
[Pin] signal_name model_name C_pin R_pin L_pin
A IN A 5p NA 2n
B IN B NA NA NA
C IN A -1 NA NA
[Model] A
Model_type Input
C_comp 1p NA NA
[Voltage Range] 3.3 NA NA
[GND Clamp]
| V typ min max
-1 0 NA NA
2 0 NA NA
[Model] B
Model_type Input
C_comp 1p NA NA
[Voltage Range] 3.3 NA NA
[GND Clamp]
-1 0 NA NA
2 0 NA NA
[End]
";
    let file = parse(input).unwrap();
    let component = &file.components[0];
    assert_eq!(component.package_model, None);
    let pin = |name: &str| component.pins.iter().find(|p| p.name == name).unwrap();
    // Pin A states its capacitance and inductance; the resistance comes from
    // the package column of the corner.
    for (corner, r_ohm) in [
        (Corner::Typ, 1e-3),
        (Corner::Min, 0.5e-3),
        (Corner::Max, 2e-3),
    ] {
        assert_eq!(
            file.package(component, pin("A"), corner).unwrap().values,
            Package {
                r_ohm,
                l_h: 2e-9,
                c_f: 5e-12
            }
        );
    }
    // Pin B states nothing: every element is the package's, and NA in the
    // corner's column is missing, not zero.
    assert_eq!(
        file.package(component, pin("B"), Corner::Typ)
            .unwrap()
            .values,
        Package {
            r_ohm: 1e-3,
            l_h: 1e-9,
            c_f: 1e-12
        }
    );
    assert_eq!(
        file.package(component, pin("B"), Corner::Max),
        Err(PackageError::Missing {
            parameter: "C_pkg",
            corner: Corner::Max
        })
    );
    assert_eq!(
        file.package(component, pin("B"), Corner::Min),
        Err(PackageError::Missing {
            parameter: "L_pkg",
            corner: Corner::Min
        })
    );
    // A stated value wins over an NA column.
    assert_eq!(
        file.package(component, pin("A"), Corner::Max)
            .unwrap()
            .values
            .c_f,
        5e-12
    );
    assert_eq!(
        file.package(component, pin("C"), Corner::Typ),
        Err(PackageError::Invalid)
    );
}

#[test]
fn unstated_package_elements_are_zero() {
    // Neither [Package] nor the pin states a value: the element is absent.
    let input = b"[IBIS Ver] 7.2
[Component] U1
[Manufacturer] Example Lab
[Pin] signal_name model_name R_pin L_pin C_pin
A IN A NA NA 2p
[Model] A
Model_type Input
C_comp 1p NA NA
[Voltage Range] 3.3 NA NA
[GND Clamp]
-1 0 NA NA
2 0 NA NA
[End]
";
    let file = parse(input).unwrap();
    let component = &file.components[0];
    assert!(component.package.is_none());
    assert_eq!(
        file.package(component, &component.pins[0], Corner::Max)
            .unwrap()
            .values,
        Package {
            r_ohm: 0.0,
            l_h: 0.0,
            c_f: 2e-12
        }
    );
}

#[test]
fn a_component_with_pin_mapping_or_an_interconnect_model_group_is_refused() {
    // Section 7.2 ranks both above every other package description, and the
    // reader reads neither: the component notes the keyword and its package
    // cannot be read for a link.
    for keyword in ["Pin Mapping", "Interconnect Model Group"] {
        let input = format!(
            "[IBIS Ver] 7.2
[Component] U1
[Manufacturer] Example Lab
[Package]
R_pkg 1m NA NA
L_pkg 1n NA NA
C_pkg 1p NA NA
[{keyword}] x
[Pin] signal_name model_name
A IN A
[Model] A
Model_type Input
C_comp 1p NA NA
[Voltage Range] 3.3 NA NA
[GND Clamp]
-1 0 NA NA
2 0 NA NA
[End]
"
        );
        let file = parse(input.as_bytes()).unwrap();
        let component = &file.components[0];
        assert_eq!(
            component.interconnect,
            Some(Located {
                line: 8,
                value: keyword
            })
        );
        assert_eq!(component.package_model, None);
        assert!(file.unknown.iter().any(|s| s.keyword == keyword));
        assert_eq!(
            file.package(component, &component.pins[0], Corner::Typ),
            Err(PackageError::Interconnect { line: 8, keyword })
        );
        let pair = DiffPin {
            line: 0,
            pin: "A",
            inv_pin: "A",
            vdiff: 0.0,
            tdelay_typ: 0.0,
            tdelay_min: 0.0,
            tdelay_max: 0.0,
        };
        assert_eq!(
            file.diff_pin_packages(component, &pair, Corner::Typ)
                .unwrap_err()
                .to_string(),
            format!(
                "the component has [{keyword}] on line 8, which overrides [Package], [Pin] and [Package Model] and is not read"
            )
        );
    }
    // An alternate list does not block: its [Package Model] stays the default.
    let input = b"[IBIS Ver] 7.2
[Component] U1
[Manufacturer] Example Lab
[Package]
R_pkg 1m NA NA
L_pkg 1n NA NA
C_pkg 1p NA NA
[Package Model] pkg1
[Alternate Package Models]
pkg2 | the other package
[End Alternate Package Models]
[Pin] signal_name model_name
A IN A
[Model] A
Model_type Input
C_comp 1p NA NA
[Voltage Range] 3.3 NA NA
[GND Clamp]
-1 0 NA NA
2 0 NA NA
[End]
";
    let file = parse(input).unwrap();
    let component = &file.components[0];
    assert_eq!(
        component.package_model,
        Some(Located {
            line: 8,
            value: "pkg1"
        })
    );
    assert_eq!(component.interconnect, None);
    assert_eq!(
        file.unknown.iter().map(|s| s.keyword).collect::<Vec<_>>(),
        ["Alternate Package Models", "End Alternate Package Models"]
    );
    // pkg1 is not defined in the file: a warning, and the package cannot be
    // read, since the model may sit in an external .pkg file, which is not.
    assert_eq!(
        file.diagnostics
            .iter()
            .map(|d| (d.severity, d.line, d.message.as_str()))
            .collect::<Vec<_>>(),
        [
            (
                Severity::Warning,
                8,
                "package model \"pkg1\" is not defined in this file; external .pkg files are not read"
            ),
            (Severity::Warning, 9, "unsupported keyword, retained as text"),
            (Severity::Warning, 11, "unsupported keyword, retained as text")
        ]
    );
    assert_eq!(
        file.package(component, &component.pins[0], Corner::Typ),
        Err(PackageError::UndefinedModel {
            line: 8,
            name: "pkg1"
        })
    );
}

/// A package resolved from `[Pin]` and `[Package]` alone.
fn lumped(values: Package) -> PinPackage<'static> {
    PinPackage {
        values,
        origin: PackageOrigin::Lumped,
    }
}

const PACKAGE: &str = include_str!("fixtures/package.ibs");
const BANDED: &str = include_str!("fixtures/package-banded.ibs");
const MILLI: f64 = 1e-3;
const NANO: f64 = 1e-9;
const PICO: f64 = 1e-12;

/// `PACKAGE` with its `[Pin]` giving pin overrides, and pin `E` added
/// outside the package model.
fn with_extra_pin() -> String {
    PACKAGE.replace(
        "[Pin] signal_name model_name\nA OUT Linear\nB OUT Linear\nC OUT Linear\nD OUT Linear\n",
        "[Pin] signal_name model_name R_pin L_pin C_pin\nA OUT Linear NA NA NA\n\
         B OUT Linear NA NA NA\nC OUT Linear NA NA NA\nD OUT Linear NA NA NA\n\
         E OUT Linear 2m NA NA\n",
    )
}

fn package_file(text: &str) -> IbisFile<'_> {
    let file = parse(text.as_bytes()).unwrap();
    assert!(file.diagnostics.is_empty(), "{:?}", file.diagnostics);
    file
}

fn pin<'a>(component: &'a Component<'a>, name: &str) -> &'a Pin<'a> {
    component.pins.iter().find(|pin| pin.name == name).unwrap()
}

#[test]
fn a_pin_listed_in_a_package_model_takes_the_matrix_diagonals() {
    // Section 7.2 ranks the model above [Package] and [Pin]: each listed pin
    // takes the diagonals of its matrices, the same in every corner, and the
    // result says the coupling the matrices state is left out. Both fixtures
    // state the same diagonals in different formats.
    for text in [PACKAGE, BANDED] {
        let file = package_file(text);
        let component = &file.components[0];
        let model = &file.package_models[0];
        for (corner, name, r_ohm, l_h, c_f) in [
            (Corner::Typ, "A", 10.0 * MILLI, 1.0 * NANO, 2.0 * PICO),
            (Corner::Min, "B", 15.0 * MILLI, 1.1 * NANO, 2.1 * PICO),
            (Corner::Max, "C", 15.0 * MILLI, 1.2 * NANO, 2.2 * PICO),
            (Corner::Typ, "D", 10.0 * MILLI, 1.3 * NANO, 2.3 * PICO),
        ] {
            assert_eq!(
                file.package(component, pin(component, name), corner)
                    .unwrap(),
                PinPackage {
                    values: Package { r_ohm, l_h, c_f },
                    origin: PackageOrigin::Model {
                        name: model.name,
                        coupled: true
                    }
                },
                "{name}"
            );
        }
    }
}

#[test]
fn a_pin_not_listed_in_the_model_keeps_the_package_values() {
    // Section 7: [Pin Numbers] need not list every pin; the others follow
    // the [Package] and [Pin] hierarchy, here a pin override and the defaults.
    let text = with_extra_pin();
    assert_ne!(text, PACKAGE);
    let file = package_file(&text);
    let component = &file.components[0];
    assert_eq!(file.package_models[0].pins.len(), 4);
    assert_eq!(
        file.package(component, pin(component, "E"), Corner::Typ)
            .unwrap(),
        lumped(Package {
            r_ohm: 2.0 * MILLI,
            l_h: 1.0 * NANO,
            c_f: 1.0 * PICO
        })
    );
    // The pair takes one package from the model and one from the defaults.
    let text = text.replace(
        "[Model] Linear",
        "[Diff Pin] inv_pin vdiff tdelay_typ\nA E NA NA\n[Model] Linear",
    );
    let file = package_file(&text);
    let component = &file.components[0];
    let [a, e] = file
        .diff_pin_packages(component, &component.diff_pins[0], Corner::Typ)
        .unwrap();
    assert_eq!(
        a.values,
        Package {
            r_ohm: 10.0 * MILLI,
            l_h: 1.0 * NANO,
            c_f: 2.0 * PICO
        }
    );
    assert!(matches!(
        a.origin,
        PackageOrigin::Model { coupled: true, .. }
    ));
    assert_eq!(e.origin, PackageOrigin::Lumped);
    assert_eq!(
        e.values,
        Package {
            r_ohm: 2.0 * MILLI,
            l_h: 1.0 * NANO,
            c_f: 1.0 * PICO
        }
    );
}

#[test]
fn a_model_without_coupling_or_resistance_says_so() {
    // Without a [Resistance Matrix] the series resistance is zero.
    let text = PACKAGE.replace(
        "[Resistance Matrix] Banded_matrix\n[Bandwidth] 0\n[Row] A\n10m\n[Row] B\n15m\n[Row] C\n15m\n[Row] D\n10m\n",
        "",
    );
    let file = package_file(&text);
    let component = &file.components[0];
    assert!(file.package_models[0]
        .data
        .as_ref()
        .unwrap()
        .resistance
        .is_none());
    let a = file
        .package(component, pin(component, "A"), Corner::Typ)
        .unwrap();
    assert_eq!(a.values.r_ohm, 0.0);
    assert!(matches!(
        a.origin,
        PackageOrigin::Model { coupled: true, .. }
    ));

    // A matrix with no entry off the diagonal couples no pins.
    let text = PACKAGE
        .replace("1.0n 0.2n 0.1n 0.05n", "1.0n 0 0 0")
        .replace("1.1n 0.2n 0.1n", "1.1n 0 0")
        .replace("1.2n 0.2n", "1.2n 0")
        .replace("B -0.2p", "B 0")
        .replace("C -0.2p", "C 0")
        .replace("D -0.2p", "D 0");
    let file = package_file(&text);
    let component = &file.components[0];
    assert!(!file.package_models[0].data.as_ref().unwrap().coupled);
    assert_eq!(
        file.package(component, pin(component, "A"), Corner::Typ)
            .unwrap(),
        PinPackage {
            values: Package {
                r_ohm: 10.0 * MILLI,
                l_h: 1.0 * NANO,
                c_f: 2.0 * PICO
            },
            origin: PackageOrigin::Model {
                name: "example_pkg",
                coupled: false
            }
        }
    );
}

#[test]
fn an_undefined_or_sectional_package_model_is_refused_with_its_line() {
    // The named model is not defined in the file: it may sit in an external
    // .pkg file, which is not read.
    let text = PACKAGE.replace("example_pkg\n[Pin]", "other_pkg\n[Pin]");
    let file = parse(text.as_bytes()).unwrap();
    assert_eq!(
        file.diagnostics
            .iter()
            .map(|d| (d.severity, d.line))
            .collect::<Vec<_>>(),
        [(Severity::Warning, 12)]
    );
    let component = &file.components[0];
    let error = file
        .package(component, &component.pins[0], Corner::Typ)
        .unwrap_err();
    assert_eq!(
        error,
        PackageError::UndefinedModel {
            line: 12,
            name: "other_pkg"
        }
    );
    assert_eq!(
        error.to_string(),
        "the [Package Model] on line 12 names \"other_pkg\", which no [Define Package Model] of the file defines; external .pkg files are not read"
    );

    // Stubs described in sections are not read: an error at [Number Of
    // Sections], whichever pin is asked for.
    let sections = PACKAGE.replace(
        "[Pin Numbers]\nA\nB\nC\nD\n[Model Data]\n| A diagonal resistance matrix: a Banded_matrix of bandwidth 0.\n[Resistance Matrix] Banded_matrix\n[Bandwidth] 0\n[Row] A\n10m\n[Row] B\n15m\n[Row] C\n15m\n[Row] D\n10m\n| A Full inductance matrix: each row gives the diagonal and the upper half.\n[Inductance Matrix] Full_matrix\n[Row] A\n1.0n 0.2n 0.1n 0.05n\n[Row] B\n1.1n 0.2n 0.1n\n[Row] C\n1.2n 0.2n\n[Row] D\n1.3n\n| A Sparse capacitance matrix of Maxwell capacitances: one entry per line.\n[Capacitance Matrix] Sparse_matrix\n[Row] A\nA 2.0p\nB -0.2p\n[Row] B\nB 2.1p\nC -0.2p\n[Row] C\nC 2.2p\nD -0.2p\n[Row] D\nD 2.3p\n[End Model Data]\n",
        "[Number Of Sections] 2\n[Pin Numbers]\nA Len=0 L=1n/\nB Len=0 L=1n/\nC Len=0 L=1n/\nD Len=0 L=1n/\n",
    );
    assert_ne!(sections, PACKAGE);
    let file = parse(sections.as_bytes()).unwrap();
    let component = &file.components[0];
    let model = &file.package_models[0];
    assert_eq!(model.sections, Some(Located { line: 66, value: 2 }));
    assert!(model.data.is_none());
    assert!(model.pins.is_empty());
    assert_eq!(
        file.diagnostics
            .iter()
            .map(|d| (d.severity, d.line, d.message.as_str()))
            .collect::<Vec<_>>(),
        [(
            Severity::Warning,
            66,
            "stubs described in sections are not read; the model has no matrices"
        )]
    );
    for name in ["A", "D"] {
        assert_eq!(
            file.package(component, pin(component, name), Corner::Typ),
            Err(PackageError::UnsupportedModel {
                line: 66,
                name: "example_pkg"
            })
        );
    }

    // A negative diagonal is as invalid as a negative [Package] value.
    let text = PACKAGE.replace("[Row] A\n10m\n", "[Row] A\n-10m\n");
    let file = package_file(&text);
    let component = &file.components[0];
    assert_eq!(
        file.package(component, pin(component, "A"), Corner::Typ),
        Err(PackageError::Invalid)
    );
}

#[test]
fn a_receiver_behind_a_package_model_runs_as_behind_its_diagonals() {
    // package.ibs gives pin A the diagonals of its package model, 10 mΩ,
    // 1.0 nH and 2.0 pF; the run is that of a receiver behind exactly those
    // values, in every corner alike.
    let file = package_file(PACKAGE);
    let component = &file.components[0];
    let section = file.models.iter().find(|m| m.name == "Linear").unwrap();
    let model = section.model(&file.submodels);
    let mut net = single_line(25.0, node("rx"));
    net.nodes[0].source.as_mut().unwrap().volts = 3.3;
    net.step_s = 1e-11;
    net.samples = 400;
    for corner in Corner::ALL {
        let resolved = file
            .package(component, pin(component, "A"), corner)
            .unwrap();
        assert_eq!(
            resolved,
            PinPackage {
                values: Package {
                    r_ohm: 10.0 * MILLI,
                    l_h: 1.0 * NANO,
                    c_f: 2.0 * PICO
                },
                origin: PackageOrigin::Model {
                    name: "example_pkg",
                    coupled: true
                }
            }
        );
        let behind = |package: Package| Receiver {
            vinl: section.vinl,
            vinh: section.vinh,
            ..receiver("rx", &model, Some(package))
        };
        let wave = net.simulate_with(None, &[behind(resolved.values)]).unwrap();
        assert_eq!(
            serde_json::to_vec(&wave).unwrap(),
            serde_json::to_vec(
                &net.simulate_with(
                    None,
                    &[behind(Package {
                        r_ohm: 10.0 * MILLI,
                        l_h: 1.0 * NANO,
                        c_f: 2.0 * PICO
                    })]
                )
                .unwrap()
            )
            .unwrap()
        );
    }
}

#[test]
fn receiver_from_a_file_runs_with_its_own_package_and_thresholds() {
    // linear.ibs gives its one pin the component's 1 mΩ, 1 nH and 1 pF,
    // and its model Vinl = 0.8 V and Vinh = 2.0 V.
    let input = include_bytes!("fixtures/linear.ibs");
    let file = parse(input).unwrap();
    let component = &file.components[0];
    let section = file.models.iter().find(|m| m.name == "Linear").unwrap();
    let package = file
        .package(component, &component.pins[0], Corner::Typ)
        .unwrap();
    assert_eq!(
        package,
        PinPackage {
            values: Package {
                r_ohm: 1e-3,
                l_h: 1e-9,
                c_f: 1e-12
            },
            origin: PackageOrigin::Lumped
        }
    );
    assert_eq!((section.vinl, section.vinh), (Some(0.8), Some(2.0)));
    let model = section.model(&file.submodels);
    let mut net = single_line(25.0, node("rx"));
    net.nodes[0].source.as_mut().unwrap().volts = 3.3;
    net.step_s = 1e-11;
    net.samples = 400;
    let receiver = Receiver {
        vinl: section.vinl,
        vinh: section.vinh,
        ..receiver("rx", &model, Some(package.values))
    };
    let wave = net.simulate_with(None, &[receiver]).unwrap();
    assert_eq!(wave.die_volts["rx"].len(), net.samples);
    let report = &wave.receivers["rx"];
    // The clamps draw nothing at 0 V, so the run starts from rest and the
    // receiver sees nothing until the wave the 25 ohm source launches, 2.2 V
    // at the transmitter, reaches it at 1 ns. The ground clamp then loads
    // the line with 10 ohms above 0 V: the die rises through Vinl and
    // settles under Vinh, towards 0.94 V.
    assert!((wave.volts["tx"][0] - 2.2).abs() < 1e-9);
    assert!(wave.volts["rx"][..100].iter().all(|&v| v == 0.0));
    assert!(wave.volts["rx"][100..]
        .iter()
        .all(|&v| (0.0..4.4).contains(&v)));
    assert!((wave.volts["rx"][net.samples - 1] - 0.943).abs() < 0.05);
    assert_eq!(report.vinl.as_ref().unwrap().threshold_v, 0.8);
    assert_eq!(report.vinh.as_ref().unwrap().threshold_v, 2.0);
    assert!(report.vinl.as_ref().unwrap().total >= 1);
    for crossings in [report.vinl.as_ref().unwrap(), report.vinh.as_ref().unwrap()] {
        assert_eq!(crossings.total, crossings.times_s.len());
        assert!(crossings
            .times_s
            .iter()
            .all(|c| (1e-9..4e-9).contains(&c.time_s)));
    }
    assert!(report.clamp_peak_a > 0.05);
    assert_eq!(report.overshoot.above_high_rail, 0.0);
    assert_eq!(report.overshoot.below_low_rail, 0.0);
    // The same run gives the same bytes.
    let a = serde_json::to_vec(&wave).unwrap();
    let b = serde_json::to_vec(&net.simulate_with(None, &[receiver]).unwrap()).unwrap();
    assert_eq!(a, b);
}

/// A dynamic clamp submodel: `table` is its clamp table under `kind`, in
/// the keyword's own reference, and `pulse` its `(trigger, pulse table)`,
/// or `None` for the static form.
fn dynamic_clamp(
    name: &str,
    mode: SubmodelMode,
    kind: TableKind,
    table: Vec<IvPoint>,
    pulse: Option<(f64, Vec<WaveformPoint>)>,
) -> AddedSubmodel {
    let (trigger, points) = pulse.unzip();
    let ground = kind == TableKind::GndClamp;
    AddedSubmodel {
        mode,
        submodel: Submodel {
            name: name.into(),
            kind: SubmodelType::DynamicClamp,
            v_trigger_f: ground.then(|| trigger.map(Corners::uniform)).flatten(),
            v_trigger_r: (!ground).then(|| trigger.map(Corners::uniform)).flatten(),
            gnd_clamp: ground.then(|| table.clone()),
            power_clamp: (!ground).then_some(table),
            gnd_pulse: ground.then_some(points.clone()).flatten(),
            power_pulse: (!ground).then_some(points).flatten(),
        },
    }
}

/// A 20 ohm clamp in the keyword's own reference: current into the
/// component as `voltage/20` for a ground clamp, which conducts below
/// ground, and as `−voltage/20` for a power clamp, which conducts above the
/// pullup reference the table measures down from.
fn ohmic_clamp(kind: TableKind) -> Vec<IvPoint> {
    let sign = if kind == TableKind::GndClamp {
        1.0
    } else {
        -1.0
    };
    table(&[(-3.3, sign * -3.3 / 20.0), (0.0, 0.0)])
}

/// What a run refused for: the submodel it names.
fn refusal<T: std::fmt::Debug>(result: Result<T, Error>) -> (String, SubmodelType, bool) {
    match result {
        Err(Error::Submodel {
            name,
            kind,
            driving,
        }) => (name, kind, driving),
        other => panic!("expected a submodel refusal, got {other:?}"),
    }
}

/// A pulse table of `[(0, 0), (1 ns, offset), (10 ns, offset), (11 ns, 0)]`.
fn pulse(offset: f64) -> Vec<WaveformPoint> {
    pulse_points(&[(0.0, 0.0), (1e-9, offset), (10e-9, offset), (11e-9, 0.0)])
}

fn pulse_points(points: &[(f64, f64)]) -> Vec<WaveformPoint> {
    points
        .iter()
        .map(|&(time, voltage)| WaveformPoint {
            time,
            voltage: Corners::uniform(voltage),
        })
        .collect()
}

/// The line of the closed-form cases: a matched 50 ohm source launches the
/// step `volts` at sample 0 along a 50 ohm line, 10 steps long, into the
/// receiver `rx` alone, so that from sample 10 the receiver sees `volts`
/// behind 50 ohms for the rest of the run.
fn driven_line(volts: f64) -> Netlist {
    let mut net = single_line(50.0, node("rx"));
    net.step_s = 1e-9;
    net.samples = 30;
    net.lines[0].delay_s = Some(1e-8);
    net.nodes[0].source.as_mut().unwrap().volts = volts;
    net
}

/// Two matched sources launch the same step on the conductors. An optional
/// resistor couples the receiver dies at the far end of the pair.
fn driven_pair(volts: f64, r_cross_ohm: Option<f64>) -> Netlist {
    let mut pair = driven_line(volts);
    pair.lines.clear();
    let second = Node {
        source: pair.nodes[0].source,
        ..node("txn")
    };
    pair.nodes.extend([second, node("rxn")]);
    pair.pair = Some(Pair {
        from: ["tx".into(), "txn".into()],
        to: ["rx".into(), "rxn".into()],
        z_even_ohm: 50.0,
        z_odd_ohm: 50.0,
        delay_even_s: 1e-8,
        delay_odd_s: 1e-8,
        r_cross_ohm,
    });
    pair
}

#[test]
fn a_static_dynamic_clamp_is_the_clamp_of_the_model_itself() {
    // With no pulse table the submodel's clamp is used directly (§6.2), so
    // a receiver whose ground clamp is the submodel's behaves as one whose
    // [GND Clamp] it is: the same bytes. A negative step makes it conduct.
    let net = driven_line(-3.3);
    let clamp = ohmic_clamp(TableKind::GndClamp);
    let own = Model {
        gnd_clamp: Some(clamp.clone()),
        ..bare(3.3)
    };
    let submodel = Model {
        submodels: vec![dynamic_clamp(
            "gnd",
            SubmodelMode::All,
            TableKind::GndClamp,
            clamp,
            None,
        )],
        ..bare(3.3)
    };
    let a = net
        .simulate_with(None, &[receiver("rx", &own, None)])
        .unwrap();
    let b = net
        .simulate_with(None, &[receiver("rx", &submodel, None)])
        .unwrap();
    assert_eq!(
        serde_json::to_vec(&a).unwrap(),
        serde_json::to_vec(&b).unwrap()
    );
    assert!(a.receivers["rx"].clamp_peak_a > 0.0);
    // The submodel's table stays off the model's own.
    assert!(submodel.gnd_clamp.is_none());
    // One used for driving only does not apply to a receiver, which leaves
    // the result unchanged; and Non-Driving does apply.
    let driving = Model {
        submodels: vec![dynamic_clamp(
            "gnd",
            SubmodelMode::Driving,
            TableKind::GndClamp,
            ohmic_clamp(TableKind::GndClamp),
            None,
        )],
        ..bare(3.3)
    };
    let open = net
        .simulate_with(None, &[receiver("rx", &bare(3.3), None)])
        .unwrap();
    let c = net
        .simulate_with(None, &[receiver("rx", &driving, None)])
        .unwrap();
    assert_eq!(
        serde_json::to_vec(&open).unwrap(),
        serde_json::to_vec(&c).unwrap()
    );
    let non_driving = Model {
        submodels: vec![dynamic_clamp(
            "gnd",
            SubmodelMode::NonDriving,
            TableKind::GndClamp,
            ohmic_clamp(TableKind::GndClamp),
            None,
        )],
        ..bare(3.3)
    };
    let d = net
        .simulate_with(None, &[receiver("rx", &non_driving, None)])
        .unwrap();
    assert_eq!(
        serde_json::to_vec(&a).unwrap(),
        serde_json::to_vec(&d).unwrap()
    );
}

/// A submodel of `kind` with no tables, for the refusals.
fn bare_submodel(kind: SubmodelType) -> Submodel {
    Submodel {
        name: "S".into(),
        kind,
        v_trigger_r: None,
        v_trigger_f: None,
        gnd_clamp: None,
        power_clamp: None,
        gnd_pulse: None,
        power_pulse: None,
    }
}

#[test]
fn a_triggered_clamp_follows_its_pulse_table_in_closed_form() {
    // A receiver with no die capacitance on a resistive load solves a DC
    // equation at each sample: the Thevenin source the line brings, `volts`
    // behind 50 ohms, against the submodel's 20 ohm clamp, which conducts
    // beyond its knee `k` as `(v − k)/20`. That gives `v = (volts + 2.5·k)/3.5`.
    // Before a trigger the knee is the clamp's reference; the die voltage
    // crossing the trigger starts the pulse, which reaches its offset
    // within a step, holds it to 10 ns and returns by 11 ns, and the clamp
    // moves by the offset. The crossing is interpolated between the
    // midpoints of the samples either side of it, at the fraction `f` of a
    // step, and sample 10, which holds it, is already `(1 − f)` ns into
    // the pulse's 1 ns rise. Sample 20 finds the pulse `(11 − f)` ns old, `f` of the way
    // back, and the knee moved by `f` times the offset. The solver finds a
    // linear segment's root to rounding; 1e-9 V covers it.
    let tolerance = 1e-9;
    for (kind, volts, trigger, offset, knee) in [
        // The power clamp is measured down from 3.3 V and a negative pulse
        // offset moves it down: it conducts above 2.3 V while the pulse holds.
        (TableKind::PowerClamp, 5.0, 2.0, -1.0, 3.3),
        // The ground clamp conducts below 1 V while its pulse holds.
        (TableKind::GndClamp, -5.0, -0.5, 1.0, 0.0),
    ] {
        let net = driven_line(volts);
        let model = Model {
            submodels: vec![dynamic_clamp(
                "clamp",
                SubmodelMode::All,
                kind,
                ohmic_clamp(kind),
                Some((trigger, pulse(offset))),
            )],
            ..bare(3.3)
        };
        let wave = net
            .simulate_with(None, &[receiver("rx", &model, None)])
            .unwrap();
        let rx = &wave.volts["rx"];
        // Before the wave arrives the line draws the node to zero, which the
        // scan reaches by extrapolation for the power clamp.
        assert!(rx[..10].iter().all(|v| v.abs() < tolerance), "{kind:?}");
        let level = |knee: f64| (volts + 2.5 * knee) / 3.5;
        let unshifted = level(knee);
        let held = level(knee + offset);
        let fraction = trigger / unshifted;
        let started = level(knee + offset * (1.0 - fraction));
        let returned = level(knee + offset * fraction);
        for (sample, expected) in [
            (10, started),
            (11, held),
            (15, held),
            (19, held),
            (20, returned),
            (21, unshifted),
            (29, unshifted),
        ] {
            let error = (rx[sample] - expected).abs();
            assert!(
                error <= tolerance,
                "{kind:?} sample {sample}: {} against {expected}",
                rx[sample]
            );
        }
        // `volts` behind 50 ohms less the die voltage is the clamp current,
        // and it peaks while the pulse holds.
        let peak = ((volts - held) / 50.0).abs();
        let error = (wave.receivers["rx"].clamp_peak_a - peak).abs();
        assert!(
            error <= tolerance,
            "{kind:?}: {}",
            wave.receivers["rx"].clamp_peak_a
        );
        // The same run gives the same bytes.
        let again = net
            .simulate_with(None, &[receiver("rx", &model, None)])
            .unwrap();
        assert_eq!(
            serde_json::to_vec(&wave).unwrap(),
            serde_json::to_vec(&again).unwrap()
        );
    }
}

#[test]
fn a_trigger_moves_its_clamp_in_the_sample_that_reaches_it_on_every_path() {
    // The case above through a series package, where the die is solved
    // apart from its pin, and through an uncoupled 50 ohm pair, where the
    // two receivers are solved together. The die sees `volts` behind
    // `50 + r` ohms, and sample 10 is already `(1 − f)` ns into the rise.
    let (volts, trigger, offset, knee) = (5.0, 2.0, -1.0, 3.3);
    let model = Model {
        submodels: vec![dynamic_clamp(
            "clamp",
            SubmodelMode::All,
            TableKind::PowerClamp,
            ohmic_clamp(TableKind::PowerClamp),
            Some((trigger, pulse(offset))),
        )],
        ..bare(3.3)
    };
    // The die voltage and the pin voltage with the knee at `knee`.
    let level = |r: f64, knee: f64| {
        let ratio = (50.0 + r) / 20.0;
        let die = (volts + ratio * knee) / (1.0 + ratio);
        (die, volts - 50.0 * (die - knee) / 20.0)
    };
    let expected = |r: f64| {
        let fraction = trigger / level(r, knee).0;
        level(r, knee + offset * (1.0 - fraction)).1
    };
    let package = Package {
        r_ohm: 30.0,
        ..Package::default()
    };
    let net = driven_line(volts);
    let wave = net
        .simulate_with(None, &[receiver("rx", &model, Some(package))])
        .unwrap();
    check(&wave, "rx", 10, expected(30.0), 1e-9);
    check(&wave, "rx", 11, level(30.0, knee + offset).1, 1e-9);

    let pair = driven_pair(volts, None);
    let both = [receiver("rx", &model, None), receiver("rxn", &model, None)];
    for receivers in [&both[..1], &both[..]] {
        let wave = pair.simulate_with(None, receivers).unwrap();
        for r in receivers {
            check(&wave, r.node, 10, expected(0.0), 1e-9);
            check(&wave, r.node, 11, level(0.0, knee + offset).1, 1e-9);
        }
    }
}

#[test]
fn an_add_submodel_row_without_its_submodel_is_refused_not_dropped() {
    let text = "[IBIS Ver] 7.2\n[Model] M\nModel_type I/O\nC_comp 1p NA NA\n\
                [Voltage Range] 3.3 NA NA\n[GND Clamp]\n-3.3 0 NA NA\n0 0 NA NA\n\
                [Add Submodel]\nMissing All\n[End]\n";
    let file = parse(text.as_bytes()).unwrap();
    let model = file.models[0].model(&file.submodels);
    let result = driven_line(1.0).simulate_with(None, &[receiver("rx", &model, None)]);
    match result {
        Err(Error::UnresolvedSubmodel { name, driving }) => {
            assert_eq!((name.as_str(), driving), ("Missing", false));
        }
        other => panic!("expected an unresolved submodel, got {other:?}"),
    }
}

#[test]
fn a_dynamic_clamp_with_no_tables_is_refused_by_name() {
    let text = b"[IBIS Ver] 7.2\n[Model] M\nModel_type Input\nC_comp 1p NA NA\n\
        [Voltage Range] 3.3 NA NA\n[Add Submodel]\nEmpty All\n\
        [Submodel] Empty\nSubmodel_type Dynamic_clamp\n[End]\n";
    let file = parse(text).unwrap();
    assert!(file
        .violations
        .iter()
        .any(|v| v.owner == Some("Empty") && v.item == "[GND Clamp]"));
    let model = file.models[0].model(&file.submodels);
    let result = driven_line(1.0).simulate_with(None, &[receiver("rx", &model, None)]);
    assert_eq!(
        refusal(result),
        ("Empty".into(), SubmodelType::DynamicClamp, false)
    );
}

#[test]
fn the_first_clamp_crossing_starts_from_the_dc_operating_point_at_zero() {
    // At the driven end a 10 V source and a matched 100 ohm line present
    // 5 V behind 50 ohms. The trigger is between DC and the first 0.5 ns
    // midpoint. At that midpoint the pulse is on its -1 V plateau.
    let mut net = single_line(100.0, node("rx"));
    net.step_s = 1e-9;
    net.samples = 1;
    net.lines[0].z_ohm = Some(100.0);
    net.nodes[1].r_ohm = Some(100.0);
    net.nodes[0].source.as_mut().unwrap().volts = 10.0;
    let points = pulse_points(&[(0.0, 0.0), (0.1e-9, -1.0), (0.55e-9, -1.0), (0.65e-9, 0.0)]);
    let model = Model {
        submodels: vec![pulsed_power_clamp("early", 3.3, 0.5, points)],
        ..bare(3.3)
    };
    let wave = net
        .simulate_with(None, &[receiver("tx", &model, None)])
        .unwrap();
    let current = (5.0 - 2.3) / (50.0 + 20.0);
    check(&wave, "tx", 0, 5.0 - 50.0 * current, 1e-9);
    assert!((wave.receivers["tx"].clamp_peak_a - current).abs() < 1e-12);
}

/// A pulse that reaches its full offset in 0.1 ns and holds for the run.
fn fast_pulse(offset: f64) -> Vec<WaveformPoint> {
    pulse_points(&[(0.0, 0.0), (0.1e-9, offset), (30e-9, offset), (31e-9, 0.0)])
}

/// A 20 ohm power clamp whose knee is given in die volts. Table voltages
/// measure down from the model's 3.3 V power reference.
fn pulsed_power_clamp(
    name: &str,
    knee: f64,
    trigger: f64,
    points: Vec<WaveformPoint>,
) -> AddedSubmodel {
    let edge = 3.3 - knee;
    dynamic_clamp(
        name,
        SubmodelMode::All,
        TableKind::PowerClamp,
        table(&[(edge - 4.0, 0.2), (edge, 0.0)]),
        Some((trigger, points)),
    )
}

#[test]
fn an_earlier_clamp_can_prevent_a_later_trigger_on_the_same_die() {
    let net = driven_line(5.0);
    let early = pulsed_power_clamp("early", 3.3, 0.5, fast_pulse(-2.0));
    let late = pulsed_power_clamp("late", 4.0, 3.1, fast_pulse(-3.0));
    let run = |submodels| {
        let model = Model {
            submodels,
            c_comp: Some(Corners::uniform(5e-12)),
            ..bare(3.3)
        };
        net.simulate_with(None, &[receiver("rx", &model, None)])
            .unwrap()
    };
    let reference = run(vec![early.clone()]);
    // Even unloaded, in the 0.1 ns pulse ramp the 50 ohm/5 pF circuit
    // can only rise from 0.5 V to 1.99 V. Its shifted equilibrium is
    // 2.36 V, so the second threshold is unreachable.
    assert!(reference.volts["rx"].iter().all(|v| *v < 3.1));
    for submodels in [vec![early.clone(), late.clone()], vec![late, early]] {
        let wave = run(submodels);
        for (i, &v) in reference.volts["rx"].iter().enumerate() {
            check(&wave, "rx", i, v, 1e-9);
        }
        assert!(
            (wave.receivers["rx"].clamp_peak_a - reference.receivers["rx"].clamp_peak_a).abs()
                < 1e-12
        );
    }
}

#[test]
fn an_earlier_clamp_can_prevent_a_later_trigger_on_a_coupled_die() {
    let mut net = driven_pair(5.0, Some(1.0));
    net.samples = 11;
    let unloaded = Model {
        c_comp: Some(Corners::uniform(5e-12)),
        ..bare(3.3)
    };
    let early = Model {
        submodels: vec![pulsed_power_clamp("early", 3.3, 0.5, fast_pulse(-2.0))],
        ..unloaded.clone()
    };
    let late = Model {
        submodels: vec![pulsed_power_clamp("late", 4.0, 3.1, fast_pulse(-3.0))],
        ..unloaded.clone()
    };
    // The 1 ohm bridge lets the early clamp pull the other die below its
    // threshold. Reverse the dies to exercise both traversal orders.
    for (a, b) in [("rx", "rxn"), ("rxn", "rx")] {
        let run = |other| {
            net.simulate_with(None, &[receiver(a, &early, None), receiver(b, other, None)])
                .unwrap()
        };
        let reference = run(&unloaded);
        assert!(reference.volts[b][10] < 3.1);
        let wave = run(&late);
        for name in [a, b] {
            check(&wave, name, 10, reference.volts[name][10], 1e-9);
        }
        assert!(wave.receivers[b].clamp_peak_a < 1e-12);
    }
}

#[test]
fn simultaneous_crossings_start_both_clamps_on_a_coupled_pair() {
    let mut net = driven_pair(5.0, Some(1.4));
    net.samples = 11;
    let model = Model {
        submodels: vec![pulsed_power_clamp("clamp", 3.3, 3.1, fast_pulse(-2.0))],
        ..bare(3.3)
    };
    let wave = net
        .simulate_with(
            None,
            &[receiver("rx", &model, None), receiver("rxn", &model, None)],
        )
        .unwrap();
    // The dies have identical drives and loads, so the bridge carries no
    // current. They reach the trigger together, even though either pulse
    // alone would pull both dies below the trigger.
    let current = (5.0 - 1.3) / (50.0 + 20.0);
    for name in ["rx", "rxn"] {
        check(&wave, name, 10, 5.0 - 50.0 * current, 1e-9);
        assert!((wave.receivers[name].clamp_peak_a - current).abs() < 1e-12);
    }
}

#[test]
fn a_later_crossing_is_timed_from_the_first_event() {
    let mut net = driven_line(5.0);
    net.samples = 11;
    let early = pulsed_power_clamp("early", 3.3, 0.5, fast_pulse(-1.0));
    let late = pulsed_power_clamp("late", 4.0, 2.5, pulse(-6.0));
    let model = Model {
        submodels: vec![late, early],
        ..bare(3.3)
    };
    let wave = net
        .simulate_with(None, &[receiver("rx", &model, None)])
        .unwrap();
    // The first crossing splits the 1 ns segment at 0.5 V. It shifts
    // the conducting knee from 3.3 to 2.3 V. Interpolate the later 2.5 V
    // crossing on the remainder to find the age of its linear ramp.
    let first = 0.5 / ((5.0 + 2.5 * 3.3) / 3.5);
    let shifted = (5.0 + 2.5 * 2.3) / 3.5;
    let second = first + (1.0 - first) * (2.5 - 0.5) / (shifted - 0.5);
    let knee = 4.0 - 6.0 * (1.0 - second);
    let v = (5.0 / 50.0 + 2.3 / 20.0 + knee / 20.0) / (1.0 / 50.0 + 2.0 / 20.0);
    check(&wave, "rx", 10, v, 1e-9);
    assert!((wave.receivers["rx"].clamp_peak_a - (5.0 - v) / 50.0).abs() < 1e-12);
}

#[test]
fn submodels_the_link_cannot_simulate_are_refused_by_name() {
    let refused = |driving: bool| ("S".to_owned(), driving);
    let net = driven_line(3.3);
    let open = net
        .simulate_with(None, &[receiver("rx", &bare(3.3), None)])
        .unwrap();
    let open = serde_json::to_vec(&open).unwrap();
    for kind in [SubmodelType::BusHold, SubmodelType::FallBack] {
        for mode in [SubmodelMode::NonDriving, SubmodelMode::All] {
            let model = Model {
                submodels: vec![AddedSubmodel {
                    mode,
                    submodel: bare_submodel(kind),
                }],
                ..bare(3.3)
            };
            let (name, refused_kind, driving) =
                refusal(net.simulate_with(None, &[receiver("rx", &model, None)]));
            assert_eq!(
                (name.as_str(), refused_kind, driving),
                (refused(false).0.as_str(), kind, false),
                "{mode:?}"
            );
        }
        // One used for driving only does not apply to a receiver.
        let model = Model {
            submodels: vec![AddedSubmodel {
                mode: SubmodelMode::Driving,
                submodel: bare_submodel(kind),
            }],
            ..bare(3.3)
        };
        let same = net
            .simulate_with(None, &[receiver("rx", &model, None)])
            .unwrap();
        assert_eq!(open, serde_json::to_vec(&same).unwrap(), "{kind:?}");
    }
    // A dynamic clamp on a buffer that is driving is not simulated either.
    let file = parse(include_bytes!("fixtures/linear.ibs")).unwrap();
    let linear = file.models[0].model(&file.submodels);
    let rising = derive_with_ramp(&linear, Corner::Typ, Edge::Rising).unwrap();
    let net = single_line(50.0, node("rx"));
    let drive = |model: &Model| {
        net.drive(Driver {
            node: "tx",
            model,
            coefficients: &rising,
            start_s: 1e-9,
            package: None,
        })
    };
    for mode in [SubmodelMode::Driving, SubmodelMode::All] {
        let model = Model {
            submodels: vec![dynamic_clamp(
                "S",
                mode,
                TableKind::PowerClamp,
                ohmic_clamp(TableKind::PowerClamp),
                Some((2.0, pulse(-1.0))),
            )],
            ..linear.clone()
        };
        assert_eq!(
            refusal(drive(&model)),
            (refused(true).0, SubmodelType::DynamicClamp, true),
            "{mode:?}"
        );
    }
    // One used for the non-driving state only does not apply while driving.
    let model = Model {
        submodels: vec![dynamic_clamp(
            "S",
            SubmodelMode::NonDriving,
            TableKind::PowerClamp,
            ohmic_clamp(TableKind::PowerClamp),
            Some((2.0, pulse(-1.0))),
        )],
        ..linear.clone()
    };
    let plain = serde_json::to_vec(&drive(&linear).unwrap()).unwrap();
    assert_eq!(plain, serde_json::to_vec(&drive(&model).unwrap()).unwrap());
    // The error names the submodel.
    let error = Error::Submodel {
        name: "Bus_hold_1".into(),
        kind: SubmodelType::BusHold,
        driving: false,
    };
    assert_eq!(
        error.to_string(),
        "the submodel Bus_hold_1 (BusHold) applies to this non-driving buffer and is not simulated"
    );
}

#[test]
fn a_parsed_dynamic_clamp_runs_and_its_neighbours_are_refused() {
    // submodel.ibs gives its model a dynamic clamp used in every state, a
    // bus hold for the non-driving state and a fall back for driving.
    let file = parse(include_bytes!("fixtures/submodel.ibs")).unwrap();
    let model = file.models[0].model(&file.submodels);
    let rising = derive_with_ramp(&model, Corner::Typ, Edge::Rising).unwrap();
    let net = driven_line(5.0);
    fn receiver_of<'a>(model: &'a Model, vinl: Option<f64>, vinh: Option<f64>) -> Receiver<'a> {
        Receiver {
            vinl,
            vinh,
            ..receiver("rx", model, None)
        }
    }
    let (vinl, vinh) = (file.models[0].vinl, file.models[0].vinh);
    // Neither state can be simulated while the bus hold and the fall back
    // apply; each refusal names the first submodel that applies.
    assert_eq!(
        refusal(net.simulate_with(None, &[receiver_of(&model, vinl, vinh)])),
        ("Bus_hold_1".to_owned(), SubmodelType::BusHold, false)
    );
    assert_eq!(
        refusal(net.drive(Driver {
            node: "tx",
            model: &model,
            coefficients: &rising,
            start_s: 1e-9,
            package: None,
        })),
        ("Dyn_clamp".to_owned(), SubmodelType::DynamicClamp, true)
    );
    // The dynamic clamp alone, read from the file and placed on a receiver
    // with no clamps of its own: the 2.5 V wave doubles at the open end at
    // sample 10, through the 3.6 V trigger, which starts the power pulse.
    // The fixture's pulse ramps to its −0.9 V offset over the second
    // nanosecond, holds it to 10 ns and returns by 11 ns, so the clamp
    // table stands 0.9 V lower from sample 12 to sample 19 than in the run
    // with the pulse tables removed, which is the static clamp. At sample
    // 21 the pulse has released and both give the same voltage again; that
    // release lets the die voltage rise through the trigger once more, and
    // §6.2 starts the pulse again: a step held across the trigger retriggers
    // its own clamp, which a transient overshoot does not.
    let clamp = model.submodels[0].clone();
    let pulsed_model = Model {
        submodels: vec![clamp.clone()],
        ..bare(3.3)
    };
    let static_model = Model {
        submodels: vec![AddedSubmodel {
            submodel: Submodel {
                gnd_pulse: None,
                power_pulse: None,
                ..clamp.submodel
            },
            ..clamp
        }],
        ..bare(3.3)
    };
    let pulsed = net
        .simulate_with(None, &[receiver("rx", &pulsed_model, None)])
        .unwrap();
    let flat = net
        .simulate_with(None, &[receiver("rx", &static_model, None)])
        .unwrap();
    let (a, b) = (&pulsed.volts["rx"], &flat.volts["rx"]);
    assert!(a[..=10].iter().zip(&b[..=10]).all(|(x, y)| x == y));
    assert!(a[10] > 3.6, "the trigger is crossed: {}", a[10]);
    assert!((b[10] - 3.927).abs() < 1e-3, "{}", b[10]);
    for k in [12, 15, 19] {
        assert!(
            (a[k] - 3.05).abs() < 1e-2 && a[k] < b[k] - 0.8,
            "{k}: {} {}",
            a[k],
            b[k]
        );
    }
    // The ramp down (sample 11) and the return (sample 20) are between.
    assert!(a[11] < b[11] && a[11] > a[12], "{}", a[11]);
    assert!(a[20] > a[19] && a[20] < b[20], "{}", a[20]);
    assert_eq!(a[21], b[21]);
    assert!((a[23] - a[15]).abs() < 1e-9, "{} {}", a[23], a[15]);
    assert!(pulsed.receivers["rx"].clamp_peak_a > flat.receivers["rx"].clamp_peak_a);
    // The static form reports the same whether or not the file stated a trigger.
    let bare_trigger = Model {
        submodels: vec![AddedSubmodel {
            submodel: Submodel {
                v_trigger_f: None,
                v_trigger_r: None,
                ..static_model.submodels[0].submodel.clone()
            },
            ..static_model.submodels[0].clone()
        }],
        ..bare(3.3)
    };
    let same = net
        .simulate_with(None, &[receiver("rx", &bare_trigger, None)])
        .unwrap();
    assert_eq!(
        serde_json::to_vec(&flat).unwrap(),
        serde_json::to_vec(&same).unwrap()
    );
}

// The coupled pair of the analytic cases: the modes differ in impedance and
// delay, and neither end is matched to either.
const Z_EVEN: f64 = 75.0;
const Z_ODD: f64 = 30.0;
const EVEN_STEPS: usize = 15;
const ODD_STEPS: usize = 10;
const PAIR_RS: f64 = 50.0;
const PAIR_RG: f64 = 100.0;

fn coupled(volts: [f64; 2], r_cross_ohm: Option<f64>) -> Netlist {
    let driven = |name: &str, volts| Node {
        source: Some(Source {
            volts,
            r_ohm: PAIR_RS,
            start: 0,
            stop: None,
        }),
        ..node(name)
    };
    let loaded = |name: &str| Node {
        r_ohm: Some(PAIR_RG),
        ..node(name)
    };
    Netlist {
        step_s: 1e-10,
        samples: 120,
        nodes: vec![
            driven("txp", volts[0]),
            driven("txn", volts[1]),
            loaded("rxp"),
            loaded("rxn"),
        ],
        lines: vec![],
        pair: Some(Pair {
            from: ["txp".into(), "txn".into()],
            to: ["rxp".into(), "rxn".into()],
            z_even_ohm: Z_EVEN,
            z_odd_ohm: Z_ODD,
            delay_even_s: EVEN_STEPS as f64 * 1e-10,
            delay_odd_s: ODD_STEPS as f64 * 1e-10,
            r_cross_ohm,
        }),
    }
}

/// The bounce diagram of one mode under a step of `volts`: the near and far
/// voltages at sample `k`.
fn bounce(volts: f64, z: f64, delay: usize, load: f64, k: usize) -> (f64, f64) {
    let launched = volts * z / (z + PAIR_RS);
    let gamma_l = (load - z) / (load + z);
    let gamma_s = (PAIR_RS - z) / (PAIR_RS + z);
    let (mut near, mut far) = (launched, 0.0);
    let mut wave = launched;
    let mut arrival = delay;
    while arrival <= k {
        far += wave * (1.0 + gamma_l);
        if arrival + delay <= k {
            near += wave * gamma_l * (1.0 + gamma_s);
        }
        wave *= gamma_l * gamma_s;
        arrival += 2 * delay;
    }
    (near, far)
}

/// Every sample of all four conductor ends against the two bounce diagrams.
fn check_modes(volts: [f64; 2], r_cross: Option<f64>) -> Waveform {
    let w = coupled(volts, r_cross).simulate().unwrap();
    let odd_load = r_cross.map_or(PAIR_RG, |rx| 1.0 / (1.0 / PAIR_RG + 2.0 / rx));
    for k in 0..120 {
        let even = bounce((volts[0] + volts[1]) / 2.0, Z_EVEN, EVEN_STEPS, PAIR_RG, k);
        let odd = bounce((volts[0] - volts[1]) / 2.0, Z_ODD, ODD_STEPS, odd_load, k);
        check(&w, "txp", k, even.0 + odd.0, 1e-12);
        check(&w, "txn", k, even.0 - odd.0, 1e-12);
        check(&w, "rxp", k, even.1 + odd.1, 1e-12);
        check(&w, "rxn", k, even.1 - odd.1, 1e-12);
    }
    w
}

fn first_arrival(trace: &[f64]) -> Option<usize> {
    trace.iter().position(|v| v.abs() > 1e-12)
}

#[test]
fn coupled_modes_reflect_and_arrive_separately() {
    for r_cross in [None, Some(120.0), Some(40.0)] {
        // Balanced excitation is all odd mode.
        let w = check_modes([1.0, -1.0], r_cross);
        assert_eq!(first_arrival(&w.volts["rxp"]), Some(ODD_STEPS));
        for (p, n) in w.volts["rxp"].iter().zip(&w.volts["rxn"]) {
            assert!((p + n).abs() < 1e-12);
        }
        // Equal polarity is all even mode.
        let w = check_modes([1.0, 1.0], r_cross);
        assert_eq!(first_arrival(&w.volts["rxp"]), Some(EVEN_STEPS));
        assert_eq!(w.volts["rxp"], w.volts["rxn"]);
        // One driven conductor excites both, and both arrivals show.
        let w = check_modes([1.0, 0.0], r_cross);
        for name in ["rxp", "rxn"] {
            let trace = &w.volts[name];
            assert_eq!(first_arrival(trace), Some(ODD_STEPS));
            assert!((trace[EVEN_STEPS] - trace[EVEN_STEPS - 1]).abs() > 0.1);
        }
    }
}

#[test]
fn cross_resistor_loads_only_the_odd_mode() {
    let run = |volts, rx| coupled(volts, rx).simulate().unwrap().volts;
    let (a, b) = (run([1.0, -1.0], Some(120.0)), run([1.0, -1.0], Some(40.0)));
    assert!((a["rxp"][ODD_STEPS] - b["rxp"][ODD_STEPS]).abs() > 0.1);
    let open = run([1.0, 1.0], None);
    for rx in [120.0, 40.0, 1e-9] {
        for (name, trace) in run([1.0, 1.0], Some(rx)) {
            for (v, expected) in trace.iter().zip(&open[&name]) {
                assert!((v - expected).abs() < 1e-12, "{name} with {rx} ohms");
            }
        }
    }
}

#[test]
fn coupled_ends_with_a_short_or_ideal_source_on_one_conductor() {
    // With equal modes the conductors are uncoupled 50 ohm lines. A short on
    // rxn leaves rxp loaded by the cross resistor alone, which matches it.
    let mut net = coupled([1.0, 0.0], Some(50.0));
    let pair = net.pair.as_mut().unwrap();
    (pair.z_even_ohm, pair.z_odd_ohm) = (50.0, 50.0);
    pair.delay_even_s = pair.delay_odd_s;
    for (live, shorted, volts) in [(2, 3, [1.0, 0.0]), (3, 2, [0.0, 1.0])] {
        net.nodes[live].r_ohm = None;
        net.nodes[shorted].r_ohm = Some(0.0);
        for (node, volts) in net.nodes.iter_mut().zip(volts) {
            node.source.as_mut().unwrap().volts = volts;
        }
        let w = net.simulate().unwrap();
        let (live, shorted) = (&net.nodes[live].name, &net.nodes[shorted].name);
        for k in 0..120 {
            check(&w, shorted, k, 0.0, 0.0);
            check(&w, live, k, if k < ODD_STEPS { 0.0 } else { 0.5 }, 1e-12);
        }
    }
    // Ideal sources hold both near conductors whatever the pair draws.
    let mut net = coupled([1.0, -1.0], Some(120.0));
    for node in &mut net.nodes[..2] {
        node.source.as_mut().unwrap().r_ohm = 0.0;
    }
    let w = net.simulate().unwrap();
    for k in 0..120 {
        check(&w, "txp", k, 1.0, 0.0);
        check(&w, "txn", k, -1.0, 0.0);
    }
    // The doubled odd-mode wave into 100 ∥ 60 = 37.5 ohms.
    check(&w, "rxp", ODD_STEPS, 2.0 * 37.5 / 67.5, 1e-12);
}

#[test]
fn coupled_pair_from_json_matches_rust() {
    let json = r#"{
        "step_s": 1e-10, "samples": 120,
        "nodes": [
            {"name":"txp", "source":{"volts":1, "r_ohm":50}},
            {"name":"txn", "source":{"volts":0, "r_ohm":50}},
            {"name":"rxp", "r_ohm":100},
            {"name":"rxn", "r_ohm":100}
        ],
        "lines": [],
        "pair": {"from":["txp","txn"], "to":["rxp","rxn"],
            "z_even_ohm":75, "z_odd_ohm":30,
            "delay_even_s":1.5e-9, "delay_odd_s":1e-9, "r_cross_ohm":120}
    }"#;
    let expected = coupled([1.0, 0.0], Some(120.0)).simulate().unwrap();
    assert_eq!(
        simulate_json(json).unwrap(),
        serde_json::to_vec(&expected).unwrap()
    );
    for (from, to) in [
        (r#""from":["txp","txn"]"#, r#""from":["txp"]"#),
        (r#""from":["txp","txn"]"#, r#""from":["txp","txn","rxp"]"#),
        (r#""z_odd_ohm":30,"#, ""),
        (r#""r_cross_ohm":120"#, r#""r_cross":120"#),
    ] {
        assert!(json.contains(from));
        assert!(matches!(
            simulate_json(&json.replace(from, to)),
            Err(Error::Json(_))
        ));
    }
}

#[test]
fn coupled_pair_rejects_invalid_parameters_and_topologies() {
    let rejected = |edit: &dyn Fn(&mut Netlist)| {
        let mut net = coupled([1.0, -1.0], Some(100.0));
        edit(&mut net);
        assert!(matches!(net.simulate(), Err(Error::Invalid(_))));
    };
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        rejected(&|net| net.pair.as_mut().unwrap().z_even_ohm = bad);
        rejected(&|net| net.pair.as_mut().unwrap().z_odd_ohm = bad);
        rejected(&|net| net.pair.as_mut().unwrap().r_cross_ohm = Some(bad));
    }
    for bad in [0.0, -1e-9, 0.99e-10, f64::NAN, f64::INFINITY] {
        rejected(&|net| net.pair.as_mut().unwrap().delay_even_s = bad);
        rejected(&|net| net.pair.as_mut().unwrap().delay_odd_s = bad);
    }
    // Repeated within an end and across them, and a name with no node.
    rejected(&|net| net.pair.as_mut().unwrap().from[1] = "txp".into());
    rejected(&|net| net.pair.as_mut().unwrap().to[0] = "txp".into());
    rejected(&|net| net.pair.as_mut().unwrap().to[1] = "gone".into());
    rejected(&|net| net.lines.push(line("txp", "rxp", 50.0, 1e-9)));
    rejected(&|net| net.nodes.push(node("extra")));
    rejected(&|net| {
        net.nodes.pop();
    });
    // Four nodes and no lines is not a link without a pair.
    rejected(&|net| net.pair = None);
}

#[test]
fn driving_a_buffer_alone_refuses_a_submodel_that_applies_to_it() {
    let file = parse(include_str!("fixtures/submodel.ibs").as_bytes()).unwrap();
    let mut model = file.models[0].model(&file.submodels);
    let coefficients = derive_with_ramp(&model, Corner::Typ, Edge::Rising).unwrap();
    let load = Load {
        r_ohm: 50.0,
        volts: 0.0,
        c_f: None,
    };
    let refused = drive(&model, &coefficients, load, 1e-10, 8);
    assert_eq!(refused, Err(BufferError::Submodel("Dyn_clamp".into())));
    model.submodels.clear();
    assert!(drive(&model, &coefficients, load, 1e-10, 8).is_ok());
}
