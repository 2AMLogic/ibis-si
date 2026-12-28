use ibis_si::link::{simulate_json, Error, Line, Netlist, Node, Source, Waveform, MAX_SAMPLES};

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
        z_ohm,
        delay_s,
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
        net.lines[0].delay_s = delay;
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
    net.lines[0].delay_s = 1e100; // Neither allocation nor indexing depends on an unbounded delay.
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
    reject(|n| n.lines[0].delay_s = n.step_s * 0.99);
    reject(|n| n.lines[0].delay_s = f64::INFINITY);
    reject(|n| n.lines[0].z_ohm = 0.0);
    reject(|n| n.lines[0].z_ohm = f64::NAN);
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
