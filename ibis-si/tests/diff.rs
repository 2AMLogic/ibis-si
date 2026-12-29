//! Complementary IBIS buffers on a coupled pair: the launch delay, the
//! receiver's differential report, agreement with single-ended runs and the
//! full-speed mask.
//!
//! The synthetic buffer is its own mirror image about half the supply: equal
//! linear output tables, a mirrored pair of clamps and, against a fixture to
//! half the supply, a falling waveform that is the supply less the rising
//! one. So complementary legs keep a constant common mode unless skewed.

use ibis_si::buffer::{derive, Coefficients};
use ibis_si::check::Edge;
use ibis_si::eye::{mask, WaveformRequest};
use ibis_si::link::{
    DiffDriver, DiffReceiver, DiffStimulus, DiffWaveform, Driver, Error, Line, Netlist, Node,
    Package, Pair, PatternDriver, Receiver, Source, MAX_CROSSINGS,
};
use ibis_si::model::{Corner, Corners, Fixture, IvPoint, Model, Waveform, WaveformPoint};
use ibis_si::parse::{parse, DiffPin};

const VCC: f64 = 3.3;
const R_OUT: f64 = 40.0;
const R_FIXTURE: f64 = 50.0;
const CORNERS: [Corner; 3] = [Corner::Typ, Corner::Min, Corner::Max];

/// A buffer whose edges take `edge_s`, sampled two hundred times.
fn model(edge_s: f64) -> Model {
    let table = |voltages: &[f64], f: fn(f64) -> f64| {
        voltages
            .iter()
            .map(|&voltage| IvPoint {
                voltage,
                current: Corners::uniform(f(voltage)),
            })
            .collect()
    };
    let outputs = [-VCC, 0.0, 2.0 * VCC];
    let clamps = [-VCC, 0.0, VCC];
    let low = 0.5 * VCC * R_OUT / (R_OUT + R_FIXTURE);
    let waveform = |from: f64, to: f64| Waveform {
        fixture: Fixture {
            r_fixture: R_FIXTURE,
            v_fixture: 0.5 * VCC,
            ..Fixture::default()
        },
        points: (0..=240)
            .map(|i| {
                let time = f64::from(i) / 200.0 * edge_s;
                let x = ((f64::from(i) - 20.0) / 200.0).clamp(0.0, 1.0);
                let smooth = x * x * x * (10.0 - 15.0 * x + 6.0 * x * x);
                WaveformPoint {
                    time,
                    voltage: Corners::uniform(from + (to - from) * smooth),
                }
            })
            .collect(),
    };
    Model {
        voltage_range: Some(Corners::uniform(VCC)),
        power_clamp_reference: Some(Corners::uniform(VCC)),
        c_comp: Some(Corners::uniform(2e-12)),
        pullup: Some(table(&outputs, |v| -v / R_OUT)),
        pulldown: Some(table(&outputs, |v| v / R_OUT)),
        gnd_clamp: Some(table(&clamps, |v| v.min(0.0) / 20.0)),
        power_clamp: Some(table(&clamps, |v| (-v).max(0.0) / 20.0)),
        rising: vec![waveform(low, VCC - low)],
        falling: vec![waveform(VCC - low, low)],
        ..Model::default()
    }
}

fn edges(model: &Model, corner: Corner) -> [Coefficients; 2] {
    [Edge::Rising, Edge::Falling].map(|edge| derive(model, corner, edge).unwrap())
}

const FILE: &str = "\
[IBIS Ver] 5.0
[File Name] pair.ibs
[File Rev] 1
[Component] pair
[Manufacturer] synthetic
[Package]
R_pkg 0.2 NA NA
L_pkg 2nH NA NA
C_pkg 1pF NA NA
[Pin] signal_name model_name R_pin L_pin C_pin
1 DP io 1.5 3nH 0.5pF
2 DN io NA NA NA
[Diff Pin] inv_pin vdiff tdelay_typ tdelay_min tdelay_max
1 2 NA 1ns -0.5ns 2ns
[End]
";

/// The component's pair and its two packages, parsed.
fn parsed() -> (DiffPin<'static>, [Package; 2]) {
    let file = parse(FILE.as_bytes()).unwrap();
    let component = &file.components[0];
    let pair = component.diff_pins[0];
    let packages = file
        .diff_pin_packages(component, &pair, Corner::Typ)
        .unwrap();
    (pair, packages.map(|package| package.values))
}

fn delayed(delay: f64) -> DiffPin<'static> {
    DiffPin {
        tdelay_typ: delay,
        tdelay_min: delay,
        tdelay_max: delay,
        ..parsed().0
    }
}

fn node(name: &str) -> Node {
    Node {
        name: name.into(),
        ..Node::default()
    }
}

/// `txp`, `txn`, `rxp`, `rxn` with a coupled segment.
fn net(step_s: f64, samples: usize, [z_even, z_odd]: [f64; 2], cross: Option<f64>) -> Netlist {
    Netlist {
        step_s,
        samples,
        nodes: ["txp", "txn", "rxp", "rxn"].map(node).into(),
        lines: vec![],
        pair: Some(Pair {
            from: ["txp".into(), "txn".into()],
            to: ["rxp".into(), "rxn".into()],
            z_even_ohm: z_even,
            z_odd_ohm: z_odd,
            delay_even_s: 1.2e-9,
            delay_odd_s: 1e-9,
            r_cross_ohm: cross,
        }),
    }
}

fn receiver<'a>(node: &'a str, model: &'a Model, package: Package) -> Receiver<'a> {
    Receiver {
        node,
        model,
        corner: Corner::Typ,
        package: Some(package),
        vinl: Some(0.8),
        vinh: Some(2.0),
    }
}

/// Drive `net` and receive it with the parsed pair's packages.
fn run(
    net: &Netlist,
    model: &Model,
    diff_pin: DiffPin<'_>,
    corner: Corner,
    stimulus: DiffStimulus<'_>,
) -> DiffWaveform {
    let (rx_pair, packages) = parsed();
    let [rising, falling] = edges(model, corner);
    net.drive_pair(
        DiffDriver {
            diff_pin,
            model,
            rising: &rising,
            falling: &falling,
            packages: packages.map(Some),
            stimulus,
        },
        DiffReceiver {
            diff_pin: rx_pair,
            pins: [
                receiver("rxp", model, packages[0]),
                receiver("rxn", model, packages[1]),
            ],
        },
    )
    .unwrap()
}

fn close(a: &[f64], b: &[f64], tolerance: f64) {
    assert_eq!(a.len(), b.len());
    for (k, (a, b)) in a.iter().zip(b).enumerate() {
        assert!((a - b).abs() <= tolerance, "sample {k}: {a} and {b}");
    }
}

/// `trace` launched `late` samples later.
fn shifted(trace: &[f64], late: usize) -> Vec<f64> {
    (0..trace.len())
        .map(|k| trace[k.saturating_sub(late)])
        .collect()
}

#[test]
fn a_parsed_pair_carries_the_delay_and_threshold_of_each_column() {
    let (pair, packages) = parsed();
    assert_eq!(pair.vdiff, 0.2);
    assert_eq!(
        CORNERS.map(|c| pair.tdelay(c)),
        [1e-9, -0.5e-9, 2e-9],
        "typ, min, max"
    );
    // The first pin overrides the package, the second takes its defaults.
    assert_eq!((packages[0].r_ohm, packages[1].r_ohm), (1.5, 0.2));
}

/// Two uncoupled lines, so that each leg's waveform is its own: a skew of a
/// whole number of steps shifts the late leg by exactly that and leaves the
/// other where the zero-skew run has it.
#[test]
fn corner_delays_move_the_late_leg_and_only_it() {
    let model = model(1e-9);
    let step = 0.05e-9;
    let mut net = net(step, 400, [50.0, 50.0], None);
    net.pair.as_mut().unwrap().delay_even_s = 1e-9;
    let bits = [false, true, true, false, true, false];
    let (pair, _) = parsed();
    // A four-column pair: no minimum, and the typical value as maximum.
    let four = FILE.replace(" tdelay_min tdelay_max", "");
    let four = four.replace("1ns -0.5ns 2ns", "-1ns");
    let four = parse(four.as_bytes()).unwrap().components[0].diff_pins[0].tdelay_max;
    assert_eq!(four, -1e-9);
    for stimulus in [
        DiffStimulus::Edge {
            edge: Edge::Rising,
            start_s: 0.5e-9,
        },
        DiffStimulus::Edge {
            edge: Edge::Falling,
            start_s: 0.5e-9,
        },
        DiffStimulus::Pattern {
            bits: &bits,
            ui_s: 2e-9,
        },
    ] {
        let base = run(&net, &model, delayed(0.0), Corner::Typ, stimulus).waveform;
        for diff_pin in [pair, delayed(-1e-9)] {
            for corner in CORNERS {
                let delay = diff_pin.tdelay(corner);
                let steps = (delay.abs() / step).round() as usize;
                let late = if delay >= 0.0 { [steps, 0] } else { [0, steps] };
                let wave = run(&net, &model, diff_pin, corner, stimulus).waveform;
                for (nodes, late) in [(["txp", "rxp"], late[0]), (["txn", "rxn"], late[1])] {
                    for name in nodes {
                        close(&wave.volts[name], &shifted(&base.volts[name], late), 1e-9);
                        let die = wave.die_trace(name).unwrap();
                        close(die, &shifted(base.die_trace(name).unwrap(), late), 1e-9);
                    }
                }
            }
        }
    }
}

/// With equal mode impedances and delays the pair is two lines, so each leg
/// must be the single-ended run with the same buffers, which solves each
/// node alone.
#[test]
fn an_uncoupled_pair_is_two_single_ended_links() {
    let model = model(1e-9);
    let (_, packages) = parsed();
    let [rising, falling] = edges(&model, Corner::Typ);
    let bits = [false, true, false, false, true, true, false];
    let complement = bits.map(|b| !b);
    let (step, samples, ui_s) = (0.05e-9, 400, 2e-9);
    let mut pair = net(step, samples, [55.0, 55.0], None);
    pair.pair.as_mut().unwrap().delay_even_s = 1e-9;
    pair.nodes[2].r_ohm = Some(200.0);
    let both = run(
        &pair,
        &model,
        delayed(0.0),
        Corner::Typ,
        DiffStimulus::Pattern { bits: &bits, ui_s },
    )
    .waveform;
    for (leg, (tx, rx, bits)) in [("txp", "rxp", &bits), ("txn", "rxn", &complement)]
        .into_iter()
        .enumerate()
    {
        let mut single = Netlist {
            step_s: step,
            samples,
            nodes: vec![node(tx), node(rx)],
            lines: vec![Line {
                from: tx.into(),
                to: rx.into(),
                z_ohm: Some(55.0),
                delay_s: Some(1e-9),
                rlgc: None,
            }],
            pair: None,
        };
        if rx == "rxp" {
            single.nodes[1].r_ohm = Some(200.0);
        }
        let wave = single
            .drive_pattern_with(
                PatternDriver {
                    node: tx,
                    model: &model,
                    rising: &rising,
                    falling: &falling,
                    bits,
                    ui_s,
                },
                Some(packages[leg]),
                &[receiver(rx, &model, packages[leg])],
            )
            .unwrap();
        for name in [tx, rx] {
            close(&both.volts[name], &wave.volts[name], 1e-9);
            close(&both.die_volts[name], &wave.die_volts[name], 1e-9);
        }
    }
    // The single-ended driver also stands alone on a pair.
    let driver = Driver {
        node: "txp",
        model: &model,
        coefficients: &rising,
        start_s: 0.0,
        package: None,
    };
    pair.drive(driver).unwrap();
}

/// Dies that draw nothing go through the joint solve, which must then agree
/// with the closed form of the linear pair, coupled and cross-terminated.
#[test]
fn the_joint_solve_of_idle_dies_is_the_linear_pair() {
    let mut pair = net(0.1e-9, 200, [60.0, 40.0], Some(90.0));
    for (i, volts) in [(0, 1.0), (1, -0.4)] {
        pair.nodes[i].source = Some(Source {
            volts,
            r_ohm: 30.0,
            start: 3,
            stop: None,
        });
    }
    pair.nodes[2].r_ohm = Some(75.0);
    let idle = Model {
        voltage_range: Some(Corners::uniform(VCC)),
        power_clamp_reference: Some(Corners::uniform(VCC)),
        c_comp: Some(Corners::uniform(0.0)),
        ..Model::default()
    };
    let linear = pair.simulate().unwrap();
    for names in [vec!["txp", "txn", "rxp", "rxn"], vec!["rxp"], vec!["txn"]] {
        let dies: Vec<Receiver> = names
            .iter()
            .map(|name| receiver(name, &idle, Package::default()))
            .collect();
        let wave = pair.simulate_with(None, &dies).unwrap();
        for (name, trace) in &linear.volts {
            close(&wave.volts[name], trace, 1e-12);
        }
    }
}

/// Before the launch arrives nothing moves: the operating point solved over
/// both conductors, through packages, loads, an inductor and the cross
/// resistor, is the one the coupled stepping holds.
#[test]
fn a_coupled_pair_starts_at_rest_at_its_operating_point() {
    let model = model(1e-9);
    let mut pair = net(0.05e-9, 200, [60.0, 40.0], Some(90.0));
    pair.nodes[2].r_ohm = Some(120.0);
    for inductive in [false, true] {
        pair.nodes[3].l_h = inductive.then_some(1e-6);
        for edge in [Edge::Rising, Edge::Falling] {
            let wave = run(
                &pair,
                &model,
                delayed(0.0),
                Corner::Typ,
                DiffStimulus::Edge {
                    edge,
                    start_s: 4e-9,
                },
            )
            .waveform;
            for trace in wave.volts.values().chain(wave.die_volts.values()) {
                for &v in &trace[..80] {
                    assert!((v - trace[0]).abs() < 1e-9, "{v} from {}", trace[0]);
                }
            }
            if inductive {
                assert!(wave.volts["rxn"][0].abs() < 1e-12);
            }
        }
    }
}

/// Interpolated crossings of `threshold`, sample `k` at `(k + 1/2)·step`.
fn crossings(trace: &[f64], step: f64, threshold: f64) -> Vec<(f64, bool)> {
    trace
        .windows(2)
        .enumerate()
        .filter(|(_, w)| (w[0] - threshold) * (w[1] - threshold) < 0.0)
        .map(|(k, w)| {
            let f = (threshold - w[0]) / (w[1] - w[0]);
            ((k as f64 + 0.5 + f) * step, w[1] > w[0])
        })
        .collect()
}

fn extremes(trace: &[f64]) -> (f64, f64) {
    trace
        .iter()
        .fold((f64::MAX, f64::MIN), |(l, h), &v| (l.min(v), h.max(v)))
}

/// Check the whole report against traces formed here from the two dies.
fn check_report(wave: &DiffWaveform, vdiff: f64) {
    let step = wave.waveform.step_s;
    let (p, n) = (
        &wave.waveform.die_volts["rxp"],
        &wave.waveform.die_volts["rxn"],
    );
    // The packages keep the dies apart from the pins.
    assert_ne!(p, &wave.waveform.volts["rxp"]);
    let diff: Vec<f64> = p.iter().zip(n).map(|(p, n)| p - n).collect();
    let common: Vec<f64> = p.iter().zip(n).map(|(p, n)| (p + n) / 2.0).collect();
    close(
        &wave.waveform.differential("rxp", "rxn").unwrap(),
        &diff,
        1e-12,
    );
    close(
        &wave.waveform.common_mode("rxp", "rxn").unwrap(),
        &common,
        1e-12,
    );
    let report = &wave.report;
    for (excursion, trace) in [(report.differential, &diff), (report.common_mode, &common)] {
        let (low, high) = extremes(trace);
        assert!((excursion.min_v - low).abs() < 1e-12);
        assert!((excursion.max_v - high).abs() < 1e-12);
    }
    for (listed, threshold) in [(&report.positive, vdiff), (&report.negative, -vdiff)] {
        assert_eq!(listed.threshold_v, threshold);
        let expected = crossings(&diff, step, threshold);
        assert_eq!(listed.total, expected.len());
        assert_eq!(listed.limit, MAX_CROSSINGS);
        assert_eq!(listed.times_s.len(), expected.len().min(MAX_CROSSINGS));
        for (got, (time, rising)) in listed.times_s.iter().zip(expected) {
            assert!((got.time_s - time).abs() < 1e-18);
            assert_eq!(got.rising, rising);
        }
        assert!(listed.times_s.windows(2).all(|w| w[0].time_s < w[1].time_s));
    }
}

#[test]
fn skew_turns_a_constant_common_mode_into_a_transient() {
    let model = model(1e-9);
    let pair = net(0.05e-9, 500, [60.0, 40.0], Some(90.0));
    let bits = [false, true, false, false, true, false, true, true];
    let stimulus = DiffStimulus::Pattern {
        bits: &bits,
        ui_s: 2.5e-9,
    };
    let level = run(&pair, &model, delayed(0.0), Corner::Typ, stimulus);
    for v in level.waveform.common_mode("rxp", "rxn").unwrap() {
        // The two pins' packages differ, so this pair is not quite mirrored.
        assert!((v - 0.5 * VCC).abs() < 0.05, "{v}");
    }
    check_report(&level, 0.2);
    // Matched packages: the common mode holds to rounding until skewed.
    let [rising, falling] = edges(&model, Corner::Typ);
    let package = Some(parsed().1[0]);
    let matched = |delay: f64| {
        pair.drive_pair(
            DiffDriver {
                diff_pin: delayed(delay),
                model: &model,
                rising: &rising,
                falling: &falling,
                packages: [package; 2],
                stimulus,
            },
            DiffReceiver {
                diff_pin: DiffPin {
                    vdiff: 0.3,
                    ..parsed().0
                },
                pins: ["rxp", "rxn"].map(|n| receiver(n, &model, parsed().1[0])),
            },
        )
        .unwrap()
    };
    let level = matched(0.0);
    assert!((level.report.common_mode.min_v - 0.5 * VCC).abs() < 1e-9);
    assert!((level.report.common_mode.max_v - 0.5 * VCC).abs() < 1e-9);
    check_report(&level, 0.3);
    for delay in [0.4e-9, -0.4e-9] {
        let skewed = matched(delay);
        let common = skewed.report.common_mode;
        assert!(common.max_v - common.min_v > 0.2, "{common:?}");
        check_report(&skewed, 0.3);
        for listed in [&skewed.report.positive, &skewed.report.negative] {
            assert!(listed.times_s.iter().any(|c| c.rising));
            assert!(listed.times_s.iter().any(|c| !c.rising));
        }
    }
}

#[test]
fn a_long_run_lists_the_first_crossings_and_counts_all() {
    let model = model(1e-9);
    let pair = net(0.25e-9, 34_000, [50.0, 50.0], Some(100.0));
    let bits: Vec<bool> = (0..4200).map(|k| k % 2 == 1).collect();
    let wave = run(
        &pair,
        &model,
        delayed(0.0),
        Corner::Typ,
        DiffStimulus::Pattern {
            bits: &bits,
            ui_s: 2e-9,
        },
    );
    for listed in [&wave.report.positive, &wave.report.negative] {
        assert!(listed.total > MAX_CROSSINGS, "{}", listed.total);
        assert_eq!(listed.times_s.len(), MAX_CROSSINGS);
    }
    check_report(&wave, 0.2);
}

#[test]
fn a_misplaced_or_unpaired_link_is_refused() {
    let model = model(1e-9);
    let [rising, falling] = edges(&model, Corner::Typ);
    let drive = |net: &Netlist, nodes: [&str; 2], swap: bool| {
        let (a, b) = if swap {
            (&falling, &rising)
        } else {
            (&rising, &falling)
        };
        net.drive_pair(
            DiffDriver {
                diff_pin: delayed(0.0),
                model: &model,
                rising: a,
                falling: b,
                packages: [None; 2],
                stimulus: DiffStimulus::Edge {
                    edge: Edge::Rising,
                    start_s: 0.0,
                },
            },
            DiffReceiver {
                diff_pin: parsed().0,
                pins: nodes.map(|n| receiver(n, &model, Package::default())),
            },
        )
    };
    let mut pair = net(0.1e-9, 10, [50.0, 50.0], None);
    assert!(drive(&pair, ["rxp", "rxn"], false).is_ok());
    for bad in [
        drive(&pair, ["rxn", "rxp"], false),
        drive(&pair, ["rxp", "rxn"], true),
    ] {
        assert!(matches!(bad, Err(Error::Invalid(_))));
    }
    pair.pair = None;
    assert!(matches!(
        drive(&pair, ["rxp", "rxn"], false),
        Err(Error::Invalid(_))
    ));
}

/// A 12 Mb/s link over a 90 ohm coupled segment, probed on each conductor to
/// ground at the receiver's pin, with `load` ohms from each to ground.
fn full_speed(load: Option<f64>) -> ([mask::Report; 2], DiffWaveform) {
    let model = model(8e-9);
    let ui_s = 1.0 / 12e6;
    let per_ui = 200;
    let bits = [
        false, true, false, true, true, false, false, true, false, true, false,
    ];
    let mut pair = net(
        ui_s / per_ui as f64,
        bits.len() * per_ui,
        [60.0, 45.0],
        None,
    );
    let segment = pair.pair.as_mut().unwrap();
    (segment.delay_even_s, segment.delay_odd_s) = (10.5e-9, 10e-9);
    for node in &mut pair.nodes[2..] {
        node.r_ohm = load;
    }
    let wave = run(
        &pair,
        &model,
        delayed(0.0),
        Corner::Typ,
        DiffStimulus::Pattern { bits: &bits, ui_s },
    );
    let complement = bits.map(|b| !b);
    let reports = [("rxp", &bits), ("rxn", &complement)].map(|(name, bits)| {
        let request = WaveformRequest {
            samples: &wave.waveform.volts[name],
            bits,
            step_s: pair.step_s,
            ui_s,
            first_sample_s: 0.5 * pair.step_s,
            // Half the edge, after its lead-in, and the line, less the
            // crossover's place ahead of the nominal boundary.
            alignment_delay_s: 0.8e-9 + 4e-9 + 10e-9 - 3e-9,
            skip_bits: 1,
            threshold_v: 1.65,
        };
        let envelopes = request.envelopes(0.0).unwrap();
        mask::usb_full_speed()
            .check(&envelopes.eye(ui_s, 0.0))
            .unwrap()
    });
    (reports, wave)
}

#[test]
fn a_full_speed_link_passes_the_mask_and_a_loaded_one_fails_it() {
    let (reports, wave) = full_speed(None);
    for report in &reports {
        assert!(report.pass, "{report:?}");
    }
    check_report(&wave, 0.2);
    // 100 ohms against the 40 ohm output holds the high level below 2.5 V.
    let (reports, wave) = full_speed(Some(100.0));
    let (again, _) = full_speed(Some(100.0));
    assert_eq!(reports, again);
    for report in &reports {
        assert!(!report.pass, "{report:?}");
        assert_eq!(report.worst.boundary, mask::Boundary::One, "{report:?}");
    }
    check_report(&wave, 0.2);
}
