use ibis_si::equalize::{self, Ctle, Dfe, Ffe};
use ibis_si::eye::mask::{
    usb_full_speed, usb_high_speed, Boundary, Error, Extremes, Eye, Mask, Report, Template, Vertex,
    MAX_VIOLATIONS,
};
use ibis_si::eye::{self, MeasuredPhase, WaveformRequest};
use ibis_si::link::{Line, Netlist, Node, Rlgc, Skin, Source};

/// Analytic cases use binary fractions, so this covers rounding only.
const CLOSE: f64 = 1e-12;

fn vertex(phase_ui: f64, voltage_v: f64) -> Vertex {
    Vertex {
        phase_ui,
        voltage_v,
    }
}

fn keep_out(polygon: Vec<Vertex>) -> Mask {
    Mask {
        polygon,
        lower_rail_v: None,
        upper_rail_v: None,
    }
}

/// Points at 1/8 and 7/8 UI, shoulders of 0.25 V from 3/8 to 5/8.
fn hexagon() -> Mask {
    keep_out(vec![
        vertex(0.125, 0.0),
        vertex(0.375, 0.25),
        vertex(0.625, 0.25),
        vertex(0.875, 0.0),
        vertex(0.625, -0.25),
        vertex(0.375, -0.25),
    ])
}

/// Inner envelopes from `(phase, ones, zeros)`, at a UI of one second with
/// offset zero at phase 0.5.
fn inner(points: &[(f64, f64, f64)]) -> Vec<MeasuredPhase> {
    points
        .iter()
        .map(|&(phase, one, zero)| MeasuredPhase {
            offset_s: phase - 0.5,
            worst_one_v: one,
            worst_zero_v: zero,
            height_v: one - zero,
        })
        .collect()
}

fn flat(one: f64, zero: f64) -> Vec<MeasuredPhase> {
    inner(&[
        (0.0, one, zero),
        (0.25, one, zero),
        (0.5, one, zero),
        (0.75, one, zero),
        (1.0, one, zero),
    ])
}

fn eye(inner: &[MeasuredPhase]) -> Eye<'_> {
    Eye {
        inner,
        outer: None,
        ui_s: 1.0,
        center_s: 0.0,
    }
}

fn assert_worst(report: &Report, phase: f64, clearance: f64, voltage: f64, boundary: Boundary) {
    let worst = report.worst;
    assert!((worst.phase_ui - phase).abs() < CLOSE, "{worst:?}");
    assert!((worst.clearance_v - clearance).abs() < CLOSE, "{worst:?}");
    assert!((worst.voltage_v - voltage).abs() < CLOSE, "{worst:?}");
    assert_eq!(worst.boundary, boundary);
}

/// Whether `found` is `outline` from any starting vertex, either way round.
fn same_cycle(found: &[Vertex], outline: &[Vertex]) -> bool {
    let n = outline.len();
    let near = |a: &Vertex, b: &Vertex| {
        (a.phase_ui - b.phase_ui).abs() < CLOSE && (a.voltage_v - b.voltage_v).abs() < CLOSE
    };
    found.len() == n
        && (0..n).any(|start| {
            [false, true].into_iter().any(|back| {
                (0..n).all(|i| {
                    let j = if back {
                        (start + n - i) % n
                    } else {
                        (start + i) % n
                    };
                    near(&found[i], &outline[j])
                })
            })
        })
}

#[test]
fn signed_clearance_of_analytic_eyes() {
    let check = |points: &[MeasuredPhase]| hexagon().check(&eye(points)).unwrap();

    let open = check(&flat(0.375, -0.375));
    assert!(open.pass && open.violations.is_empty());
    // Ties go to the earlier phase, then the ones.
    assert_worst(&open, 0.375, 0.125, 0.375, Boundary::One);

    // Contact at a vertex, with no sample there.
    let touch = check(&flat(0.25, -0.375));
    assert!(!touch.pass);
    assert_worst(&touch, 0.375, 0.0, 0.25, Boundary::One);

    // Contact on the sloped edge from (1/8, 0) to (3/8, 1/4) only: the
    // ones rise along the line 1/8 + (x - 1/4) / 2, which meets it at 1/4.
    let slope = inner(&[
        (0.0, 0.0, -0.5),
        (0.25, 0.125, -0.5),
        (0.5, 0.5, -0.5),
        (1.0, 0.5, -0.5),
    ]);
    let touch = check(&slope);
    assert!(!touch.pass);
    assert_eq!(touch.violation_count, 1);
    assert_worst(&touch, 0.25, 0.0, 0.125, Boundary::One);

    // Inside the polygon from above and from below.
    let above = check(&flat(0.125, -0.375));
    assert!(!above.pass);
    assert_worst(&above, 0.375, -0.125, 0.125, Boundary::One);
    let below = check(&flat(0.375, -0.125));
    assert!(!below.pass);
    assert_worst(&below, 0.375, -0.125, -0.125, Boundary::Zero);
}

#[test]
fn the_worst_phase_may_fall_between_samples() {
    // No sample is on the shoulder that decides: the ones fall from 0.5 at
    // 0.5 UI to 0.25 at 1 UI, reading 0.4375 at the vertex at 0.625.
    let points = inner(&[(0.0, 0.5, -0.5), (0.5, 0.5, -0.5), (1.0, 0.25, -0.5)]);
    let report = hexagon().check(&eye(&points)).unwrap();
    assert!(report.pass);
    assert_worst(&report, 0.625, 0.1875, 0.4375, Boundary::One);

    // The same eye on another time origin and unit interval.
    let moved: Vec<_> = points
        .iter()
        .map(|p| MeasuredPhase {
            offset_s: 3.0 + 4.0 * p.offset_s,
            ..*p
        })
        .collect();
    let again = hexagon()
        .check(&Eye {
            ui_s: 4.0,
            center_s: 3.0,
            ..eye(&moved)
        })
        .unwrap();
    assert_eq!(again, report);
}

#[test]
fn bad_polygons_and_missing_coverage_are_errors() {
    let points = flat(0.5, -0.5);
    let check = |polygon: Vec<Vertex>| keep_out(polygon).check(&eye(&points));
    let square = |a: f64, b: f64| {
        vec![
            vertex(a, -0.1),
            vertex(b, -0.1),
            vertex(b, 0.1),
            vertex(a, 0.1),
        ]
    };
    assert!(check(square(0.25, 0.75)).unwrap().pass);
    let mut reversed = square(0.25, 0.75);
    reversed.reverse();
    assert_eq!(check(reversed), check(square(0.25, 0.75)));

    let concave = vec![
        vertex(0.2, 0.0),
        vertex(0.5, 0.05),
        vertex(0.8, 0.0),
        vertex(0.5, 0.3),
    ];
    let crossed = vec![
        vertex(0.2, -0.1),
        vertex(0.8, 0.1),
        vertex(0.8, -0.1),
        vertex(0.2, 0.1),
    ];
    let star = [0, 2, 4, 1, 3]
        .map(|i| {
            let angle = f64::from(i) * std::f64::consts::TAU / 5.0;
            vertex(0.5 + 0.3 * angle.cos(), 0.3 * angle.sin())
        })
        .to_vec();
    let collinear = vec![vertex(0.2, 0.0), vertex(0.5, 0.0), vertex(0.8, 0.0)];
    let mut repeated = square(0.25, 0.75);
    repeated.push(vertex(0.25, -0.1));
    let line = vec![vertex(0.2, 0.0), vertex(0.8, 0.0)];
    let nan = vec![vertex(0.2, 0.0), vertex(0.5, f64::NAN), vertex(0.8, 0.0)];
    for bad in [concave, crossed, star, collinear, repeated, line, nan] {
        assert!(
            matches!(check(bad.clone()), Err(Error::Polygon(_))),
            "{bad:?}"
        );
    }
    assert_eq!(check(square(-0.01, 0.5)), Err(Error::OutOfWindow));
    assert_eq!(check(square(0.5, 1.01)), Err(Error::OutOfWindow));

    let short = inner(&[(0.25, 0.5, -0.5), (0.75, 0.5, -0.5)]);
    assert!(hexagon().check(&eye(&flat(0.5, -0.5))).is_ok());
    assert_eq!(hexagon().check(&eye(&short)), Err(Error::Coverage));
    assert_eq!(hexagon().check(&eye(&[])), Err(Error::Coverage));
    // A shifted centre uncovers one end.
    let shifted = Eye {
        center_s: 0.25,
        ..eye(&points)
    };
    assert_eq!(hexagon().check(&shifted), Err(Error::Coverage));

    for bad in [
        Eye {
            ui_s: 0.0,
            ..eye(&points)
        },
        Eye {
            center_s: f64::NAN,
            ..eye(&points)
        },
        eye(&flat(f64::NAN, 0.0)),
        eye(&inner(&[(1.0, 0.5, -0.5), (0.0, 0.5, -0.5)])),
    ] {
        assert!(matches!(hexagon().check(&bad), Err(Error::Invalid(_))));
    }
    let mut mask = hexagon();
    (mask.lower_rail_v, mask.upper_rail_v) = (Some(0.5), Some(-0.5));
    assert!(matches!(mask.check(&eye(&points)), Err(Error::Invalid(_))));
}

#[test]
fn rails_read_the_outer_envelope() {
    let points = flat(0.375, -0.375);
    let outer = |low: f64, high: f64| {
        [0.0, 0.5, 1.0].map(|phase| Extremes {
            offset_s: phase - 0.5,
            lowest_v: if phase == 0.5 { low } else { -0.5 },
            highest_v: if phase == 0.5 { high } else { 0.5 },
        })
    };
    let mut mask = hexagon();
    (mask.lower_rail_v, mask.upper_rail_v) = (Some(-0.625), Some(0.625));
    let check = |extremes: &[Extremes]| {
        mask.check(&Eye {
            outer: Some(extremes),
            ..eye(&points)
        })
        .unwrap()
    };

    let exact = check(&outer(-0.625, 0.625));
    assert!(exact.pass);
    assert_worst(&exact, 0.5, 0.0, 0.625, Boundary::UpperRail);
    let over = check(&outer(-0.5, 0.75));
    assert!(!over.pass);
    assert_worst(&over, 0.5, -0.125, 0.75, Boundary::UpperRail);
    let under = check(&outer(-0.75, 0.5));
    assert!(!under.pass);
    assert_worst(&under, 0.5, -0.125, -0.75, Boundary::LowerRail);

    // The rails apply outside the polygon's span too.
    let mut edge = outer(-0.5, 0.5);
    edge[0].highest_v = 0.75;
    assert_worst(&check(&edge), 0.0, -0.125, 0.75, Boundary::UpperRail);

    assert_eq!(mask.check(&eye(&points)), Err(Error::MissingExtremes));
    let short = outer(-0.5, 0.5);
    assert_eq!(
        mask.check(&Eye {
            outer: Some(&short[..2]),
            ..eye(&points)
        }),
        Err(Error::Coverage)
    );
}

#[test]
fn waveform_eyes_with_the_same_inner_envelope_differ_at_the_rails() {
    // Alternating bits at four samples per UI, the last to complete the
    // window before it. Only the two middle samples of the first one differ,
    // above the other one's level, which stays the lowest.
    let trace = |peak: f64| {
        let mut samples: Vec<f64> = [-0.4, 0.4, -0.4, 0.4, -0.4]
            .iter()
            .flat_map(|&v| [v; 4])
            .collect();
        samples[5..7].fill(peak);
        samples
    };
    let bits = [false, true, false, true, false];
    let mask = usb_high_speed(Template::One);
    let run = |samples: &[f64]| {
        let request = WaveformRequest {
            samples,
            bits: &bits,
            step_s: 1.0,
            ui_s: 4.0,
            first_sample_s: 0.5,
            alignment_delay_s: 0.0,
            skip_bits: 1,
            threshold_v: 0.0,
        };
        let report = request.analyse().unwrap();
        let envelopes = request.envelopes(0.0).unwrap();
        assert_eq!(envelopes.inner, report.phases);
        let verdict = mask.check(&envelopes.eye(4.0, 0.0)).unwrap();
        (report, verdict)
    };
    let (quiet, pass) = run(&trace(0.625));
    let (loud, fail) = run(&trace(0.75));
    assert_eq!(quiet.phases, loud.phases);
    assert!(pass.pass, "{pass:?}");
    assert!(!fail.pass);
    assert_eq!(fail.worst.boundary, Boundary::UpperRail);
    assert_eq!(fail.worst.voltage_v, 0.75);
}

/// A spike in one bit, read by no grid phase because the bits fall at
/// different fractions of a step, still reaches the outer envelope.
#[test]
fn outer_envelope_keeps_excursions_between_grid_phases() {
    let bits = [false, true, false, true, false, true];
    for spike in 4..20 {
        let mut samples = vec![0.0; 22];
        samples[spike] = 1.0;
        let request = WaveformRequest {
            samples: &samples,
            bits: &bits,
            step_s: 1.0,
            ui_s: 3.3,
            first_sample_s: 0.0,
            alignment_delay_s: 0.0,
            skip_bits: 1,
            threshold_v: 0.0,
        };
        let outer = request.envelopes(0.0).unwrap().outer;
        let top = outer.iter().map(|p| p.highest_v).fold(0.0, f64::max);
        assert_eq!(top, 1.0, "spike at {spike}");
    }
}

#[test]
fn pulse_outer_envelope_bounds_every_pattern() {
    let samples = [0.0, 0.25, 1.0, 0.5, -0.25, 0.125, 0.0];
    let request = eye::Request {
        samples: &samples,
        step_s: 1.0,
        ui_s: 2.5,
        low_v: -1.0,
        high_v: 1.0,
        threshold_v: 0.0,
    };
    let p = |t: f64| {
        if !(0.0..=6.0).contains(&t) {
            return 0.0;
        }
        let i = (t.floor() as usize).min(5);
        samples[i] + (samples[i + 1] - samples[i]) * (t - i as f64)
    };
    for center in [0.0, -0.75, 0.6] {
        let envelopes = request.envelopes(center).unwrap();
        if center == 0.0 {
            let report = request.analyse().unwrap();
            let phases: Vec<MeasuredPhase> = report.phases.iter().map(Into::into).collect();
            assert_eq!(envelopes.inner, phases);
        }
        let outer = &envelopes.outer;
        let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
        for step in 0..=250 {
            let offset = center - 1.25 + f64::from(step) * 0.01;
            let i = outer
                .partition_point(|e| e.offset_s < offset)
                .clamp(1, outer.len() - 1);
            let (a, b) = (outer[i - 1], outer[i]);
            let f = (offset - a.offset_s) / (b.offset_s - a.offset_s);
            for pattern in 0..128_u32 {
                let v = -1.0
                    + 2.0
                        * (0..7)
                            .filter(|bit| pattern >> bit & 1 == 1)
                            .map(|bit| p(2.0 + offset + f64::from(bit - 3) * 2.5))
                            .sum::<f64>();
                (low, high) = (low.min(v), high.max(v));
                assert!(v <= a.highest_v + (b.highest_v - a.highest_v) * f + 1e-9);
                assert!(v >= a.lowest_v + (b.lowest_v - a.lowest_v) * f - 1e-9);
            }
        }
        // Not merely a bound: the extremes are voltages some pattern reaches.
        let top = outer.iter().map(|e| e.highest_v).fold(f64::MIN, f64::max);
        let bottom = outer.iter().map(|e| e.lowest_v).fold(f64::MAX, f64::min);
        assert!((top - high).abs() < 1e-9, "{center}: {top} {high}");
        assert!((bottom - low).abs() < 1e-9, "{center}: {bottom} {low}");
    }
    assert!(matches!(
        request.envelopes(1.3),
        Err(eye::Error::Invalid(_))
    ));
}

/// USB 2.0 Figures 7-13 to 7-16, points 1 to 6 as (mV, % UI), and the rails
/// in mV of the DC Resistance ECN (Templates 1 and 2) and Figures 7-15 and
/// 7-16, which it leaves alone.
#[test]
fn usb_templates_match_the_specification() {
    #[rustfmt::skip]
    let tables = [
        (Template::One, 625.0, [(0.0, 7.5), (0.0, 92.5), (300.0, 37.5), (300.0, 62.5), (-300.0, 37.5), (-300.0, 62.5)]),
        (Template::Two, 575.0, [(0.0, 12.5), (0.0, 87.5), (175.0, 35.0), (175.0, 65.0), (-175.0, 35.0), (-175.0, 65.0)]),
        (Template::Three, 575.0, [(0.0, 10.0), (0.0, 90.0), (275.0, 40.0), (275.0, 60.0), (-275.0, 40.0), (-275.0, 60.0)]),
        (Template::Four, 575.0, [(0.0, 15.0), (0.0, 85.0), (150.0, 35.0), (150.0, 65.0), (-150.0, 35.0), (-150.0, 65.0)]),
    ];
    for (template, rail, points) in tables {
        let mask = usb_high_speed(template);
        assert_eq!(mask.upper_rail_v, Some(rail / 1000.0));
        assert_eq!(mask.lower_rail_v, Some(-rail / 1000.0));
        // The polygon is stored around its outline.
        let outline = [1, 3, 4, 2, 6, 5].map(|n| points[n - 1]);
        assert_eq!(mask.polygon.len(), outline.len());
        for (vertex, (mv, percent)) in mask.polygon.iter().zip(outline) {
            assert!((vertex.voltage_v - mv / 1000.0).abs() < CLOSE);
            assert!((vertex.phase_ui - percent / 100.0).abs() < CLOSE);
        }
    }
}

#[test]
fn the_nominal_bit_center_is_half_a_ui() {
    // Zero, one, zero at 480 Mb/s, with a dip at the centre of the one.
    let ui_s = 1.0 / 480e6;
    let mut samples: Vec<f64> = [-0.4, 0.4, -0.4].iter().flat_map(|&v| [v; 8]).collect();
    samples[12] = 0.1;
    let request = WaveformRequest {
        samples: &samples,
        bits: &[false, true, false],
        step_s: ui_s / 8.0,
        ui_s,
        first_sample_s: 0.0,
        alignment_delay_s: 0.0,
        skip_bits: 0,
        threshold_v: 0.0,
    };
    let envelopes = request.envelopes(0.0).unwrap();
    let report = usb_high_speed(Template::Four)
        .check(&envelopes.eye(ui_s, 0.0))
        .unwrap();
    assert!((report.worst.phase_ui - 0.5).abs() < 1e-9, "{report:?}");
    assert!((report.worst.clearance_v + 0.05).abs() < 1e-9, "{report:?}");
}

/// The USB-IF full-speed template of Compliance Update 93 in chart order,
/// as (ns from the nominal bit boundary, V), with its rails.
#[test]
fn usb_full_speed_template_matches_the_published_outline() {
    #[rustfmt::skip]
    let chart = [
        (8.20, 1.65), (21.15, 2.50), (69.93, 2.50),
        (75.13, 1.65), (69.93, 0.80), (21.15, 0.80),
    ];
    // Phase 0 is the nominal bit boundary of the 12 Mb/s unit interval.
    let ui_ns = 1e9 / 12e6;
    let outline: Vec<Vertex> = chart
        .iter()
        .map(|&(t_ns, v)| vertex(t_ns / ui_ns, v))
        .collect();
    let mask = usb_full_speed();
    assert_eq!(mask.lower_rail_v, Some(-0.90));
    assert_eq!(mask.upper_rail_v, Some(4.40));
    assert_eq!(mask.polygon.len(), outline.len());
    assert!(same_cycle(&mask.polygon, &outline), "{:?}", mask.polygon);
}

/// A 12 Mb/s D+ trace in volts against ground at the probe point, eight
/// samples per UI and flat at the levels given, folded by
/// `WaveformRequest::envelopes` and checked against the full-speed mask.
#[test]
fn a_full_speed_waveform_eye_passes_through_the_template() {
    let bits = [false, true, false, true, false];
    let ui_s = 1.0 / 12e6;
    let mask = usb_full_speed();
    let check = |low: f64, high: f64| {
        let samples: Vec<f64> = bits
            .iter()
            .flat_map(|&bit| [if bit { high } else { low }; 8])
            .collect();
        let request = WaveformRequest {
            samples: &samples,
            bits: &bits,
            step_s: ui_s / 8.0,
            ui_s,
            first_sample_s: 0.0,
            alignment_delay_s: 0.0,
            skip_bits: 1,
            threshold_v: 1.8,
        };
        mask.check(&request.envelopes(0.0).unwrap().eye(ui_s, 0.0))
            .unwrap()
    };
    // The shoulder where the ones must clear 2.50 V and the zeros 0.80 V.
    let shoulder = 21.15 / (1e9 / 12e6);

    let pass = check(0.3, 3.3);
    assert!(pass.pass, "{pass:?}");
    assert_worst(&pass, shoulder, 0.5, 0.3, Boundary::Zero);

    // Contact with the polygon fails, from above and from below.
    let high = check(0.3, 2.50);
    assert!(!high.pass, "{high:?}");
    assert_worst(&high, shoulder, 0.0, 2.50, Boundary::One);
    let low = check(0.80, 3.3);
    assert!(!low.pass, "{low:?}");
    assert_worst(&low, shoulder, 0.0, 0.80, Boundary::Zero);

    // Each rail is touched in passing, and crossed beyond the tolerance.
    let top = check(0.3, 4.40);
    assert!(top.pass, "{top:?}");
    assert_worst(&top, 0.0, 0.0, 4.40, Boundary::UpperRail);
    let over = check(0.3, 4.41);
    assert!(!over.pass, "{over:?}");
    assert_worst(&over, 0.0, -0.01, 4.41, Boundary::UpperRail);
    let bottom = check(-0.90, 3.3);
    assert!(bottom.pass, "{bottom:?}");
    assert_worst(&bottom, 0.0, 0.0, -0.90, Boundary::LowerRail);
    let under = check(-0.91, 3.3);
    assert!(!under.pass, "{under:?}");
    assert_worst(&under, 0.0, -0.01, -0.91, Boundary::LowerRail);
}

/// The far end of 3 m of lossy line into a matched load, from a 1 UI pulse
/// of 2 V behind 50 ohms: unit swing at the transmitter end.
fn lossy_pulse(ui_s: f64, per_ui: usize) -> Vec<f64> {
    let node = |name: &str| Node {
        name: name.into(),
        ..Node::default()
    };
    let net = Netlist {
        step_s: ui_s / per_ui as f64,
        samples: 16 * per_ui,
        nodes: vec![
            Node {
                source: Some(Source {
                    r_ohm: 50.0,
                    volts: 2.0,
                    start: 0,
                    stop: Some(per_ui),
                }),
                ..node("tx")
            },
            Node {
                r_ohm: Some(50.0),
                ..node("rx")
            },
        ],
        pair: None,
        lines: vec![Line {
            from: "tx".into(),
            to: "rx".into(),
            z_ohm: None,
            delay_s: None,
            rlgc: Some(Rlgc {
                length_m: 3.0,
                r_ohm_per_m: 5.0,
                l_h_per_m: 250e-9,
                g_s_per_m: 0.0,
                c_f_per_m: 100e-12,
                skin: Some(Skin {
                    r_ohm_per_m: 40.0,
                    f_hz: 1e9,
                }),
                loss_tangent: None,
                fit_tolerance: None,
            }),
        }],
    };
    net.simulate().unwrap().volts.remove("rx").unwrap()
}

/// One custom mask in differential volts (levels of +-0.4 V, threshold
/// zero), centred on the main-cursor sample, before and after a receive
/// filter.
#[test]
fn equalization_opens_a_lossy_eye_through_the_mask() {
    let ui_s = 1.0 / 480e6;
    let samples = lossy_pulse(ui_s, 32);
    let mask = keep_out(vec![
        vertex(0.3, 0.0),
        vertex(0.4, 0.1),
        vertex(0.6, 0.1),
        vertex(0.7, 0.0),
        vertex(0.6, -0.1),
        vertex(0.4, -0.1),
    ]);
    let raw = eye::Request {
        samples: &samples,
        step_s: ui_s / 32.0,
        ui_s,
        low_v: -0.4,
        high_v: 0.4,
        threshold_v: 0.0,
    };
    let (transmit, receive, feedback) = (
        Ffe {
            pre: vec![],
            main: 1.0,
            post: vec![],
        },
        Ctle {
            dc_gain: 1.0,
            zeros: vec![100e6],
            poles: vec![300e6],
        },
        Dfe {
            post_cursors: 0,
            tap_limit: 0.0,
        },
    );
    let equalized = equalize::Request {
        samples: &samples,
        step_s: ui_s / 32.0,
        ui_s,
        low_v: -0.4,
        high_v: 0.4,
        threshold_v: 0.0,
        transmit: &transmit,
        receive: &receive,
        feedback: &feedback,
        peak_swing: 1.0,
    };

    let check = |phases: &[eye::Phase]| {
        let inner: Vec<MeasuredPhase> = phases.iter().map(Into::into).collect();
        mask.check(&Eye {
            ui_s,
            ..eye(&inner)
        })
        .unwrap()
    };
    let before = check(&raw.analyse().unwrap().phases);
    let after = check(&equalized.analyse().unwrap().eye.phases);
    assert!(
        !before.pass && before.worst.clearance_v < -0.1,
        "{before:?}"
    );
    assert!(after.pass && after.worst.clearance_v > 0.02, "{after:?}");

    // The envelope route gives the same verdicts.
    let envelopes = raw.envelopes(0.0).unwrap();
    assert_eq!(mask.check(&envelopes.eye(ui_s, 0.0)).unwrap(), before);
    let envelopes = equalized.envelopes(0.0).unwrap();
    assert_eq!(mask.check(&envelopes.eye(ui_s, 0.0)).unwrap(), after);
}

#[test]
fn violations_are_capped_counted_and_ordered() {
    // Forty samples inside a rectangle, all equally deep but for one.
    let mut points: Vec<(f64, f64, f64)> = (0..=64)
        .map(|i| (f64::from(i) / 64.0, 0.125, -0.5))
        .collect();
    points[40].1 = 0.0625;
    let points = inner(&points);
    let mask = keep_out(vec![
        vertex(0.1875, -0.25),
        vertex(0.796875, -0.25),
        vertex(0.796875, 0.25),
        vertex(0.1875, 0.25),
    ]);
    let report = mask.check(&eye(&points)).unwrap();
    // Phases 12/64 to 51/64.
    assert_eq!(report.violation_count, 40);
    assert_eq!(report.violations.len(), MAX_VIOLATIONS);
    assert_eq!(report.violations[0], report.worst);
    assert_eq!(report.worst.phase_ui, 0.625);
    let rest: Vec<f64> = report.violations[1..].iter().map(|p| p.phase_ui).collect();
    let first: Vec<f64> = (12..27).map(|i| f64::from(i) / 64.0).collect();
    assert_eq!(rest, first);
    assert_eq!(
        serde_json::to_vec(&report).unwrap(),
        serde_json::to_vec(&mask.check(&eye(&points)).unwrap()).unwrap()
    );
}
