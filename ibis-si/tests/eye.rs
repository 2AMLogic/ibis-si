//! Peak-distortion eye against exhaustive superposition and hand-computed
//! values.

use ibis_si::eye::{Error, Pattern, Report, Request, Width, MAX_CURSORS, MAX_PHASES};

/// Pulse units. Both sides sum up to about 15 cursors in different orders.
const TOL: f64 = 1e-12;

fn request(samples: &[f64], step_s: f64, ui_s: f64) -> Request<'_> {
    Request {
        samples,
        step_s,
        ui_s,
        low_v: 0.0,
        high_v: 1.0,
        threshold_v: 0.5,
    }
}

/// The test's own piecewise-linear pulse: zero outside the record.
fn pulse_at(samples: &[f64], step: f64, t: f64) -> f64 {
    let last = (samples.len() - 1) as f64 * step;
    if !(0.0..=last).contains(&t) {
        return 0.0;
    }
    let pos = t / step;
    let i = pos.floor() as usize;
    if i + 1 >= samples.len() {
        return samples[samples.len() - 1];
    }
    samples[i] + (samples[i + 1] - samples[i]) * (pos - i as f64)
}

/// Level of a bit pattern at `phase`, by direct superposition.
fn level(samples: &[f64], step: f64, ui: f64, phase: f64, bits: &[i64]) -> f64 {
    bits.iter()
        .map(|&k| pulse_at(samples, step, phase + k as f64 * ui))
        .sum()
}

/// Superposes every bit pattern over the cursors that can be non-zero at
/// `phase`. Returns the lowest level with the main bit 1 and the highest
/// with the main bit 0.
fn exhaustive(samples: &[f64], step: f64, ui: f64, phase: f64) -> (f64, f64) {
    let last = (samples.len() - 1) as f64 * step;
    let lo = (((-phase / ui).ceil() as i64) - 2).min(0);
    let hi = ((((last - phase) / ui).floor() as i64) + 2).max(0);
    let bits = (hi - lo + 1) as u32;
    assert!(bits <= 18, "{bits} cursors at phase {phase}");
    let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
    for pattern in 0u64..(1 << bits) {
        let ones: Vec<i64> = (lo..=hi)
            .filter(|&k| (pattern >> (k - lo)) & 1 == 1)
            .collect();
        let v = level(samples, step, ui, phase, &ones);
        if (pattern >> (-lo)) & 1 == 1 {
            low = low.min(v);
        } else {
            high = high.max(v);
        }
    }
    (low, high)
}

/// Uniform in [-1, 1), with a fixed seed.
struct Lcg(u64);

impl Lcg {
    fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((self.0 >> 33) as f64 / (1u64 << 31) as f64) * 2.0 - 1.0
    }

    fn samples(&mut self, n: usize) -> Vec<f64> {
        (0..n).map(|_| self.next()).collect()
    }
}

/// A smooth hump with ringing, on both sides of the peak.
fn hump(n: usize) -> Vec<f64> {
    (0..n)
        .map(|i| {
            let x = i as f64 - n as f64 / 2.0;
            (-x * x / 8.0).exp() + 0.2 * (x * 1.9).sin() * (-x * x / 20.0).exp()
        })
        .collect()
}

fn check_against_exhaustive(samples: &[f64], step: f64, ui: f64) -> Report {
    let report = request(samples, step, ui).analyse().unwrap();
    for phase in &report.phases {
        let t = report.peak_time_s + phase.offset_s;
        let (low, high) = exhaustive(samples, step, ui, t);
        assert!((phase.worst_one_v - low).abs() < TOL, "{phase:?}");
        assert!((phase.worst_zero_v - high).abs() < TOL, "{phase:?}");
        assert!((phase.height_v - (low - high)).abs() < TOL, "{phase:?}");
    }
    let best = &report.phases[report.best];
    let t = report.peak_time_s + best.offset_s;
    let (low, high) = exhaustive(samples, step, ui, t);
    assert!((level(samples, step, ui, t, &report.worst_one.bits) - low).abs() < TOL);
    assert!((level(samples, step, ui, t, &report.worst_zero.bits) - high).abs() < TOL);
    let one = level(samples, step, ui, t, &report.worst_one.bits);
    let zero = level(samples, step, ui, t, &report.worst_zero.bits);
    assert!((one - zero - best.height_v).abs() < TOL);
    assert!(report.phases.iter().all(|p| p.height_v <= best.height_v));
    assert!(report.worst_one.bits.contains(&0));
    assert!(report.worst_zero.bits.iter().all(|&k| k != 0));
    for bits in [&report.worst_one.bits, &report.worst_zero.bits] {
        assert!(bits.windows(2).all(|w| w[0] < w[1]), "{bits:?}");
    }
    report
}

#[test]
fn every_phase_equals_exhaustive_superposition() {
    // Up to 18 cursors per phase, negative and positive, before and after
    // the main cursor, with whole and fractional samples per unit interval.
    let shapes = [
        (9usize, 1.0, 2.0),
        (14, 1.0, 2.5),
        (13, 1.0, 3.0),
        (20, 1.0, 4.0),
    ];
    for (n, step, ui) in shapes {
        let mut lcg = Lcg(0x5eed_0000 + n as u64);
        for _ in 0..3 {
            check_against_exhaustive(&lcg.samples(n), step, ui);
            let mut noisy = hump(n);
            for s in &mut noisy {
                *s += 0.3 * lcg.next();
            }
            check_against_exhaustive(&noisy, step, ui);
        }
        check_against_exhaustive(&hump(n), step, ui);
    }
    // Finer than one sample per unit interval, and a record shorter than
    // two unit intervals.
    let mut lcg = Lcg(11);
    check_against_exhaustive(&lcg.samples(25), 0.5, 1.0);
    check_against_exhaustive(&lcg.samples(6), 1.0, 4.0);
    check_against_exhaustive(&lcg.samples(5), 1.0, 0.75);
    check_against_exhaustive(&hump(25), 0.5, 1.0);
}

#[test]
fn reported_patterns_superpose_to_the_reported_height() {
    let samples = hump(20);
    let report = request(&samples, 1.0, 3.0).analyse().unwrap();
    let best = &report.phases[report.best];
    let t = report.peak_time_s + best.offset_s;
    let one = level(&samples, 1.0, 3.0, t, &report.worst_one.bits);
    let zero = level(&samples, 1.0, 3.0, t, &report.worst_zero.bits);
    assert!((one - zero - best.height_v).abs() < TOL);
    assert!(report.worst_one.bits.contains(&0));
}

#[test]
fn closed_eye_is_negative_height_not_an_error() {
    // The postcursor of -1 overwhelms the 0.5 main cursor.
    let samples = [0.0, 0.5, -1.0, 0.0];
    let report = request(&samples, 1.0, 1.0).analyse().unwrap();
    let heights: Vec<f64> = report.phases.iter().map(|p| p.height_v).collect();
    assert_eq!(heights, [-1.5, -0.5, -1.5]);
    assert_eq!(report.best, 1);
    assert_eq!(report.worst_one, Pattern { bits: vec![0, 1] });
    assert_eq!(report.worst_zero, Pattern { bits: vec![] });
}

#[test]
fn ideal_pulse_gives_full_swing_and_one_ui_at_any_delay() {
    let (low, high) = (0.3, 1.1);
    let swing = high - low;
    for per_ui in [2usize, 3, 4, 5, 8] {
        let n = per_ui + 6;
        for delay in 0..=n - per_ui {
            let samples: Vec<f64> = (0..n)
                .map(|i| {
                    if (delay..delay + per_ui).contains(&i) {
                        1.0
                    } else {
                        0.0
                    }
                })
                .collect();
            let mut r = request(&samples, 1.0, per_ui as f64);
            r.low_v = low;
            r.high_v = high;
            r.threshold_v = low + swing / 2.0;
            let report = r.analyse().unwrap();
            let best = &report.phases[report.best];
            assert_eq!(best.offset_s, 0.0, "per_ui {per_ui}, delay {delay}");
            assert!((best.height_v - swing).abs() < 1e-12);
            assert!((report.width.width_s - (per_ui - 1) as f64).abs() < 1e-12);
            assert_eq!(report.worst_one, Pattern { bits: vec![0] });
            assert_eq!(report.worst_zero, Pattern { bits: vec![] });
            let open = report.phases.iter().filter(|p| p.height_v > 0.0).count();
            assert_eq!(open, per_ui);
        }
    }
}

#[test]
fn fractional_unit_interval_reads_cursors_at_exact_times() {
    // Step 1 s, UI 2.5 s: cursor 1 lands half a sample past an index.
    // The peak is sample 2, so the phases are at 0, 1, 2, 3, 4 s. For
    // instance at 3 s the cursors are p(-1) = p(0.5) = 0.125, p(0) = 0.5
    // and p(1) = p(5.5) = -0.0625, so the worst one is [0, 1] at
    // 2 * (0.5 - 0.0625) = 0.875 V and the worst zero is [-1] at 0.25 V.
    let samples = [0.0, 0.25, 1.0, 0.5, 0.0, -0.125, 0.0];
    let mut r = request(&samples, 1.0, 2.5);
    r.high_v = 2.0;
    r.threshold_v = 1.0;
    let report = r.analyse().unwrap();
    assert_eq!(report.peak_time_s, 2.0);
    let rows: Vec<_> = report
        .phases
        .iter()
        .map(|p| {
            (
                p.offset_s,
                p.cursor_v,
                p.worst_one_v,
                p.worst_zero_v,
                p.height_v,
            )
        })
        .collect();
    #[rustfmt::skip]
    assert_eq!(rows, [
        (-2.0, 0.0, -0.25, 1.5, -1.75),
        (-1.0, 0.5, 0.5, 0.5, 0.0),
        (0.0, 2.0, 1.875, 0.0, 1.875),
        (1.0, 1.0, 0.875, 0.25, 0.625),
        (2.0, 0.0, 0.0, 1.25, -1.25),
    ]);
    assert_eq!(report.best, 2);
    assert_eq!(report.worst_one, Pattern { bits: vec![0, 1] });
    assert_eq!(report.worst_zero, Pattern { bits: vec![] });
    assert_eq!(
        report.width,
        Width {
            threshold_v: 1.0,
            width_s: 0.0,
            open: Some((0.0, 0.0)),
        }
    );
    let one = level(&samples, 1.0, 2.5, 2.0, &[0, 1]);
    let zero = level(&samples, 1.0, 2.5, 2.0, &[]);
    assert_eq!(2.0 * (one - zero), 1.875);

    // Levels only scale and shift the pulse: low 1 V, high 3 V and a
    // threshold 1 V higher give the same eye one volt up.
    let mut r = request(&samples, 1.0, 2.5);
    r.low_v = 1.0;
    r.high_v = 3.0;
    r.threshold_v = 2.0;
    let shifted = r.analyse().unwrap();
    assert_eq!(shifted.best, report.best);
    assert_eq!(shifted.width.threshold_v, 2.0);
    assert_eq!(shifted.width.width_s, report.width.width_s);
    assert_eq!(shifted.width.open, report.width.open);
    for (a, b) in report.phases.iter().zip(&shifted.phases) {
        assert_eq!(a.offset_s, b.offset_s);
        assert_eq!(a.cursor_v, b.cursor_v);
        assert_eq!(a.worst_one_v + 1.0, b.worst_one_v);
        assert_eq!(a.worst_zero_v + 1.0, b.worst_zero_v);
        assert_eq!(a.height_v, b.height_v);
    }
}

#[test]
fn width_matches_hand_computed_runs() {
    // Step 1 s, UI 4 s, peak at 2 s: phases 0..4 s with heights
    // 0, 0.25, 1, 0.5, 0 V. The -0.25 postcursor halves the 1 s phase.
    let samples = [0.0, 0.5, 1.0, 0.5, 0.0, -0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    let mut r = request(&samples, 1.0, 4.0);
    for (threshold_v, expected) in [
        (0.2, Some(2.0)),
        (0.3, Some(1.0)),
        (0.6, Some(0.0)),
        (2.0, None),
        (0.0, None),
    ] {
        r.threshold_v = threshold_v;
        let width = r.analyse().unwrap().width;
        assert_eq!(width.threshold_v, threshold_v);
        match expected {
            Some(w) => assert_eq!(width.width_s, w, "threshold {threshold_v}"),
            None => assert_eq!(
                width,
                Width {
                    threshold_v,
                    width_s: 0.0,
                    open: None
                }
            ),
        }
    }
    let mut r = request(&samples, 1.0, 4.0);
    r.threshold_v = 0.2;
    assert_eq!(
        r.analyse().unwrap().width,
        Width {
            threshold_v: 0.2,
            width_s: 2.0,
            open: Some((-1.0, 1.0)),
        }
    );
    r.threshold_v = 0.3;
    assert_eq!(
        r.analyse().unwrap().width,
        Width {
            threshold_v: 0.3,
            width_s: 1.0,
            open: Some((0.0, 1.0)),
        }
    );

    // Two open runs: the wider one is reported, whichever comes first.
    let early = [0.0, 0.8, 0.8, 0.2, 0.8, 0.0, 0.0, 0.0];
    let late = [0.0, 0.8, 0.2, 0.8, 0.8, 0.0, 0.0, 0.0];
    for (samples, open) in [(&early[..], (-1.0, 0.0)), (&late[..], (2.0, 3.0))] {
        let width = request(samples, 1.0, 8.0).analyse().unwrap().width;
        assert_eq!(width.width_s, 1.0);
        assert_eq!(width.open, Some(open));
    }
    // Equal runs: the earliest.
    let split = [0.0, 0.8, 0.2, 0.8, 0.2, 0.8, 0.0, 0.0];
    let width = request(&split, 1.0, 8.0).analyse().unwrap().width;
    assert_eq!(width.width_s, 0.0);
    assert_eq!(width.open, Some((0.0, 0.0)));

    // A fully closed eye is open at no threshold.
    let closed = [0.0, 0.5, -1.0, 0.0];
    let mut r = request(&closed, 1.0, 1.0);
    for threshold_v in [-1.2, -0.7, -0.1, 0.25, 0.9] {
        r.threshold_v = threshold_v;
        assert_eq!(
            r.analyse().unwrap().width,
            Width {
                threshold_v,
                width_s: 0.0,
                open: None
            }
        );
    }
}

#[test]
fn invalid_input_is_an_error_not_a_panic() {
    let ok = [0.0, 1.0, 0.0];
    let nan = [0.0, f64::NAN];
    let inf = [f64::INFINITY, 1.0];
    let mut cases = vec![
        request(&[], 1.0, 1.0),
        request(&nan, 1.0, 1.0),
        request(&inf, 1.0, 1.0),
        request(&[f64::NEG_INFINITY], 1.0, 1.0),
        request(&ok, 0.0, 1.0),
        request(&ok, -1.0, 1.0),
        request(&ok, f64::NAN, 1.0),
        request(&ok, f64::INFINITY, 1.0),
        request(&ok, 1.0, 0.0),
        request(&ok, 1.0, -1.0),
        request(&ok, 1.0, f64::NAN),
        request(&ok, 1.0, f64::INFINITY),
    ];
    for (low_v, high_v) in [
        (1.0, 1.0),
        (2.0, 1.0),
        (f64::NAN, 1.0),
        (0.0, f64::INFINITY),
        (-1e308, 1e308),
    ] {
        let mut r = request(&ok, 1.0, 1.0);
        r.low_v = low_v;
        r.high_v = high_v;
        cases.push(r);
    }
    for threshold_v in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut r = request(&ok, 1.0, 1.0);
        r.threshold_v = threshold_v;
        cases.push(r);
    }
    assert_eq!(cases.len(), 20);
    for r in cases {
        assert!(matches!(r.analyse(), Err(Error::Invalid(_))));
    }
}

#[test]
fn bounds_are_errors_not_truncation() {
    let samples = [0.0, 1.0, 0.0];
    let a = MAX_PHASES / 2;
    assert!(request(&samples, 1.0, 2.0 * (a - 1) as f64)
        .analyse()
        .is_ok());
    assert_eq!(
        request(&samples, 1.0, 2.0 * a as f64).analyse(),
        Err(Error::PhaseLimit)
    );
    assert_eq!(
        request(&samples, 1e-300, 1.0).analyse(),
        Err(Error::PhaseLimit)
    );

    // All samples equal: the main sample is the middle one, and a record
    // of MAX_CURSORS - 2 unit intervals just fits. One cursor beyond each
    // end of the record reads zero, and one is the main cursor.
    let fits = vec![0.25; MAX_CURSORS - 2];
    let report = request(&fits, 1.0, 1.0).analyse().unwrap();
    assert_eq!(report.phases.len(), 3);
    assert_eq!(report.worst_zero.bits.len(), MAX_CURSORS - 3);
    assert_eq!(
        report.worst_zero.bits.first().copied(),
        Some(-(MAX_CURSORS as i64) / 2 + 1)
    );
    let long = vec![0.25; MAX_CURSORS + 2];
    assert_eq!(request(&long, 1.0, 1.0).analyse(), Err(Error::CursorLimit));
}

#[test]
fn output_is_deterministic() {
    // Eight samples per unit interval: phases at -4 to +4 steps around
    // the peak, nine in all.
    let samples = hump(20);
    let r = request(&samples, 0.25, 2.0);
    let (first, second) = (r.analyse().unwrap(), r.analyse().unwrap());
    assert_eq!(first, second);
    assert_eq!(
        serde_json::to_vec(&first).unwrap(),
        serde_json::to_vec(&second).unwrap()
    );
    assert_eq!(first.phases.len(), 9);
    assert!(first.phases[first.best].height_v > 0.5);
    let json: serde_json::Value = serde_json::to_value(&first).unwrap();
    assert_eq!(json["phases"].as_array().unwrap().len(), 9);
    assert_eq!(json["best"], first.best);
    assert_eq!(json["width"]["threshold_v"], 0.5);
    assert!(json["worst_one"]["bits"]
        .as_array()
        .unwrap()
        .contains(&serde_json::json!(0)));
    assert!(json["peak_time_s"].as_f64().unwrap() > 0.0);
}
