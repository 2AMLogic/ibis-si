//! Statistical-eye checks through the public pulse-response API.

use ibis_si::eye::{statistical::Options, Request};

fn pulse(samples: &[f64], ui_s: f64) -> Request<'_> {
    Request {
        samples,
        step_s: 1.0,
        ui_s,
        low_v: 0.0,
        high_v: 1.0,
        threshold_v: 0.5,
    }
}

fn options<'a>(bers: &'a [f64]) -> Options<'a> {
    Options {
        bers,
        bin_width_v: 0.01,
        noise_sigma_v: 0.0,
        random_jitter_sigma_s: 0.0,
        deterministic_jitter_s: 0.0,
        max_contour_points: 100,
    }
}

#[test]
fn one_cursor_gaussian_bathtub_resolves_every_decade() {
    // Independent inverse-normal reference values, Q(z) = 10^-n.
    let z = [
        3.090232306167813,
        3.7190164854556804,
        4.264890793922825,
        4.753424308822899,
        5.1993375821928165,
        5.612001244174789,
        5.9978070150076865,
        6.361340902404057,
        6.706023155495137,
        7.034483825301132,
        7.348796102800677,
        7.6506280929352695,
        7.941345326170997,
    ];
    let r = pulse(&[0.0, 1.0, 0.0], 4.0);
    for (i, z) in z.into_iter().enumerate() {
        let expected = 10f64.powi(-3 - i as i32);
        let rates = [expected];
        let mut model = options(&rates);
        model.noise_sigma_v = 0.5 / z;
        let report = r.statistical(&model).unwrap();
        let centre = &report.bathtub[2];
        for actual in [centre.zero_error, centre.one_error, centre.ber] {
            assert!(
                (actual / expected - 1.0).abs() < 1e-11,
                "{actual} vs {expected}"
            );
        }
        assert!(report.eyes[0].height_v.abs() < 1e-12);
    }
}

/// Enumerate absolute voltages by summing the unrounded, linearly
/// interpolated pulse for each data word. Keep the main bit fixed.
fn enumerate(r: &Request<'_>, time: f64, one: bool) -> Vec<f64> {
    let at = |t: f64| {
        let x = t / r.step_s;
        let last = r.samples.len() - 1;
        if !(0.0..=last as f64).contains(&x) {
            return 0.0;
        }
        let i = x as usize;
        let next = r.samples[(i + 1).min(last)];
        r.samples[i] + (x - i as f64) * (next - r.samples[i])
    };
    let end = (r.samples.len() - 1) as f64 * r.step_s;
    let lo = (-time / r.ui_s).floor() as i64;
    let hi = ((end - time) / r.ui_s).ceil() as i64;
    let sides: Vec<_> = (lo..=hi)
        .filter(|&k| k != 0)
        .map(|k| at(time + k as f64 * r.ui_s))
        .collect();
    assert!(sides.len() <= 12);
    (0..(1 << sides.len()))
        .map(|word: usize| {
            let mut level = if one { at(time) } else { 0.0 };
            for (k, &v) in sides.iter().enumerate() {
                if word & (1 << k) != 0 {
                    level += v;
                }
            }
            r.low_v + (r.high_v - r.low_v) * level
        })
        .collect()
}

#[test]
fn both_conditional_cdfs_are_bracketed_by_enumeration() {
    // Signed side cursors, 2.5 samples per UI, non-unit swing and offset.
    let mut r = pulse(
        &[0.0, -0.38, 0.62, 1.0, 0.74, -0.21, 0.31, 0.16, -0.25, 0.0],
        2.5,
    );
    r.low_v = -0.3;
    r.high_v = 1.1;
    let mut opt = options(&[0.01]);
    opt.bin_width_v = 0.18;
    let reference = r.analyse().unwrap();
    let words: Vec<_> = reference
        .phases
        .iter()
        .map(|p| {
            let t = reference.peak_time_s + p.offset_s;
            (enumerate(&r, t, false), enumerate(&r, t, true))
        })
        .collect();
    for i in -200..280 {
        r.threshold_v = i as f64 / 100.0;
        let report = r.statistical(&opt).unwrap();
        // At most four nonzero side cursors in this window.
        assert!(report.bin_error_v > opt.bin_width_v / 2.0);
        assert!(report.bin_error_v <= 4.0 * opt.bin_width_v / 2.0);
        for (phase, (zeros, ones)) in report.bathtub.iter().zip(&words) {
            // For zeros the reported upper tail is the CDF of -V at -T.
            for (samples, sign, actual) in [
                (zeros, -1.0, phase.zero_error),
                (ones, 1.0, phase.one_error),
            ] {
                let cdf = |v: f64| {
                    samples.iter().filter(|x| sign * **x <= v).count() as f64 / samples.len() as f64
                };
                let t = sign * r.threshold_v;
                assert!(
                    (cdf(t - report.bin_error_v)..=cdf(t + report.bin_error_v)).contains(&actual),
                    "offset {} at {t}, CDF {actual}",
                    phase.offset_s
                );
            }
        }
    }
}

#[test]
fn rare_pattern_limit_matches_peak_including_ties_and_closed_eyes() {
    let rates = [0.4, 0.25, 0.1, 0.001, 1e-15];
    let mut opt = options(&rates);
    opt.bin_width_v = 0.23; // Deliberately coarse, even the main level is off-grid.
    for (samples, ui) in [
        (
            &[0.0, -0.16, 0.2, 0.9, 0.67, 0.13, -0.31, 0.25, 0.0][..],
            3.0,
        ),
        (&[0.0, 0.5, -1.0, 0.0], 1.0),
    ] {
        let mut r = pulse(samples, ui);
        let baseline = r.analyse().unwrap();
        let mut thresholds = vec![0.45];
        for p in &baseline.phases {
            thresholds.extend([
                p.worst_zero_v,
                p.worst_one_v,
                p.worst_zero_v.next_up(),
                p.worst_one_v.next_down(),
            ]);
        }
        for threshold in thresholds {
            r.threshold_v = threshold;
            let peak = r.analyse().unwrap();
            let stat = r.statistical(&opt).unwrap();
            let peak_height = peak.phases[peak.best].height_v;
            for eye in &stat.eyes {
                assert!(eye.height_v >= peak_height);
                assert!(eye.width.width_s >= peak.width.width_s);
            }
            for pair in stat.eyes.windows(2) {
                assert!(pair[0].height_v >= pair[1].height_v);
                assert!(pair[0].width.width_s >= pair[1].width.width_s);
            }
            let rare = stat.eyes.last().unwrap();
            assert_eq!(
                (rare.best, rare.height_v, rare.width),
                (peak.best, peak_height, peak.width)
            );
            for (s, p) in rare.contour.iter().zip(peak.phases) {
                assert_eq!(
                    (s.offset_s, s.zero_v, s.one_v),
                    (p.offset_s, p.worst_zero_v, p.worst_one_v)
                );
            }
        }
    }
}

fn q(z: f64) -> f64 {
    0.5 * libm::erfc(z / std::f64::consts::SQRT_2)
}

#[test]
fn gaussian_time_bathtub_matches_escape_from_trapezoid() {
    // Each edge is halfway between timing nodes. At the central phase both
    // 8-sigma tails contribute. The nearest other UI is over 40 sigma away
    // even at the ends of the phase window.
    let mut r = pulse(&[0.0, 0.5, 1.0, 1.0, 1.0, 0.5, 0.0], 32.0);
    let mut opt = options(&[1e-12]);
    opt.random_jitter_sigma_s = 0.25;
    opt.bin_width_v = 1.0 / 2048.0;
    r.threshold_v = 0.5 - 0.5 * opt.random_jitter_sigma_s / 64.0;
    let a = r.threshold_v / 0.5;
    let b = 6.0 - a;
    let report = r.statistical(&opt).unwrap();
    for p in report.bathtub {
        let t = report.peak_time_s + p.offset_s;
        let escape =
            q((t - a) / opt.random_jitter_sigma_s) + q((b - t) / opt.random_jitter_sigma_s);
        assert_eq!(p.zero_error, 0.0);
        assert!(
            (p.one_error / escape - 1.0).abs() < 1e-12,
            "{t}: {} vs {escape}",
            p.one_error
        );
        assert!((p.ber / (0.5 * escape) - 1.0).abs() < 1e-12);
    }
}

#[test]
fn dual_dirac_jitter_samples_both_sides_of_the_ramp() {
    let mut r = pulse(&[0.0, 0.25, 0.5, 0.75, 1.0, 0.75, 0.5, 0.25, 0.0], 20.0);
    let mut opt = options(&[0.1]);
    opt.bin_width_v = 1.0 / 4096.0;
    opt.deterministic_jitter_s = 0.5;
    // At t=2, the two sampled voltages for a one are 0.375 and 0.625.
    let ramp_phase = 8;
    for (t, prob) in [
        (0.374, 0.0),
        (0.375, 0.5),
        (0.47, 0.5),
        (0.625, 1.0),
        (0.65, 1.0),
    ] {
        r.threshold_v = t;
        let p = r.statistical(&opt).unwrap().bathtub[ramp_phase];
        assert_eq!(
            (p.offset_s, p.one_error, p.zero_error, p.ber),
            (-2.0, prob, 0.0, 0.5 * prob)
        );
    }
    // On this linear part of the pulse, timing and voltage Gaussian
    // variances add. The entire 10-sigma timing range lies on the ramp.
    r.threshold_v = 0.61;
    opt.random_jitter_sigma_s = 1.0 / 32.0;
    opt.noise_sigma_v = 1.0 / 64.0;
    let sigma = opt.noise_sigma_v.hypot(0.25 * opt.random_jitter_sigma_s);
    let reference = 0.5 * (q((0.375 - r.threshold_v) / sigma) + q((0.625 - r.threshold_v) / sigma));
    let p = r.statistical(&opt).unwrap().bathtub[ramp_phase];
    assert!((p.one_error / reference - 1.0).abs() < 1e-5);
}

#[test]
fn contour_points_meet_their_own_tail_budget_and_caps_only_thin_output() {
    let mut r = pulse(&[0.0, -0.125, 0.25, 1.0, 0.75, 0.125, -0.25, 0.0], 3.0);
    r.step_s = 0.5;
    r.ui_s = 1.5;
    let rates = [1e-9, 0.05, 1e-4];
    let mut opt = options(&rates);
    opt.bin_width_v = 1.0 / 64.0;
    opt.noise_sigma_v = 0.0625;
    let report = r.statistical(&opt).unwrap();
    assert_eq!(report.bathtub.len(), 5);
    for (&target, eye) in rates.iter().zip(&report.eyes) {
        assert_eq!(eye.target_ber, target);
        assert_eq!(eye.contour.len(), report.bathtub.len());
        for s in &eye.contour {
            let t = report.peak_time_s + s.offset_s;
            for (one, v, sign) in [(false, s.zero_v, -1.0), (true, s.one_v, 1.0)] {
                let levels = enumerate(&r, t, one);
                let tail = levels
                    .iter()
                    .map(|x| q(sign * (x - v) / opt.noise_sigma_v))
                    .sum::<f64>()
                    / levels.len() as f64;
                assert!((tail / target - 1.0).abs() < 1e-11);
            }
        }
    }
    for cap in [0, 1, 2, 5, 6, usize::MAX] {
        opt.max_contour_points = cap;
        let thin = r.statistical(&opt).unwrap();
        assert_eq!(
            serde_json::to_vec(&thin).unwrap(),
            serde_json::to_vec(&r.statistical(&opt).unwrap()).unwrap()
        );
        assert_eq!(thin.bathtub, report.bathtub);
        for (a, b) in thin.eyes.iter().zip(&report.eyes) {
            assert_eq!((a.best, a.height_v, a.width), (b.best, b.height_v, b.width));
            let count = (cap / 2).min(b.contour.len());
            assert_eq!(a.contour.len(), count);
            if count == 1 {
                assert_eq!(a.contour[0], b.contour[b.best]);
            }
            if count >= 2 {
                assert_eq!(a.contour.first(), b.contour.first());
                assert_eq!(a.contour.last(), b.contour.last());
            }
            assert!(a.contour.iter().all(|s| b.contour.contains(s)));
        }
    }
}

#[test]
fn invalid_or_unrepresentable_requests_return_errors() {
    use ibis_si::eye::statistical::{MAX_RATES, MAX_VOLTAGE_BINS};
    let r = pulse(&[0.0, 0.25, 1.0, 0.5, 0.0], 2.0);
    for rates in [
        &[][..],
        &[0.0],
        &[-0.3],
        &[0.5],
        &[f64::NAN],
        &[0.1; MAX_RATES + 1],
    ] {
        assert!(r.statistical(&options(rates)).is_err());
    }
    let valid = options(&[0.01]);
    for value in [-1.0, f64::INFINITY, f64::NAN] {
        for opt in [
            Options {
                bin_width_v: value,
                ..valid
            },
            Options {
                random_jitter_sigma_s: value,
                ..valid
            },
            Options {
                deterministic_jitter_s: value,
                ..valid
            },
            Options {
                noise_sigma_v: value,
                ..valid
            },
        ] {
            assert!(r.statistical(&opt).is_err());
        }
    }
    for opt in [
        Options {
            bin_width_v: 0.0,
            ..valid
        },
        Options {
            bin_width_v: 1.0 / (4 * MAX_VOLTAGE_BINS) as f64,
            ..valid
        },
        Options {
            noise_sigma_v: f64::MAX,
            ..valid
        },
        Options {
            random_jitter_sigma_s: f64::MAX,
            ..valid
        },
    ] {
        assert!(r.statistical(&opt).is_err());
    }
}

#[test]
fn width_requires_both_tails_to_meet_each_requested_rate() {
    let mut r = pulse(&[0.0, 0.5, 1.0, 0.5, 0.0], 8.0);
    r.threshold_v = 0.4;
    let mut opt = options(&[0.35, 0.25, 0.01]);
    opt.noise_sigma_v = 0.2;
    let report = r.statistical(&opt).unwrap();
    // At offset -1 and +1 a one is only half a sigma above threshold.
    // The average BER passes 0.25 there, but the one-error tail exceeds it.
    for p in [&report.bathtub[3], &report.bathtub[5]] {
        assert!((p.one_error - q(0.5)).abs() < 1e-14);
        assert!(p.ber < 0.25);
    }
    assert_eq!(report.eyes[0].width.open, Some((-1.0, 1.0)));
    assert_eq!(report.eyes[0].width.width_s, 2.0);
    assert_eq!(report.eyes[1].width.open, Some((0.0, 0.0)));
    assert_eq!(report.eyes[2].width.open, None);
}

#[test]
fn displaced_sampling_time_moves_the_side_cursors_together() {
    let mut r = pulse(&[0.0, -0.25, 0.75, 1.0, 0.25, -0.5, 0.5, 0.0], 2.5);
    let mut opt = options(&[0.1]);
    opt.bin_width_v = 1.0 / 128.0;
    opt.deterministic_jitter_s = 2.75; // Cross a UI boundary in both directions.
    for threshold in [-0.25, 0.0, 0.125, 0.5, 0.875, 1.25] {
        r.threshold_v = threshold;
        let report = r.statistical(&opt).unwrap();
        for p in &report.bathtub {
            let t = report.peak_time_s + p.offset_s;
            for (one, actual) in [(false, p.zero_error), (true, p.one_error)] {
                let mut expected = 0.0;
                for offset in [-opt.deterministic_jitter_s, opt.deterministic_jitter_s] {
                    let levels = enumerate(&r, t + offset, one);
                    let errors = levels
                        .iter()
                        .filter(|&&v| if one { v <= threshold } else { v >= threshold })
                        .count();
                    expected += 0.5 * errors as f64 / levels.len() as f64;
                }
                assert_eq!(actual, expected);
            }
        }
    }
}

#[test]
fn noise_tail_can_be_much_narrower_than_the_separation_of_isi_levels() {
    // At the peak the zero levels are {-1, 0} and the one levels {0, 1}.
    // Half the patterns sit at zero. The distant rail mass gives negligible
    // error, so the limiting thresholds are ±6 sigma regardless of the gap.
    let r = pulse(&[0.0, -1.0, 1.0, 0.0], 1.0);
    let rates = [0.5 * q(6.0)];
    let mut opt = options(&rates);
    opt.noise_sigma_v = 1e-25;
    let eye = r.statistical(&opt).unwrap();
    let slice = eye.eyes[0].contour[1];
    assert_eq!(slice.offset_s, 0.0);
    assert!((slice.zero_v / opt.noise_sigma_v - 6.0).abs() < 1e-12);
    assert!((slice.one_v / opt.noise_sigma_v + 6.0).abs() < 1e-12);
}

/// Level 0/1 V pulse, one UI per sample: a main cursor and 40 side
/// cursors of 1/64 V.
fn binary_side_cursors(main: f64) -> Vec<f64> {
    let mut samples = vec![1.0 / 64.0; 41];
    samples[20] = main;
    samples
}

#[test]
fn a_conditional_error_exactly_on_the_budget_keeps_the_eye_open() {
    // 40 large side cursors and 61 of one bin each. A zero reaches the
    // threshold exactly when all large bits are set: probability 2^-40.
    let mut taps = vec![1.0 / 8192.0; 102];
    taps[..40].fill(1.0 / 64.0);
    taps[50] = 21.0 / 32.0;
    let samples: Vec<f64> = taps.iter().flat_map(|&t| [t; 3]).collect();
    let mut r = pulse(&samples, 3.0);
    r.threshold_v = 0.62;
    let budget = 0.5f64.powi(40);
    let rates = [budget, budget.next_down()];
    let mut opt = options(&rates);
    opt.bin_width_v = 1.0 / 8192.0;
    let report = r.statistical(&opt).unwrap();
    let centre = report.bathtub.len() / 2;
    for p in &report.bathtub[centre - 1..=centre + 1] {
        assert_eq!((p.zero_error, p.one_error), (budget, 0.0));
    }

    let [on, under] = &report.eyes[..] else {
        panic!("expected two eyes")
    };
    assert_eq!((on.width.open, on.width.width_s), (Some((-1.0, 1.0)), 2.0));
    assert_eq!((under.width.open, under.width.width_s), (None, 0.0));
    // On budget the zero boundary is the highest level with 39 large bits.
    // One step under it (2^-93 less) only 256 of the 2^61 small patterns of
    // the top cluster may be left out: C(61,0) + C(61,1) fit, C(61,2) do not.
    for i in centre - 1..=centre + 1 {
        assert_eq!(on.contour[i].zero_v, 39.0 / 64.0 + 61.0 / 8192.0);
        assert_eq!(under.contour[i].zero_v, 40.0 / 64.0 + 2.0 / 8192.0);
    }
}

/// Inward distance `d` from the worst level at which the noise tail of the
/// worst pattern equals that of all the others, for 40 side cursors of
/// 1/64 V: `Q(d/σ) = Σ choose(40,k) Q((k/64 − d)/σ)`, solved in logarithms.
fn balanced_distance(sigma: f64) -> f64 {
    let ln_q = |z: f64| {
        if z < 37.0 {
            q(z).ln()
        } else {
            let u = 1.0 / (z * z);
            -0.5 * z * z - (z * (2.0 * std::f64::consts::PI).sqrt()).ln()
                + (1.0 - u + 3.0 * u * u - 15.0 * u * u * u).ln()
        }
    };
    let (mut lo, mut hi) = (0.0, 1.0 / 64.0);
    for _ in 0..100 {
        let d = 0.5 * (lo + hi);
        let mut choose = 1.0;
        let mut others = 0.0;
        for k in 1..=40 {
            choose *= f64::from(41 - k) / f64::from(k);
            let z = (f64::from(k) / 64.0 - d) / sigma;
            others += choose * (ln_q(z) - ln_q(d / sigma)).exp();
        }
        if others < 1.0 {
            lo = d;
        } else {
            hi = d;
        }
    }
    lo
}

#[test]
fn gaussian_contour_resolves_tails_against_the_worst_pattern_mass() {
    let samples = binary_side_cursors(155.0 / 256.0);
    let mut r = pulse(&samples, 1.0);
    r.threshold_v = 0.615234375;
    let rates = [0.5f64.powi(40)];
    // The second noise level puts both balancing tails far below the
    // smallest positive f64.
    for sigma in [1.0 / 4096.0, 1.0 / 16384.0] {
        let mut opt = options(&rates);
        opt.bin_width_v = 1.0 / 8192.0;
        opt.noise_sigma_v = sigma;
        let report = r.statistical(&opt).unwrap();
        let eye = &report.eyes[0];
        let centre = eye.contour[eye.contour.len() / 2];
        assert_eq!(centre.offset_s, 0.0);
        let d = balanced_distance(sigma);
        assert!((centre.zero_v - (0.625 - d)).abs() < 1e-12, "{centre:?}");
        assert!(
            (centre.one_v - (155.0 / 256.0 + d)).abs() < 1e-12,
            "{centre:?}"
        );
        assert!(centre.one_v < centre.zero_v);
        assert_eq!(eye.width.open, None);
    }
    assert!((balanced_distance(1.0 / 4096.0) - 0.007798441744).abs() < 1e-12);
}

#[test]
fn timing_jitter_on_a_flat_pulse_does_not_change_the_eye() {
    // Five samples per cursor and at most 10/64 sample of jitter: the three
    // central phases see the same voltages with and without it.
    let samples: Vec<f64> = binary_side_cursors(155.0 / 256.0)
        .iter()
        .flat_map(|&t| [t; 5])
        .collect();
    let mut r = pulse(&samples, 5.0);
    r.threshold_v = 0.615234375;
    let rates = [0.5f64.powi(40)];
    let mut opt = options(&rates);
    opt.bin_width_v = 1.0 / 256.0;
    opt.noise_sigma_v = 1.0 / 4096.0;
    let still = r.statistical(&opt).unwrap();
    opt.random_jitter_sigma_s = 1.0 / 64.0;
    let jittered = r.statistical(&opt).unwrap();
    let centre = still.bathtub.len() / 2;
    for i in centre - 1..=centre + 1 {
        let (a, b) = (still.eyes[0].contour[i], jittered.eyes[0].contour[i]);
        assert!((a.zero_v - b.zero_v).abs() < 1e-12, "{a:?} {b:?}");
        assert!((a.one_v - b.one_v).abs() < 1e-12, "{a:?} {b:?}");
        assert!(b.one_v < b.zero_v);
    }
    assert_eq!(jittered.eyes[0].width.open, None);
}

#[test]
fn a_small_noise_tail_still_closes_a_threshold_on_a_voltage_level() {
    // Zeros are 0 or 0.5 V with equal mass and the threshold is 0.5 V. The
    // error is 0.25 + 0.5 Q(10): over a budget of 0.25 by the far level.
    let mut r = pulse(&[0.5, 0.5, 0.5, 1.0, 1.0, 1.0], 3.0);
    let mut opt = options(&[0.25]);
    opt.bin_width_v = 1.0 / 32.0;
    opt.noise_sigma_v = 0.05;
    let width = r.statistical(&opt).unwrap().eyes[0].width;
    assert_eq!((width.open, width.width_s), (None, 0.0));

    // Zero levels 0, 1/4, 1 and 5/4 V. Halfway between the highest two,
    // their tails cancel and the two lower levels put the error over 0.25.
    let samples: Vec<f64> = [0.25, 2.0, 1.0].iter().flat_map(|&t| [t; 3]).collect();
    r = pulse(&samples, 3.0);
    opt.noise_sigma_v = 1.0 / 16.0;
    for threshold in [0.125, 1.125] {
        r.threshold_v = threshold;
        let width = r.statistical(&opt).unwrap().eyes[0].width;
        assert_eq!((width.open, width.width_s), (None, 0.0));
    }
}

#[test]
fn half_the_mass_of_a_level_on_the_threshold_can_equal_the_budget() {
    // 39 side cursors: the zero rail tops out at 39/64 V with mass 2^-39.
    // Half of it is the budget, so the lower levels' noise tails exceed it.
    let mut taps = vec![1.0 / 64.0; 40];
    taps[20] = 1.0;
    let samples: Vec<f64> = taps.iter().flat_map(|&t| [t; 3]).collect();
    let mut r = pulse(&samples, 3.0);
    r.threshold_v = 39.0 / 64.0;
    let rates = [0.5f64.powi(40)];
    let mut opt = options(&rates);
    opt.bin_width_v = 1.0 / 64.0;
    opt.noise_sigma_v = 1.0 / 640.0;
    let width = r.statistical(&opt).unwrap().eyes[0].width;
    assert_eq!((width.open, width.width_s), (None, 0.0));
}

#[test]
fn gaussian_width_preserves_the_residual_of_almost_balanced_tails() {
    let mut taps = vec![1.0 / 2048.0; 60];
    taps.extend([31.0 / 2048.0; 39]);
    taps.insert(30, 1.0);
    let samples: Vec<f64> = taps.iter().flat_map(|&t| [t; 3]).collect();
    let mut r = pulse(&samples, 3.0);
    r.threshold_v = 1239.0 / 2048.0;
    let budget = 0.5f64.powi(40);
    let rates = [budget, budget.next_up()];
    let mut opt = options(&rates);
    opt.bin_width_v = 1.0 / 2048.0;
    opt.noise_sigma_v = 1.0 / 4096.0;
    let report = r.statistical(&opt).unwrap();

    // With all 39 large bits set, the small bits and noise are symmetric
    // about the threshold and contribute exactly 2^-40. The patterns with a
    // large bit clear add strictly positive error (about 1.52e-30 in all),
    // less than the gap between the two requested budgets.
    assert_eq!(report.eyes[0].width.open, None);
    assert_eq!(report.eyes[1].width.open, Some((-1.0, 1.0)));
}

#[test]
fn gaussian_contour_resolves_tails_when_squared_distances_overflow() {
    let samples: Vec<f64> = [0.25, 2.0, 1.0].iter().flat_map(|&t| [t; 3]).collect();
    let mut r = pulse(&samples, 3.0);
    r.threshold_v = 1.125;
    let mut opt = options(&[0.25]);
    opt.bin_width_v = 1.0 / 32.0;

    // The two nearest levels on each rail have equal mass. The other two
    // levels shift the exact boundaries toward the open eye by less than
    // one representable step at these noise amplitudes.
    for sigma in [1.0 / 16.0, 1e-200, 1e-310] {
        opt.noise_sigma_v = sigma;
        let eye = &r.statistical(&opt).unwrap().eyes[0];
        let centre = eye.contour.len() / 2;
        for slice in &eye.contour[centre - 1..=centre + 1] {
            assert!(
                (1.125..=1.125_f64.next_up()).contains(&slice.zero_v),
                "sigma {sigma:e}: {slice:?}"
            );
            assert!(
                (2.125_f64.next_down()..=2.125).contains(&slice.one_v),
                "sigma {sigma:e}: {slice:?}"
            );
        }
        assert_eq!(eye.width.open, None);
    }
}

#[test]
fn gaussian_contour_preserves_a_small_shift_from_balanced_levels() {
    let samples: Vec<f64> = [0.25, 2.0, 1.0].iter().flat_map(|&t| [t; 3]).collect();
    let mut r = pulse(&samples, 3.0);
    r.low_v = -1.125;
    r.high_v = -0.125;
    r.threshold_v = 0.0;
    let mut opt = options(&[0.25]);
    opt.bin_width_v = 1.0 / 32.0;
    opt.noise_sigma_v = 1.0 / 16.0;

    // The two nearest zero levels are at ±2σ. At zero the two farther
    // levels add (Q(14) + Q(18))/4 to the budget. The slope is -φ(2)/(2σ);
    // the voltage change is small enough that higher orders are negligible.
    let density = (-2.0_f64).exp() / (2.0 * std::f64::consts::PI).sqrt();
    let expected = opt.noise_sigma_v * (q(14.0) + q(18.0)) / (2.0 * density);
    let report = r.statistical(&opt).unwrap();
    let centre = report.bathtub.len() / 2;
    let actual = report.eyes[0].contour[centre].zero_v;
    assert!(
        (actual / expected - 1.0).abs() < 1e-12,
        "expected {expected:e}, got {actual:e}"
    );
}
