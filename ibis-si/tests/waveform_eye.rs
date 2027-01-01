use ibis_si::eye::{Error, WaveformRequest, MAX_PHASES};
use ibis_si::link::{MAX_BITS, MAX_SAMPLES};

fn request<'a>(samples: &'a [f64], bits: &'a [bool]) -> WaveformRequest<'a> {
    WaveformRequest {
        samples,
        bits,
        step_s: 1.0,
        ui_s: 4.0,
        first_sample_s: 0.5,
        alignment_delay_s: 0.5,
        skip_bits: 0,
        threshold_v: 0.5,
    }
}

#[test]
fn folds_only_complete_bits_after_startup_at_the_aligned_receiver() {
    let samples = [
        -1.0, -1.0, -1.0, -1.0, // startup one
        0.75, 0.25, 0.125, 0.25, // zero
        0.375, 0.875, 1.0, 0.875, // one
        0.625, 0.375, 0.0, 0.25, // zero
        0.375, 0.625, 0.875, 0.75,  // one
        0.625, // incomplete final zero
    ];
    let bits = [true, false, true, false, true, false];
    let mut r = request(&samples, &bits);
    r.skip_bits = 1;
    let eye = r.analyse().unwrap();
    assert_eq!((eye.first_bit, eye.ones, eye.zeros), (1, 2, 2));
    for ((p, one), zero) in eye
        .phases
        .iter()
        .zip([0.375, 0.625, 0.875, 0.75, 0.625])
        .zip([0.75, 0.375, 0.125, 0.25, 0.375])
    {
        assert_eq!(
            (p.worst_one_v, p.worst_zero_v, p.height_v),
            (one, zero, one - zero)
        );
    }
    assert_eq!(eye.phases[eye.best].offset_s, 0.0);
    assert_eq!(eye.width.open, Some((-1.0, 2.0)));
    assert_eq!(eye.width.width_s, 3.0);
    // Interpolation puts edges 1/4, 1/2, 1/2 s after boundaries 2, 3, 4.
    let edges = eye.crossings.unwrap();
    assert_eq!(edges.count, 3);
    assert_eq!(
        (edges.earliest_s, edges.latest_s, edges.spread_s),
        (0.25, 0.5, 0.25)
    );
    assert_eq!(
        serde_json::to_vec(&eye).unwrap(),
        serde_json::to_vec(&r.analyse().unwrap()).unwrap()
    );

    r.skip_bits = 0;
    assert_eq!(r.analyse().unwrap().phases[2].worst_one_v, -1.0);
    // A recording that starts at the second launch retains the same bits.
    let late_record = WaveformRequest {
        samples: &samples[4..],
        first_sample_s: r.first_sample_s + 4.0,
        ..r
    };
    assert_eq!(late_record.analyse().unwrap(), eye);
    r.skip_bits = 1;
    r.alignment_delay_s += 1.0;
    let later = r.analyse().unwrap();
    assert_eq!((later.first_bit, later.ones, later.zeros), (1, 1, 2));
    assert_eq!(later.phases[2].worst_zero_v, 0.25);

    // Only a one and the partial zero remain.
    r.alignment_delay_s = 0.5;
    r.skip_bits = 4;
    assert!(matches!(r.analyse(), Err(Error::Invalid(_))));
}

#[test]
fn fractional_ui_reads_between_recorded_samples() {
    let mut r = request(&[0., 1., 2., 3., 4., 5., 6., 7.], &[false, true, false]);
    r.ui_s = 2.5;
    r.first_sample_s = 0.0;
    r.alignment_delay_s = 0.75;
    let eye = r.analyse().unwrap();
    assert_eq!((eye.ones, eye.zeros), (1, 1));
    assert_eq!(eye.phases.len(), 5);
    for (i, p) in eye.phases.iter().enumerate() {
        assert_eq!(p.offset_s, i as f64 - 2.0);
        assert_eq!((p.worst_zero_v, p.worst_one_v), (i as f64, 2.5 + i as f64));
    }
    assert_eq!(eye.best, 2); // same height at every phase
}

#[test]
fn retains_a_bit_ending_at_the_last_sample_at_either_time_scale() {
    let bits = [false, false, false, true];
    // At 3 ps, a UI of six steps rounds slightly above six when divided back.
    for (step, steps_per_ui) in [(1.0, 2), (10e-12, 2), (1.0, 6), (3e-12, 6)] {
        let mut samples = vec![0.; bits.len() * steps_per_ui + 1];
        samples[3 * steps_per_ui + 1..].fill(1.);
        let r = WaveformRequest {
            first_sample_s: 0.0,
            alignment_delay_s: 0.0,
            step_s: step,
            ui_s: steps_per_ui as f64 * step,
            ..request(&samples, &bits)
        };
        let eye = r.analyse().unwrap();
        assert_eq!((eye.first_bit, eye.ones, eye.zeros), (0, 1, 3));
        assert_eq!(eye.phases.len(), steps_per_ui + 1);
        assert_eq!(eye.phases.last().unwrap().worst_one_v, 1.0);
    }
}

#[test]
fn a_sample_on_the_threshold_stays_closed_at_either_time_scale() {
    let mut r = request(&[0., 0., 0.5, 1., 1.], &[false, true]);
    r.first_sample_s = 0.0;
    r.alignment_delay_s = 0.0;
    for step in [1.0, 10e-12] {
        r.step_s = step;
        r.ui_s = 2.0 * step;
        let eye = r.analyse().unwrap();
        assert_eq!(eye.phases[0].worst_one_v, 0.5);
        assert_eq!((eye.width.open, eye.width.width_s), (Some((0.0, 0.0)), 0.0));
    }
}

#[test]
fn crossing_window_stays_half_open_at_either_time_scale() {
    let mut r = request(&[0., 0., 0., 0., 1., 1.], &[false, true]);
    r.first_sample_s = 0.0;
    for step in [1.0, 100e-12] {
        r.step_s = step;
        r.ui_s = 2.0 * step;
        r.alignment_delay_s = 0.5 * step;
        // This rise is at the second bit's centre and belongs outside the window.
        assert_eq!(r.analyse().unwrap().crossings, None);

        // The first bit's centre is the included end of the same window.
        let left = WaveformRequest {
            samples: &[0., 0., 1., 1., 1., 1.],
            ..r
        };
        let edge = left.analyse().unwrap().crossings.unwrap();
        assert_eq!(
            (edge.count, edge.earliest_s, edge.latest_s),
            (1, -step, -step)
        );
    }
}

#[test]
fn crossing_spread_counts_one_directional_crossing_per_transition() {
    let mut samples = [0.; 25];
    // A wrong-direction fall at 4.5, a rise at 5.5, then a fall and
    // another rise. Only the first rise belongs to the transition at 8.
    samples[..5].fill(1.0);
    samples[6] = 1.0;
    samples[9..15].fill(1.0);
    samples[15..17].fill(0.5); // hits threshold and leaves via a plateau
    let mut r = request(&samples, &[false, true, false]);
    r.ui_s = 8.0;
    let one = r.analyse().unwrap().crossings.unwrap();
    assert_eq!((one.count, one.earliest_s, one.spread_s), (1, -2.5, 0.0));
    r.skip_bits = 1;
    assert_eq!(r.analyse().unwrap().crossings, None);
}

#[test]
fn rejects_oversized_input_and_phase_grids() {
    let samples = vec![0.; MAX_SAMPLES + 1];
    let bits = vec![false; MAX_BITS + 1];
    assert_eq!(
        request(&samples, &[false, true]).analyse(),
        Err(Error::SampleLimit)
    );
    assert_eq!(request(&[0., 1.], &bits).analyse(), Err(Error::BitLimit));
    let mut r = request(&[0., 1.], &[false, true]);
    r.ui_s = MAX_PHASES as f64;
    assert_eq!(r.analyse(), Err(Error::PhaseLimit));
}

#[test]
fn equal_height_and_width_ties_choose_the_earlier_phase() {
    let mut r = request(
        &[0.5, 0.1, 0.2, 0.1, 0.5, 0.9, 0.5, 0.9, 0.4],
        &[false, true],
    );
    let eye = r.analyse().unwrap();
    assert_eq!(eye.phases[eye.best].offset_s, -1.0);
    assert_eq!(
        (eye.width.width_s, eye.width.open),
        (0.0, Some((-1.0, -1.0)))
    );
    r.threshold_v = 1.0;
    let closed = r.analyse().unwrap();
    assert_eq!((closed.width.width_s, closed.width.open), (0.0, None));
}

#[test]
fn superposed_pattern_envelopes_equal_or_bound_peak_distortion() {
    use ibis_si::eye::{statistical::Options, Request};
    use ibis_si::pattern::{Polynomial, Prbs};

    // Four samples/UI. The peak is at 6, so phases 4..=8 can see only
    // the previous two bits, the main bit and its successor (end taps zero).
    let taps = [
        0., -0.125, 0., 0.25, 0.5, 0.875, 1., 0.75, 0.5, 0.125, -0.125, -0.25, 0., 0.125, 0.0625,
        0., 0.,
    ];
    let pulse = Request {
        samples: &taps,
        ui_s: 4.0,
        step_s: 1.0,
        low_v: -0.25,
        high_v: 1.25,
        threshold_v: 0.5,
    };
    let worst = pulse.analyse().unwrap();
    assert_eq!(worst.peak_time_s, 6.0);

    // Form the complete trace at integer sample times by adding the
    // response of every launched one, including the trailing bit.
    let fold = |bits: &[bool]| {
        let mut trace = vec![pulse.low_v; 4 * (bits.len() - 2) + 8 + 1];
        for (k, &one) in bits.iter().enumerate() {
            if one {
                for (v, tap) in trace[4 * k..].iter_mut().zip(taps) {
                    *v += (pulse.high_v - pulse.low_v) * tap;
                }
            }
        }
        WaveformRequest {
            samples: &trace,
            bits,
            first_sample_s: 0.,
            step_s: pulse.step_s,
            ui_s: pulse.ui_s,
            threshold_v: pulse.threshold_v,
            alignment_delay_s: worst.peak_time_s - pulse.ui_s / 2.,
            skip_bits: 2,
        }
        .analyse()
        .unwrap()
    };
    let mut contexts = vec![false; 2];
    for word in 0..16 {
        contexts.extend((0..4).map(|i| word & (1 << i) != 0));
    }
    contexts.push(false);
    let all = fold(&contexts);
    assert_eq!(all.ones + all.zeros, contexts.len() - 3);
    let bits: Vec<_> = Prbs::new(Polynomial::Prbs7, 5).unwrap().take(16).collect();
    let prbs = fold(&bits);

    // 1 pV allows for the different summation orders. All offsets and
    // widths are integer sample spacings and must agree exactly.
    const TOL_V: f64 = 1e-12;
    assert_eq!(all.phases.len(), worst.phases.len());
    assert_eq!(prbs.phases.len(), worst.phases.len());
    for ((a, b), p) in all.phases.iter().zip(&worst.phases).zip(&prbs.phases) {
        assert_eq!(a.offset_s, b.offset_s);
        assert_eq!(p.offset_s, b.offset_s);
        assert!((a.worst_one_v - b.worst_one_v).abs() < TOL_V, "{a:?} {b:?}");
        assert!(
            (a.worst_zero_v - b.worst_zero_v).abs() < TOL_V,
            "{a:?} {b:?}"
        );
        assert!((a.height_v - b.height_v).abs() < TOL_V, "{a:?} {b:?}");
        assert!(p.height_v >= b.height_v - TOL_V, "{p:?} {b:?}");
    }
    // This short PRBS misses a limiting context one sample before the peak.
    assert!(prbs.phases[1].height_v > worst.phases[1].height_v + TOL_V);
    assert_eq!(all.best, worst.best);
    assert_eq!(all.width, worst.width);
    assert!(all.width.width_s > 0.);

    // Each of the 16 four-bit contexts is more likely than this BER.
    // With no noise or jitter, the contour must trace the measured extrema.
    let report = pulse
        .statistical(&Options {
            bers: &[1e-6],
            bin_width_v: 1.0 / 64.0,
            noise_sigma_v: 0.0,
            random_jitter_sigma_s: 0.0,
            deterministic_jitter_s: 0.0,
            max_contour_points: 2 * all.phases.len(),
        })
        .unwrap();
    let eye = &report.eyes[0];
    assert_eq!((eye.best, eye.width), (all.best, all.width));
    assert_eq!(eye.contour.len(), all.phases.len());
    for (slice, phase) in eye.contour.iter().zip(&all.phases) {
        assert_eq!(slice.offset_s, phase.offset_s);
        assert!((slice.one_v - phase.worst_one_v).abs() < TOL_V);
        assert!((slice.zero_v - phase.worst_zero_v).abs() < TOL_V);
    }
}
