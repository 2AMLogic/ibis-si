//! Equalization against superposition, closed forms, hand-computed values,
//! an exhaustive loop and an ngspice run of an equivalent circuit.

use ibis_si::equalize::{
    Ctle, Dfe, Error, Ffe, Objective, Request, Search, MAX_CASES, MAX_POLES, MAX_SAMPLES, MAX_TAPS,
};
use ibis_si::eye::{self, Pattern, Width};

mod common;

use common::{measured, ngspice};

const TOL: f64 = 1e-12;
const TAU: f64 = 2.0 * std::f64::consts::PI;

fn ffe(pre: &[f64], main: f64, post: &[f64]) -> Ffe {
    Ffe {
        pre: pre.to_vec(),
        main,
        post: post.to_vec(),
    }
}

fn ctle(dc_gain: f64, zeros: &[f64], poles: &[f64]) -> Ctle {
    Ctle {
        dc_gain,
        zeros: zeros.to_vec(),
        poles: poles.to_vec(),
    }
}

fn dfe(post_cursors: usize, tap_limit: f64) -> Dfe {
    Dfe {
        post_cursors,
        tap_limit,
    }
}

fn none() -> Dfe {
    dfe(0, 0.0)
}

fn request<'a>(
    samples: &'a [f64],
    step_s: f64,
    ui_s: f64,
    transmit: &'a Ffe,
    receive: &'a Ctle,
    feedback: &'a Dfe,
) -> Request<'a> {
    Request {
        samples,
        step_s,
        ui_s,
        low_v: 0.0,
        high_v: 1.0,
        threshold_v: 0.5,
        transmit,
        receive,
        feedback,
        peak_swing: 4.0,
    }
}

fn plain(samples: &[f64], step_s: f64, ui_s: f64) -> eye::Request<'_> {
    eye::Request {
        samples,
        step_s,
        ui_s,
        low_v: 0.0,
        high_v: 1.0,
        threshold_v: 0.5,
    }
}

/// The test's own piecewise-linear pulse at a fractional sample index:
/// linear between samples, zero outside the record.
fn pulse_at(samples: &[f64], pos: f64) -> f64 {
    let last = (samples.len() - 1) as f64;
    if !(0.0..=last).contains(&pos) {
        return 0.0;
    }
    let i = pos.floor();
    if i == pos {
        return samples[pos as usize];
    }
    let fraction = pos - i;
    samples[i as usize] * (1.0 - fraction) + samples[i as usize + 1] * fraction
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

#[test]
fn identity_settings_give_the_present_eye_bit_for_bit() {
    let (transmit, receive, feedback) = (ffe(&[], 1.0, &[]), ctle(1.0, &[], &[]), none());
    for (n, step, ui) in [
        (20usize, 1.0, 4.0),
        (25, 0.5, 1.0),
        (13, 1.0, 2.5),
        (41, 1e-12, 3.2e-12),
    ] {
        let samples = hump(n);
        for (low_v, high_v) in [(0.0, 1.0), (0.3, 1.1)] {
            let mut r = request(&samples, step, ui, &transmit, &receive, &feedback);
            (r.low_v, r.high_v) = (low_v, high_v);
            let mut expected = plain(&samples, step, ui);
            (expected.low_v, expected.high_v) = (low_v, high_v);
            let expected = expected.analyse().unwrap();
            let report = r.analyse().unwrap();
            assert_eq!(report.eye, expected, "n {n}, step {step}, ui {ui}");
            assert_eq!(
                serde_json::to_vec(&report.eye).unwrap(),
                serde_json::to_vec(&expected).unwrap()
            );
            assert_eq!(report.origin_s, 0.0);
            assert_eq!(report.samples, n);
            assert!(report.feedback_taps.is_empty());
            let record = r.equalize().unwrap();
            assert_eq!(record.samples, samples);
            assert_eq!((record.step_s, record.origin_s), (step, 0.0));
        }
    }
}

#[test]
fn two_tap_transmit_filter_cancels_a_geometric_tail_exactly() {
    // Cursors 1, a, a^2, ... for exactly representable a, one or two samples
    // per unit interval. The tap -a takes a times the previous cursor off
    // each one, leaving exactly zero.
    let cursors = 10;
    for (a, per_ui) in [(0.5, 1usize), (0.25, 1), (0.5, 2)] {
        let mut samples = Vec::new();
        let mut cursor = 1.0;
        for _ in 0..cursors {
            samples.extend([cursor; 8][..per_ui].iter().copied());
            cursor *= a;
        }
        let n = samples.len();
        let (transmit, receive, feedback) = (ffe(&[], 1.0, &[-a]), ctle(1.0, &[], &[]), none());
        let r = request(&samples, 1.0, per_ui as f64, &transmit, &receive, &feedback);
        let record = r.equalize().unwrap();
        assert_eq!(record.samples.len(), n + per_ui);
        assert_eq!(&record.samples[..per_ui], vec![1.0; per_ui].as_slice());
        assert!(
            record.samples[per_ui..n].iter().all(|&y| y == 0.0),
            "a {a}, per_ui {per_ui}: {:?}",
            &record.samples[per_ui..n]
        );
        // The input record ends before the tail does: the cursor it would
        // have cancelled keeps -a times the final input sample.
        let mut residual = 1.0;
        for _ in 0..cursors - 1 {
            residual *= a;
        }
        assert_eq!(record.samples[n..], vec![-a * residual; per_ui]);

        // That residual is the only interference left: a post-cursor ten
        // unit intervals on, at the centre of the phase window.
        let report = r.analyse().unwrap();
        assert_eq!(report.origin_s, 0.0);
        assert_eq!(report.samples, n + per_ui);
        let best = &report.eye.phases[report.eye.best];
        assert_eq!(best.offset_s, 0.0);
        assert_eq!(best.worst_one_v, 1.0 - a * residual);
        assert_eq!(best.worst_zero_v, 0.0);
        assert_eq!(
            report.eye.worst_one,
            Pattern {
                bits: vec![0, cursors as i64]
            }
        );
        assert_eq!(report.eye.worst_zero, Pattern { bits: vec![] });
    }
}

#[test]
fn transmit_filter_matches_a_superposition_of_shifted_copies() {
    // Two and a half samples per unit interval: the copies fall between
    // samples. The record starts two unit intervals, five samples, before
    // the input and ends five samples after its last sample.
    let (step, ui) = (1.0, 2.5);
    let samples = hump(17);
    let filter = ffe(&[0.2, -0.1], 1.0, &[-0.3, 0.05]);
    let (flat, open) = (ctle(1.0, &[], &[]), none());
    let r = request(&samples, step, ui, &filter, &flat, &open);
    let record = r.equalize().unwrap();
    assert_eq!(record.origin_s, -5.0);
    assert_eq!(record.samples.len(), 27);
    for (i, &y) in record.samples.iter().enumerate() {
        let t = i as f64 - 5.0;
        let expected = 0.2 * pulse_at(&samples, t + 5.0) - 0.1 * pulse_at(&samples, t + 2.5)
            + pulse_at(&samples, t)
            - 0.3 * pulse_at(&samples, t - 2.5)
            + 0.05 * pulse_at(&samples, t - 5.0);
        assert!((y - expected).abs() < TOL, "sample {i}: {y} vs {expected}");
    }
    // The eye is the eye of that record.
    let report = r.analyse().unwrap();
    assert_eq!(
        report.eye,
        plain(&record.samples, step, ui).analyse().unwrap()
    );
    assert_eq!(report.origin_s, -5.0);
    assert_eq!(report.samples, 27);

    // The peak swing is 1 + 0.25 + 0.5 + 0.25 = 2: at the limit it passes,
    // below it the request is rejected before anything is computed.
    let taps = ffe(&[0.25], 1.0, &[0.5, 0.25]);
    let mut r = request(&samples, step, ui, &taps, &flat, &open);
    r.peak_swing = 2.0;
    assert!(r.analyse().is_ok());
    r.peak_swing = 1.5;
    assert_eq!(r.analyse(), Err(Error::PeakSwing));
    assert_eq!(r.equalize(), Err(Error::PeakSwing));
}

#[test]
fn receive_filter_step_response_matches_its_closed_form() {
    let (transmit, feedback) = (ffe(&[], 1.0, &[]), none());
    // One step per 5 ps.
    let (step, n) = (5e-12, 200);

    // Zero at 2 GHz and pole at 6 GHz with DC gain 0.25: the gain is 0.75
    // at high frequency, and the step response 0.25 + 0.5 exp(-2 pi 6 GHz t).
    let single = ctle(0.25, &[2e9], &[6e9]);
    let w = TAU * 6e9;
    let step_response = |t: f64| 0.25 + 0.5 * (-w * t).exp();
    let step_input = vec![1.0; n];
    let r = request(&step_input, step, 20e-12, &transmit, &single, &feedback);
    let record = r.equalize().unwrap();
    // The ring is ln(1e12) time constants of the pole, 146.6 steps.
    let ring = 147;
    assert_eq!(record.samples.len(), n + ring);
    // The record ends at its last sample, where the input drops back to
    // zero, and the ring is the response to that drop.
    let end = (n - 1) as f64 * step;
    let mut worst = 0.0_f64;
    for (i, &y) in record.samples.iter().enumerate() {
        let t = i as f64 * step;
        let drop = if t > end { step_response(t - end) } else { 0.0 };
        worst = worst.max((y - (step_response(t) - drop)).abs());
    }
    assert!(worst < 1e-13, "worst {worst:e} V");
    assert!((record.samples[n - 1] - step_response(end)).abs() < 1e-13);
    assert!(record.samples[n + ring - 1].abs() < 1e-12);

    // Any other piecewise-linear input: against the filter's differential
    // equation dx/dt = wp (u - x) integrated in fine fourth-order
    // Runge-Kutta steps, over a record that ends off zero so the ring
    // answers a drop.
    let input = hump(40);
    let r = request(&input, step, 20e-12, &transmit, &single, &feedback);
    let record = r.equalize().unwrap();
    let integrated = integrated(&input, step, w, record.samples.len());
    let mut worst = 0.0_f64;
    for (y, x) in record.samples.iter().zip(&integrated) {
        worst = worst.max((y - x).abs());
    }
    assert!(worst < 1e-12, "worst {worst:e} V");

    // Two poles at 3 and 8 GHz, no zero, DC gain 0.6: the textbook response
    // 0.6 (1 - (w2 e^{-w1 t} - w1 e^{-w2 t}) / (w2 - w1)).
    let (w1, w2) = (TAU * 3e9, TAU * 8e9);
    let double = ctle(0.6, &[], &[3e9, 8e9]);
    let r = request(&step_input, step, 20e-12, &transmit, &double, &feedback);
    let record = r.equalize().unwrap();
    // The ring follows the slower pole: ln(1e12) / (2 pi 3 GHz) = 293.2 steps.
    assert_eq!(record.samples.len(), n + 294);
    let two_pole = |t: f64| 0.6 * (1.0 - (w2 * (-w1 * t).exp() - w1 * (-w2 * t).exp()) / (w2 - w1));
    let mut worst = 0.0_f64;
    for (i, &y) in record.samples[..n].iter().enumerate() {
        worst = worst.max((y - two_pole(i as f64 * step)).abs());
    }
    assert!(worst < 1e-13, "worst {worst:e} V");
    // In the ring the step has dropped back to zero, so the response is the
    // step less the step 999 ps later.
    let end = (n - 1) as f64 * step;
    let mut worst = 0.0_f64;
    for (i, &y) in record.samples[n..].iter().enumerate() {
        let t = (n + i) as f64 * step;
        let expected = two_pole(t) - two_pole(t - end);
        worst = worst.max((y - expected).abs());
    }
    assert!(worst < 1e-13, "worst {worst:e} V");

    // The first sample is the high-frequency gain: no state has moved yet.
    assert_eq!(record.samples[0], 0.0);
    assert!(
        (request(&step_input, step, 20e-12, &transmit, &single, &feedback)
            .equalize()
            .unwrap()
            .samples[0]
            - 0.75)
            .abs()
            < 1e-15
    );
}

#[test]
fn feedback_taps_remove_post_cursors_and_leave_the_remainder_at_the_limit() {
    // Main cursor 1 at sample 1, post-cursors 0.5 and -0.25 after it.
    let samples = [0.0, 1.0, 0.5, -0.25, 0.0, 0.0];
    let (transmit, receive) = (ffe(&[], 1.0, &[]), ctle(1.0, &[], &[]));

    // Without feedback the post-cursors leave a height of 0.25 at the centre.
    let plain = request(&samples, 1.0, 1.0, &transmit, &receive, &none())
        .analyse()
        .unwrap();
    assert_eq!(plain.eye.phases[1].height_v, 0.25);

    // Two taps take both post-cursors off exactly at the centre, and are
    // subtracted unchanged at every other phase.
    let full = dfe(2, 1.0);
    let r = request(&samples, 1.0, 1.0, &transmit, &receive, &full);
    let report = r.analyse().unwrap();
    assert_eq!(report.feedback_taps, [0.5, -0.25]);
    let rows: Vec<_> = report
        .eye
        .phases
        .iter()
        .map(|p| (p.offset_s, p.worst_one_v, p.worst_zero_v, p.height_v))
        .collect();
    assert_eq!(
        rows,
        [
            (-1.0, -0.25, 1.25, -1.5),
            (0.0, 1.0, 0.0, 1.0),
            (1.0, -0.25, 1.25, -1.5)
        ]
    );
    assert_eq!(report.eye.best, 1);
    assert_eq!(report.eye.worst_one, Pattern { bits: vec![0] });
    assert_eq!(report.eye.worst_zero, Pattern { bits: vec![] });

    // A tap held to 0.3 leaves the remainder 0.2, which now hurts a zero;
    // the other tap, inside the limit, still removes its cursor.
    let clamped = dfe(2, 0.3);
    let report = request(&samples, 1.0, 1.0, &transmit, &receive, &clamped)
        .analyse()
        .unwrap();
    assert_eq!(report.feedback_taps, [0.3, -0.25]);
    let best = &report.eye.phases[report.eye.best];
    assert_eq!(best.offset_s, 0.0);
    assert_eq!(
        (best.worst_one_v, best.worst_zero_v, best.height_v),
        (1.0, 0.2, 0.8)
    );
    assert_eq!(report.eye.worst_one, Pattern { bits: vec![0] });
    assert_eq!(report.eye.worst_zero, Pattern { bits: vec![1] });

    // More taps than the record has post-cursors read zero, and a limit of
    // zero leaves the eye as it was, with taps of positive zero.
    let report = request(&samples, 1.0, 1.0, &transmit, &receive, &dfe(5, 1.0))
        .analyse()
        .unwrap();
    assert_eq!(report.feedback_taps, [0.5, -0.25, 0.0, 0.0, 0.0]);
    let report = request(&samples, 1.0, 1.0, &transmit, &receive, &dfe(2, 0.0))
        .analyse()
        .unwrap();
    assert_eq!(report.feedback_taps, [0.0, 0.0]);
    assert_eq!(report.eye, plain.eye);
    assert_eq!(
        serde_json::to_vec(&report.feedback_taps).unwrap(),
        b"[0.0,0.0]"
    );

    // Two samples per unit interval: the taps read cursors two samples
    // apart, so the first is the -0.25 at sample 3, not the 0.5 at sample 2.
    let sparse = dfe(3, 1.0);
    let report = request(&samples, 1.0, 2.0, &transmit, &receive, &sparse)
        .analyse()
        .unwrap();
    assert_eq!(report.feedback_taps, [-0.25, 0.0, 0.0]);
}

#[test]
fn attenuating_filter_keeps_the_zero_level_and_moves_the_one_level() {
    // An ideal pulse four samples per unit interval through a filter of DC
    // gain 0.5 and no pole: the one level is 0.5, not 1, and the zero level
    // stays at 0. The height is 0.5 whatever the threshold says.
    let per_ui = 4;
    let mut samples = vec![0.0; per_ui];
    samples.extend(vec![1.0; per_ui]);
    samples.extend(vec![0.0; 2 * per_ui]);
    let (transmit, feedback) = (ffe(&[], 1.0, &[]), none());
    let half = ctle(0.5, &[], &[]);
    for (low_v, high_v, threshold_v, open) in [
        (0.0, 1.0, 0.5, None),
        (0.0, 1.0, 0.4, Some((-2.0, 1.0))),
        (0.2, 1.2, 0.6, Some((-2.0, 1.0))),
        (0.2, 1.2, 0.7, None),
    ] {
        let mut r = request(&samples, 1.0, per_ui as f64, &transmit, &half, &feedback);
        (r.low_v, r.high_v, r.threshold_v) = (low_v, high_v, threshold_v);
        let report = r.analyse().unwrap();
        let best = &report.eye.phases[report.eye.best];
        assert_eq!(best.offset_s, 0.0);
        assert_eq!(best.cursor_v, 0.5 * (high_v - low_v));
        assert_eq!(best.worst_one_v, low_v + 0.5 * (high_v - low_v));
        assert_eq!(best.worst_zero_v, low_v);
        assert_eq!(best.height_v, best.worst_one_v - best.worst_zero_v);
        assert!((best.height_v - 0.5 * (high_v - low_v)).abs() < 1e-15);
        assert_eq!(
            report.eye.width,
            Width {
                threshold_v,
                width_s: open.map_or(0.0, |_| 3.0),
                open,
            },
            "threshold {threshold_v}"
        );
    }
}

#[test]
fn search_matches_an_exhaustive_loop_and_breaks_ties_in_grid_order() {
    let (step, ui) = (1.0, 4.0);
    let samples = hump(30);
    let identity = ffe(&[], 1.0, &[]);
    let transmits = [
        identity.clone(),
        ffe(&[0.1], 1.0, &[-0.2, 0.05]),
        ffe(&[], 1.0, &[-0.3]),
        ffe(&[0.3, 0.2], 1.0, &[0.4]),
    ];
    let receives = [
        ctle(1.0, &[], &[]),
        ctle(0.9, &[0.02], &[0.05]),
        ctle(0.9, &[0.02], &[0.05]),
    ];
    let feedbacks = [none(), dfe(1, 0.5), dfe(3, 0.1)];

    for objective in [Objective::Height, Objective::Width] {
        let search = Search {
            transmits: &transmits,
            receives: &receives,
            feedbacks: &feedbacks,
            peak_swing: 1.5,
            objective,
            ..search_of(&samples, step, ui)
        };
        let result = search.run().unwrap();
        // The fourth transmit filter is over the peak swing with every
        // receive filter and feedback stage: nine cases rejected.
        assert_eq!(
            (result.objective, result.cases_tried, result.rejected),
            (objective, 36, 9)
        );
        let measure = |report: &ibis_si::equalize::Report| match objective {
            Objective::Height => report.eye.phases[report.eye.best].height_v,
            Objective::Width => report.eye.width.width_s,
        };

        // The loop over the grid, taking a later case only when strictly
        // better.
        let mut best: Option<(usize, usize, usize, f64)> = None;
        let mut rejected = 0;
        for (t, transmit) in transmits.iter().enumerate() {
            for (r, receive) in receives.iter().enumerate() {
                for (f, feedback) in feedbacks.iter().enumerate() {
                    let mut request = request(&samples, step, ui, transmit, receive, feedback);
                    request.peak_swing = 1.5;
                    let value = match request.analyse() {
                        Err(Error::PeakSwing) => {
                            rejected += 1;
                            continue;
                        }
                        Ok(report) => measure(&report),
                        Err(error) => panic!("{error}"),
                    };
                    if best.is_none_or(|(_, _, _, v)| value > v) {
                        best = Some((t, r, f, value));
                    }
                }
            }
        }
        assert_eq!(rejected, 9);
        let (t, r, f, value) = best.unwrap();
        let found = result.best.clone().unwrap();
        assert_eq!(
            (found.transmit, found.receive, found.feedback),
            (t, r, f),
            "{objective:?}"
        );
        assert_eq!(measure(&found.report), value);
        assert!(found.transmit < 3);
        assert_eq!(result.best.as_ref().unwrap().report, found.report);
        let json = serde_json::to_value(&result).unwrap();
        assert_eq!(json["objective"], serde_json::to_value(objective).unwrap());
        assert_eq!(json["best"]["transmit"], t);
        assert_eq!(json["best"]["receive"], r);
        assert_eq!(json["best"]["feedback"], f);
        assert_eq!(json["rejected"], 9);
    }

    // Ties go to the earliest case, in either order: two equal receive
    // filters, for both objectives.
    for objective in [Objective::Height, Objective::Width] {
        for pair in [
            [receives[1].clone(), receives[2].clone()],
            [receives[2].clone(), receives[1].clone()],
        ] {
            let search = Search {
                transmits: &transmits[..1],
                receives: &pair,
                feedbacks: &feedbacks[..1],
                objective,
                ..search_of(&samples, step, ui)
            };
            let result = search.run().unwrap();
            assert_eq!(result.cases_tried, 2);
            assert_eq!(result.best.as_ref().unwrap().receive, 0);
        }
    }

    // Two transmit filters with the same width and different heights: for
    // width the earlier case wins whichever has the taller eye, and for
    // height the taller eye wins.
    let tiny = ffe(&[], 1.0, &[-0.001]);
    let opening = |transmit: &Ffe| {
        let report = request(&samples, step, ui, transmit, &receives[0], &feedbacks[0])
            .analyse()
            .unwrap();
        (
            report.eye.width.width_s,
            report.eye.phases[report.eye.best].height_v,
        )
    };
    let (plain_width, plain_height) = opening(&identity);
    let (tiny_width, tiny_height) = opening(&tiny);
    assert_eq!(plain_width, tiny_width);
    assert_ne!(plain_height, tiny_height);
    for (order, (plain_at, tiny_at)) in [
        ([identity.clone(), tiny.clone()], (0, 1)),
        ([tiny.clone(), identity.clone()], (1, 0)),
    ] {
        let taller = if tiny_height > plain_height {
            tiny_at
        } else {
            plain_at
        };
        for (objective, expected) in [(Objective::Width, 0), (Objective::Height, taller)] {
            let search = Search {
                transmits: &order,
                receives: &receives[..1],
                feedbacks: &feedbacks[..1],
                objective,
                ..search_of(&samples, step, ui)
            };
            assert_eq!(
                search.run().unwrap().best.unwrap().transmit,
                expected,
                "{objective:?}, plain at {plain_at}"
            );
        }
    }

    // The case limit is on the grid's size, and is checked before any case
    // runs. A grid of exactly the limit is all ties, so the first wins.
    let over = vec![identity.clone(); MAX_CASES + 1];
    let search = Search {
        transmits: &over,
        receives: &receives[..1],
        feedbacks: &feedbacks[..1],
        ..search_of(&samples, step, ui)
    };
    assert_eq!(search.run(), Err(Error::CaseLimit));
    let fits = vec![identity; MAX_CASES];
    let search = Search {
        transmits: &fits,
        receives: &receives[..1],
        feedbacks: &feedbacks[..1],
        ..search_of(&samples, step, ui)
    };
    let result = search.run().unwrap();
    assert_eq!((result.cases_tried, result.rejected), (MAX_CASES, 0));
    assert_eq!(result.best.unwrap().transmit, 0);

    // An empty list has no case and no best.
    let search = Search {
        transmits: &[],
        receives: &receives,
        feedbacks: &feedbacks,
        ..search_of(&samples, step, ui)
    };
    let result = search.run().unwrap();
    assert_eq!((result.cases_tried, result.rejected), (0, 0));
    assert!(result.best.is_none());
}

/// The fields every search in this file shares.
fn search_of<'a>(samples: &'a [f64], step_s: f64, ui_s: f64) -> Search<'a> {
    Search {
        samples,
        step_s,
        ui_s,
        low_v: 0.0,
        high_v: 1.0,
        threshold_v: 0.5,
        transmits: &[],
        receives: &[],
        feedbacks: &[],
        peak_swing: 4.0,
        objective: Objective::Height,
    }
}

#[test]
fn invalid_input_is_an_error_not_a_panic() {
    use Error::Invalid;
    let samples = hump(12);
    let (step, ui) = (1.0, 2.5);
    let (transmit, receive, feedback) = (ffe(&[], 1.0, &[]), ctle(1.0, &[], &[]), none());
    let too_many_poles = vec![1e9; MAX_POLES + 1];
    let taps = Error::TapLimit;
    let poles = Error::PoleLimit;
    let zero_frequency = Invalid("zeros must be finite positive frequencies");
    let pole_frequency = Invalid("poles must be finite positive frequencies");
    let tap_limit = Invalid("tap_limit must be finite and not negative");
    let swing = Invalid("peak_swing must be finite and positive");
    let cases = vec![
        (
            ffe(&[], f64::NAN, &[]),
            receive.clone(),
            feedback.clone(),
            4.0,
            Invalid("transmit taps must be finite"),
        ),
        (
            ffe(&[], 1.0, &[f64::INFINITY]),
            receive.clone(),
            feedback.clone(),
            4.0,
            Invalid("transmit taps must be finite"),
        ),
        (
            Ffe {
                pre: vec![0.0; MAX_TAPS],
                main: 1.0,
                post: vec![],
            },
            receive.clone(),
            feedback.clone(),
            4.0,
            taps,
        ),
        (
            transmit.clone(),
            ctle(f64::NAN, &[], &[]),
            feedback.clone(),
            4.0,
            Invalid("dc_gain must be finite"),
        ),
        (
            transmit.clone(),
            ctle(1.0, &[1e9], &[]),
            feedback.clone(),
            4.0,
            Invalid("a receive filter has at most as many zeros as poles"),
        ),
        (
            transmit.clone(),
            ctle(1.0, &[], &too_many_poles),
            feedback.clone(),
            4.0,
            poles,
        ),
        (
            transmit.clone(),
            ctle(1.0, &[0.0], &[1e9]),
            feedback.clone(),
            4.0,
            zero_frequency,
        ),
        (
            transmit.clone(),
            ctle(1.0, &[-1e9], &[1e9]),
            feedback.clone(),
            4.0,
            zero_frequency,
        ),
        (
            transmit.clone(),
            ctle(1.0, &[f64::NAN], &[1e9]),
            feedback.clone(),
            4.0,
            zero_frequency,
        ),
        (
            transmit.clone(),
            ctle(1.0, &[f64::INFINITY], &[1e9]),
            feedback.clone(),
            4.0,
            zero_frequency,
        ),
        (
            transmit.clone(),
            ctle(1.0, &[], &[0.0]),
            feedback.clone(),
            4.0,
            pole_frequency,
        ),
        (
            transmit.clone(),
            ctle(1.0, &[], &[-1e9]),
            feedback.clone(),
            4.0,
            pole_frequency,
        ),
        (
            transmit.clone(),
            ctle(1.0, &[], &[f64::INFINITY]),
            feedback.clone(),
            4.0,
            pole_frequency,
        ),
        (
            transmit.clone(),
            ctle(1.0, &[1e9], &[3e9, 3e9]),
            feedback.clone(),
            4.0,
            Invalid("poles must be distinct"),
        ),
        (
            transmit.clone(),
            receive.clone(),
            dfe(MAX_TAPS + 1, 1.0),
            4.0,
            taps,
        ),
        (
            transmit.clone(),
            receive.clone(),
            dfe(2, -0.1),
            4.0,
            tap_limit,
        ),
        (
            transmit.clone(),
            receive.clone(),
            dfe(2, f64::NAN),
            4.0,
            tap_limit,
        ),
        (
            transmit.clone(),
            receive.clone(),
            dfe(2, f64::INFINITY),
            4.0,
            tap_limit,
        ),
        (
            transmit.clone(),
            receive.clone(),
            feedback.clone(),
            0.0,
            swing,
        ),
        (
            transmit.clone(),
            receive.clone(),
            feedback.clone(),
            f64::INFINITY,
            swing,
        ),
        (
            transmit.clone(),
            receive.clone(),
            feedback.clone(),
            f64::NAN,
            swing,
        ),
    ];
    assert_eq!(cases.len(), 21);
    for (transmit, receive, feedback, peak_swing, expected) in cases {
        let r = request_with(
            &samples, step, ui, &transmit, &receive, &feedback, peak_swing,
        );
        assert_eq!(r.analyse(), Err(expected), "{expected}");
    }

    // The largest sizes that pass.
    let fits = [
        Ffe {
            pre: vec![0.0; MAX_TAPS - 1],
            main: 1.0,
            post: vec![],
        },
        ffe(&[], 1.0, &[0.5]),
    ];
    let sixteen = ctle(
        1.0,
        &[],
        &(1..=MAX_POLES as u32)
            .map(|k| f64::from(k) * 1e9)
            .collect::<Vec<_>>(),
    );
    for (transmit, receive, feedback) in [
        (&fits[0], &receive, &feedback),
        (&transmit, &sixteen, &feedback),
        (&transmit, &receive, &dfe(MAX_TAPS, 1.0)),
    ] {
        assert!(request(&samples, step, ui, transmit, receive, feedback)
            .analyse()
            .is_ok());
    }

    // The request's own fields, before any setting is read.
    let mut r = request(&[], step, ui, &transmit, &receive, &feedback);
    assert_eq!(
        r.analyse(),
        Err(Invalid("expected at least one pulse sample"))
    );
    assert_eq!(
        r.equalize(),
        Err(Invalid("expected at least one pulse sample"))
    );
    let nan = [0.0, f64::NAN];
    r.samples = &nan;
    assert_eq!(r.equalize(), Err(Invalid("pulse samples must be finite")));
    r.samples = &samples;
    r.step_s = 0.0;
    assert_eq!(
        r.equalize(),
        Err(Invalid("step_s must be finite and positive"))
    );
    r.step_s = step;
    r.ui_s = -1.0;
    assert_eq!(
        r.equalize(),
        Err(Invalid("ui_s must be finite and positive"))
    );

    // Records beyond the sample limit: a post-cursor that lands half a
    // sample past a million, and a ring that would outlast it.
    let far = request(
        &samples,
        step,
        MAX_SAMPLES as f64 + 0.5,
        &fits[1],
        &receive,
        &feedback,
    );
    assert_eq!(far.equalize(), Err(Error::SampleLimit));
    assert_eq!(far.analyse(), Err(Error::SampleLimit));
    let slow_pole = ctle(1.0, &[], &[1e-12]);
    let slow = request(&samples, 1.0, 2.5, &transmit, &slow_pole, &feedback);
    assert_eq!(slow.equalize(), Err(Error::SampleLimit));

    // The eye's own limits come through.
    let long = vec![0.25; eye::MAX_CURSORS + 2];
    let r = request(&long, 1.0, 1.0, &transmit, &receive, &feedback);
    assert_eq!(r.analyse(), Err(Error::Eye(eye::Error::CursorLimit)));

    // Every error says something.
    for error in [
        Invalid("reason"),
        Error::PeakSwing,
        Error::TapLimit,
        Error::PoleLimit,
        Error::CaseLimit,
        Error::SampleLimit,
        Error::Eye(eye::Error::PhaseLimit),
    ] {
        assert!(!error.to_string().is_empty());
    }
}

fn request_with<'a>(
    samples: &'a [f64],
    step_s: f64,
    ui_s: f64,
    transmit: &'a Ffe,
    receive: &'a Ctle,
    feedback: &'a Dfe,
    peak_swing: f64,
) -> Request<'a> {
    Request {
        samples,
        step_s,
        ui_s,
        low_v: 0.0,
        high_v: 1.0,
        threshold_v: 0.5,
        transmit,
        receive,
        feedback,
        peak_swing,
    }
}

#[test]
fn output_is_deterministic() {
    let samples = hump(60);
    let (transmit, receive, feedback) = (
        ffe(&[0.05], 1.0, &[-0.2, 0.05]),
        ctle(0.8, &[2e9], &[6e9, 9e9]),
        dfe(2, 0.3),
    );
    let r = request(&samples, 2e-12, 32e-12, &transmit, &receive, &feedback);
    let (first, second) = (r.analyse().unwrap(), r.analyse().unwrap());
    assert_eq!(first, second);
    assert_eq!(
        serde_json::to_vec(&first).unwrap(),
        serde_json::to_vec(&second).unwrap()
    );
    assert_eq!(r.equalize(), r.equalize());
    assert_eq!(first.feedback_taps.len(), 2);
    assert!(first.feedback_taps.iter().all(|t| t.abs() <= 0.3));
    assert_eq!(first.origin_s, -16.0 * 2e-12);
    // Sixty samples, sixteen before for the pre-cursor, thirty-two after
    // for the post-cursors, and 367 of ring behind the 6 GHz pole.
    assert_eq!(first.samples, 60 + 16 + 32 + 367);
    assert!(first.eye.phases[first.eye.best].height_v > 0.0);
    let json = serde_json::to_value(&first).unwrap();
    assert_eq!(json["feedback_taps"].as_array().unwrap().len(), 2);
    assert_eq!(json["eye"]["phases"].as_array().unwrap().len(), 17);

    let (flat, open) = (ffe(&[], 1.0, &[]), none());
    let search = Search {
        transmits: &[transmit, flat],
        receives: &[receive, ctle(1.0, &[], &[])],
        feedbacks: &[feedback, open],
        objective: Objective::Width,
        ..search_of(&samples, 2e-12, 32e-12)
    };
    assert_eq!(search.run(), search.run());
    let result = search.run().unwrap();
    assert_eq!(result.cases_tried, 8);
    assert_eq!(
        serde_json::to_vec(&result).unwrap(),
        serde_json::to_vec(&search.run().unwrap()).unwrap()
    );
}

/// The single zero and pole filter as a differential equation, dx/dt =
/// wp (u - x) for the state of its low-pass and y = 0.75 u - 0.5 x, with
/// `u` the piecewise-linear input and zero after its record: integrated in
/// 200 fourth-order Runge-Kutta steps per sample.
fn integrated(input: &[f64], step: f64, wp: f64, count: usize) -> Vec<f64> {
    let (mut out, mut x) = (Vec::with_capacity(count), 0.0);
    let h = step / 200.0;
    for i in 0..count {
        if i > 0 {
            for k in 0..200 {
                let t = (i - 1) as f64 * step + k as f64 * h;
                let slope = |t: f64, x: f64| wp * (pulse_at(input, t / step) - x);
                let k1 = slope(t, x);
                let k2 = slope(t + h / 2.0, x + h / 2.0 * k1);
                let k3 = slope(t + h / 2.0, x + h / 2.0 * k2);
                let k4 = slope(t + h, x + h * k3);
                x += h / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
            }
        }
        out.push(0.75 * pulse_at(input, i as f64) - 0.5 * x);
    }
    out
}

/// A voltage source holding a record of one-picosecond samples, linear
/// between them and at its last value after them.
fn source(samples: &[f64]) -> String {
    let mut deck = String::from("Vin in 0 PWL(");
    for (i, &v) in samples.iter().enumerate() {
        if i % 8 == 0 {
            deck.push_str("\n+ ");
        }
        deck.push_str(&format!("{}p {:e} ", i, v));
    }
    deck.push_str(")\n");
    deck
}

#[test]
fn ngspice_receive_filter_of_an_equivalent_circuit() {
    // The filter 0.25 (1 + s/wz)/(1 + s/wp) with fz = 2 GHz and fp = 6 GHz
    // is the network of R1 in parallel with C1, in series with R2 in
    // parallel with C2 to ground: wz = 1/(R1 C1) and wp = (R1 + R2)/(R1 R2
    // (C1 + C2)), with DC gain R2/(R1 + R2).
    let (r1, r2) = (75.0, 25.0);
    let (fz, fp) = (2e9, 6e9);
    let c1 = 1.0 / (r1 * TAU * fz);
    let c2 = (r1 + r2) / (r1 * r2 * TAU * fp) - c1;
    let receive = ctle(r2 / (r1 + r2), &[fz], &[fp]);
    let circuit = format!(
        "R1 in out {r1}\nC1 in out {c1:e}\nR2 out 0 {r2}\nC2 out 0 {c2:e}\n\
         .options reltol=1e-7 abstol=1e-18 vntol=1e-12\n"
    );
    let (transmit, feedback) = (ffe(&[], 1.0, &[]), none());
    let step = 1e-12;
    let w = TAU * fp;
    let closed = |t: f64| 0.25 + 0.5 * (-w * t).exp();

    // A step at the first sample rises to 0.75 and settles to 0.25. The
    // deck's step takes 1 fs, and ngspice's own step control errs most in
    // the tens of picoseconds after it, so the comparisons start at 50 ps.
    let n = 200;
    let input = vec![1.0; n];
    let mut deck =
        format!("Receive filter step\nVstep in 0 PWL(0 0 1f 1)\n{circuit}.tran 1p 250p 0 1p\n");
    for i in (50..n).step_by(4) {
        deck.push_str(&format!(".measure tran s{i} find v(out) at={i}p\n"));
    }
    deck.push_str(".end\n");
    let Some(stdout) = ngspice(&deck, "ngspice_receive_filter_step") else {
        return;
    };
    let record = request(&input, step, 32e-12, &transmit, &receive, &feedback)
        .equalize()
        .unwrap();
    let mut worst = [0.0_f64; 2];
    for i in (50..n).step_by(4) {
        let reference = measured(&stdout, &format!("s{i}"));
        worst[0] = worst[0].max((reference - closed(i as f64 * step)).abs());
        worst[1] = worst[1].max((record.samples[i] - reference).abs());
    }
    // ngspice integrates the same network on a 1 ps grid, where the
    // closed-form response is exact at every sample. The measured worst
    // disagreement is 4.2e-6 V, against the closed form and against the
    // library alike.
    assert!(worst[0] < 1e-5 && worst[1] < 1e-5, "worst {worst:?} V");

    // A pulse: a one-unit-interval rectangle through a 5 GHz pole, 32 ps
    // per unit interval, forced to end at zero so the source holds zero.
    let (ui, n) = (32e-12, 300);
    let wc = TAU * 5e9;
    let mut input: Vec<f64> = (0..n)
        .map(|i| {
            let t = i as f64 * step;
            if t < ui {
                1.0 - (-wc * t).exp()
            } else {
                ((wc * ui).exp() - 1.0) * (-wc * t).exp()
            }
        })
        .collect();
    input[n - 1] = 0.0;
    let record = request(&input, step, ui, &transmit, &receive, &feedback)
        .equalize()
        .unwrap();
    let mut deck = format!(
        "Receive filter pulse\n{}\n{circuit}.tran 1p 1100p 0 1p\n",
        source(&input)
    );
    let at = (0..record.samples.len()).step_by(5);
    for i in at.clone() {
        deck.push_str(&format!(".measure tran p{i} find v(out) at={i}p\n"));
    }
    deck.push_str(".end\n");
    let Some(stdout) = ngspice(&deck, "ngspice_receive_filter_pulse") else {
        return;
    };
    let mut worst = 0.0_f64;
    for i in at {
        let reference = measured(&stdout, &format!("p{i}"));
        worst = worst.max((record.samples[i] - reference).abs());
    }
    // The ring runs 733 samples past the input, down to 1e-12 of its
    // envelope bound; the measured worst disagreement is 1e-5 V.
    assert_eq!(record.samples.len(), n + 733);
    // The measured worst disagreement is 1.3e-6 V.
    assert!(worst < 1e-5, "worst {worst:e} V");
    assert!(record.samples.last().unwrap().abs() < 1e-9);
}
