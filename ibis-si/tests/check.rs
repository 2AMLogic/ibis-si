//! Semantic checker against closed-form DC levels of linear buffers.

use ibis_si::check::*;
use ibis_si::model::*;

/// Volts; the linear fixtures are exact up to floating-point rounding.
const TOL: f64 = 1e-9;

const R_UP: f64 = 40.0;
const R_DOWN: f64 = 25.0;

/// Rows of `current = f(table voltage)`, the same in every column.
fn table(voltages: &[f64], f: impl Fn(f64) -> f64) -> IvTable {
    voltages
        .iter()
        .map(|&voltage| IvPoint {
            voltage,
            current: Corners::uniform(f(voltage)),
        })
        .collect()
}

/// Spans Table 17 for supplies from 3.0 V to 3.6 V.
const OUTPUT: [f64; 7] = [-3.6, -1.8, 0.0, 1.0, 2.0, 3.6, 7.2];

/// A 3.3 V push-pull buffer: 40 ohm up, 25 ohm down, no clamps.
fn buffer() -> Model {
    Model {
        name: "linear".into(),
        voltage_range: Some(Corners::uniform(3.3)),
        // Supply-relative: positive table voltage is a pad below the supply,
        // where the pull-up sources current (negative into the component).
        pullup: Some(table(&OUTPUT, |v| -v / R_UP)),
        pulldown: Some(table(&OUTPUT, |v| v / R_DOWN)),
        ..Model::default()
    }
}

fn load(v_fixture: f64) -> Fixture {
    Fixture {
        r_fixture: 50.0,
        v_fixture,
        ..Fixture::default()
    }
}

/// Divider formed by `r` to `rail` and the fixture.
fn divider(rail: f64, r: f64, fixture_v: f64, fixture_r: f64) -> f64 {
    (rail / r + fixture_v / fixture_r) / (1.0 / r + 1.0 / fixture_r)
}

fn waveform(fixture: Fixture, start: f64, end: f64) -> Waveform {
    Waveform {
        fixture,
        points: [(0.0, start), (1e-9, end)]
            .map(|(time, v)| WaveformPoint {
                time,
                voltage: Corners::uniform(v),
            })
            .to_vec(),
    }
}

fn level(model: &Model, corner: Corner, state: DrivenState, fixture: Fixture) -> f64 {
    dc_level(model, corner, state, &fixture).expect("a DC level")
}

fn assert_close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < TOL, "{actual} != {expected}");
}

fn of_kind(report: &Report, kind: FindingKind) -> Vec<&Finding> {
    report.findings.iter().filter(|f| f.kind == kind).collect()
}

#[test]
fn linear_buffer_reproduces_analytic_levels() {
    let model = buffer();
    let high = level(&model, Corner::Typ, DrivenState::High, load(0.0));
    let low = level(&model, Corner::Typ, DrivenState::Low, load(3.3));
    assert_close(high, 3.3 * 50.0 / 90.0); // 1.8333 V
    assert_close(low, 3.3 * 25.0 / 75.0); // 1.1 V
    assert_eq!(check_model(&model), Report::default());
}

#[test]
fn matching_waveforms_report_nothing() {
    let mut model = buffer();
    let high = 3.3 * 50.0 / 90.0;
    model.rising = vec![waveform(load(0.0), 0.0, high)];
    model.falling = vec![waveform(load(0.0), high, 0.0)];
    assert!(check_model(&model).is_clean());
}

#[test]
fn power_clamp_is_supply_relative() {
    let mut model = buffer();
    // 10 ohm to the supply, conducting only above it (table voltage < 0).
    model.power_clamp = Some(table(&[-3.6, 0.0], |v| -v / 10.0));
    model.pullup = None;
    // Fixture to 6 V: the clamp alone holds the pad.
    let off = level(&model, Corner::Typ, DrivenState::Off, load(6.0));
    assert_close(off, divider(3.3, 10.0, 6.0, 50.0));
}

#[test]
fn gnd_clamp_is_ground_relative() {
    let mut model = buffer();
    model.gnd_clamp = Some(table(&[-3.6, 0.0, 3.6], |v| v.min(0.0) / 10.0));
    let off = level(&model, Corner::Typ, DrivenState::Off, load(-2.0));
    assert_close(off, divider(0.0, 10.0, -2.0, 50.0));
}

#[test]
fn explicit_references_override_the_voltage_range() {
    let mut model = buffer();
    model.pullup_reference = Some(Corners::uniform(2.5));
    model.pulldown_reference = Some(Corners::uniform(0.2));
    let high = level(&model, Corner::Typ, DrivenState::High, load(0.0));
    let low = level(&model, Corner::Typ, DrivenState::Low, load(3.3));
    assert_close(high, divider(2.5, R_UP, 0.0, 50.0));
    assert_close(low, divider(0.2, R_DOWN, 3.3, 50.0));
}

#[test]
fn each_corner_uses_its_own_supply() {
    let mut model = buffer();
    model.voltage_range = Some(Corners::new(3.3, 3.0, 3.6));
    let mut fixture = load(3.3);
    fixture.v_fixture_min = Some(3.0);
    fixture.v_fixture_max = Some(3.6);
    for (corner, vcc) in Corner::ALL.into_iter().zip([3.3, 3.0, 3.6]) {
        let high = level(&model, corner, DrivenState::High, load(0.0));
        assert_close(high, divider(vcc, R_UP, 0.0, 50.0));
        let low = level(&model, corner, DrivenState::Low, fixture);
        assert_close(low, divider(0.0, R_DOWN, vcc, 50.0));
    }
}

#[test]
fn r_dut_is_between_die_and_measurement_node() {
    let mut fixture = load(0.0);
    fixture.r_dut = Some(10.0);
    let high = level(&buffer(), Corner::Typ, DrivenState::High, fixture);
    // Supply, 40 ohm, die, 10 ohm, node, 50 ohm, ground.
    assert_close(high, 3.3 * 50.0 / 100.0);
}

#[test]
fn na_rows_are_interpolated_not_zeroed() {
    let mut model = buffer();
    for row in &mut model.pullup.as_mut().unwrap()[1..6] {
        row.current.min = None;
    }
    let high = level(&model, Corner::Min, DrivenState::High, load(0.0));
    assert_close(high, 3.3 * 50.0 / 90.0);
    assert!(check_model(&model).is_clean());
}

#[test]
fn na_endpoint_is_reported_and_na_column_is_skipped() {
    let mut model = buffer();
    let rows = model.pullup.as_mut().unwrap();
    rows[0].current.min = None;
    for row in rows.iter_mut() {
        row.current.max = None;
    }
    let report = check_model(&model);
    let missing = of_kind(&report, FindingKind::MissingEndpoint);
    assert_eq!(missing.len(), 1);
    assert_eq!(
        (missing[0].corner, missing[0].index),
        (Some(Corner::Min), Some(0))
    );
    assert!(report.skipped.iter().any(|s| {
        s.corner == Some(Corner::Max)
            && s.subject == Subject::Table(TableKind::Pullup)
            && s.reason == SkipReason::ColumnNotAvailable
    }));
    assert_eq!(
        dc_level(&model, Corner::Max, DrivenState::High, &load(0.0)),
        None
    );
}

#[test]
fn na_reference_skips_the_corner() {
    let mut model = buffer();
    model.voltage_range = Some(Corners {
        typ: Some(3.3),
        min: None,
        max: Some(3.3),
    });
    let report = check_model(&model);
    assert_eq!(report.total_findings, 0);
    assert!(report
        .skipped
        .iter()
        .any(|s| s.reason == SkipReason::ReferenceNotAvailable));
}

#[test]
fn absent_reference_is_reported() {
    let mut model = buffer();
    model.voltage_range = None;
    let report = check_model(&model);
    assert!(!of_kind(&report, FindingKind::MissingReference).is_empty());
}

#[test]
fn ecl_outputs_share_the_supply_at_zero_and_positive_vcc() {
    for vcc in [0.0, 3.3] {
        let mut model = Model {
            model_type: ModelType::Ecl,
            voltage_range: Some(Corners::uniform(vcc)),
            pullup: Some(table(&[0.0, 2.2], |v| (0.8 - v) / R_UP)),
            pulldown: Some(table(&[0.0, 2.2], |v| (1.5 - v) / R_UP)),
            ..Model::default()
        };
        let fixture = load(vcc - 2.0);
        let low = divider(vcc - 1.5, R_UP, fixture.v_fixture, 50.0);
        let high = divider(vcc - 0.8, R_UP, fixture.v_fixture, 50.0);
        assert_close(level(&model, Corner::Typ, DrivenState::Low, fixture), low);
        assert_close(level(&model, Corner::Typ, DrivenState::High, fixture), high);
        model.rising = vec![waveform(fixture, low + 0.04, high)];
        assert!(check_model(&model).is_clean());

        model.pullup_reference = Some(Corners::uniform(vcc));
        model.voltage_range = Some(Corners::uniform(5.0));
        model.rising[0].points[0].voltage = Corners::uniform(low + 0.05);
        let report = check_model(&model);
        let mismatch = of_kind(&report, FindingKind::StartMismatch);
        assert_eq!(mismatch.len(), 3);
        assert_close(mismatch[0].tolerance.unwrap(), 0.044);
        assert_close(mismatch[0].limit.unwrap(), low);

        model.pulldown.as_mut().unwrap()[1].voltage = 2.1;
        let report = check_model(&model);
        let short = of_kind(&report, FindingKind::CoverageLow);
        assert_eq!(short.len(), 3);
        assert_close(short[0].limit.unwrap(), vcc - 2.2);
        assert_close(short[0].measured.unwrap(), vcc - 2.1);
    }
}

#[test]
fn coverage_requires_the_opposite_rail_even_without_its_table() {
    let mut model = buffer();
    model.voltage_range = None;
    model.pullup_reference = Some(Corners::uniform(3.3));
    model.pulldown_reference = Some(Corners::uniform(0.0));
    model.gnd_clamp_reference = Some(Corners::uniform(0.0));
    model.gnd_clamp = Some(table(&[-0.1, 0.1], |_| 0.0));
    let report = check_model(&model);
    let missing = of_kind(&report, FindingKind::MissingReference);
    // One for the absent keyword itself, then one per corner that needs it.
    assert_eq!(missing.len(), 4);
    assert_eq!(missing[0].subject, Subject::Model);
    assert!(missing[1..]
        .iter()
        .all(|f| f.subject == Subject::Table(TableKind::GndClamp)));

    model.power_clamp_reference = Some(Corners {
        min: None,
        ..Corners::uniform(3.3)
    });
    let report = check_model(&model);
    assert_eq!(of_kind(&report, FindingKind::CoverageLow).len(), 2);
    assert_eq!(of_kind(&report, FindingKind::CoverageHigh).len(), 2);
    assert!(report.skipped.iter().any(|s| {
        s.subject == Subject::Table(TableKind::GndClamp)
            && s.corner == Some(Corner::Min)
            && s.reason == SkipReason::ReferenceNotAvailable
    }));
}

#[test]
fn decreasing_current_is_monotonic_until_it_reverses() {
    let mut model = buffer();
    model.pulldown = Some(table(&[-3.3, 0.0, 6.6], |v| -v / 200.0));
    assert!(check_model(&model).is_clean());
    // An initial sub-picoamp step leaves the direction unset.
    model.pulldown = Some(table(&[-3.3, -1.0, 0.0, 1.0, 6.6], |v| {
        if v < 0.0 {
            0.01
        } else {
            v.min(1.0) / 200.0
        }
    }));
    model.pulldown.as_mut().unwrap()[1].current = Corners::uniform(0.01 + 5e-13);
    let report = check_model(&model);
    let reversals = of_kind(&report, FindingKind::NonMonotonic);
    assert_eq!(reversals.len(), 3);
    assert_eq!(reversals[0].index, Some(3));
    assert_eq!(
        (reversals[0].measured, reversals[0].limit),
        (Some(0.005), Some(0.0))
    );
}

#[test]
fn injected_non_monotonic_point_is_reported_with_its_grid_index() {
    let mut model = buffer();
    // Table row 3 (1.0 V) drops below row 2.
    model.pulldown.as_mut().unwrap()[3].current.typ = Some(-0.01);
    // A clamp adds grid points, so grid and row indices differ.
    model.gnd_clamp = Some(table(&[-3.6, -2.0, 3.6], |_| 0.0));
    let report = check_model(&model);
    assert_eq!(report.total_findings, 1, "{report:?}");
    let finding = &report.findings[0];
    assert_eq!(finding.kind, FindingKind::NonMonotonic);
    assert_eq!(finding.model, "linear");
    assert_eq!(finding.corner, Some(Corner::Typ));
    assert_eq!(finding.subject, Subject::State(DrivenState::Low));
    // Grid: -3.6, -2.0, -1.8, 0.0, 1.0, ...
    assert_eq!(finding.index, Some(4));
    assert_eq!((finding.measured, finding.limit), (Some(-0.01), Some(0.0)));
}

#[test]
fn insufficient_coverage_is_reported() {
    let mut model = buffer();
    // Table 17: [Pulldown] must reach POWER + POWER = 6.6 V.
    model.pulldown = Some(table(&[-3.3, 6.5], |v| v / R_DOWN));
    let report = check_model(&model);
    let short = of_kind(&report, FindingKind::CoverageHigh);
    assert_eq!(short.len(), 3);
    assert_eq!(short[0].subject, Subject::Table(TableKind::Pulldown));
    assert_eq!(short[0].measured, Some(6.5));
    assert_close(short[0].limit.unwrap(), 6.6);
    assert!(of_kind(&report, FindingKind::CoverageLow).is_empty());
}

#[test]
fn coverage_of_supply_relative_tables_is_judged_at_the_pad() {
    let mut model = buffer();
    // Pad -3.2 V to 6.9 V: misses GND - POWER = -3.3 V only.
    model.pullup = Some(table(&[-3.6, 6.5], |v| -v / R_UP));
    let report = check_model(&model);
    assert_eq!(of_kind(&report, FindingKind::CoverageLow).len(), 3);
    assert!(of_kind(&report, FindingKind::CoverageHigh).is_empty());
}

#[test]
fn coverage_spans_rows_whose_current_is_na() {
    // Only the middle row has a current; the `NA` ends still set the bounds.
    let mut model = buffer();
    model.pulldown = Some(table(&[-3.6, 0.0, 7.2], |v| v / R_DOWN));
    let rows = model.pulldown.as_mut().unwrap();
    rows[0].current = Corners::default();
    rows[2].current = Corners::default();
    let report = check_model(&model);
    assert_eq!(of_kind(&report, FindingKind::MissingEndpoint).len(), 6);
    assert!(report
        .findings
        .iter()
        .all(|f| f.kind == FindingKind::MissingEndpoint));

    // Pad -3.1 V to 6.3 V, read from the `NA` ends of the min column too.
    let mut model = buffer();
    model.pullup = Some(table(&[-3.0, 0.0, 6.4], |v| -v / R_UP));
    let rows = model.pullup.as_mut().unwrap();
    rows[0].current.min = None;
    rows[2].current.min = None;
    let report = check_model(&model);
    for (kind, measured, limit) in [
        (FindingKind::CoverageLow, -3.1, -3.3),
        (FindingKind::CoverageHigh, 6.3, 6.6),
    ] {
        let found = of_kind(&report, kind);
        assert_eq!(found.len(), 3, "{kind:?}");
        assert_eq!(found[1].corner, Some(Corner::Min));
        assert_close(found[1].measured.unwrap(), measured);
        assert_close(found[1].limit.unwrap(), limit);
    }
}

#[test]
fn nonfinite_pads_leave_coverage_unreported() {
    let mut model = buffer();
    for row in model.pulldown.as_mut().unwrap().iter_mut() {
        row.voltage = f64::NAN;
    }
    let report = check_model(&model);
    assert_eq!(of_kind(&report, FindingKind::NonFinite).len(), 7);
    assert!(of_kind(&report, FindingKind::CoverageLow).is_empty());
    assert!(of_kind(&report, FindingKind::CoverageHigh).is_empty());

    // The bottom pad overflows, so the finite top is not reported either.
    let mut model = buffer();
    model.pullup_reference = Some(Corners::uniform(0.5e308));
    model.pulldown_reference = Some(Corners::uniform(-0.3e308));
    model.pullup = Some(table(&[-1.4e308, 6.5], |v| -v / R_UP));
    let report = check_model(&model);
    for kind in [FindingKind::CoverageLow, FindingKind::CoverageHigh] {
        let found = of_kind(&report, kind);
        assert_eq!(found.len(), 3, "{kind:?}");
        assert!(found
            .iter()
            .all(|f| f.subject == Subject::Table(TableKind::Pulldown)));
    }
}

#[test]
fn duplicate_and_out_of_order_voltages_are_reported() {
    let mut model = buffer();
    let rows = model.pulldown.as_mut().unwrap();
    rows.insert(3, rows[2]);
    let report = check_model(&model);
    let duplicate = of_kind(&report, FindingKind::DuplicateVoltage);
    assert_eq!(report.total_findings, 1);
    assert_eq!(
        (duplicate[0].index, duplicate[0].measured),
        (Some(3), Some(0.0))
    );

    let mut model = buffer();
    model.pulldown.as_mut().unwrap().swap(2, 3);
    let report = check_model(&model);
    assert_eq!(report.total_findings, 1);
    assert_eq!(report.findings[0].kind, FindingKind::OutOfOrder);
    assert_eq!(report.findings[0].index, Some(3));

    let mut model = buffer();
    model.pulldown.as_mut().unwrap().reverse();
    assert!(check_model(&model).is_clean(), "descending is consistent");
}

#[test]
fn waveform_disagreement_is_reported_with_both_values() {
    let mut model = buffer();
    let high = 3.3 * 50.0 / 90.0;
    model.rising = vec![waveform(load(0.0), 0.5, high)];
    model.falling = vec![waveform(load(0.0), high, 0.5)];
    let report = check_model(&model);
    for (edge, kind) in [
        (Edge::Rising, FindingKind::StartMismatch),
        (Edge::Falling, FindingKind::EndMismatch),
    ] {
        let found = of_kind(&report, kind);
        assert_eq!(found.len(), 3);
        assert_eq!(found[0].subject, Subject::Waveform { edge, number: 0 });
        assert_eq!(found[0].measured, Some(0.5));
        assert_close(found[0].limit.unwrap(), 0.0);
    }
    assert_eq!(report.total_findings, 6);
}

#[test]
fn unavailable_state_does_not_hide_the_other_endpoint() {
    let mut model = buffer();
    for row in model.pullup.as_mut().unwrap() {
        row.current.min = None;
    }
    let high = 3.3 * 50.0 / 90.0;
    let mut rising = waveform(load(0.0), 0.0, high);
    let mut falling = waveform(load(0.0), high, 0.0);
    rising.points[0].voltage.min = Some(0.75);
    falling.points[1].voltage.min = Some(0.75);
    model.rising = vec![rising];
    model.falling = vec![falling];
    let report = check_model(&model);
    assert_eq!(report.total_findings, 2);
    for (edge, kind) in [
        (Edge::Rising, FindingKind::StartMismatch),
        (Edge::Falling, FindingKind::EndMismatch),
    ] {
        let finding = of_kind(&report, kind)[0];
        assert_eq!(finding.corner, Some(Corner::Min));
        assert_eq!(finding.measured, Some(0.75));
        assert_close(finding.limit.unwrap(), 0.0);
        assert!(report.skipped.iter().any(|s| {
            s.corner == Some(Corner::Min)
                && s.subject == Subject::Waveform { edge, number: 0 }
                && s.reason == SkipReason::UnusableTable
        }));
    }
}

#[test]
fn overflow_cannot_pass_a_waveform_or_return_a_nonfinite_level() {
    let mut model = buffer();
    model.pulldown = Some(table(
        &[-3.3, 6.6],
        |v| if v < 0.0 { -1e308 } else { 1e308 },
    ));
    let fixture = load(0.0);
    // With a 1 ohm fixture the residuals are finite, but their difference
    // overflows. The crossing is halfway between the two voltages.
    let small_load = Fixture {
        r_fixture: 1.0,
        ..fixture
    };
    model.rising = vec![
        waveform(fixture, -1234.0, 3.3 * 50.0 / 90.0),
        waveform(small_load, 0.0, 3.3 / 41.0),
    ];
    assert_eq!(
        dc_level(&model, Corner::Typ, DrivenState::Low, &fixture),
        None
    );
    // Both waveforms read the same low curve, each through its own fixture.
    let report = check_model(&model);
    let errors = of_kind(&report, FindingKind::NonFinite);
    assert_eq!(errors.len(), 3);
    assert_eq!(errors[0].index, Some(0));
    let rising = |number| Subject::Waveform {
        edge: Edge::Rising,
        number,
    };
    assert!(errors.iter().all(|f| f.subject == rising(0)));
    let mismatches = of_kind(&report, FindingKind::StartMismatch);
    assert_eq!(mismatches.len(), 3);
    assert_eq!(mismatches[0].subject, rising(1));
    assert_eq!(mismatches[0].measured, Some(0.0));
    assert_close(mismatches[0].limit.unwrap(), 1.65);
    assert_eq!(report.total_findings, 6);
    assert_close(
        level(&model, Corner::Typ, DrivenState::Low, small_load),
        1.65,
    );
    // The clamp adds a breakpoint where the device current must be interpolated.
    model.gnd_clamp = Some(table(&[-3.3, 0.0, 3.3], |_| 0.0));
    assert_close(
        level(&model, Corner::Typ, DrivenState::Low, small_load),
        1.65,
    );
    // A second large current at the last point overflows the sum, so the low
    // state has no curve at all. The state is reported once per corner, and
    // so is each endpoint that needs it, with its own fixture's voltage.
    model.gnd_clamp = Some(table(
        &[-3.3, 6.5, 6.6],
        |v| if v < 6.6 { 0.0 } else { 1e308 },
    ));
    model.rising = vec![
        waveform(small_load, 0.0, 3.3 / 41.0),
        waveform(
            Fixture {
                v_fixture: 1.0,
                ..small_load
            },
            0.0,
            43.3 / 41.0,
        ),
    ];
    assert_eq!(
        dc_level(&model, Corner::Typ, DrivenState::Low, &small_load),
        None
    );
    let report = check_model(&model);
    let errors = of_kind(&report, FindingKind::NonFinite);
    assert_eq!(report.total_findings, 9);
    for (corner, errors) in Corner::ALL.into_iter().zip(errors.chunks(3)) {
        assert_eq!(errors[0].corner, Some(corner));
        assert_eq!(errors[0].subject, Subject::State(DrivenState::Low));
        for (i, number, voltage) in [(1, 0, 0.0), (2, 1, 1.0)] {
            let f = &errors[i];
            assert_eq!(
                (f.subject, f.index, f.measured),
                (rising(number), Some(0), Some(voltage))
            );
        }
    }
    assert!(report.findings.iter().all(|f| {
        [f.measured, f.limit, f.tolerance]
            .into_iter()
            .flatten()
            .all(f64::is_finite)
    }));
}

#[test]
fn waveform_time_is_checked_once_for_all_corners() {
    let mut model = buffer();
    let mut rising = waveform(load(0.0), 0.0, 3.3 * 50.0 / 90.0);
    rising.points[1].time = 0.0;
    let mut falling = waveform(load(0.0), 3.3 * 50.0 / 90.0, 0.0);
    falling.points[1].time = -1e-9;
    model.rising = vec![rising];
    model.falling = vec![falling];
    let report = check_model(&model);
    let errors = of_kind(&report, FindingKind::OutOfOrder);
    assert_eq!(errors.len(), 2);
    assert!(errors
        .iter()
        .all(|f| f.corner.is_none() && f.index == Some(1)));
    assert_eq!(
        (errors[0].measured, errors[0].limit),
        (Some(0.0), Some(0.0))
    );

    model.rising[0].points[1].time = f64::NAN;
    model.falling[0].points[1].time = 1e-9;
    model.falling[0].points[0].voltage.typ = Some(f64::INFINITY);
    let report = check_model(&model);
    let errors = of_kind(&report, FindingKind::NonFinite);
    assert_eq!(errors.len(), 2);
    assert_eq!((errors[0].corner, errors[0].index), (None, Some(1)));
    assert_eq!(
        (errors[1].corner, errors[1].index),
        (Some(Corner::Typ), Some(0))
    );
}

#[test]
fn missing_model_data_is_distinct_from_a_released_output() {
    let fixture = load(3.3);
    for state in [DrivenState::Low, DrivenState::High, DrivenState::Off] {
        assert_eq!(
            dc_level(&Model::default(), Corner::Typ, state, &fixture),
            None
        );
    }
    let mut model = buffer();
    model.pullup = None;
    assert_close(level(&model, Corner::Typ, DrivenState::High, fixture), 3.3);
    model.pulldown = None;
    model.gnd_clamp = Some(table(&[-3.3, 3.3], |v| v / R_DOWN));
    assert_eq!(
        dc_level(&model, Corner::Typ, DrivenState::Low, &fixture),
        None
    );
    assert_close(level(&model, Corner::Typ, DrivenState::Off, fixture), 1.1);
}

#[test]
fn waveform_tolerance_is_two_percent_of_the_supply() {
    let tolerance = WAVEFORM_TOLERANCE_FRACTION * 3.3;
    let high = 3.3 * 50.0 / 90.0;
    for (error, findings) in [(tolerance * 0.999, 0), (tolerance * 1.001, 3)] {
        for sign in [-1.0, 1.0] {
            let mut model = buffer();
            model.rising = vec![waveform(load(0.0), 0.0, high + sign * error)];
            let report = check_model(&model);
            assert_eq!(report.total_findings, findings, "{report:?}");
            if let Some(finding) = report.findings.first() {
                assert_eq!(finding.tolerance, Some(tolerance));
            }
        }
    }
}

#[test]
fn open_drain_has_a_documented_skip_and_checks_its_released_level() {
    let mut model = buffer();
    model.pullup = None;
    let low = divider(0.0, R_DOWN, 3.3, 50.0);
    model.rising = vec![waveform(load(3.3), low, 3.3)];
    let report = check_model(&model);
    assert_eq!(report.total_findings, 0, "{report:?}");
    assert_eq!(report.total_skipped, 3);
    assert!(report
        .skipped
        .iter()
        .all(|s| s.reason == SkipReason::NotDriven));
}

#[test]
fn degenerate_input_never_passes_silently() {
    for rows in [vec![], vec![buffer().pulldown.unwrap()[0]]] {
        let mut model = buffer();
        model.pulldown = Some(rows);
        model.rising = vec![waveform(load(0.0), 0.0, 1.0)];
        let report = check_model(&model);
        assert_eq!(of_kind(&report, FindingKind::TooFewPoints).len(), 1);
        assert!(report.total_skipped > 0);
    }

    let report = check_model(&Model::default());
    assert_eq!(report.skipped[0].reason, SkipReason::NoTables);

    let mut model = buffer();
    model.pulldown.as_mut().unwrap()[1].voltage = f64::NAN;
    model.pullup.as_mut().unwrap()[1].current.typ = Some(f64::INFINITY);
    assert_eq!(
        of_kind(&check_model(&model), FindingKind::NonFinite).len(),
        2
    );

    let mut model = buffer();
    model.rising = vec![
        Waveform::default(),
        waveform(Fixture::default(), 0.0, 1.0),
        waveform(load(100.0), 0.0, 1.0),
    ];
    let report = check_model(&model);
    assert!(!of_kind(&report, FindingKind::TooFewPoints).is_empty());
    assert!(!of_kind(&report, FindingKind::BadFixture).is_empty());
    // 100 V is beyond what the output tables can reach.
    assert!(!of_kind(&report, FindingKind::NoDcSolution).is_empty());
}

#[test]
fn findings_are_capped_counted_and_deterministic() {
    let mut model = buffer();
    model.rising = vec![waveform(load(0.0), 1.0, 1.0); 40];
    let report = check_model(&model);
    assert_eq!(report.findings.len(), MAX_FINDINGS);
    assert_eq!(report.total_findings, 40 * 2 * 3);
    let keys: Vec<_> = report
        .findings
        .iter()
        .map(|f| (f.corner, f.subject, f.kind))
        .collect();
    assert!(keys.windows(2).all(|w| w[0] <= w[1]));
    assert_eq!(
        serde_json::to_string(&report).unwrap(),
        serde_json::to_string(&check_model(&model)).unwrap()
    );
}

#[test]
fn slow_reversal_cannot_hide_behind_grid_points() {
    let mut model = buffer();
    model.voltage_range = Some(Corners::uniform(1.0));
    model.pullup = Some(table(&[-1.0, 2.0], |v| -v / R_UP));
    // Peaks at 0.25 V, then falls by 14.55 pA up to 1 V.
    model.pulldown = Some(table(&[-1.0, 0.25, 1.0, 2.0], |v| {
        if v < 0.0 {
            -1e-3
        } else if v < 0.5 {
            1e-3
        } else {
            1e-3 - 14.55e-12
        }
    }));
    let coarse = check_model(&model);
    assert_eq!(of_kind(&coarse, FindingKind::NonMonotonic).len(), 3);
    // A zero-current clamp leaves the curve alone but splits the fall into
    // steps below the 1 pA tolerance.
    let mut grid = vec![-1.0];
    grid.extend((0..=32).map(|k| 0.25 + 0.75 * f64::from(k) / 32.0));
    model.gnd_clamp = Some(table(&grid, |_| 0.0));
    let fine = check_model(&model);
    assert_eq!(of_kind(&fine, FindingKind::NonMonotonic).len(), 3);
}

#[test]
fn dc_level_rejects_conflicting_and_nonfinite_samples() {
    let fixture = load(0.0);
    let rows = |currents: [(f64, f64); 4]| {
        currents
            .map(|(voltage, current)| IvPoint {
                voltage,
                current: Corners::uniform(current),
            })
            .to_vec()
    };
    let mut points = [(-3.3, -0.132), (0.0, 0.0), (0.0, 0.1), (6.6, 0.264)];
    let mut model = buffer();
    for _ in 0..2 {
        model.pulldown = Some(rows(points));
        assert_eq!(
            dc_level(&model, Corner::Typ, DrivenState::Low, &load(3.3)),
            None
        );
        points.swap(1, 2);
    }
    for bad in [f64::INFINITY, f64::NAN] {
        model.pulldown = Some(rows([
            (-3.3, -0.132),
            (0.0, bad),
            (3.3, 0.132),
            (6.6, 0.264),
        ]));
        assert_eq!(
            dc_level(&model, Corner::Typ, DrivenState::Low, &fixture),
            None
        );
    }
    let mut model = buffer();
    model.pulldown.as_mut().unwrap()[1].voltage = f64::NAN;
    assert_eq!(
        dc_level(&model, Corner::Typ, DrivenState::Low, &fixture),
        None
    );
}

#[test]
fn ground_references_are_required_without_a_voltage_range() {
    let mut model = buffer();
    model.voltage_range = None;
    model.pullup_reference = Some(Corners::uniform(3.3));
    model.power_clamp_reference = Some(Corners::uniform(3.3));
    model.gnd_clamp_reference = Some(Corners::uniform(0.0));
    let report = check_model(&model);
    assert!(!of_kind(&report, FindingKind::MissingReference).is_empty());
    assert_eq!(
        dc_level(&model, Corner::Typ, DrivenState::Low, &load(3.3)),
        None
    );
    // A keyword no table uses is still required.
    model.pulldown_reference = Some(Corners::uniform(0.0));
    model.gnd_clamp_reference = None;
    let report = check_model(&model);
    assert_eq!(report.total_findings, 1, "{report:?}");
    assert_eq!(report.findings[0].subject, Subject::Model);
    assert_eq!(report.findings[0].kind, FindingKind::MissingReference);
}

#[test]
fn intersection_at_a_table_end_survives_roundoff() {
    let mut model = buffer();
    model.voltage_range = Some(Corners::uniform(1.2));
    model.pulldown = Some(table(&[-1.2, 2.4], |v| if v < 0.0 { 0.030 } else { 0.036 }));
    let fixture = load(0.3);
    assert_close(level(&model, Corner::Typ, DrivenState::Low, fixture), -1.2);
    assert_eq!(
        dc_level(&model, Corner::Typ, DrivenState::Low, &load(0.3 - 1e-9)),
        None
    );
}

#[test]
fn exact_intersection_at_a_grid_point_is_one_solution() {
    // The 50 ohm fixture across the 25 ohm output meets it where 3v = v_fixture.
    let model = buffer();
    for v in [-3.6, 1.0, 7.2] {
        assert_eq!(
            dc_level(&model, Corner::Typ, DrivenState::Low, &load(3.0 * v)),
            Some(v)
        );
    }
}

#[test]
fn coincident_load_line_is_ambiguous_unless_a_residual_overflows() {
    // From 0 V to 1 V the pulldown follows the 50 ohm load line of a 3.3 V
    // source, so both ends of that segment are intersections.
    let mut model = buffer();
    model.pulldown = Some(table(&[-3.3, 0.0, 1.0, 3.3], |v| {
        if (0.0..=1.0).contains(&v) {
            (3.3 - v) / 50.0
        } else {
            v / R_DOWN
        }
    }));
    let fixture = load(3.3);
    assert_eq!(
        dc_level(&model, Corner::Typ, DrivenState::Low, &fixture),
        None
    );
    model.rising = vec![waveform(fixture, 0.0, 3.3 * 50.0 / 90.0)];
    let report = check_model(&model);
    let start = Subject::Waveform {
        edge: Edge::Rising,
        number: 0,
    };
    let ambiguous = of_kind(&report, FindingKind::AmbiguousDcSolution);
    assert_eq!(ambiguous.len(), 3);
    assert!(ambiguous
        .iter()
        .all(|f| f.subject == start && f.index == Some(0)));
    // The last point's residual overflows, which takes precedence.
    model.pulldown.as_mut().unwrap()[3].current = Corners::uniform(1e308);
    let report = check_model(&model);
    assert!(of_kind(&report, FindingKind::AmbiguousDcSolution).is_empty());
    let errors = of_kind(&report, FindingKind::NonFinite);
    assert_eq!(errors.len(), 3);
    assert!(errors.iter().all(|f| f.subject == start));
}

#[test]
fn released_output_meets_the_load_line_beyond_its_clamp_table() {
    // Past the table the clamp holds its end current of ±1 V / 25 ohm, so
    // the 50 ohm load line meets it 2 V short of v_fixture.
    let mut model = buffer();
    model.pullup = None;
    model.pulldown = None;
    model.gnd_clamp = Some(table(&[-1.0, 1.0], |v| v / R_DOWN));
    for (v_fixture, expected) in [(-4.0, -2.0), (4.0, 2.0)] {
        assert_eq!(
            dc_level(&model, Corner::Typ, DrivenState::Off, &load(v_fixture)),
            Some(expected)
        );
    }
}
