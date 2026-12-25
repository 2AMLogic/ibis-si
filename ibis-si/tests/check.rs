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
