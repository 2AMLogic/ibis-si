//! CLI checks using synthetic IBIS 7.2 §§3–6 input.

use ibis_si::check::{check_model, MAX_FINDINGS};
use ibis_si::parse::{parse, MAX_ITEMS};
use std::path::Path;
use std::process::{Command, Output};

fn inspect(path: &Path) -> Output {
    Command::new(env!("CARGO_BIN_EXE_ibis-si"))
        .arg("inspect")
        .arg(path)
        .output()
        .unwrap()
}

fn scratch(name: &str, input: &str) -> Output {
    let path =
        Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("{name}-{}.ibs", std::process::id()));
    std::fs::write(&path, input).unwrap();
    let output = inspect(&path);
    std::fs::remove_file(&path).unwrap();
    output
}

#[test]
fn deterministic_report_and_exit_status() {
    // Fixture, exit status, line of the first component, diagnostics,
    // findings, violations.
    for (name, status, line, count, findings, violations) in [
        ("board", 0, 8, 0, 0, 0),
        ("linear", 0, 5, 0, 0, 0),
        ("tables", 0, 5, 0, 0, 0),
        ("non-monotonic", 1, 5, 0, 2, 0),
        ("vendor-extension", 1, 5, 4, 3, 0),
        // [Ramp] on its Output model.
        ("broken", 1, 4, 7, 0, 1),
    ] {
        let path = Path::new("tests/fixtures").join(format!("{name}.ibs"));
        let first = inspect(&path);
        assert_eq!(first.status.code(), Some(status), "{name}");
        assert!(first.stderr.is_empty(), "{name}");
        assert_eq!(first.stdout, inspect(&path).stdout, "{name}");
        let report: serde_json::Value = serde_json::from_slice(&first.stdout).unwrap();
        assert_eq!(report["ok"], status == 0, "{name}");
        assert_eq!(report["components"]["items"][0]["line"], line, "{name}");
        assert_eq!(report["diagnostics"]["total"], count, "{name}");
        assert_eq!(report["check"]["findings"]["total"], findings, "{name}");
        assert_eq!(report["violations"]["total"], violations, "{name}");
    }
}

#[test]
fn a_finding_names_its_line_and_skips_do_not_fail_the_file() {
    let path = Path::new("tests/fixtures/non-monotonic.ibs");
    let output = inspect(path);
    let report: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    let findings = &report["check"]["findings"];
    assert_eq!(findings["total"], 2);
    let first = &findings["items"][0];
    assert_eq!(first["line"], 22);
    assert_eq!(first["kind"], "non_monotonic");
    assert_eq!(first["subject"], serde_json::json!({"state": "low"}));
    assert_eq!(first["index"], 9);

    // A file the checker cannot finish is still ok when it finds nothing.
    let path = Path::new("tests/fixtures/linear.ibs");
    let report: serde_json::Value = serde_json::from_slice(&inspect(path).stdout).unwrap();
    assert_eq!(report["ok"], true);
    assert_eq!(report["check"]["skipped"]["total"], 16);
    assert_eq!(
        report["check"]["skipped"]["items"][0],
        serde_json::json!({
            "line": 22, "model": "Linear", "corner": "min",
            "subject": {"table": "pullup"}, "reason": "column_not_available"
        })
    );
}

/// `linear.ibs` with each `(from, to)` edit applied.
fn edited(edits: &[(&str, &str)]) -> String {
    let mut text = include_str!("fixtures/linear.ibs").to_owned();
    for (from, to) in edits {
        assert!(text.contains(from), "{from:?} is not in linear.ibs");
        text = text.replacen(from, to, 1);
    }
    text
}

/// The one-based line of `linear.ibs` that starts with `start`.
fn line_of(text: &str, start: &str) -> usize {
    text.lines()
        .position(|line| line.starts_with(start))
        .unwrap()
        + 1
}

const RAMP: &str = "[Ramp]\n| variable  typ    min  max\ndV/dt_r     2.0/1n  NA   NA\n\
                    dV/dt_f     2.0/1n  NA   NA\nR_load = 50\n";
const PACKAGE: &str = "[Package]\nR_pkg 1m NA NA\nL_pkg 1n NA NA\nC_pkg 1p NA NA\n";

/// The `(line, kind, item, owner)` of each violation of `text`, and whether
/// `inspect` fails on them alone.
fn violations(name: &str, text: &str) -> Vec<(u64, String, String, Option<String>)> {
    let output = scratch(name, text);
    let report: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(report["diagnostics"]["total"], 0, "{name}");
    assert_eq!(report["check"]["findings"]["total"], 0, "{name}");
    let items = report["violations"]["items"].as_array().unwrap();
    let status = i32::from(!items.is_empty());
    assert_eq!(output.status.code(), Some(status), "{name}");
    assert_eq!(report["ok"], status == 0, "{name}");
    items
        .iter()
        .map(|item| {
            let text = |key: &str| item[key].as_str().map(str::to_owned);
            (
                item["line"].as_u64().unwrap(),
                text("kind").unwrap(),
                text("item").unwrap(),
                text("owner"),
            )
        })
        .collect()
}

#[test]
fn each_missing_item_names_the_line_that_should_hold_it() {
    let component = Some(("[Component]", "Driver"));
    let model = Some(("[Model]", "Linear"));
    for (item, edit, owner) in [
        ("[File Name]", "[File Name] linear.ibs\n", None),
        ("[File Rev]", "[File Rev] 1.0\n", None),
        ("[Manufacturer]", "[Manufacturer] Example Lab\n", component),
        ("[Package]", PACKAGE, component),
        ("R_pkg", "R_pkg 1m NA NA\n", component),
        ("L_pkg", "L_pkg 1n NA NA\n", component),
        ("C_pkg", "C_pkg 1p NA NA\n", component),
        (
            "[Pin]",
            "[Pin] signal_name model_name\nA OUT Linear\n",
            component,
        ),
        ("Model_type", "Model_type I/O\n", model),
        ("C_comp", "C_comp 1p NA NA\n", model),
        ("[Ramp]", RAMP, model),
    ] {
        let text = edited(&[(edit, "")]);
        let line = owner.map_or(1, |(keyword, _)| line_of(&text, keyword));
        let expected = (
            line as u64,
            "missing".to_owned(),
            item.to_owned(),
            owner.map(|(_, name)| name.to_owned()),
        );
        assert_eq!(violations("missing", &text), [expected], "{item}");
    }
}

#[test]
fn an_unknown_model_names_its_row_and_model_names_match_by_case() {
    for model in ["Nope", "linear"] {
        let text = edited(&[("A OUT Linear", &format!("A OUT {model}"))]);
        let expected = (
            line_of(&text, "A OUT") as u64,
            "unknown_model".to_owned(),
            model.to_owned(),
            Some("Driver".to_owned()),
        );
        assert_eq!(violations("pin", &text), [expected]);
    }
    let text = edited(&[
        ("A OUT Linear", "A OUT Pick"),
        (
            "[Model] Linear",
            "[Model Selector] Pick\nLinear Known\nNope Unknown\n[Model] Linear",
        ),
    ]);
    let expected = (
        line_of(&text, "Nope") as u64,
        "unknown_model".to_owned(),
        "Nope".to_owned(),
        Some("Pick".to_owned()),
    );
    assert_eq!(violations("selector", &text), [expected]);
}

#[test]
fn reserved_pins_and_a_split_c_comp_are_accepted() {
    let rows = "A OUT Linear\nB VDD POWER\nC VDD power\nD VSS Gnd\nE NC nc\n\
                F X CircuitCall\n";
    let text = edited(&[("A OUT Linear\n", rows)]);
    assert_eq!(violations("reserved", &text), []);
    for split in ["pullup", "pulldown", "power_clamp", "gnd_clamp"] {
        let text = edited(&[("C_comp 1p", &format!("C_comp_{split} 1p"))]);
        assert_eq!(violations("split", &text), [], "{split}");
    }
}

#[test]
fn a_ramp_is_required_of_output_capable_model_types_only() {
    let types = [
        ("Input", false),
        ("Input_ECL", false),
        ("Input_diff", false),
        ("Terminator", false),
        ("Series", false),
        ("Series_switch", false),
        ("Output", true),
        ("I/O", true),
        ("3-state", true),
        ("Open_drain", true),
        ("I/O_open_drain", true),
        ("Open_sink", true),
        ("I/O_open_sink", true),
        ("Open_source", true),
        ("I/O_open_source", true),
        ("Output_ECL", true),
        ("I/O_ECL", true),
        ("3-state_ECL", true),
        ("Output_diff", true),
        ("I/O_diff", true),
        ("3-state_diff", true),
    ];
    for (kind, required) in types {
        let text = edited(&[
            (RAMP, ""),
            ("Model_type I/O", &format!("Model_type {kind}")),
        ]);
        let file = parse(text.as_bytes()).unwrap();
        let items: Vec<_> = file.violations.iter().map(|v| v.item).collect();
        let expected: &[&str] = if required { &["[Ramp]"] } else { &[] };
        assert_eq!(items, expected, "{kind}");
    }
}

#[test]
fn a_malformed_item_is_an_error_and_not_also_missing() {
    let text = edited(&[
        ("R_pkg 1m", "R_pkg NA"),
        ("Model_type I/O", "Model_type Foo"),
        ("C_comp 1p", "C_comp NA"),
        ("dV/dt_f     2.0/1n  NA   NA\n", ""),
    ]);
    let error = parse(text.as_bytes()).unwrap_err();
    assert_eq!(error.partial.violations, []);
    let text = edited(&[("signal_name model_name", "signal model")]);
    assert_eq!(parse(text.as_bytes()).unwrap_err().partial.violations, []);
}

#[test]
fn violations_are_capped_with_a_total() {
    let mut text = edited(&[("A OUT Linear\n", "")]);
    let rows: String = (0..MAX_ITEMS + 3)
        .map(|i| format!("{i} S Nope\n"))
        .collect();
    text = text.replace(
        "[Pin] signal_name model_name\n",
        &format!("[Pin] signal_name model_name\n{rows}"),
    );
    let output = scratch("many", &text);
    let report: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    let list = &report["violations"];
    assert_eq!(list["total"], MAX_ITEMS + 3);
    assert_eq!(list["limit"], MAX_ITEMS);
    assert_eq!(list["items"].as_array().unwrap().len(), MAX_ITEMS);
}

#[test]
fn every_preview_has_a_limit_and_total_and_a_late_error_still_fails() {
    let n = MAX_ITEMS + 3;
    let mut input = String::from("[IBIS Ver] 7.2\n");
    for i in 0..n {
        input.push_str(&format!("[Notes] note {i}\n[Extension {i}]\n"));
        input.push_str(&"payload\n".repeat(n));
    }
    for i in 0..n {
        input.push_str(&format!("[Component] C{i}\n[Pin] signal_name model_name\n"));
        for j in 0..n {
            input.push_str(&format!("{j} Signal{j} S{j}\n"));
        }
    }
    for i in 0..n {
        input.push_str(&format!("[Model Selector] S{i}\n"));
        for j in 0..n {
            input.push_str(&format!("M{j} Option {j}\n"));
        }
    }
    for i in 0..n {
        input.push_str(&format!(
            "[Model] M{i}\nModel_type Output\nC_comp 1p NA NA\n[Pulldown]\n"
        ));
        for v in 0..n {
            input.push_str(&format!("{v} 0 NA NA\n"));
        }
        input.push_str("[Ramp]\ndV/dt_r 1/1n NA NA\ndV/dt_f 1/1n NA NA\n");
        for j in 0..n {
            input.push_str(&format!(
                "[Rising Waveform]\nR_fixture = 50\nV_fixture = {j}\n"
            ));
            for t in 0..n {
                input.push_str(&format!("{t}n 0 NA NA\n"));
            }
        }
    }
    input.push_str("[Voltage Range] NA NA NA\n[End]\n");
    let err = parse(input.as_bytes()).unwrap_err();
    let model = &err.partial.models[n - 1];
    assert_eq!(model.pulldown.as_ref().unwrap().rows.len(), n);
    assert_eq!(model.rising.len(), n);
    assert_eq!(model.rising[0].points.len(), n);
    assert_eq!(err.partial.unknown[n - 1].rows.len(), n);
    assert_eq!(err.partial.components[n - 1].pins.len(), n);
    assert_eq!(err.partial.diagnostics.len(), n + 1);

    let output = scratch("large", &input);
    assert_eq!(output.status.code(), Some(1));
    let report: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(report["ok"], false);
    let check = |list: &serde_json::Value, total| {
        assert_eq!(list["total"], total);
        assert_eq!(list["limit"], MAX_ITEMS);
        assert_eq!(list["items"].as_array().unwrap().len(), MAX_ITEMS);
    };
    for key in [
        "metadata",
        "components",
        "model_selectors",
        "models",
        "unknown",
    ] {
        check(&report[key], n);
    }
    check(&report["components"]["items"][0]["pins"], n);
    check(&report["model_selectors"]["items"][0]["entries"], n);
    check(&report["unknown"]["items"][0]["rows"], n);
    check(&report["diagnostics"], n + 1);
    let first = &report["models"]["items"][0];
    check(&first["pulldown"]["rows"], n);
    check(&first["rising"], n);
    check(&first["rising"]["items"][0]["points"], n);
    let totals: Vec<_> = err
        .partial
        .models
        .iter()
        .map(|model| check_model(&model.model()))
        .collect();
    check(
        &report["check"]["findings"],
        totals.iter().map(|r| r.total_findings).sum::<usize>(),
    );
    check(
        &report["check"]["skipped"],
        totals.iter().map(|r| r.total_skipped).sum::<usize>(),
    );
    for key in ["findings", "skipped"] {
        let lines: Vec<_> = report["check"][key]["items"]
            .as_array()
            .unwrap()
            .iter()
            .map(|item| item["line"].as_u64().unwrap())
            .collect();
        assert!(
            lines.windows(2).all(|pair| pair[0] <= pair[1]),
            "{key}: {lines:?}"
        );
    }
}

#[test]
fn the_check_total_counts_findings_beyond_every_cap() {
    // 100 rows alternating between two voltages: out of order and repeated.
    let mut input = String::from(
        "[IBIS Ver] 7.2\n[Model] M\nModel_type Output\nC_comp 1p NA NA\n\
         [Voltage Range] 3.3 3.0 3.6\n[Pulldown]\n",
    );
    for v in 0..100 {
        input.push_str(&format!("{} 0 NA NA\n", v % 2));
    }
    input.push_str("[End]\n");
    let file = parse(input.as_bytes()).unwrap();
    let report = check_model(&file.models[0].model());
    assert!(report.total_findings > MAX_FINDINGS);
    let check = file.check();
    assert_eq!(check.findings.total, report.total_findings);
    assert_eq!(check.findings.items.len(), MAX_FINDINGS);
    assert_eq!(check.skipped.total, report.total_skipped);
    let output = scratch("capped", &input);
    assert_eq!(output.status.code(), Some(1));
    let json: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(json["check"]["findings"]["total"], report.total_findings);
    assert_eq!(
        json["check"]["findings"]["items"].as_array().unwrap().len(),
        MAX_ITEMS
    );
    assert_eq!(json["check"]["skipped"]["total"], report.total_skipped);
}

#[test]
fn usage_and_io_failures_do_not_emit_a_report() {
    for output in [
        Command::new(env!("CARGO_BIN_EXE_ibis-si"))
            .output()
            .unwrap(),
        inspect(Path::new("tests/fixtures/missing.ibs")),
    ] {
        assert_eq!(output.status.code(), Some(2));
        assert!(output.stdout.is_empty());
        assert!(!output.stderr.is_empty());
    }
}
