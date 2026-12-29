//! CLI checks using synthetic IBIS 7.2 §§3–7 input.

use ibis_si::check::{check_model, MAX_FINDINGS};
use ibis_si::parse::{parse, Severity, MAX_ITEMS};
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
        ("package", 0, 6, 0, 0, 0),
        ("package-banded", 0, 6, 0, 0, 0),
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

/// `submodel.ibs` with each `(from, to)` edit applied once.
fn edited_submodel(edits: &[(&str, &str)]) -> String {
    let mut text = include_str!("fixtures/submodel.ibs").to_owned();
    for (from, to) in edits {
        assert!(text.contains(from), "{from:?} is not in submodel.ibs");
        text = text.replacen(from, to, 1);
    }
    text
}

/// The `(line, kind, item, owner)` of each violation of `text` as `violations`
/// does, allowing the warnings with which the reader keeps the tables of a
/// bus hold or a fall back as text.
fn submodel_violations(name: &str, text: &str) -> Vec<(u64, String, String, Option<String>)> {
    let output = scratch(name, text);
    let report: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    let warnings = |item: &serde_json::Value| item["severity"] == "warning";
    assert_eq!(report["diagnostics"]["total"], 5, "{name}");
    assert!(
        report["diagnostics"]["items"]
            .as_array()
            .unwrap()
            .iter()
            .all(warnings),
        "{name}"
    );
    assert_eq!(report["check"]["findings"]["total"], 0, "{name}");
    let items = report["violations"]["items"].as_array().unwrap();
    let status = i32::from(!items.is_empty());
    assert_eq!(output.status.code(), Some(status), "{name}");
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
fn submodel_violations_name_their_row_or_keyword() {
    // A row that names no [Submodel] is a violation at the row, in the
    // model's name, as an unknown model is.
    let renamed = edited_submodel(&[("[Submodel] Dyn_clamp\n", "[Submodel] Other\n")]);
    assert_eq!(
        submodel_violations("submodel-unknown", &renamed),
        [(
            line_of(&renamed, "Dyn_clamp") as u64,
            "unknown_submodel".to_owned(),
            "Dyn_clamp".to_owned(),
            Some("Linear".to_owned())
        )]
    );
    // A [Submodel] without its Submodel_type reports its keyword, and a
    // dynamic clamp without a clamp or pulse table likewise.
    let untyped = edited_submodel(&[("Submodel_type Dynamic_clamp\n", "")]);
    assert_eq!(
        submodel_violations("submodel-untyped", &untyped),
        [(
            line_of(&untyped, "[Submodel] Dyn_clamp") as u64,
            "missing".to_owned(),
            "Submodel_type".to_owned(),
            Some("Dyn_clamp".to_owned())
        )]
    );
    for (name, kind) in [("Bus_hold_1", "Bus_hold"), ("Fall_back_1", "Fall_back")] {
        let dynamic = edited_submodel(&[(
            &format!("[Submodel] {name}\nSubmodel_type {kind}\n"),
            &format!("[Submodel] {name}\nSubmodel_type Dynamic_clamp\n"),
        )]);
        assert_eq!(
            submodel_violations("submodel-tableless", &dynamic),
            [(
                line_of(&dynamic, &format!("[Submodel] {name}")) as u64,
                "missing".to_owned(),
                "[GND Clamp]".to_owned(),
                Some(name.to_owned())
            )],
            "{name}"
        );
    }
    // The file as written has none.
    assert!(submodel_violations("submodel", include_str!("fixtures/submodel.ibs")).is_empty());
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
        // Each model adds every submodel, which the file defines later.
        input.push_str("[Add Submodel]\n");
        for j in 0..n {
            input.push_str(&format!("D{j} All\n"));
        }
    }
    for i in 0..n {
        input.push_str(&format!(
            "[Submodel] D{i}\nSubmodel_type Dynamic_clamp\n[Submodel Spec]\nV_trigger_f 1.4 1.2 1.6\n[GND Pulse Table]\n"
        ));
        for t in 0..n {
            input.push_str(&format!("{t}n 0 NA NA\n"));
        }
        input.push_str("[GND Clamp]\n");
        for v in 0..n {
            input.push_str(&format!("{v} 0 NA NA\n"));
        }
    }
    input.push_str("[Voltage Range] NA NA NA\n[End]\n");
    let err = parse(input.as_bytes()).unwrap_err();
    let model = &err.partial.models[n - 1];
    assert_eq!(model.pulldown.as_ref().unwrap().rows.len(), n);
    assert_eq!(model.rising.len(), n);
    assert_eq!(model.rising[0].points.len(), n);
    assert_eq!(model.submodels.len(), n);
    let submodel = &err.partial.submodels[n - 1];
    assert_eq!(submodel.gnd_clamp.as_ref().unwrap().rows.len(), n);
    assert_eq!(submodel.gnd_pulse.as_ref().unwrap().points.len(), n);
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
        "submodels",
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
    check(&first["submodels"], n);
    let submodel = &report["submodels"]["items"][0];
    check(&submodel["gnd_clamp"]["rows"], n);
    check(&submodel["gnd_pulse"]["points"], n);
    assert_eq!(
        report["submodels"]["items"][0]["line"],
        line_of(&input, "[Submodel] D0")
    );
    let totals: Vec<_> = err
        .partial
        .models
        .iter()
        .map(|model| check_model(&model.model(&err.partial.submodels)))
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
    let report = check_model(&file.models[0].model(&file.submodels));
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

/// `linear.ibs` with the pins `rows` added after pin `A` and then a
/// `[Diff Pin]` of `columns` and `pairs`.
fn differential(rows: &str, columns: &str, pairs: &str) -> String {
    edited(&[(
        "A OUT Linear\n",
        &format!("A OUT Linear\n{rows}[Diff Pin] {columns}\n{pairs}"),
    )])
}

const FOUR: &str = "inv_pin vdiff tdelay_typ";
const SIX: &str = "inv_pin vdiff tdelay_typ tdelay_min tdelay_max";
const MATES: &str = "Z OUTN Linear\nC CLK Linear\nD CLKN Linear\n";

#[test]
fn diff_pairs_resolve_signs_and_na_defaults() {
    // Row, then vdiff and the typ, min and max delays it stands for.
    let cases = [
        (FOUR, "A Z -150mV -1ns", [0.15, -1e-9, 0.0, -1e-9]),
        (FOUR, "A Z 150mV 1ns", [0.15, 1e-9, 0.0, 1e-9]),
        (FOUR, "A Z NA NA", [0.2, 0.0, 0.0, 0.0]),
        (SIX, "A Z 0V 1ns", [0.0, 1e-9, 0.0, 1e-9]),
        (SIX, "A Z na 1ns NA NA", [0.2, 1e-9, 0.0, 1e-9]),
        (SIX, "A Z 1V NA -1ns -2ns", [1.0, 0.0, -1e-9, -2e-9]),
        (SIX, "A Z 1V 1ns NA 2ns", [1.0, 1e-9, 0.0, 2e-9]),
        (SIX, "A Z 1V 1ns 3ns NA", [1.0, 1e-9, 3e-9, 1e-9]),
    ];
    for (columns, row, expected) in cases {
        // The values do not depend on the model type.
        for model_type in ["I/O", "Input", "Output"] {
            let text = differential(MATES, columns, &format!("{row}\n"))
                .replace("Model_type I/O", &format!("Model_type {model_type}"));
            let file = parse(text.as_bytes()).unwrap();
            let pair = file.components[0].diff_pins[0];
            assert_eq!((pair.pin, pair.inv_pin), ("A", "Z"), "{row}");
            assert_eq!(pair.line, line_of(&text, row), "{row}");
            let values = [
                pair.vdiff,
                pair.tdelay_typ,
                pair.tdelay_min,
                pair.tdelay_max,
            ];
            for (value, expected) in values.into_iter().zip(expected) {
                assert!((value - expected).abs() < 1e-18, "{row}: {values:?}");
            }
        }
    }
}

#[test]
fn diff_pair_preview_is_bounded_and_the_keyword_is_optional() {
    let count = MAX_ITEMS + 1;
    let pins: String = (0..count)
        .map(|i| format!("P{i} P Linear\nN{i} N Linear\n"))
        .collect();
    let pairs: String = (0..count).map(|i| format!("P{i} N{i} NA NA\n")).collect();
    let output = scratch("diff-many", &differential(&pins, FOUR, &pairs));
    assert_eq!(output.status.code(), Some(0));
    let report: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(report["diagnostics"]["total"], 0);
    let preview = &report["components"]["items"][0]["diff_pins"];
    assert_eq!(preview["total"], count);
    assert_eq!(preview["limit"], MAX_ITEMS);
    let items = preview["items"].as_array().unwrap();
    assert_eq!(items.len(), MAX_ITEMS);
    for (i, item) in items.iter().enumerate() {
        assert_eq!(item["pin"], format!("P{i}"));
        assert_eq!(item["inv_pin"], format!("N{i}"));
    }
    assert_eq!(items[0]["vdiff"], 0.2);

    let output = inspect(Path::new("tests/fixtures/linear.ibs"));
    assert_eq!(output.status.code(), Some(0));
    let report: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(report["components"]["items"][0]["diff_pins"]["total"], 0);
}

/// Asserts that `inspect` fails on `text` with its first diagnostic an error
/// on `line` whose message is `message`.
fn rejected(text: &str, line: usize, message: &str) {
    let output = scratch("diff-bad", text);
    assert_eq!(output.status.code(), Some(1), "{message}: {text}");
    let report: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    let first = &report["diagnostics"]["items"][0];
    assert_eq!(first["severity"], "error", "{message}: {text}");
    assert_eq!(first["line"], line, "{message}: {text}");
    assert_eq!(first["message"], message, "{text}");
}

#[test]
fn a_bad_diff_pin_row_or_header_is_named_by_line() {
    let undeclared = "pin is not declared in [Pin]";
    let reused = "pin already belongs to a differential pair";
    let columns = "expected four or six columns";
    let long = "number exceeds 9 characters";
    let number = "expected a finite number";
    let mates = format!("{MATES}ABCDE E Linear\n");
    // Header columns and rows; the last row is the bad one.
    for (header, rows, message) in [
        (FOUR, "A Q 0V 1ns", undeclared),
        (FOUR, "Q Z 0V 1ns", undeclared),
        (FOUR, "a Z 0V 1ns", undeclared),
        (FOUR, "A z 0V 1ns", undeclared),
        (FOUR, "A A 0V 1ns", "a pin cannot pair with itself"),
        (FOUR, "A Z 0V 1ns\nA C 0V 1ns", reused),
        (FOUR, "A Z 0V 1ns\nC Z 0V 1ns", reused),
        (FOUR, "A Z 0V 1ns\nZ A 0V 1ns", reused),
        (FOUR, "A Z 0V 1ns\nA Z 0V 1ns", reused),
        (FOUR, "A Z 0V", columns),
        (SIX, "A Z 0V 1ns NA", columns),
        (SIX, "A Z 0V 1ns NA NA NA", columns),
        (
            FOUR,
            "A Z 0V 1ns NA NA",
            "six columns need tdelay_min and tdelay_max headers",
        ),
        (FOUR, "ABCDEF Z 0V 1ns", "pin name exceeds 5 characters"),
        (FOUR, "A ABCDEF 0V 1ns", "pin name exceeds 5 characters"),
        (FOUR, "A Z 0.1500000V 1ns", long),
        (FOUR, "A Z 0V 1.000000ns", long),
        (SIX, "A Z 0V 1ns 1.000000ns NA", long),
        (SIX, "A Z 0V 1ns NA 1.000000ns", long),
        (FOUR, "A Z abc 1ns", number),
        (FOUR, "A Z 0V 1e-", number),
        (SIX, "A Z 0V 1ns x NA", number),
        (SIX, "A Z 0V 1ns NA x", number),
    ] {
        let text = differential(&mates, header, &format!("{rows}\n"));
        // The line before [Model] is the last row.
        rejected(&text, line_of(&text, "[Model]") - 1, message);
    }

    // Exactly five and nine characters are within the limits.
    let text = differential(&mates, FOUR, "A ABCDE 0.150000V 1.00000ns\n");
    assert_eq!(
        parse(text.as_bytes()).unwrap().components[0]
            .diff_pins
            .len(),
        1
    );

    for model in ["POWER", "gnd", "Nc", "CircuitCall"] {
        for row in ["A Z 0V 1ns", "Z A 0V 1ns"] {
            let text = differential(&format!("Z X {model}\n"), FOUR, &format!("{row}\n"));
            rejected(&text, line_of(&text, row), "pin has a reserved model name");
        }
    }

    let headers = "expected inv_pin vdiff tdelay_typ and optional tdelay_min tdelay_max headers";
    for header in [
        "",
        "inv_pin vdiff",
        "inv vdiff tdelay_typ",
        "Inv_pin vdiff tdelay_typ",
        "inv_pin vdiff tdelay_typ tdelay_min",
        "inv_pin vdiff tdelay_typ tdelay_max",
        "inv_pin vdiff tdelay_typ tdelay_max tdelay_min",
    ] {
        let text = differential(MATES, header, "A Z 0V 1ns\n");
        rejected(&text, line_of(&text, "[Diff Pin]"), headers);
    }
    let text = differential(MATES, FOUR, "");
    rejected(&text, line_of(&text, "[Diff Pin]"), "empty table");
    let text = differential(
        MATES,
        FOUR,
        &format!("A Z 0V 1ns\n[Diff Pin] {FOUR}\nC D 0V 1ns\n"),
    );
    rejected(
        &text,
        line_of(&text, "[Diff Pin]") + 2,
        "duplicate [Diff Pin]",
    );

    // Pins are those the same component has already declared.
    let other = format!(
        "[Component] Other\n[Manufacturer] Example Lab\n{PACKAGE}[Pin] signal_name model_name\n\
         Y OUT Linear\n[Diff Pin] {FOUR}\nA Y 0V 1ns\n[Model] Linear"
    );
    let text = edited(&[("[Model] Linear", &other)]);
    rejected(&text, line_of(&text, "A Y"), undeclared);
    let text = edited(&[("[Pin]", &format!("[Diff Pin] {FOUR}\nA Z 0V 1ns\n[Pin]"))]);
    rejected(&text, line_of(&text, "A Z"), undeclared);
}

/// A complete `[Define Package Model]` of one pin whose stubs are described
/// in sections: the shortest block the reader accepts.
const PACKAGE_MODEL: &str = "[Define Package Model] Package1\n[Manufacturer] Other Lab\n\
                            [OEM] Other\n[Description] One pin\n[Number Of Pins] 1\n\
                            [Number Of Sections] 1\n[Pin Numbers]\nA Len=0 L=1n/\n\
                            [End Package Model]\n";

#[test]
fn a_retained_top_level_declaration_ends_the_component() {
    let extension = format!("[Diff Pin] {FOUR}\nA Z -150mV -1ns\n");
    let pins = "A OUT Linear\nZ INV Linear\n";
    for keyword in [
        "[Test Data] Data1\n",
        "[Test Load] Load1\n",
        "[External Circuit] Circuit1\n",
        PACKAGE_MODEL,
        "[Interconnect Model Set] Set1\n",
    ] {
        let inside = format!("{pins}{extension}{keyword}");
        let text = edited(&[("A OUT Linear\n", &inside)]);
        let file = parse(text.as_bytes()).unwrap();
        assert_eq!(file.components[0].diff_pins.len(), 1, "{keyword}");
        assert_eq!(
            file.package_models.len(),
            usize::from(keyword == PACKAGE_MODEL)
        );

        let outside = format!("{pins}{keyword}{extension}");
        let text = edited(&[("A OUT Linear\n", &outside)]);
        let file = parse(text.as_bytes()).unwrap_err().partial;
        // The retained keyword warns first; the header is the only error.
        let errors: Vec<_> = file
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .map(|d| (d.line, d.message.as_ref()))
            .collect();
        let header = line_of(&text, "[Diff Pin]");
        assert_eq!(
            errors,
            [(header, "expected a preceding [Component]")],
            "{keyword}"
        );
        assert!(file.components[0].diff_pins.is_empty(), "{keyword}");
    }
}

#[test]
fn a_definition_keeps_its_own_manufacturer() {
    // A [Manufacturer] inside a definition or an interconnect model set is
    // that block's, not the component's.
    let block = format!("{PACKAGE_MODEL}[End]");
    let text = edited(&[("[End]", &block)]);
    let file = parse(text.as_bytes()).unwrap();
    assert_eq!(file.components[0].manufacturer, Some("Example Lab"));
    assert_eq!(file.package_models[0].manufacturer, Some("Other Lab"));
    assert!(
        file.diagnostics
            .iter()
            .all(|d| d.severity == Severity::Warning),
        "{:?}",
        file.diagnostics
    );
    let block = "[Interconnect Model Set] Block1\n[Manufacturer] Other Lab\n[End]";
    let text = edited(&[("[End]", block)]);
    let file = parse(text.as_bytes()).unwrap();
    assert_eq!(file.components[0].manufacturer, Some("Example Lab"));
    assert!(
        file.diagnostics
            .iter()
            .all(|d| d.severity == Severity::Warning),
        "{:?}",
        file.diagnostics
    );
}

/// `linear.ibs` whose component has `count` pins `P0`... and names a package
/// model of them, each matrix a `Banded_matrix` of bandwidth 1 circling back.
fn banded(count: usize) -> String {
    let names: Vec<String> = (0..count).map(|i| format!("P{i}")).collect();
    let pins = names
        .iter()
        .map(|name| format!("{name} OUT Linear\n"))
        .collect::<String>();
    let numbers = names
        .iter()
        .map(|name| format!("{name}\n"))
        .collect::<String>();
    let matrix = |keyword: &str, value: &str| {
        let rows = names
            .iter()
            .map(|name| format!("[Row] {name}\n{value} {value}\n"))
            .collect::<String>();
        format!("[{keyword}] Banded_matrix\n[Bandwidth] 1\n{rows}")
    };
    let model = LINEAR[LINEAR.find("[Model] Linear").unwrap()..].replace("[End]\n", "");
    format!(
        "[IBIS Ver] 7.2\n[File Name] linear.ibs\n[File Rev] 1.0\n[Component] Driver\n\
         [Manufacturer] Example Lab\n[Package]\nR_pkg 1m NA NA\nL_pkg 1n NA NA\n\
         C_pkg 1p NA NA\n[Package Model] many\n[Pin] signal_name model_name\n{pins}\
         {model}\n[Define Package Model] many\n[Manufacturer] Example Lab\n\
         [OEM] Acme Package Co.\n[Description] {count} pins\n[Number Of Pins] {count}\n\
         [Pin Numbers]\n{numbers}\n[Model Data]\n{}{}{}[End Model Data]\n\
         [End Package Model]\n[End]\n",
        matrix("Resistance Matrix", "1m"),
        matrix("Inductance Matrix", "1n"),
        matrix("Capacitance Matrix", "1p"),
    )
}

const LINEAR: &str = include_str!("fixtures/linear.ibs");

#[test]
fn package_models_are_listed_with_bounded_previews() {
    let path = Path::new("tests/fixtures/package-banded.ibs");
    let first = inspect(path);
    assert_eq!(first.status.code(), Some(0));
    assert!(first.stderr.is_empty());
    assert_eq!(first.stdout, inspect(path).stdout);
    let report: serde_json::Value = serde_json::from_slice(&first.stdout).unwrap();
    let component = &report["components"]["items"][0];
    assert_eq!(
        component["package_model"],
        serde_json::json!({"line": 12, "value": "banded_pkg"})
    );
    assert!(component.get("interconnect").is_none());
    let output = inspect(Path::new("tests/fixtures/linear.ibs"));
    let plain: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert!(plain["components"]["items"][0]
        .get("package_model")
        .is_none());
    assert_eq!(plain["package_models"]["total"], 0);
    let models = &report["package_models"];
    assert_eq!(models["total"], 1);
    assert_eq!(models["limit"], MAX_ITEMS);
    let model = &models["items"][0];
    assert_eq!(model["line"], 61);
    assert_eq!(model["name"], "banded_pkg");
    assert_eq!(model["manufacturer"], "Example Lab");
    assert_eq!(model["oem"], "Acme Package Co.");
    assert_eq!(model["pins"]["total"], 4);
    assert_eq!(
        model["pins"]["items"][3],
        serde_json::json!({"line": 70, "value": "D"})
    );
    assert!(model.get("sections").is_none());
    assert_eq!(model["data"]["coupled"], true);
    let inductance = &model["data"]["inductance"];
    assert_eq!(inductance["line"], 84);
    assert_eq!(
        inductance["format"],
        serde_json::json!({"banded": {"bandwidth": 1, "wrap": true}})
    );
    assert_eq!(
        inductance["rows"]["items"][3],
        serde_json::json!({
            "line": 92,
            "entries": {
                "total": 4,
                "limit": MAX_ITEMS,
                // The entry circling back from D to A comes first.
                "items": [0.2 * 1e-9, 0.0, 0.2 * 1e-9, 1.3 * 1e-9]
            }
        })
    );
    assert_eq!(
        model["data"]["resistance"]["format"],
        serde_json::json!({"banded": {"bandwidth": 1, "wrap": false}})
    );

    // Every list of a large model is capped: the models, the pins of one,
    // its rows and the entries of each row.
    let n = MAX_ITEMS + 3;
    let output = scratch("package-many", &banded(n));
    assert_eq!(output.status.code(), Some(0));
    let report: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    let check = |list: &serde_json::Value, total| {
        assert_eq!(list["total"], total);
        assert_eq!(list["limit"], MAX_ITEMS);
        assert_eq!(
            list["items"].as_array().unwrap().len(),
            MAX_ITEMS.min(total)
        );
    };
    let model = &report["package_models"]["items"][0];
    check(&report["package_models"], 1);
    check(&model["pins"], n);
    let rows = &model["data"]["inductance"]["rows"];
    check(rows, n);
    check(&rows["items"][0]["entries"], n);
    check(&model["data"]["capacitance"]["rows"], n);
}
