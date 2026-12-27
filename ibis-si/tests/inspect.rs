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
    // Fixture, exit status, line of the first component, diagnostics, findings.
    for (name, status, line, count, findings) in [
        ("board", 0, 8, 0, 0),
        ("linear", 0, 5, 0, 0),
        ("tables", 0, 5, 0, 0),
        ("non-monotonic", 1, 5, 0, 2),
        ("vendor-extension", 1, 5, 4, 3),
        ("broken", 1, 4, 7, 0),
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
