//! CLI checks using synthetic IBIS 7.2 §§3–6 input.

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

#[test]
fn deterministic_report_and_exit_status() {
    for (name, status, line, count) in [
        ("board", 0, 8, 0),
        ("vendor-extension", 0, 5, 4),
        ("broken", 1, 4, 7),
    ] {
        let path = Path::new("tests/fixtures").join(format!("{name}.ibs"));
        let first = inspect(&path);
        assert_eq!(first.status.code(), Some(status));
        assert!(first.stderr.is_empty());
        assert_eq!(first.stdout, inspect(&path).stdout);
        let report: serde_json::Value = serde_json::from_slice(&first.stdout).unwrap();
        assert_eq!(report["ok"], status == 0);
        assert_eq!(report["components"]["items"][0]["line"], line);
        assert_eq!(report["diagnostics"]["total"], count);
    }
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
            "[Model] M{i}\nModel_type Output\nC_comp 1p NA NA\n"
        ));
    }
    input.push_str("[Voltage Range] NA NA NA\n[End]\n");
    let err = parse(input.as_bytes()).unwrap_err();
    assert_eq!(err.partial.unknown[n - 1].rows.len(), n);
    assert_eq!(err.partial.components[n - 1].pins.len(), n);
    assert_eq!(err.partial.diagnostics.len(), n + 1);

    let path =
        Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("large-{}.ibs", std::process::id()));
    std::fs::write(&path, input).unwrap();
    let output = inspect(&path);
    std::fs::remove_file(&path).unwrap();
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
