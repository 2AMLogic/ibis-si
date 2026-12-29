//! CLI checks of `simulate` on synthetic IBIS 7.2 input: the same bytes as
//! the library call, the report, and every refusal with its exit code.

use ibis_si::buffer::derive;
use ibis_si::check::Edge;
use ibis_si::link::{
    Driver, Netlist, PatternDriver, Receiver, MAX_BITS, MAX_CROSSINGS, MAX_SAMPLES,
};
use ibis_si::model::Corner;
use ibis_si::parse::parse;
use ibis_si::pattern::{Polynomial, Prbs};
use std::{
    fs,
    path::{Path, PathBuf},
    process::{Command, Output},
};

const LINK: &str = include_str!("../examples/link.ibs");
const BOARD: &str = include_str!("fixtures/board.ibs");
const NON_MONOTONIC: &str = include_str!("fixtures/non-monotonic.ibs");
const BROKEN: &str = include_str!("fixtures/broken.ibs");

const NETLIST: &str = r#"{
    "step_s": 1e-11, "samples": 600,
    "nodes": [{"name": "tx"}, {"name": "rx"}],
    "lines": [{"from": "tx", "to": "rx", "z_ohm": 50, "delay_s": 1e-9}]
  }"#;

const RECEIVER: &str = r#"{"component": "Port", "pin": "A", "corner": "typ", "node": "rx"}"#;

/// A request for the `link.ibs` port driving its twin through `NETLIST`,
/// its waveform written to `wave.json`.
fn request(stimulus: &str) -> String {
    build(stimulus, r#","waveform_file": "wave.json""#)
}

fn build(stimulus: &str, tail: &str) -> String {
    format!(
        r#"{{
          "files": ["link.ibs"],
          "driver": {{"component": "Port", "pin": "A", "corner": "typ", "node": "tx", {stimulus}}},
          "receivers": [{RECEIVER}],
          "netlist": {NETLIST}{tail}
        }}"#
    )
}

const EDGE: &str = r#""edge": "rising", "start_s": 1e-9"#;
const PRBS: &str =
    r#""pattern": {"ui_s": 2e-9, "prbs": {"polynomial": "prbs7", "seed": 1, "length": 7}}"#;

/// A directory of scratch files for one test, removed when dropped.
struct Scratch(PathBuf);

impl Scratch {
    fn new(name: &str) -> Self {
        let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("simulate-{name}"));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        Self(dir)
    }

    fn write(&self, name: &str, text: &str) -> PathBuf {
        let path = self.0.join(name);
        fs::write(&path, text).unwrap();
        path
    }

    /// Run `simulate` on `text` written as `request.json` here.
    fn run(&self, text: &str) -> Output {
        let path = self.write("request.json", text);
        run(&path)
    }

    fn wave(&self) -> Vec<u8> {
        fs::read(self.0.join("wave.json")).unwrap()
    }
}

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn run(request: &Path) -> Output {
    Command::new(env!("CARGO_BIN_EXE_ibis-si"))
        .arg("simulate")
        .arg(request)
        .output()
        .unwrap()
}

fn stdout(output: &Output) -> serde_json::Value {
    assert!(
        output.stderr.is_empty(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    serde_json::from_slice(&output.stdout).unwrap()
}

fn stderr(output: &Output) -> String {
    assert!(
        output.stdout.is_empty(),
        "{}",
        String::from_utf8_lossy(&output.stdout)
    );
    String::from_utf8_lossy(&output.stderr).into_owned()
}

/// The seven bits the PRBS7 request plays.
fn seven_bits() -> Vec<bool> {
    Prbs::new(Polynomial::Prbs7, 1).unwrap().take(7).collect()
}

/// The equivalent library call: the port's model and package read from
/// `link.ibs`, driving `NETLIST` into its twin, as [`request`] names it.
fn library(pattern: bool) -> Vec<u8> {
    let file = parse(LINK.as_bytes()).unwrap();
    let component = &file.components[0];
    let section = file.models.iter().find(|m| m.name == "PushPull").unwrap();
    let model = section.model(&file.submodels);
    let package = file
        .package(component, &component.pins[0], Corner::Typ)
        .unwrap()
        .values;
    let netlist: Netlist = serde_json::from_str(NETLIST).unwrap();
    let receivers = [Receiver {
        node: "rx",
        model: &model,
        corner: Corner::Typ,
        package: Some(package),
        vinl: section.vinl,
        vinh: section.vinh,
    }];
    let wave = if pattern {
        let rising = derive(&model, Corner::Typ, Edge::Rising).unwrap();
        let falling = derive(&model, Corner::Typ, Edge::Falling).unwrap();
        netlist
            .drive_pattern_with(
                PatternDriver {
                    node: "tx",
                    model: &model,
                    rising: &rising,
                    falling: &falling,
                    bits: &seven_bits(),
                    ui_s: 2e-9,
                },
                Some(package),
                &receivers,
            )
            .unwrap()
    } else {
        let coefficients = derive(&model, Corner::Typ, Edge::Rising).unwrap();
        netlist
            .simulate_with(
                Some(&Driver {
                    node: "tx",
                    model: &model,
                    coefficients: &coefficients,
                    start_s: 1e-9,
                    package: Some(package),
                }),
                &receivers,
            )
            .unwrap()
    };
    serde_json::to_vec(&wave).unwrap()
}

#[test]
fn the_waveform_file_is_the_library_waveform_byte_for_byte() {
    let scratch = Scratch::new("bytes");
    scratch.write("link.ibs", LINK);
    for (stimulus, pattern) in [(EDGE, false), (PRBS, true)] {
        let output = scratch.run(&request(stimulus));
        assert_eq!(output.status.code(), Some(0), "{stimulus}");
        assert_eq!(scratch.wave(), library(pattern), "{stimulus}");
        // The file is exactly what the library serializes: no newline added.
        assert_eq!(scratch.wave().last(), Some(&b'}'));
        let report = stdout(&output);
        assert_eq!(report["waveform"]["samples"], 600);
        assert_eq!(report["waveform"]["traces"], 4);
        assert_eq!(report["waveform"]["file"], "wave.json");
        assert!(report.get("volts").is_none() && report.get("die_volts").is_none());
    }
}

#[test]
fn a_prbs_plays_as_the_same_bits_written_out() {
    let scratch = Scratch::new("prbs");
    scratch.write("link.ibs", LINK);
    let output = scratch.run(&request(PRBS));
    assert_eq!(output.status.code(), Some(0));
    let prbs_wave = scratch.wave();
    let prbs_report = stdout(&output);
    let bits: String = seven_bits()
        .iter()
        .map(|&b| if b { '1' } else { '0' })
        .collect();
    let written = format!(r#""pattern": {{"ui_s": 2e-9, "bits": "{bits}"}}"#);
    let output = scratch.run(&request(&written));
    assert_eq!(output.status.code(), Some(0));
    assert_eq!(scratch.wave(), prbs_wave);
    let written_report = stdout(&output);
    // The reports differ only in how the pattern was named.
    assert_eq!(written_report["driver"]["stimulus"]["pattern"]["bits"], 7);
    assert_eq!(
        prbs_report["driver"]["stimulus"]["pattern"],
        serde_json::json!({"ui_s": 2e-9, "bits": 7, "prbs": {"polynomial": "prbs7", "seed": 1, "length": 7}})
    );
    assert_eq!(
        prbs_report["driver"]["package"],
        written_report["driver"]["package"]
    );
    assert_eq!(prbs_report["receivers"], written_report["receivers"]);
}

#[test]
fn two_runs_give_the_same_bytes_and_stdout_holds_no_trace() {
    let scratch = Scratch::new("deterministic");
    scratch.write("link.ibs", LINK);
    let first = scratch.run(&request(PRBS));
    let first_wave = scratch.wave();
    let second = scratch.run(&request(PRBS));
    assert_eq!(first.status.code(), Some(0));
    assert_eq!(first.stdout, second.stdout);
    assert_eq!(first_wave, scratch.wave());
    let wave: serde_json::Value = serde_json::from_slice(&first_wave).unwrap();
    assert_eq!(wave["volts"].as_object().unwrap().len(), 2);
    assert_eq!(wave["die_volts"].as_object().unwrap().len(), 2);
    for trace in wave["volts"]
        .as_object()
        .unwrap()
        .values()
        .chain(wave["die_volts"].as_object().unwrap().values())
    {
        assert_eq!(trace.as_array().unwrap().len(), 600);
    }

    // Without a waveform file, stdout holds the report and no trace.
    let text = build(PRBS, "");
    let _ = fs::remove_file(scratch.0.join("wave.json"));
    let output = scratch.run(&text);
    assert_eq!(output.status.code(), Some(0));
    let report = stdout(&output);
    assert!(report["waveform"].get("file").is_none());
    assert!(report["waveform"]["samples"] == 600 && report["waveform"]["traces"] == 4);
    assert!(output.stdout.len() < 8_000, "{}", output.stdout.len());
    assert!(!scratch.0.join("wave.json").exists());
    // The report of the run is the same as with the file, minus the name.
    let with_file = stdout(&second);
    assert_eq!(report["receivers"], with_file["receivers"]);
    assert_eq!(report["driver"], with_file["driver"]);
}

#[test]
fn the_report_names_the_derivation_of_each_edge_and_the_receiver() {
    let scratch = Scratch::new("report");
    scratch.write("link.ibs", LINK);
    let report = stdout(&scratch.run(&request(EDGE)));
    assert_eq!(report["ok"], true);
    let driver = &report["driver"];
    assert_eq!(driver["file"], "link.ibs");
    assert_eq!(driver["model"], "PushPull");
    assert_eq!(driver["corner"], "typ");
    assert_eq!(
        driver["package"],
        serde_json::json!({"r_ohm": 0.05, "l_h": 3e-10, "c_f": 3e-13})
    );
    assert_eq!(
        driver["stimulus"],
        serde_json::json!({"edge": "rising", "start_s": 1e-9})
    );
    assert_eq!(
        driver["derivation"],
        serde_json::json!([{"edge": "rising", "method": "two_waveforms", "interpolated": 0}])
    );
    let receiver = &report["receivers"]["rx"];
    assert_eq!(receiver["file"], "link.ibs");
    assert_eq!(receiver["model"], "PushPull");
    assert_eq!(receiver["package"], driver["package"]);
    assert_eq!(receiver["vinl"]["threshold_v"], 0.8);
    assert_eq!(receiver["vinh"]["threshold_v"], 2.0);
    assert_eq!(receiver["vinl"]["limit"], MAX_CROSSINGS);
    assert!(receiver["vinl"]["times_s"].as_array().unwrap().len() <= MAX_CROSSINGS);
    assert!(receiver["vinl"]["total"].as_u64().unwrap() >= 1);
    assert!(receiver["clamp_peak_a"].as_f64().unwrap() > 0.0);
    assert_eq!(report["waveform"]["samples"], 600);

    // A pattern derives both edges, in order.
    let report = stdout(&scratch.run(&request(PRBS)));
    assert_eq!(
        report["driver"]["derivation"]
            .as_array()
            .unwrap()
            .iter()
            .map(|d| d["edge"].clone())
            .collect::<Vec<_>>(),
        ["rising", "falling"]
    );
    assert!(report["driver"]["derivation"][0]["method"].is_string());
}

#[test]
fn a_selector_is_resolved_by_a_choice_that_names_an_entry() {
    let scratch = Scratch::new("selector");
    scratch.write("board.ibs", BOARD);
    let request = |select: &str| {
        format!(
            r#"{{
              "files": ["board.ibs"],
              "driver": {{"component": "Port A", "pin": "A1", "corner": "typ", "node": "tx", {select}
                          "edge": "rising", "start_s": 0.0}},
              "netlist": {NETLIST}
            }}"#
        )
    };
    // board.ibs gives pin A1 the selector SetA, of TxFast and TxSlow.
    let output = scratch.run(&request(""));
    assert_eq!(output.status.code(), Some(2));
    let text = stderr(&output);
    assert!(
        text.contains(
            "driver: board.ibs: the model \"SetA\" is a model selector; \
             name the model to use with \"select\": TxFast, TxSlow"
        ),
        "{text}"
    );

    let output = scratch.run(&request(r#""select": "TxMedium","#));
    assert_eq!(output.status.code(), Some(2));
    let text = stderr(&output);
    assert!(
        text.contains("the model selector \"SetA\" has no entry \"TxMedium\": TxFast, TxSlow"),
        "{text}"
    );

    // The entry chosen, the run reaches that model's tables.
    let output = scratch.run(&request(r#""select": "TxFast","#));
    assert_eq!(output.status.code(), Some(2));
    let text = stderr(&output);
    assert!(
        text.contains(
            "driver: the rising edge of model \"TxFast\" in board.ibs: the model has neither a pullup nor a pulldown table"
        ),
        "{text}"
    );

    // A model named directly takes no choice.
    let direct = |select: &str| {
        request(select).replace(
            r#""component": "Port A", "pin": "A1", "#,
            r#""model": "TxFast","#,
        )
    };
    let output = scratch.run(&direct(r#""select": "TxFast","#));
    assert_eq!(output.status.code(), Some(2));
    assert!(
        stderr(&output).contains("\"TxFast\" is a model, not a model selector"),
        "{}",
        stderr(&output)
    );
    let output = scratch.run(&direct(""));
    assert_eq!(output.status.code(), Some(2));
    assert!(stderr(&output).contains("the rising edge of model \"TxFast\""));
}

#[test]
fn an_unknown_field_is_an_error_with_its_path() {
    let scratch = Scratch::new("unknown");
    scratch.write("link.ibs", LINK);
    let cases: [(String, &str); 7] = [
        (
            request(EDGE).replace("\"files\":", "\"filse\":"),
            "filse: unknown field `filse`, expected one of `files`",
        ),
        (
            request(EDGE).replace(r#""node": "rx"}"#, r#""node": "rx", "thresh": 1.0}"#),
            "receivers[0].thresh: unknown field `thresh`, expected one of `node`",
        ),
        (
            request(PRBS).replace(r#""length": 7}"#, r#""length": 7, "bits": 3}"#),
            "driver.pattern.prbs.bits: unknown field `bits`",
        ),
        (
            request(EDGE).replace(r#""delay_s": 1e-9}"#, r#""delay_s": 1e-9, "loss": 0.1}"#),
            "netlist.lines[0].loss: unknown field `loss`",
        ),
        (
            request(EDGE).replace(
                r#""nodes": [{"name": "tx"}"#,
                r#""nodes": [{"name": "tx", "z": 0}"#,
            ),
            "netlist.nodes[0].z: unknown field `z`",
        ),
        (
            request(EDGE).replace(
                r#""waveform_file": "wave.json""#,
                r#""waveform_file": "wave.json", "equalize": true"#,
            ),
            "equalize: unknown field `equalize`",
        ),
        (
            request(EDGE).replace(r#""step_s": 1e-11"#, r#""step_s": 1e-11, "eye": {}"#),
            "netlist.eye: unknown field `eye`",
        ),
    ];
    for (text, expected) in cases {
        let output = scratch.run(&text);
        assert_eq!(output.status.code(), Some(2), "{expected}");
        let stderr = stderr(&output);
        assert!(
            stderr.starts_with("ibis-si: simulate ")
                && stderr.contains(&format!("request.json: {expected}")),
            "expected {expected:?} in {stderr}"
        );
    }
}

#[test]
fn a_bad_request_names_its_field_and_stays_on_stderr() {
    let scratch = Scratch::new("bad");
    scratch.write("link.ibs", LINK);
    let cases: Vec<(String, &str)> = vec![
        ("{".to_owned(), "EOF while parsing an object at line 1 column 1"),
        ("[]".to_owned(), "invalid type: sequence, expected struct Request"),
        (
            request(r#""file": "link.ibs""#),
            "driver: name one edge with its start_s, or a pattern",
        ),
        (
            request(r#""edge": "rising""#),
            "driver: name one edge with its start_s, or a pattern",
        ),
        (
            request(r#""edge": "rising", "start_s": -1.0"#),
            "the link: driver start_s must be finite and nonnegative",
        ),
        (
            request(r#""pattern": {"ui_s": 2e-9}"#),
            "driver.pattern: name bits or a prbs",
        ),
        (
            request(r#""pattern": {"ui_s": 2e-9, "bits": "01", "prbs": {"polynomial": "prbs7", "seed": 1, "length": 2}}"#),
            "driver.pattern: name bits or a prbs, not both",
        ),
        (
            request(r#""pattern": {"ui_s": 2e-9, "bits": "0x1"}"#),
            "driver.pattern.bits: write the bits as the characters 0 and 1, at least one",
        ),
        (
            request(r#""pattern": {"ui_s": 2e-9, "prbs": {"polynomial": "prbs7", "seed": 0, "length": 2}}"#),
            "driver.pattern.prbs.seed: a zero seed locks the register at zero",
        ),
        (
            request(r#""pattern": {"ui_s": 2e-9, "prbs": {"polynomial": "prbs7", "seed": 128, "length": 2}}"#),
            "driver.pattern.prbs.seed: the seed does not fit the register",
        ),
        (
            request(r#""pattern": {"ui_s": 2e-9, "prbs": {"polynomial": "prbs15", "seed": 1, "length": 0}}"#),
            "driver.pattern.prbs.length: name 1 to 1000000 bits",
        ),
        (
            request(r#""pattern": {"ui_s": 2e-9, "prbs": {"polynomial": "prbs9", "seed": 1, "length": 2}}"#),
            "driver.pattern.prbs.polynomial: unknown variant `prbs9`, expected one of `prbs7`",
        ),
        (
            request(EDGE).replace(r#""corner": "typ", "node": "tx""#, r#""corner": "typo", "node": "tx""#),
            "driver.corner: unknown variant `typo`, expected one of `typ`",
        ),
        (
            request(EDGE).replace(r#""corner": "typ", "node": "tx", "#, r#""node": "tx", "#),
            "driver: missing field `corner`",
        ),
        (
            request(EDGE).replace(r#""component": "Port", "#, ""),
            "driver: link.ibs: name a component and its pin, or a model",
        ),
        (
            request(EDGE).replace(r#""pin": "A","#, r#""pin": "B","#),
            "driver: link.ibs: component \"Port\" has no pin \"B\"; its pins are A",
        ),
        (
            request(EDGE).replace(r#""component": "Port","#, r#""component": "Harbour","#),
            "driver: link.ibs: no component is named \"Harbour\"; the components are Port",
        ),
        (
            request(EDGE).replace(r#""component": "Port", "pin": "A","#, r#""model": "PushOver","#),
            "driver: link.ibs: no model or model selector is named \"PushOver\"; the models are PushPull",
        ),
        (
            request(EDGE).replace(r#""files": ["link.ibs"]"#, r#""files": ["link.ibs", "link.ibs"]"#),
            "files: names \"link.ibs\" twice",
        ),
        (
            request(EDGE).replace(r#""files": ["link.ibs"]"#, r#""files": []"#),
            "files: name 1 to 64 files",
        ),
        (
            request(EDGE).replace(r#""node": "rx"#, r#""node": "tx"#),
            "the link: a node holds at most one buffer",
        ),
        (
            request(EDGE).replace(r#""node": "rx"#, r#""node": "rX"#),
            "the link: unknown receiver node",
        ),
        (
            request(EDGE).replace(r#""samples": 600"#, &format!(r#""samples": {}"#, MAX_SAMPLES / 4 * 4 + 1)),
            "the link: waveform exceeds 1000000 voltage samples",
        ),
        (
            request(EDGE).replace(r#""samples": 600"#, r#""samples": 0"#),
            "the link: expected a positive, finite run duration",
        ),
    ];
    for (text, expected) in cases {
        let output = scratch.run(&text);
        assert_eq!(output.status.code(), Some(2), "{expected}");
        let stderr = stderr(&output);
        assert!(
            stderr.starts_with("ibis-si: simulate ")
                && stderr.contains(&format!("request.json: {expected}")),
            "expected {expected:?} in {stderr}"
        );
    }
    // A pattern with more bits than the library takes.
    let bits = "0".repeat(MAX_BITS + 1);
    let output = scratch.run(&request(&format!(
        r#""pattern": {{"ui_s": 2e-9, "bits": "{bits}"}}"#
    )));
    assert_eq!(output.status.code(), Some(2));
    assert!(stderr(&output).contains("driver.pattern.bits: more than 1000000 bits"));
    // A request over its size limit fails before it is parsed.
    let bits = "0".repeat(ibis_si::request::MAX_REQUEST_BYTES);
    let output = scratch.run(&request(&format!(
        r#""pattern": {{"ui_s": 2e-9, "bits": "{bits}"}}"#
    )));
    assert_eq!(output.status.code(), Some(2));
    assert!(stderr(&output).contains("exceeds 4194304 bytes"));
    // More receivers than nodes to hold them.
    let receivers: String = (0..65)
        .map(|_| RECEIVER.to_owned())
        .collect::<Vec<_>>()
        .join(", ");
    let text = request(EDGE).replace(&format!("[{RECEIVER}]"), &format!("[{receivers}]"));
    let output = scratch.run(&text);
    assert_eq!(output.status.code(), Some(2));
    assert!(stderr(&output).contains("receivers: more than 64 receivers"));
    // More files than nodes to hold their buffers.
    let files: String = (0..65)
        .map(|i| format!("\"{i}.ibs\""))
        .collect::<Vec<_>>()
        .join(", ");
    let output = scratch.run(&request(EDGE).replace(
        r#""files": ["link.ibs"]"#,
        &format!(r#""files": [{files}]"#),
    ));
    assert_eq!(output.status.code(), Some(2));
    assert!(stderr(&output).contains("files: name 1 to 64 files"));
    // The usage line names both commands.
    let output = Command::new(env!("CARGO_BIN_EXE_ibis-si"))
        .output()
        .unwrap();
    assert_eq!(output.status.code(), Some(2));
    let text = String::from_utf8_lossy(&output.stderr);
    assert!(
        text.contains("ibis-si inspect <file>") && text.contains("ibis-si simulate <request.json>")
    );
}

#[test]
fn a_reader_error_or_a_checker_finding_stops_the_run_with_its_line() {
    let scratch = Scratch::new("refused");
    scratch.write("broken.ibs", BROKEN);
    scratch.write("non-monotonic.ibs", NON_MONOTONIC);
    scratch.write("link.ibs", LINK);
    let text = |files: &str, extra: &str| {
        request(EDGE)
            .replace(
                r#""files": ["link.ibs"]"#,
                &format!(r#""files": [{files}]"#),
            )
            .replace(
                r#""waveform_file": "wave.json""#,
                &format!(r#""waveform_file": "wave.json"{extra}"#),
            )
    };
    // broken.ibs: the reader reports an error at its line.
    let output = scratch.run(&text(r#""broken.ibs""#, ""));
    assert_eq!(output.status.code(), Some(1));
    let report = stdout(&output);
    assert_eq!(report["ok"], false);
    assert_eq!(report["error"]["kind"], "reader_error");
    assert_eq!(report["error"]["file"], "broken.ibs");
    let broken = parse(BROKEN.as_bytes()).unwrap_err();
    let errors: Vec<_> = broken
        .partial
        .diagnostics
        .iter()
        .filter(|d| d.severity == ibis_si::parse::Severity::Error)
        .collect();
    assert_eq!(report["error"]["diagnostics"]["total"], errors.len());
    assert_eq!(report["error"]["diagnostics"]["limit"], 16);
    let lines: Vec<_> = report["error"]["diagnostics"]["items"]
        .as_array()
        .unwrap()
        .iter()
        .map(|d| d["line"].as_u64().unwrap() as usize)
        .collect();
    assert_eq!(lines, errors.iter().map(|d| d.line).collect::<Vec<_>>());
    assert_eq!(
        report["error"]["message"],
        format!(
            "line {} [{}] {}",
            errors[0].line, errors[0].keyword, errors[0].message
        )
    );
    assert_eq!(report.as_object().unwrap().len(), 2);

    // non-monotonic.ibs reads, but the checker finds its pulldown turns back.
    let output = scratch.run(&text(r#""non-monotonic.ibs""#, ""));
    assert_eq!(output.status.code(), Some(1));
    let report = stdout(&output);
    assert_eq!(report["ok"], false);
    assert_eq!(report["error"]["kind"], "check_finding");
    assert_eq!(report["error"]["file"], "non-monotonic.ibs");
    assert_eq!(
        report["error"]["message"],
        "the checker reports 2 findings; the first is at line 22"
    );
    assert_eq!(report["error"]["check"]["findings"]["total"], 2);
    assert_eq!(report["error"]["check"]["findings"]["items"][0]["line"], 22);
    assert_eq!(
        report["error"]["check"]["findings"]["items"][0]["kind"],
        "non_monotonic"
    );
    assert!(report["error"].get("diagnostics").is_none());
    assert_eq!(
        output.stdout,
        scratch.run(&text(r#""non-monotonic.ibs""#, "")).stdout
    );
    // Nothing was written.
    assert!(!scratch.0.join("wave.json").exists());

    // With two files, the driver names its own; a finding in the other
    // still stops the run, unless the request ignores findings.
    let two = |extra: &str| {
        request(EDGE)
            .replace(
                r#""files": ["link.ibs"]"#,
                r#""files": ["link.ibs", "non-monotonic.ibs"]"#,
            )
            .replace(
                r#""driver": {"component""#,
                r#""driver": {"file": "link.ibs", "component""#,
            )
            .replace(
                r#""receivers": [{"component""#,
                r#""receivers": [{"file": "link.ibs", "component""#,
            )
            .replace(
                r#""waveform_file": "wave.json""#,
                &format!(r#""waveform_file": "wave.json"{extra}"#),
            )
    };
    let output = scratch.run(&two(""));
    assert_eq!(output.status.code(), Some(1));
    assert_eq!(stdout(&output)["error"]["file"], "non-monotonic.ibs");
    let output = scratch.run(&two(r#", "ignore_findings": true"#));
    assert_eq!(
        output.status.code(),
        Some(0),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    assert_eq!(stdout(&output)["ok"], true);
    assert_eq!(scratch.wave(), library(false));
}

#[test]
fn a_missing_file_is_an_io_error_on_stderr() {
    let scratch = Scratch::new("missing");
    let output = scratch.run(&request(EDGE));
    assert_eq!(output.status.code(), Some(2));
    let text = stderr(&output);
    assert!(
        text.starts_with("ibis-si: simulate ") && text.contains("cannot read \"link.ibs\":"),
        "{text}"
    );
    // A missing request, or a waveform file that cannot be written, is an
    // I/O error naming its file.
    let output = run(&scratch.0.join("nowhere.json"));
    assert_eq!(output.status.code(), Some(2));
    let text = stderr(&output);
    assert!(
        text.starts_with(&format!(
            "ibis-si: cannot read {}",
            scratch.0.join("nowhere.json").display()
        )),
        "{text}"
    );
    scratch.write("link.ibs", LINK);
    let output = scratch.run(&request(EDGE).replace("wave.json", "nowhere/wave.json"));
    assert_eq!(output.status.code(), Some(2));
    let text = stderr(&output);
    assert!(
        text.starts_with(&format!(
            "ibis-si: cannot write {}",
            scratch.0.join("nowhere/wave.json").display()
        )),
        "{text}"
    );
    // A request that is not UTF-8.
    let path = scratch.0.join("bytes.json");
    fs::write(&path, [0xff, 0xfe]).unwrap();
    assert_eq!(run(&path).status.code(), Some(2));
}

#[test]
fn buffers_read_their_file_and_need_a_driving_or_receiving_model_type() {
    let scratch = Scratch::new("files");
    scratch.write("a.ibs", LINK);
    scratch.write("b.ibs", LINK);
    scratch.write("board.ibs", BOARD);
    scratch.write(
        "input.ibs",
        "[IBIS Ver] 7.2\n[File Name] input.ibs\n[File Rev] 1.0\n[Component] Sink\n[Manufacturer] Example Lab\n\
         [Package]\nR_pkg 1m NA NA\nL_pkg 1n NA NA\nC_pkg 1p NA NA\n\
         [Pin] signal_name model_name\nA A In\n\
         [Model] In\nModel_type Input\nVinl = 0.8\nVinh = 2.0\nC_comp 1p NA NA\n\
         [Voltage Range] 3.3 NA NA\n[GND Clamp]\n-3.3 -0.5 NA NA\n0 0 NA NA\n3.3 0 NA NA\n\
         [POWER Clamp]\n0 0 NA NA\n-3.3 0.5 NA NA\n[End]\n",
    );
    let text = |files: &str, driver: &str, receivers: &str| {
        format!(
            r#"{{
              "files": [{files}],
              "driver": {driver},
              "receivers": [{receivers}],
              "netlist": {NETLIST},
              "waveform_file": "wave.json"
            }}"#
        )
    };
    // With two files, every buffer names its own.
    let driver =
        format!(r#"{{"component": "Port", "pin": "A", "corner": "typ", "node": "tx", {PRBS}}}"#);
    let receiver = RECEIVER.replace(r#"{"component""#, r#"{"file": "b.ibs", "component""#);
    let output = scratch.run(&text(r#""a.ibs", "b.ibs""#, &driver, &receiver));
    assert_eq!(output.status.code(), Some(2));
    assert!(
        stderr(&output).contains("driver: name the file: a.ibs, b.ibs"),
        "{}",
        stderr(&output)
    );
    let driver = driver.replace(r#""component""#, r#""file": "c.ibs", "component""#);
    let output = scratch.run(&text(r#""a.ibs", "b.ibs""#, &driver, &receiver));
    assert_eq!(output.status.code(), Some(2));
    assert!(stderr(&output).contains("driver: file \"c.ibs\" is not among the files: a.ibs, b.ibs"));
    let driver = driver.replace(r#""file": "c.ibs""#, r#""file": "a.ibs""#);
    let output = scratch.run(&text(r#""a.ibs", "b.ibs""#, &driver, &receiver));
    assert_eq!(
        output.status.code(),
        Some(0),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let report = stdout(&output);
    assert_eq!(report["driver"]["file"], "a.ibs");
    assert_eq!(report["receivers"]["rx"]["file"], "b.ibs");
    assert_eq!(scratch.wave(), library(true));

    // A model named alone has no package, and drives from any file it is in.
    let driver = format!(
        r#"{{"file": "a.ibs", "model": "PushPull", "corner": "typ", "node": "tx", {PRBS}}}"#
    );
    let output = scratch.run(&text(r#""a.ibs", "b.ibs""#, &driver, ""));
    assert_eq!(
        output.status.code(),
        Some(0),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let report = stdout(&output);
    assert_eq!(report["driver"]["package"], serde_json::json!(null));
    assert_eq!(report["receivers"], serde_json::json!({}));
    assert_eq!(report["waveform"]["traces"], 2);

    // An input model cannot drive, an output model cannot receive.
    let driver =
        r#"{"model": "In", "corner": "typ", "node": "tx", "edge": "rising", "start_s": 1e-9}"#;
    let output = scratch.run(&text("\"input.ibs\"", driver, ""));
    assert_eq!(output.status.code(), Some(2));
    assert!(stderr(&output).contains("model \"In\" is a Input model, which cannot drive; a driver needs an Output, I/O, 3-state"), "{}", stderr(&output));
    let driver = r#"{"file": "a.ibs", "model": "PushPull", "corner": "typ", "node": "tx", "edge": "rising", "start_s": 1e-9}"#;
    let receiver = r#"{"file": "board.ibs", "model": "TxSlow", "corner": "typ", "node": "rx"}"#;
    let output = scratch.run(&text(r#""a.ibs", "board.ibs""#, driver, receiver));
    assert_eq!(output.status.code(), Some(2));
    assert!(stderr(&output).contains("receivers[0]: board.ibs: model \"TxSlow\" is a Output model, which cannot receive; a receiver needs an Input"), "{}", stderr(&output));
}

#[test]
fn the_readme_example_is_the_committed_request_and_file() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let committed = fs::read_to_string(root.join("examples/simulate.json")).unwrap();
    // The README shows the committed request and names the committed file.
    let readme = fs::read_to_string(root.join("../README.md")).unwrap();
    let shown: serde_json::Value = serde_json::from_str(
        readme
            .split("```json\n")
            .nth(1)
            .and_then(|rest| rest.split("```").next())
            .expect("a json block in README.md"),
    )
    .unwrap();
    assert_eq!(
        shown,
        serde_json::from_str::<serde_json::Value>(&committed).unwrap()
    );
    assert!(readme.contains("cargo run --quiet -- simulate ibis-si/examples/simulate.json"));
    assert!(readme.contains("ibis-si/examples/link.ibs"));

    // It runs from its own directory, wherever the command is run from.
    let scratch = Scratch::new("readme");
    assert_eq!(scratch.write("link.ibs", LINK), scratch.0.join("link.ibs"));
    let path = scratch.write("simulate.json", &committed);
    let output = Command::new(env!("CARGO_BIN_EXE_ibis-si"))
        .arg("simulate")
        .arg(&path)
        .current_dir("/")
        .output()
        .unwrap();
    assert_eq!(
        output.status.code(),
        Some(0),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let report = stdout(&output);
    assert_eq!(report["ok"], true);
    assert_eq!(report["driver"]["model"], "PushPull");
    assert_eq!(report["driver"]["stimulus"]["pattern"]["bits"], 16);
    assert_eq!(report["driver"]["derivation"].as_array().unwrap().len(), 2);
    assert_eq!(
        report["waveform"],
        serde_json::json!({"samples": 3400, "traces": 4, "file": "waveform.json"})
    );
    assert!(report["receivers"]["rx"]["vinh"]["total"].as_u64().unwrap() >= 1);
    // The waveform file is the library's own, with the example's parameters.
    let file = parse(LINK.as_bytes()).unwrap();
    let component = &file.components[0];
    let section = file.models.iter().find(|m| m.name == "PushPull").unwrap();
    let model = section.model(&file.submodels);
    let package = file
        .package(component, &component.pins[0], Corner::Typ)
        .unwrap()
        .values;
    let netlist: Netlist = serde_json::from_str(
        r#"{"step_s": 10e-12, "samples": 3400, "nodes": [{"name": "tx"}, {"name": "rx"}],
           "lines": [{"from": "tx", "to": "rx", "z_ohm": 50, "delay_s": 1e-9}]}"#,
    )
    .unwrap();
    let rising = derive(&model, Corner::Typ, Edge::Rising).unwrap();
    let falling = derive(&model, Corner::Typ, Edge::Falling).unwrap();
    let bits: Vec<bool> = Prbs::new(Polynomial::Prbs7, 1).unwrap().take(16).collect();
    let receivers = [Receiver {
        node: "rx",
        model: &model,
        corner: Corner::Typ,
        package: Some(package),
        vinl: section.vinl,
        vinh: section.vinh,
    }];
    let wave = netlist
        .drive_pattern_with(
            PatternDriver {
                node: "tx",
                model: &model,
                rising: &rising,
                falling: &falling,
                bits: &bits,
                ui_s: 2e-9,
            },
            Some(package),
            &receivers,
        )
        .unwrap();
    assert_eq!(
        fs::read(scratch.0.join("waveform.json")).unwrap(),
        serde_json::to_vec(&wave).unwrap()
    );
    // And the example file itself passes inspect.
    let output = Command::new(env!("CARGO_BIN_EXE_ibis-si"))
        .arg("inspect")
        .arg(root.join("examples/link.ibs"))
        .output()
        .unwrap();
    assert_eq!(
        output.status.code(),
        Some(0),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
}

#[test]
fn a_waveform_file_that_is_an_input_is_refused_and_the_input_survives() {
    let dir = Scratch::new("overwrite");
    let ibs = dir.write("link.ibs", LINK);
    let mut names = vec!["link.ibs", "./link.ibs", "request.json", "./request.json"];
    #[cfg(any(unix, windows))]
    {
        fs::hard_link(&ibs, dir.0.join("model-link")).unwrap();
        let request = dir.write("request.json", "");
        fs::hard_link(request, dir.0.join("request-link")).unwrap();
        names.extend(["model-link", "request-link"]);
    }
    #[cfg(unix)]
    {
        std::os::unix::fs::symlink(&ibs, dir.0.join("symlink")).unwrap();
        names.push("symlink");
    }
    for name in names {
        let text = build(EDGE, &format!(r#","waveform_file": "{name}""#));
        let output = dir.run(&text);
        assert_eq!(output.status.code(), Some(2), "{name}");
        let message = stderr(&output);
        assert!(
            message.contains("waveform_file: ") && message.contains("would overwrite"),
            "{message}"
        );
        assert_eq!(fs::read_to_string(&ibs).unwrap(), LINK, "{name}");
        let left = fs::read_to_string(dir.0.join("request.json")).unwrap();
        assert_eq!(left, text, "{name}");
    }
}

#[test]
fn waveform_file_sharing_redirected_stdout_is_refused_before_either_write() {
    let dir = Scratch::new("redirected");
    dir.write("link.ibs", LINK);
    let path = dir.write("request.json", &request(EDGE));
    let wave = dir.write("wave.json", "existing bytes");
    let output = Command::new(env!("CARGO_BIN_EXE_ibis-si"))
        .arg("simulate")
        .arg(path)
        .stdout(fs::OpenOptions::new().write(true).open(wave).unwrap())
        .output()
        .unwrap();
    assert_eq!(output.status.code(), Some(2));
    assert!(stderr(&output).contains("shares stdout"));
    assert_eq!(dir.wave(), b"existing bytes");
}

#[cfg(target_os = "linux")]
#[test]
fn waveform_file_sharing_piped_stdout_is_refused_before_either_write() {
    let dir = Scratch::new("piped");
    dir.write("link.ibs", LINK);
    let output = dir.run(&request(EDGE).replace("wave.json", "/dev/stdout"));
    assert_eq!(output.status.code(), Some(2));
    assert!(stderr(&output).contains("shares stdout"));
}

#[test]
fn a_name_the_file_holds_twice_is_ambiguous() {
    let dir = Scratch::new("ambiguous");
    let start = LINK.find("[Model] ").unwrap();
    let end = LINK.find("[End]").unwrap();
    let twice = format!("{}{}[End]\n", &LINK[..end], &LINK[start..end]);
    dir.write("link.ibs", &twice);
    let output = dir.run(&request(EDGE));
    assert_eq!(output.status.code(), Some(2));
    let message = stderr(&output);
    assert!(
        message.contains(r#"link.ibs: two models are named "PushPull""#),
        "{message}"
    );
}

#[test]
fn a_field_written_twice_is_an_error_with_its_path() {
    let dir = Scratch::new("duplicate");
    dir.write("link.ibs", LINK);
    let good = request(EDGE);
    for (from, to, path) in [
        (
            r#""driver":"#,
            r#""driver": {"bogus": 1}, "driver":"#,
            "driver: duplicate field",
        ),
        (
            r#""step_s":"#,
            r#""step_s": 1, "step_s":"#,
            "netlist.step_s: duplicate field",
        ),
        (
            r#"{"name": "rx"}"#,
            r#"{"name": "tx", "name": "rx"}"#,
            "netlist.nodes[1].name: duplicate field",
        ),
    ] {
        assert!(good.contains(from), "{from}");
        let output = dir.run(&good.replacen(from, to, 1));
        assert_eq!(output.status.code(), Some(2), "{path}");
        let message = stderr(&output);
        assert!(message.contains(path), "{message}");
    }
}

/// An endless request: only a bounded read gets to the refusal.
#[cfg(unix)]
#[test]
fn a_request_over_the_limit_is_refused_without_reading_it_all() {
    let output = run(Path::new("/dev/zero"));
    assert_eq!(output.status.code(), Some(2));
    let message = stderr(&output);
    assert!(message.contains("the request exceeds"), "{message}");
}

#[test]
fn a_buffer_with_behaviour_the_solver_cannot_run_is_refused() {
    let dir = Scratch::new("unread-behaviour");
    let refused = |file: String, expected: &str| {
        dir.write("link.ibs", &file);
        // Asking to run despite findings does not lift the refusal.
        for tail in ["", r#","ignore_findings": true"#] {
            let output = dir.run(&build(EDGE, tail));
            assert_eq!(output.status.code(), Some(2), "{expected}");
            let message = stderr(&output);
            assert!(message.contains(expected), "{message}");
        }
    };
    // A single-ended external load, and the others a [Model] can state.
    for keyword in [
        "External Model",
        "Add Submodel",
        "Driver Schedule",
        "Rgnd",
        "Rpower",
        "Rac",
        "Cac",
    ] {
        // [Add Submodel] needs a row to be read at all.
        let rows = if keyword == "Add Submodel" {
            "Bus_hold All\n"
        } else {
            ""
        };
        let file = LINK.replace("[End]", &format!("[{keyword}]\n{rows}[End]"));
        refused(
            file,
            &format!(r#"driver: link.ibs: model "PushPull" uses [{keyword}]"#),
        );
    }
    for kind in ["I/O_diff", "Input_diff", "Output_diff", "3-state_diff"] {
        let file = LINK.replace("Model_type    I/O", &format!("Model_type    {kind}"));
        refused(
            file,
            &format!(
                r#"driver: link.ibs: model "PushPull" is a {kind} model, a true differential"#
            ),
        );
    }
    let file = LINK.replace("[Model]  ", "[Circuit Call] Load\n[Model]  ");
    refused(
        file,
        r#"[Circuit Call], which is not simulated (pin "A", model "PushPull")"#,
    );
}

#[test]
fn a_receiver_with_unread_thresholds_is_refused_before_any_crossing() {
    let dir = Scratch::new("unread-thresholds");
    // The receiver reads a copy of the port model, so the driver's is as is.
    let start = LINK.find("[Model]  ").unwrap();
    let end = LINK.find("[End]").unwrap();
    let copy = LINK[start..end].replace("PushPull", "Receive");
    let file = |section: &str| LINK.replacen("[End]", &format!("{copy}{section}[End]"), 1);
    let request = |corner: &str, tail: &str| {
        let receiver = r#""component": "Port", "pin": "A", "corner": "typ", "node": "rx""#;
        let request = build(EDGE, tail);
        assert!(request.contains(receiver));
        request.replace(
            receiver,
            &format!(r#""model": "Receive", "corner": "{corner}", "node": "rx""#),
        )
    };
    for (keyword, section) in [
        (
            "Model Spec",
            "[Model Spec]\nVinl 0.8 0.7 0.9\nVinh 2.0 1.8 2.2\n",
        ),
        ("Model Spec", "[Model Spec]\nVinh+ 2.0 1.8 2.2\n"),
        ("Receiver Thresholds", "[Receiver Thresholds]\nVth = 1.5\n"),
    ] {
        dir.write("link.ibs", &file(section));
        for corner in ["typ", "min", "max"] {
            for tail in ["", r#","ignore_findings": true"#] {
                let output = dir.run(&request(corner, tail));
                assert_eq!(output.status.code(), Some(2), "{keyword} {corner}");
                assert!(output.stdout.is_empty());
                let message = stderr(&output);
                let expected = format!(
                    "receivers[0]: link.ibs: model \"Receive\" states receiver thresholds \
                     under [{keyword}]"
                );
                assert!(message.contains(&expected), "{message}");
            }
        }
    }
    // A [Model Spec] of other sub-parameters leaves the thresholds be.
    dir.write("link.ibs", &file("[Model Spec]\nVmeas 1.5 1.4 1.6\n"));
    let output = dir.run(&request("typ", ""));
    assert_eq!(output.status.code(), Some(0), "{}", stderr(&output));
}
