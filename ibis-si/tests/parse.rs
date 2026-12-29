//! Synthetic IBIS 7.2 files exercising §§3.2–4, 5, 6.1 and 7, with its
//! tables and package models.

use ibis_si::buffer::{derive, derive_with_ramp, Error, Method, Missing};
use ibis_si::check::{DrivenState, Edge, FindingKind, Subject, TableKind};
use ibis_si::model::{
    Corner, Corners, Fixture, IvPoint, IvTable, ModelType, Ramp, SubmodelMode, SubmodelType,
    WaveformPoint,
};
use ibis_si::parse::{
    parse, Check, FixtureSection, IbisFile, IvRow, IvSection, Located, MatrixFormat, MatrixRow,
    Severity, ViolationKind, WaveformRow,
};

const BOARD: &str = include_str!("fixtures/board.ibs");

#[test]
fn components_pins_selectors_and_models_stay_in_file_order() {
    let file = parse(BOARD.as_bytes()).unwrap();
    assert!(file.diagnostics.is_empty());
    assert_eq!(file.version, "7.2");
    assert_eq!(file.file_name, Some("board.ibs"));
    assert_eq!(file.file_rev, Some("0.1"));
    assert_eq!(file.metadata[0].rows[0].text, "A literal backslash \\");
    assert_eq!(file.metadata[0].rows[1].text, "+ another line");
    assert_eq!(file.components.len(), 2);
    let port = &file.components[0];
    assert_eq!(port.name, "Port A");
    assert_eq!(port.manufacturer, Some("Example Lab"));
    assert_eq!(port.si_location, Some("Die"));
    assert_eq!(port.timing_location, Some("Pin"));
    let pkg = port.package.as_ref().unwrap();
    assert_eq!(pkg.r_pkg, Some(Corners::new(0.002, 0.001, 0.003)));
    assert_eq!(pkg.l_pkg.unwrap().min, None);
    assert_eq!(pkg.c_pkg.unwrap().typ, Some(4e-12));
    assert_eq!(pkg.c_pkg.unwrap().max, None);
    let pin = &port.pins[0];
    assert_eq!((pin.name, pin.signal, pin.model), ("A1", "OUT", "SetA"));
    assert_eq!(
        (pin.r_pin, pin.l_pin, pin.c_pin),
        (None, Some(2e-9), Some(5e-12))
    );
    assert_eq!(port.pins[1].r_pin, None);
    assert_eq!(file.components[1].pins[0].model, "POWER");

    let selector = &file.model_selectors[0];
    assert_eq!(selector.name, pin.model);
    assert_eq!(selector.entries[0].model, "TxFast");
    assert_eq!(selector.entries[1].description, "Low drive option");
    let fast = &file.models[0];
    assert_eq!(fast.name, selector.entries[0].model);
    assert_eq!(fast.model_type, Some("I/O"));
    assert_eq!(fast.polarity, Some("Non-Inverting"));
    assert_eq!(fast.enable, Some("Active-High"));
    assert_eq!((fast.vinl, fast.vinh), (Some(0.8), Some(2.0)));
    assert_eq!(fast.rref, Some(1e6));
    assert_eq!(fast.c_comp.unwrap().min, None);
    assert_eq!(fast.voltage_range, Some(Corners::new(3.3, 3.0, 3.6)));
    assert_eq!(fast.temperature_range, Some(Corners::new(45., 95., -20.)));
    let slow = &file.models[1];
    assert_eq!(slow.c_comp_pullup.unwrap().typ, Some(2e-12));
    assert_eq!(slow.pullup_reference.unwrap().typ, Some(3.3));
    assert_eq!(slow.gnd_clamp_reference.unwrap().typ, Some(0.));
    assert!(slow.voltage_range.is_none());
    let model = slow.model(&file.submodels);
    assert_eq!(model.c_comp, None);
    assert_eq!(model.c_comp_pullup, slow.c_comp_pullup);
    assert_eq!(model.c_comp_pulldown, slow.c_comp_pulldown);
    assert_eq!(model.c_comp_power_clamp, slow.c_comp_power_clamp);
    assert_eq!(model.c_comp_gnd_clamp, slow.c_comp_gnd_clamp);
}

#[test]
fn keywords_normalize_but_data_does_not() {
    let variant = BOARD
        .replace("[Model Selector]", "[moDEL_sELECtor]")
        .replace("[IBIS Ver]", "[IbIs_vEr]")
        .replace("[Component]", "[COMPONENT]")
        .replace("[Voltage Range]", "[vOltagE_rAnge]")
        .replace("[End]", "[eNd]")
        .replace('\n', "\r\n");
    assert_eq!(
        parse(variant.as_bytes()).unwrap(),
        parse(BOARD.as_bytes()).unwrap()
    );
    for (number, expected) in [
        ("1T", 1e12),
        ("1G", 1e9),
        ("1M", 1e6),
        ("1k", 1e3),
        ("1m", 1e-3),
        ("1u", 1e-6),
        ("1n", 1e-9),
        ("1p", 1e-12),
        ("1f", 1e-15),
        ("-.5e+2V", -50.),
    ] {
        let text = BOARD.replace("1MOhm", number);
        assert_eq!(
            parse(text.as_bytes()).unwrap().models[0].rref,
            Some(expected)
        );
    }
}

#[test]
fn comments_can_change_in_a_table_and_unsupported_sections_survive() {
    let file = parse(include_bytes!("fixtures/vendor-extension.ibs"))
        .unwrap_err()
        .partial;
    assert_eq!(
        file.components[0]
            .package
            .as_ref()
            .unwrap()
            .l_pkg
            .unwrap()
            .typ,
        Some(2e-9)
    );
    let extension = &file.unknown[0];
    assert_eq!(extension.argument, "retain | pipe");
    assert_eq!(extension.rows[0].text, "+ literal text");
    assert_eq!(extension.rows[1].text, "second line");
    let warnings: Vec<_> = file
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Warning)
        .map(|d| {
            assert_eq!(d.severity, Severity::Warning);
            (d.line, d.keyword)
        })
        .collect();
    assert_eq!(warnings, [(14, "Vendor_Field")]);
    assert_eq!(file.unknown.len(), 1);
    // The tables are read: the one-row [Pullup] is kept with its error, the
    // [Ramp] without dV/dt_f and the waveform without V_fixture are not.
    let model = &file.models[0];
    assert_eq!(
        model.pullup,
        Some(IvSection {
            line: 22,
            rows: vec![IvRow {
                line: 23,
                voltage: 0.0,
                current: Corners {
                    typ: Some(0.0),
                    min: None,
                    max: None,
                },
            }],
        })
    );
    assert!(model.ramp.is_none());
    assert!(model.rising.is_empty());
    assert_eq!(
        diagnostic_details(&file),
        [
            (14, "Vendor_Field", "unsupported keyword, retained as text"),
            (22, "Pullup", "expected at least 2 rows"),
            (24, "Ramp", "expected dV/dt_r and dV/dt_f"),
            (26, "Rising Waveform", "expected R_fixture and V_fixture"),
        ]
    );
    let text = include_str!("fixtures/vendor-extension.ibs");
    let variant = text
        .replace("[Comment_Char] !_char", "[cOmMent_ChAr] !_char")
        .replace("[End]", "[eNd]");
    assert_eq!(
        parse(variant.as_bytes()).unwrap_err().partial,
        parse(text.as_bytes()).unwrap_err().partial
    );
}

#[test]
fn errors_recover_at_the_next_row_and_report_physical_lines() {
    let err = parse(include_bytes!("fixtures/broken.ibs")).unwrap_err();
    let diagnostics = &err.partial.diagnostics;
    for (line, keyword, reason) in [
        (7, "Package", "typ"),
        (8, "Package", "typ"),
        (9, "Package", "number"),
        (11, "Pin", "columns"),
        (13, "Model Selector", "description"),
        (16, "Model", "typ"),
        (17, "Voltage Range", "typ"),
    ] {
        assert!(
            diagnostics.iter().any(|d| d.severity == Severity::Error
                && d.line == line
                && d.keyword == keyword
                && d.message.contains(reason)),
            "{diagnostics:?}"
        );
    }
}

fn assert_error(input: &[u8], line: usize, keyword: &str, reason: &str) {
    let err = parse(input).unwrap_err();
    assert!(
        err.partial
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error
                && d.line == line
                && d.keyword == keyword
                && d.message.contains(reason)),
        "{err:?}"
    );
}

#[test]
fn malformed_lines_and_incomplete_envelopes() {
    for (input, line, keyword, reason) in [
        ("", 1, "IBIS Ver", "first"),
        ("text\n", 1, "file", "before first"),
        (
            "[IBIS Ver] 7.2\n[IBIS Ver] 7.2\n[End]\n",
            2,
            "IBIS Ver",
            "duplicate",
        ),
        ("[IBIS Ver] 7.2\n[Component", 2, "file", "closing bracket"),
        ("[IBIS Ver] 7.2\n [Model] B\n", 2, "Model", "indentation"),
        (
            "[IBIS Ver] 7.2\n[Model__Selector] A\n",
            2,
            "Model__Selector",
            "keyword",
        ),
        (
            "[IBIS Ver] 7.2\n[Comment Char] +_char\n",
            2,
            "Comment Char",
            "_char",
        ),
        (
            "[IBIS Ver] 7.2\n[Comment Char] !\n",
            2,
            "Comment Char",
            "_char",
        ),
        ("[IBIS Ver] 7.2\n[Component] C\n", 2, "End", "missing"),
        ("[IBIS Ver] 7.2\n[End]\n[Component] C\n", 3, "End", "after"),
        ("[IBIS Ver] 7.2\n[eNd]\n[Component] C\n", 3, "End", "after"),
        ("[IBIS Ver] 7.2\n[End] data\n", 2, "End", "argument"),
        ("[IBIS Ver] 7.2\n[End]", 2, "file", "termination"),
        ("[IBIS Ver] 7.2\n| \u{0080}\n[End]\n", 2, "file", "ASCII"),
        ("[IBIS Ver] 7.2\n|\rdata\n[End]\n", 2, "file", "ASCII"),
    ] {
        assert_error(input.as_bytes(), line, keyword, reason);
    }
    assert_error(b"[IBIS Ver] 7.2\n|\xff\n[End]\n", 2, "file", "ASCII");
    let at_limit = format!("[IBIS Ver] 7.2\n|{}\r\n[End]\n", "x".repeat(1023));
    assert!(parse(at_limit.as_bytes()).is_ok());
    assert_error(at_limit.replace('|', "||").as_bytes(), 2, "file", "1024");
}

#[test]
fn malformed_sections_and_fields() {
    for (body, line, keyword, reason) in [
        ("[Model]", 2, "Model", "missing"),
        ("[Model Selector] Options", 2, "Model Selector", "empty"),
        ("[Component] A\n[Package]", 3, "Package", "empty"),
        (
            "[Component] A\n[Pin] signal_name model_name",
            3,
            "Pin",
            "empty",
        ),
        ("[File Name] test.ibs\nextra", 3, "File Name", "unexpected"),
        ("[Package]", 2, "Package", "[Component]"),
        (
            "[Component] A\n[Voltage Range] 1 NA NA",
            3,
            "Voltage Range",
            "[Model]",
        ),
        ("[Component] A\nMode on", 3, "Component", "unknown"),
        (
            "[Component] A\n[Package]\nT_pkg 1 NA NA",
            4,
            "Package",
            "unknown",
        ),
        (
            "[Component] A\n[Pin] signal_name model_name C_pin L_pin C_pin",
            3,
            "Pin",
            "headers",
        ),
        (
            "[Component] A\n[Pin] signal_name model_name R_pin L_pin C_pin\n1 B C 1p 1e- NA",
            4,
            "Pin",
            "number",
        ),
        ("[Model] A\nMode on", 3, "Model", "unknown"),
        ("[Model] A\nModel_type", 3, "Model", "one value"),
        ("[Model] A\nC_comp", 3, "Model", "typ"),
        ("[Model] A\nC_comp 1p 2p NA NA", 3, "Model", "columns"),
        ("[Model] A\nVinl = 1e309", 3, "Model", "number"),
        ("[Model] A\nVinl = 1e308T", 3, "Model", "number"),
        ("[Model] A\nVinl = NaN", 3, "Model", "number"),
    ] {
        let text = format!("[IBIS Ver] 7.2\n{body}\n[End]\n");
        assert_error(text.as_bytes(), line, keyword, reason);
    }
}

#[test]
fn versions_the_specification_does_not_name_are_rejected() {
    for version in [
        "7.3", "8.1", "9.9", "10.0", "07.2", "7.20", "7.2.0", "7", "x", "7.2V", "7_2",
    ] {
        let text = format!("[IBIS Ver] {version}\n[End]\n");
        assert_error(text.as_bytes(), 1, "IBIS Ver", "approved IBIS version");
    }
}

#[test]
fn long_names_repeated_pins_and_unlisted_values_report_their_line() {
    let long = "N".repeat(41);
    for (body, line, keyword, reason) in [
        (
            format!("[Component] {long}"),
            2,
            "Component",
            "40 characters",
        ),
        (
            format!("[Component] C\n[Manufacturer] {long}"),
            3,
            "Manufacturer",
            "40 characters",
        ),
        (format!("[Date] {long}"), 2, "Date", "40 characters"),
        (
            "[Component] C\n[Pin] signal_name model_name\nABCDEF OUT GND".into(),
            4,
            "Pin",
            "pin name exceeds 5 characters",
        ),
        (
            format!("[Component] C\n[Pin] signal_name model_name\nA {long} GND"),
            4,
            "Pin",
            "signal name exceeds 40 characters",
        ),
        (
            format!("[Component] C\n[Pin] signal_name model_name\nA OUT {long}"),
            4,
            "Pin",
            "model name exceeds 40 characters",
        ),
        (format!("[Model] {long}"), 2, "Model", "40 characters"),
        (
            format!("[Model Selector] {long}\nM option"),
            2,
            "Model Selector",
            "40 characters",
        ),
        (
            format!("[Model Selector] S\n{long} option"),
            3,
            "Model Selector",
            "model name exceeds 40 characters",
        ),
        (
            "[Component] C\n[Pin] signal_name model_name\nA OUT GND\nA RETURN GND".into(),
            5,
            "Pin",
            "repeated",
        ),
        (
            "[Component] C\nSi_location Board".into(),
            3,
            "Component",
            "Die or Pin",
        ),
        (
            "[Component] C\nSi_location die".into(),
            3,
            "Component",
            "Die or Pin",
        ),
        (
            "[Component] C\nTiming_location Board".into(),
            3,
            "Component",
            "Die or Pin",
        ),
        (
            "[Model] M\nModel_type Foo".into(),
            3,
            "Model",
            "Model_type value",
        ),
        (
            "[Model] M\nModel_type i/o".into(),
            3,
            "Model",
            "Model_type value",
        ),
        (
            "[Model] M\nModel_type Input\nPolarity Foo".into(),
            4,
            "Model",
            "Non-Inverting or Inverting",
        ),
        (
            "[Model] M\nModel_type Input\nPolarity non-inverting".into(),
            4,
            "Model",
            "Non-Inverting or Inverting",
        ),
        (
            "[Model] M\nModel_type Input\nEnable Foo".into(),
            4,
            "Model",
            "Active-High or Active-Low",
        ),
        (
            "[Model] M\nModel_type Input\nEnable ACTIVE-LOW".into(),
            4,
            "Model",
            "Active-High or Active-Low",
        ),
    ] {
        let text = format!("[IBIS Ver] 7.2\n{body}\n[End]\n");
        assert_error(text.as_bytes(), line, keyword, reason);
    }
}

#[test]
fn subparameter_names_are_case_sensitive_and_follow_their_spelling() {
    for (body, line, keyword, reason) in [
        (
            "[Component] C\n[Package]\nr_PKG 1 NA NA",
            4,
            "Package",
            "unknown package parameter",
        ),
        (
            "[Component] C\n[Package]\nR_pkg = 1 NA NA",
            4,
            "Package",
            "unexpected =",
        ),
        (
            "[Component] C\nSI_LOCATION Die",
            3,
            "Component",
            "unknown component",
        ),
        (
            "[Component] C\nSi_location=Die",
            3,
            "Component",
            "unexpected =",
        ),
        (
            "[Component] C\nSi_location = Die",
            3,
            "Component",
            "unexpected =",
        ),
        (
            "[Component] C\n[Pin] Signal_Name Model_Name\nA OUT GND",
            3,
            "Pin",
            "headers",
        ),
        (
            "[Component] C\n[Pin] signal_name model_name R_PIN L_PIN C_PIN\nA OUT GND 1 1 1",
            3,
            "Pin",
            "headers",
        ),
        (
            "[Model] M\nmodel_type I/O",
            3,
            "Model",
            "unknown model parameter",
        ),
        (
            "[Model] M\nVINH = 2.0",
            3,
            "Model",
            "unknown model parameter",
        ),
        (
            "[Model] M\nC_COMP 1p NA NA",
            3,
            "Model",
            "unknown model parameter",
        ),
        ("[Model] M\nVinh 2.0", 3, "Model", "name = value"),
        ("[Model] M\nRref 1", 3, "Model", "name = value"),
        ("[Model] M\nModel_type = I/O", 3, "Model", "unexpected ="),
        ("[Model] M\nC_comp = 1p NA NA", 3, "Model", "unexpected ="),
    ] {
        let text = format!("[IBIS Ver] 7.2\n{body}\n[End]\n");
        assert_error(text.as_bytes(), line, keyword, reason);
    }
}

#[test]
fn named_versions_and_names_at_their_limits_are_accepted() {
    for version in [
        "1.0", "1.1", "2.0", "2.1", "3.0", "3.1", "3.2", "4.0", "4.1", "4.2", "5.0", "5.1", "6.0",
        "6.1", "7.0", "7.1", "7.2", "8.0",
    ] {
        let text = format!("| note\n[IBIS Ver]  {version} \n[End]\r\n");
        let file = parse(text.as_bytes()).unwrap();
        assert!(
            file.diagnostics.is_empty(),
            "{version}: {:?}",
            file.diagnostics
        );
        assert_eq!(file.version, version);
    }
    let limit = |c: char| c.to_string().repeat(40);
    let (component, maker, model, picker) = (limit('N'), limit('M'), limit('B'), limit('P'));
    let input = format!(
        "[IBIS Ver] 7.2\n[Date] {} | date\n[Component] {component}\nSi_location Die\n\
         Timing_location Pin\n[Manufacturer] {maker}\n[Package]\nR_pkg 1m NA NA\n\
         [Pin] signal_name model_name R_pin L_pin C_pin\n\
         ABCDE {} {picker} NA 2n NA\na {} {model} 2m NA 2p\n\
         [Model Selector] {picker}\n{model} Fast buffer option\n[Model] {model}\n\
         Model_type I/O\nPolarity Non-Inverting\nEnable Active-High\nVinh=2.0V\n\
         Vinl = 0.8\nC_comp 1p NA NA\n[End]\n",
        "D".repeat(40),
        limit('S'),
        limit('s')
    );
    let file = parse(input.as_bytes()).unwrap();
    assert!(file.diagnostics.is_empty(), "{:?}", file.diagnostics);
    assert_eq!(file.metadata[0].keyword, "Date");
    let port = &file.components[0];
    assert_eq!(port.name, component);
    assert_eq!(port.si_location, Some("Die"));
    assert_eq!(port.timing_location, Some("Pin"));
    assert_eq!(port.manufacturer, Some(maker.as_str()));
    let names: Vec<_> = port.pins.iter().map(|pin| (pin.name, pin.signal)).collect();
    assert_eq!(
        names,
        [("ABCDE", limit('S').as_str()), ("a", limit('s').as_str())]
    );
    assert_eq!(port.pins[0].model, picker);
    assert_eq!(port.pins[0].l_pin, Some(2e-9));
    assert_eq!(port.pins[1].model, model);
    assert_eq!(
        (port.pins[1].r_pin, port.pins[1].c_pin),
        (Some(2e-3), Some(2e-12))
    );
    let selector = &file.model_selectors[0];
    assert_eq!(
        (selector.name, selector.entries[0].model),
        (picker.as_str(), model.as_str())
    );
    assert_eq!(file.models[0].name, model);
    assert_eq!(file.models[0].model_type, Some("I/O"));
    assert_eq!(file.models[0].polarity, Some("Non-Inverting"));
    assert_eq!(file.models[0].enable, Some("Active-High"));
    assert_eq!(
        (file.models[0].vinh, file.models[0].vinl),
        (Some(2.0), Some(0.8))
    );
}

#[test]
fn a_repeated_pin_name_keeps_the_first_pin_and_the_rows_after_it() {
    let input = b"[IBIS Ver] 7.2\n[Component] Port\n[Pin] signal_name model_name\n\
                  A A GND\nA RETURN GND\nB B GND\n[End]\n";
    let file = parse(input).unwrap_err().partial;
    assert_eq!(
        diagnostic_details(&file),
        [(5, "Pin", "pin name repeated in this [Pin]")]
    );
    let pins = &file.components[0].pins;
    assert_eq!(
        pins.iter().map(|p| (p.line, p.name)).collect::<Vec<_>>(),
        [(4, "A"), (6, "B")]
    );
}

fn diagnostic_details<'a, 'b>(file: &'b IbisFile<'a>) -> Vec<(usize, &'a str, &'b str)> {
    file.diagnostics
        .iter()
        .map(|d| (d.line, d.keyword, d.message.as_str()))
        .collect()
}

#[test]
fn wrong_width_pin_rows_report_one_error_each_and_keep_the_next_row() {
    let input = b"[IBIS Ver] 7.2\n[Component] Port\n[Pin] signal_name model_name\n\
                  A A GND extra\nB B GND 1p 2n 3p\nC C GND\n[End]\n";
    let file = parse(input).unwrap_err().partial;
    assert_eq!(
        diagnostic_details(&file),
        [
            (4, "Pin", "expected three columns or six with pin headers"),
            (5, "Pin", "expected three columns or six with pin headers"),
        ]
    );
    let pins = &file.components[0].pins;
    assert_eq!(
        pins.iter().map(|p| (p.line, p.name)).collect::<Vec<_>>(),
        [(6, "C")]
    );
}

#[test]
fn a_bad_numeric_override_keeps_the_pin_and_its_valid_overrides() {
    let input = b"[IBIS Ver] 7.2\n[Component] Port\n\
                  [Pin] signal_name model_name C_pin R_pin L_pin\n\
                  A A GND 5pF bogus 2nH\nB B GND NA 1 NA\n[End]\n";
    let file = parse(input).unwrap_err().partial;
    assert_eq!(
        diagnostic_details(&file),
        [(4, "Pin", "expected a finite number")]
    );
    let pins = &file.components[0].pins;
    let first = &pins[0];
    assert_eq!(
        (first.line, first.name, first.signal, first.model),
        (4, "A", "A", "GND")
    );
    assert_eq!(
        (first.r_pin, first.l_pin, first.c_pin),
        (None, Some(2e-9), Some(5e-12))
    );
    let second = &pins[1];
    assert_eq!((second.line, second.name), (5, "B"));
    assert_eq!(
        (second.r_pin, second.l_pin, second.c_pin),
        (Some(1.), None, None)
    );
}

#[test]
fn duplicate_declarations_do_not_replace_the_first_values() {
    let input = b"[IBIS Ver] 7.2\n[Component] Port\n[Package]\nR_pkg 1 NA NA\n\
                  R_pkg 2 NA NA\n[Package]\nR_pkg 3 NA NA\n\
                  [Pin] signal_name model_name\nA A GND\n[Pin] signal_name model_name\nB B GND\n\
                  [Model] Tx\nModel_type Input\nModel_type Output\n\
                  [Voltage Range] 1.8 NA NA\n[Voltage_Range] 3.3 NA NA\n[End]\n";
    let file = parse(input).unwrap_err().partial;
    let lines: Vec<_> = file.diagnostics.iter().map(|d| d.line).collect();
    assert_eq!(lines, [5, 6, 10, 14, 16]);
    let component = &file.components[0];
    assert_eq!(
        component.package.as_ref().unwrap().r_pkg.unwrap().typ,
        Some(1.)
    );
    assert_eq!(component.pins[0].name, "A");
    assert_eq!(file.models[0].model_type, Some("Input"));
    assert_eq!(file.models[0].voltage_range.unwrap().typ, Some(1.8));
}

#[test]
fn bounded_random_truncation_and_binary_input_always_fail() {
    let mut seed = 0x1b15_u32;
    let mut random = || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        seed as usize
    };
    for _ in 0..512 {
        let end = random() % BOARD.len();
        assert!(parse(&BOARD.as_bytes()[..end]).is_err());
        let mut bytes = BOARD.as_bytes().to_vec();
        let pos = random() % bytes.len();
        bytes[pos] = [0, 1, 0x7f, 0x80, 0xff][random() % 5];
        assert!(parse(&bytes).is_err());
        let arbitrary: Vec<_> = (0..random() % 256).map(|_| random() as u8).collect();
        assert!(parse(&arbitrary).is_err());
    }
}

const TABLES: &str = include_str!("fixtures/tables.ibs");
const LINEAR: &str = include_str!("fixtures/linear.ibs");

/// A `[Model]` with its references, five lines before the tables.
const MODEL: &str = "[IBIS Ver] 7.2\n[Model] M\nModel_type Output\nC_comp 1p NA NA\n\
                     [Voltage Range] 3.3 3.0 3.6\n";

/// The reader multiplies a mantissa by its unit's scale.
const M: f64 = 1e-3;
const N: f64 = 1e-9;
const P: f64 = 1e-12;

fn iv_row(line: usize, voltage: f64, typ: f64, min: f64, max: f64) -> IvRow {
    IvRow {
        line,
        voltage,
        current: Corners::new(typ, min, max),
    }
}

fn vt_row(line: usize, time: f64, typ: f64, min: f64, max: f64) -> WaveformRow {
    WaveformRow {
        line,
        time,
        voltage: Corners::new(typ, min, max),
    }
}

#[test]
fn every_table_keyword_is_read_with_its_lines() {
    let file = parse(TABLES.as_bytes()).unwrap();
    assert!(file.diagnostics.is_empty(), "{:?}", file.diagnostics);
    assert_eq!(file.models.len(), 1);
    let model = &file.models[0];
    assert_eq!(
        model.pulldown,
        Some(IvSection {
            line: 22,
            rows: vec![
                iv_row(24, -3.6, -144.0 * M, -72.0 * M, -120.0 * M),
                iv_row(25, -1.8, -72.0 * M, -36.0 * M, -60.0 * M),
                iv_row(26, 0.0, 0.0, 0.0, 0.0),
                iv_row(27, 1.8, 72.0 * M, 36.0 * M, 60.0 * M),
                iv_row(28, 3.6, 144.0 * M, 72.0 * M, 120.0 * M),
                iv_row(29, 7.2, 288.0 * M, 144.0 * M, 240.0 * M),
            ],
        })
    );
    assert_eq!(
        model.pullup,
        Some(IvSection {
            line: 30,
            rows: vec![
                iv_row(32, -3.6, 90.0 * M, 72.0 * M, 120.0 * M),
                iv_row(33, -1.8, 45.0 * M, 36.0 * M, 60.0 * M),
                iv_row(34, 0.0, 0.0, 0.0, 0.0),
                iv_row(35, 1.8, -45.0 * M, -36.0 * M, -60.0 * M),
                iv_row(36, 3.6, -90.0 * M, -72.0 * M, -120.0 * M),
                iv_row(37, 7.2, -180.0 * M, -144.0 * M, -240.0 * M),
            ],
        })
    );
    assert_eq!(
        model.power_clamp,
        Some(IvSection {
            line: 38,
            rows: vec![
                iv_row(40, -3.6, 360.0 * M, 300.0 * M, 450.0 * M),
                iv_row(41, -1.8, 180.0 * M, 150.0 * M, 225.0 * M),
                iv_row(42, 0.0, 0.0, 0.0, 0.0),
                iv_row(43, 3.6, 0.0, 0.0, 0.0),
            ],
        })
    );
    assert_eq!(
        model.gnd_clamp,
        Some(IvSection {
            line: 44,
            rows: vec![
                iv_row(46, -3.6, -360.0 * M, -300.0 * M, -450.0 * M),
                iv_row(47, -1.8, -180.0 * M, -150.0 * M, -225.0 * M),
                iv_row(48, 0.0, 0.0, 0.0, 0.0),
                iv_row(49, 3.6, 0.0, 0.0, 0.0),
            ],
        })
    );
    let ramp = model.ramp.as_ref().unwrap();
    assert_eq!(ramp.line, 50);
    assert_eq!(
        (ramp.dv_dt_r, ramp.dv_dt_f, ramp.r_load),
        (
            Located {
                line: 52,
                value: Corners::new(2.4e9, 1.8e9, 3.6e9),
            },
            Located {
                line: 53,
                value: Corners::new(1.8e9, 1.2e9, 3.0e9),
            },
            Some(Located {
                line: 54,
                value: 50.0,
            }),
        )
    );
    assert_eq!(model.rising.len(), 1);
    let rising = &model.rising[0];
    assert_eq!(rising.line, 55);
    assert_eq!(
        rising.fixture,
        FixtureSection {
            r_fixture: Located {
                line: 56,
                value: 50.0,
            },
            v_fixture: Located {
                line: 57,
                value: 0.0,
            },
            v_fixture_min: Some(Located {
                line: 58,
                value: 0.05,
            }),
            v_fixture_max: Some(Located {
                line: 59,
                value: 0.1,
            }),
            r_dut: Some(Located {
                line: 60,
                value: 1.0,
            }),
            c_dut: None,
            l_dut: None,
            c_fixture: None,
            l_fixture: None,
        }
    );
    assert_eq!(
        rising.points,
        vec![
            vt_row(62, 0.0, 0.0, 0.0252, 0.0383),
            vt_row(63, 0.5 * N, 0.9, 0.7, 1.1),
            vt_row(64, N, 1.6, 1.3, 2.0),
            vt_row(65, 2.0 * N, 1.8132, 1.5104, 2.2605),
        ]
    );
    assert_eq!(model.falling.len(), 1);
    let falling = &model.falling[0];
    assert_eq!(falling.line, 66);
    assert_eq!(
        falling.fixture,
        FixtureSection {
            r_fixture: Located {
                line: 67,
                value: 50.0,
            },
            v_fixture: Located {
                line: 68,
                value: 3.3,
            },
            v_fixture_min: Some(Located {
                line: 69,
                value: 3.0,
            }),
            v_fixture_max: Some(Located {
                line: 70,
                value: 3.6,
            }),
            r_dut: None,
            c_dut: Some(Located {
                line: 73,
                value: 2.0 * P,
            }),
            l_dut: Some(Located {
                line: 74,
                value: 0.5 * N,
            }),
            c_fixture: Some(Located {
                line: 71,
                value: 10.0 * P,
            }),
            l_fixture: Some(Located {
                line: 72,
                value: 1.0 * N,
            }),
        }
    );
    assert_eq!(
        falling.points,
        vec![
            vt_row(76, 0.0, 3.3, 3.0, 3.6),
            vt_row(77, 0.5 * N, 2.6, 2.3, 2.7),
            vt_row(78, N, 1.5, 1.8, 1.7),
            vt_row(79, 2.0 * N, 1.1, 1.5, 1.35),
        ]
    );
    assert_eq!(file.check(), Check::default());
}

#[test]
fn the_model_keeps_the_electrical_values_as_the_file_states_them() {
    let file = parse(TABLES.as_bytes()).unwrap();
    let model = file.models[0].model(&file.submodels);
    assert_eq!(model.name, "Tables");
    assert_eq!(model.model_type, ModelType::PushPull);
    assert_eq!(
        model.c_comp,
        Some(Corners {
            typ: Some(P),
            min: None,
            max: None
        })
    );
    assert_eq!(model.voltage_range, Some(Corners::new(3.3, 3.0, 3.6)));
    assert_eq!(model.pullup_reference, None);
    // The [Ramp] keeps its rates as stated, and R_load with no default.
    assert_eq!(
        model.ramp,
        Some(Ramp {
            dv_dt_r: Corners::new(2.4e9, 1.8e9, 3.6e9),
            dv_dt_f: Corners::new(1.8e9, 1.2e9, 3.0e9),
            r_load: Some(50.0),
        })
    );
    let voltages = |table: &Option<IvTable>| {
        table
            .as_ref()
            .unwrap()
            .iter()
            .map(|point| point.voltage)
            .collect::<Vec<_>>()
    };
    // The Vcc-relative tables keep the file's voltage column.
    assert_eq!(voltages(&model.pullup), [-3.6, -1.8, 0.0, 1.8, 3.6, 7.2]);
    assert_eq!(voltages(&model.power_clamp), [-3.6, -1.8, 0.0, 3.6]);
    assert_eq!(voltages(&model.pulldown), [-3.6, -1.8, 0.0, 1.8, 3.6, 7.2]);
    assert_eq!(voltages(&model.gnd_clamp), [-3.6, -1.8, 0.0, 3.6]);
    assert_eq!(
        model.pullup.as_ref().unwrap()[5],
        IvPoint {
            voltage: 7.2,
            current: Corners::new(-180.0 * M, -144.0 * M, -240.0 * M),
        }
    );
    assert_eq!(
        model.rising[0].fixture,
        Fixture {
            r_fixture: 50.0,
            v_fixture: 0.0,
            v_fixture_min: Some(0.05),
            v_fixture_max: Some(0.1),
            r_dut: Some(1.0),
            ..Fixture::default()
        }
    );
    assert_eq!(
        model.falling[0].fixture,
        Fixture {
            r_fixture: 50.0,
            v_fixture: 3.3,
            v_fixture_min: Some(3.0),
            v_fixture_max: Some(3.6),
            r_dut: None,
            l_fixture: Some(N),
            c_fixture: Some(10.0 * P),
            l_dut: Some(0.5 * N),
            c_dut: Some(2.0 * P),
        }
    );
    assert_eq!(
        model.rising[0].points[3],
        WaveformPoint {
            time: 2.0 * N,
            voltage: Corners::new(1.8132, 1.5104, 2.2605),
        }
    );
    assert_eq!((model.rising.len(), model.falling.len()), (1, 1));
    assert_eq!(
        derive(&model, Corner::Typ, Edge::Falling),
        Err(Error::UnsupportedFixture(0))
    );
    // A waveform that is present but unsupported is an error, not a
    // fallback to the ramp.
    assert_eq!(
        derive_with_ramp(&model, Corner::Typ, Edge::Falling),
        Err(Error::UnsupportedFixture(0))
    );
}

#[test]
fn model_types_group_by_how_the_buffer_drives() {
    use ModelType::*;
    for (kind, group, ecl) in [
        ("Input", Passive, false),
        ("Output", PushPull, false),
        ("I/O", PushPull, false),
        ("3-state", PushPull, false),
        ("Open_drain", OpenDrain, false),
        ("I/O_open_drain", OpenDrain, false),
        ("Open_sink", OpenDrain, false),
        ("I/O_open_sink", OpenDrain, false),
        ("Open_source", OpenSource, false),
        ("I/O_open_source", OpenSource, false),
        ("Input_ECL", Ecl, true),
        ("Output_ECL", Ecl, true),
        ("I/O_ECL", Ecl, true),
        ("3-state_ECL", Ecl, true),
        ("Terminator", Passive, false),
        ("Series", Passive, false),
        ("Series_switch", Passive, false),
        ("Input_diff", Passive, false),
        ("Output_diff", PushPull, false),
        ("I/O_diff", PushPull, false),
        ("3-state_diff", PushPull, false),
    ] {
        let text = TABLES.replace("Model_type I/O", &format!("Model_type {kind}"));
        let file = parse(text.as_bytes()).unwrap();
        let model = file.models[0].model(&file.submodels);
        assert_eq!(model.model_type, group, "{kind}");
        assert_eq!(model.ecl(), ecl, "{kind}");
    }
    // A model with no Model_type states none.
    let text = TABLES.replace("Model_type I/O\n", "");
    let file = parse(text.as_bytes()).unwrap();
    let model = file.models[0].model(&file.submodels);
    assert_eq!(model.model_type, Unstated);
    assert_eq!(ModelType::of(Some("Series_switch")), Passive);
    assert_eq!(ModelType::of(Some("Shmegulator")), Passive);
    assert_eq!(ModelType::of(None), Unstated);
}

#[test]
fn na_is_absent_in_any_column_and_an_endpoint_is_left_to_the_checker() {
    let text = TABLES.replace("1.8    72m    36m    60m\n", "1.8    NA     36m    NA\n");
    let file = parse(text.as_bytes()).unwrap();
    assert!(file.diagnostics.is_empty(), "{:?}", file.diagnostics);
    assert_eq!(
        file.models[0].pulldown.as_ref().unwrap().rows[3].current,
        Corners {
            typ: None,
            min: Some(36.0 * M),
            max: None,
        }
    );
    assert_eq!(file.check(), Check::default());

    let text = TABLES.replace("7.2    288m   144m   240m\n", "7.2    NA     144m   240m\n");
    let file = parse(text.as_bytes()).unwrap();
    let check = file.check();
    assert_eq!(check.findings.total, 1);
    let finding = &check.findings.items[0].item;
    assert_eq!(
        (finding.kind, finding.subject, finding.corner, finding.index,),
        (
            FindingKind::MissingEndpoint,
            Subject::Table(TableKind::Pulldown),
            Some(Corner::Typ),
            Some(5),
        )
    );

    let text = TABLES.replace(
        "1n       1.6      1.3      2.0\n",
        "1n       NA       1.3      NA\n",
    );
    let file = parse(text.as_bytes()).unwrap();
    assert_eq!(
        file.models[0].rising[0].points[2].voltage,
        Corners {
            typ: None,
            min: Some(1.3),
            max: None,
        }
    );
    assert_eq!(file.check(), Check::default());

    let text = TABLES.replace(
        "2n       1.8132   1.5104   2.2605\n",
        "2n       1.8132   NA       2.2605\n",
    );
    let file = parse(text.as_bytes()).unwrap();
    let finding = &file.check().findings.items[0].item;
    assert_eq!(
        (finding.kind, finding.subject, finding.corner, finding.index,),
        (
            FindingKind::MissingWaveformEndpoint,
            Subject::Waveform {
                edge: Edge::Rising,
                number: 0
            },
            Some(Corner::Min),
            Some(3),
        )
    );

    // An NA optional fixture value is absent.
    let text = TABLES
        .replace("V_fixture_min = 0.05\n", "V_fixture_min = NA\n")
        .replace("R_dut = 1\n", "R_dut = NA\n");
    let file = parse(text.as_bytes()).unwrap();
    let rising = &file.models[0].rising[0];
    assert_eq!(
        (rising.fixture.v_fixture_min, rising.fixture.r_dut),
        (None, None)
    );
    let fixture = &file.models[0].model(&file.submodels).rising[0].fixture;
    assert_eq!((fixture.v_fixture_min, fixture.r_dut), (None, None));
}

#[test]
fn an_na_fixture_value_is_a_declaration_and_an_invalid_one_is_not() {
    // A declared NA is absent, and a second declaration of it is a duplicate.
    let text = format!(
        "{MODEL}[Rising Waveform]\nR_fixture = 50\nV_fixture = 0\n\
         V_fixture_min = NA\nV_fixture_min = 1\n0 0 NA NA\n1n 1 NA NA\n[End]\n"
    );
    let file = parse(text.as_bytes()).unwrap_err().partial;
    assert_eq!(
        diagnostic_details(&file),
        [(
            10,
            "Rising Waveform",
            "V_fixture_min: duplicate declaration"
        )]
    );
    let rising = &file.models[0].rising[0];
    assert_eq!((rising.line, rising.points.len()), (6, 2));
    assert_eq!(rising.fixture.v_fixture_min, None);

    // A value that fails to parse is not a declaration; a later valid one is stored.
    let text = format!(
        "{MODEL}[Rising Waveform]\nR_fixture = 50\nV_fixture = 0\n\
         V_fixture_min = foo\nV_fixture_min = 1\n0 0 NA NA\n1n 1 NA NA\n[End]\n"
    );
    let file = parse(text.as_bytes()).unwrap_err().partial;
    assert_eq!(
        diagnostic_details(&file),
        [(
            9,
            "Rising Waveform",
            "V_fixture_min: expected a finite number"
        )]
    );
    assert_eq!(
        file.models[0].rising[0].fixture.v_fixture_min,
        Some(Located {
            line: 10,
            value: 1.0
        })
    );
}

#[test]
fn na_is_case_insensitive_in_every_numeric_column() {
    let text = format!(
        "{}[End]\n",
        MODEL.replace(
            "[Voltage Range] 3.3 3.0 3.6\n",
            "[Voltage Range] 3.3 na nA\n"
        )
    );
    let file = parse(text.as_bytes()).unwrap();
    assert!(file.diagnostics.is_empty(), "{:?}", file.diagnostics);
    assert_eq!(
        file.models[0].voltage_range,
        Some(Corners {
            typ: Some(3.3),
            min: None,
            max: None
        })
    );

    let text = format!("{MODEL}[Ramp]\ndV/dt_r 1/1n na Na\ndV/dt_f 2/1n 1/1n nA\n[End]\n");
    let file = parse(text.as_bytes()).unwrap();
    assert!(file.diagnostics.is_empty(), "{:?}", file.diagnostics);
    let ramp = file.models[0].ramp.as_ref().unwrap();
    assert_eq!(
        (ramp.dv_dt_r.value, ramp.dv_dt_f.value),
        (
            Corners {
                typ: Some(1.0 / N),
                min: None,
                max: None
            },
            Corners {
                typ: Some(2.0 / N),
                min: Some(1.0 / N),
                max: None
            }
        )
    );

    let text = format!(
        "{MODEL}[Pulldown]\n-1 na Na nA\n0 0 1m 2m\n[Rising Waveform]\nR_fixture = 50\n\
         V_fixture = 0\nV_fixture_min = na\nV_fixture_max = Na\nR_dut = nA\nC_dut = NA\n\
         L_dut = na\nC_fixture = Na\nL_fixture = nA\n0 0 0 na\n1n 1 1 nA\n[End]\n"
    );
    let file = parse(text.as_bytes()).unwrap();
    assert!(file.diagnostics.is_empty(), "{:?}", file.diagnostics);
    let model = &file.models[0];
    let rows = &model.pulldown.as_ref().unwrap().rows;
    assert_eq!(
        (rows[0].current, rows[1].current),
        (
            Corners {
                typ: None,
                min: None,
                max: None
            },
            Corners::new(0.0, 1e-3, 2e-3)
        )
    );
    let rising = &model.rising[0];
    assert_eq!(
        rising.fixture,
        FixtureSection {
            r_fixture: Located {
                line: 10,
                value: 50.0
            },
            v_fixture: Located {
                line: 11,
                value: 0.0
            },
            v_fixture_min: None,
            v_fixture_max: None,
            r_dut: None,
            c_dut: None,
            l_dut: None,
            c_fixture: None,
            l_fixture: None,
        }
    );
    let points = &rising.points;
    assert_eq!(
        (points[0].voltage, points[1].voltage),
        (
            Corners {
                typ: Some(0.0),
                min: Some(0.0),
                max: None
            },
            Corners {
                typ: Some(1.0),
                min: Some(1.0),
                max: None
            }
        )
    );

    let input = b"[IBIS Ver] 7.2\n[Component] Port\n\
                  [Pin] signal_name model_name R_pin L_pin C_pin\n\
                  A A GND na 1 nA\nB B GND 2 3 4p\n[End]\n";
    let file = parse(input).unwrap();
    assert!(file.diagnostics.is_empty(), "{:?}", file.diagnostics);
    let pins = &file.components[0].pins;
    assert_eq!(
        (
            (pins[0].r_pin, pins[0].l_pin, pins[0].c_pin),
            (pins[1].r_pin, pins[1].l_pin, pins[1].c_pin)
        ),
        ((None, Some(1.), None), (Some(2.), Some(3.), Some(4e-12)))
    );

    for (body, line, keyword, reason) in [
        (
            "[Temperature Range] 0 x 85\n",
            6,
            "Temperature Range",
            "expected a finite number",
        ),
        (
            "[Temperature Range] na 40 85\n",
            6,
            "Temperature Range",
            "expected a numeric typ value",
        ),
        (
            "[Ramp]\ndV/dt_r 1/1n x NA\ndV/dt_f 1/1n NA NA\n",
            7,
            "Ramp",
            "expected a positive voltage/time",
        ),
        (
            "[Ramp]\ndV/dt_r na 1/1n 2/1n\ndV/dt_f 1/1n NA NA\n",
            7,
            "Ramp",
            "expected a numeric typ value",
        ),
        (
            "[Pulldown]\n0 x NA NA\n1 1 1m 1m\n",
            7,
            "Pulldown",
            "expected a finite number",
        ),
        (
            "[Rising Waveform]\nR_fixture = 50\nV_fixture = 0\nV_fixture_min = x\n0 0 0 0\n\
             1n 1 1 1\n",
            9,
            "Rising Waveform",
            "expected a finite number",
        ),
        (
            "[Rising Waveform]\nR_fixture = 50\nV_fixture = 0\n0 0 x NA\n1n 1 1 1\n",
            9,
            "Rising Waveform",
            "expected a finite number",
        ),
    ] {
        let text = format!("{MODEL}{body}[End]\n");
        assert_error(text.as_bytes(), line, keyword, reason);
    }

    let text = format!("{MODEL}[Pulldown]\n0 x NA\n1 1 1m 1m\n[End]\n");
    let file = parse(text.as_bytes()).unwrap_err().partial;
    assert_eq!(
        diagnostic_details(&file),
        [(
            7,
            "Pulldown",
            "expected a voltage and typ, min and max currents"
        )]
    );
}

#[test]
fn a_finding_reports_the_line_of_its_row_or_keyword() {
    let file = parse(TABLES.as_bytes()).unwrap();
    let model = &file.models[0];
    let line = |subject, index| model.line_of(subject, index);
    assert_eq!(line(Subject::Model, None), 13);
    for (kind, keyword, first) in [
        (TableKind::Pulldown, 22, 24),
        (TableKind::Pullup, 30, 32),
        (TableKind::GndClamp, 44, 46),
        (TableKind::PowerClamp, 38, 40),
    ] {
        assert_eq!(line(Subject::Table(kind), None), keyword);
        assert_eq!(line(Subject::Table(kind), Some(0)), first);
        assert_eq!(line(Subject::Table(kind), Some(3)), first + 3);
        assert_eq!(line(Subject::Table(kind), Some(100)), keyword);
    }
    // A state reports its output table, whatever grid position the index is.
    assert_eq!(line(Subject::State(DrivenState::High), None), 30);
    assert_eq!(line(Subject::State(DrivenState::Low), Some(9)), 22);
    // The off state reports the first clamp table in the file.
    assert_eq!(line(Subject::State(DrivenState::Off), None), 38);
    assert_eq!(
        line(
            Subject::Waveform {
                edge: Edge::Rising,
                number: 0
            },
            None
        ),
        55
    );
    assert_eq!(
        line(
            Subject::Waveform {
                edge: Edge::Rising,
                number: 0
            },
            Some(3)
        ),
        65
    );
    assert_eq!(
        line(
            Subject::Waveform {
                edge: Edge::Falling,
                number: 0
            },
            Some(0)
        ),
        76
    );
    // A subject without its table reports the [Model].
    assert_eq!(
        line(
            Subject::Waveform {
                edge: Edge::Falling,
                number: 3
            },
            None
        ),
        13
    );
    let second = "[Rising Waveform]\nR_fixture = 75\nV_fixture = 1\n0 0 NA NA\n1n 1 NA NA\n";
    let text = TABLES.replace(
        "[Falling Waveform]\n",
        &format!("{second}[Falling Waveform]\n"),
    );
    let model = &parse(text.as_bytes()).unwrap().models[0];
    assert_eq!(model.rising.len(), 2);
    assert_eq!(
        model.line_of(
            Subject::Waveform {
                edge: Edge::Rising,
                number: 1
            },
            Some(1)
        ),
        70
    );
}

#[test]
fn a_non_monotonic_table_is_a_check_finding_at_the_output_keyword() {
    let file = parse(include_bytes!("fixtures/non-monotonic.ibs")).unwrap();
    assert!(file.diagnostics.is_empty(), "{:?}", file.diagnostics);
    let check = file.check();
    assert_eq!((check.findings.total, check.skipped.total), (2, 0));
    for (entry, corner) in check.findings.items.iter().zip([Corner::Typ, Corner::Min]) {
        assert_eq!(entry.line, 22);
        let finding = &entry.item;
        assert_eq!(
            (finding.kind, finding.subject, finding.corner, finding.index,),
            (
                FindingKind::NonMonotonic,
                Subject::State(DrivenState::Low),
                Some(corner),
                Some(9),
            )
        );
    }
}

const SUBMODEL: &str = include_str!("fixtures/submodel.ibs");

#[test]
fn a_submodel_is_read_and_the_tables_of_a_bus_hold_are_kept_as_text() {
    let input = b"[IBIS Ver] 7.2\n\
                  [Model] M\nModel_type I/O\nC_comp 1p NA NA\n[Voltage Range] 3.3 NA NA\n\
                  [Add Submodel]\nS Non-Driving\n\
                  [Submodel] S\nSubmodel_type Bus_hold\n\
                  [Pulldown]\n-3.3 0 NA NA\n0 0 NA NA\n\
                  [Ramp]\ndV/dt_r 1/1n NA NA\ndV/dt_f 1/1n NA NA\n\
                  [Rising Waveform]\nR_fixture = 50\nV_fixture = 0\n0 0 NA NA\n1n 0 NA NA\n\
                  [Model] N\nModel_type Input\nC_comp 1p NA NA\n\
                  [GND Clamp]\n-3.3 0 NA NA\n0 0 NA NA\n[End]\n";
    let file = parse(input).unwrap();
    assert!(file
        .diagnostics
        .iter()
        .all(|d| d.severity == Severity::Warning));
    // The bus hold's tables belong to it, not to the [Model] before, and
    // are kept as text.
    let retained: Vec<_> = file
        .unknown
        .iter()
        .map(|section| (section.line, section.keyword))
        .collect();
    assert_eq!(
        retained,
        [(10, "Pulldown"), (13, "Ramp"), (16, "Rising Waveform")]
    );
    let model = &file.models[0];
    assert!(model.pulldown.is_none() && model.ramp.is_none());
    assert!(model.rising.is_empty() && model.falling.is_empty());
    assert!(file.models[1].gnd_clamp.is_some());
    // A keyword the submodel does not take still needs a [Model].
    assert_error(
        b"[IBIS Ver] 7.2\n[Model] M\n[Submodel] S\nSubmodel_type Bus_hold\n[Voltage Range] 3.3 NA NA\n[End]\n",
        5,
        "Voltage Range",
        "preceding [Model]",
    );
}

#[test]
fn a_dynamic_clamp_is_read_with_its_triggers_and_pulse_tables() {
    let file = parse(SUBMODEL.as_bytes()).unwrap();
    // The bus hold's and the fall back's tables are kept as text.
    let retained: Vec<_> = file
        .unknown
        .iter()
        .map(|section| (section.line, section.keyword))
        .collect();
    assert_eq!(
        retained,
        [
            (110, "Pulldown"),
            (118, "Pullup"),
            (126, "Ramp"),
            (138, "Pulldown"),
            (142, "Ramp")
        ]
    );
    assert!(file
        .diagnostics
        .iter()
        .all(|d| d.severity == Severity::Warning));
    assert!(file.violations.is_empty(), "{:?}", file.violations);
    assert_eq!(file.submodels.len(), 3);
    let model = &file.models[0];
    let rows: Vec<_> = model
        .submodels
        .iter()
        .map(|added| (added.line, added.name, added.mode))
        .collect();
    assert_eq!(
        rows,
        [
            (58, "Dyn_clamp", SubmodelMode::All),
            (59, "Bus_hold_1", SubmodelMode::NonDriving),
            (60, "Fall_back_1", SubmodelMode::Driving)
        ]
    );
    let [dynamic, bus_hold, fall_back] = &file.submodels[..] else {
        panic!("three submodels");
    };
    assert_eq!((dynamic.line, dynamic.name), (63, "Dyn_clamp"));
    assert_eq!(dynamic.submodel_type, Some("Dynamic_clamp"));
    let spec = dynamic.spec.as_ref().unwrap();
    assert_eq!(spec.line, 65);
    assert_eq!(spec.v_trigger_f.as_ref().unwrap().value.typ, Some(1.4));
    assert_eq!(spec.v_trigger_f.as_ref().unwrap().value.min, Some(1.2));
    assert_eq!(spec.v_trigger_r.as_ref().unwrap().line, 68);
    assert!(spec.off_delay.is_none());
    let gnd_pulse = dynamic.gnd_pulse.as_ref().unwrap();
    assert_eq!(gnd_pulse.line, 73);
    assert_eq!(gnd_pulse.points.len(), 5);
    assert_eq!(
        (gnd_pulse.points[2].line, gnd_pulse.points[2].time),
        (77, 2e-9)
    );
    assert_eq!(gnd_pulse.points[2].voltage, Corners::new(0.9, 0.8, 1.0));
    assert_eq!(dynamic.power_pulse.as_ref().unwrap().line, 88);
    let clamp = dynamic.gnd_clamp.as_ref().unwrap();
    assert_eq!((clamp.line, clamp.rows.len()), (80, 5));
    assert_eq!(clamp.rows[0].voltage, -3.3);
    assert_eq!(dynamic.power_clamp.as_ref().unwrap().line, 95);
    // The tables stay off the top-level model, which keeps its own.
    assert_eq!(model.gnd_clamp.as_ref().unwrap().line, 45);
    assert_eq!(model.gnd_clamp.as_ref().unwrap().rows.len(), 4);
    assert_eq!(bus_hold.submodel_type, Some("Bus_hold"));
    assert!(bus_hold.gnd_clamp.is_none() && bus_hold.gnd_pulse.is_none());
    assert_eq!(fall_back.submodel_type, Some("Fall_back"));
    // The [Submodel] the rows name, as the buffer module reads them.
    let typed = file.models[0].model(&file.submodels);
    let names: Vec<_> = typed
        .submodels
        .iter()
        .map(|added| (added.submodel.name.as_str(), added.submodel.kind))
        .collect();
    assert_eq!(
        names,
        [
            ("Dyn_clamp", SubmodelType::DynamicClamp),
            ("Bus_hold_1", SubmodelType::BusHold),
            ("Fall_back_1", SubmodelType::FallBack)
        ]
    );
    let clamp = &typed.submodels[0].submodel;
    assert_eq!(clamp.v_trigger_r.unwrap().max, Some(4.3));
    assert_eq!(clamp.gnd_clamp.as_ref().unwrap().len(), 5);
    assert_eq!(clamp.power_pulse.as_ref().unwrap()[3].time, 10e-9);
    assert_eq!(
        clamp.power_pulse.as_ref().unwrap()[2].voltage,
        Corners::new(-0.9, -1.0, -0.8)
    );
    assert!(typed.submodels[1].submodel.v_trigger_f.is_some());
}

#[test]
fn submodel_references_names_and_types_report_their_line() {
    let head = "[IBIS Ver] 7.2\n[Model] M\nModel_type I/O\nC_comp 1p NA NA\n\
                [Voltage Range] 3.3 NA NA\n[Add Submodel]\n";
    let tail = "[Submodel] S\nSubmodel_type Dynamic_clamp\n[GND Clamp]\n-3.3 0 NA NA\n0 0 NA NA\n";
    // A row that names no [Submodel] is a violation at the row, in the
    // model's name, and adds nothing to the model.
    let text = format!("{head}S Non-Driving\nT All\n[End]\n");
    let file = parse(text.as_bytes()).unwrap();
    assert!(file.diagnostics.is_empty(), "{:?}", file.diagnostics);
    let unknown: Vec<_> = file
        .violations
        .iter()
        .filter(|v| v.kind == ViolationKind::UnknownSubmodel)
        .map(|v| (v.line, v.item, v.owner))
        .collect();
    // Neither row names a [Submodel] of this file.
    assert_eq!(unknown, [(7, "S", Some("M")), (8, "T", Some("M"))]);
    let typed = file.models[0].model(&file.submodels);
    assert_eq!(typed.submodels.len(), 0);
    // A [Submodel] without its Submodel_type is a violation at its keyword,
    // and one without a clamp or pulse table a second one.
    let text = format!(
        "{head}S Non-Driving\n[Submodel] S\n[Submodel Spec]\nV_trigger_f 1.4 1.2 1.6\n[End]\n"
    );
    let file = parse(text.as_bytes()).unwrap();
    assert!(file.diagnostics.is_empty(), "{:?}", file.diagnostics);
    let items: Vec<_> = file
        .violations
        .iter()
        .filter(|v| v.owner == Some("S"))
        .map(|v| (v.line, v.kind, v.item, v.owner))
        .collect();
    assert_eq!(
        items,
        [(8, ViolationKind::Missing, "Submodel_type", Some("S"))]
    );
    let typed = file.models[0].model(&file.submodels);
    assert!(typed.submodels.is_empty());
    // Named by case (section 3.2 rule 1).
    let text = format!("{head}s Non-Driving\n{tail}[End]\n");
    let file = parse(text.as_bytes()).unwrap();
    assert!(file
        .violations
        .iter()
        .any(|v| v.kind == ViolationKind::UnknownSubmodel && v.item == "s"));
    // A dynamic clamp with a table meets the requirement; a submodel of
    // another type needs none.
    for (kind, required) in [
        ("Dynamic_clamp", true),
        ("Bus_hold", false),
        ("Fall_back", false),
    ] {
        let text = format!("{head}S Non-Driving\n[Submodel] S\nSubmodel_type {kind}\n[End]\n");
        let file = parse(text.as_bytes()).unwrap();
        let missing = file
            .violations
            .iter()
            .any(|v| v.line == 8 && v.item == "[GND Clamp]");
        assert_eq!(required, missing, "{kind}");
    }
    let text = format!("{head}S Non-Driving\n{tail}{tail}");
    assert_error(text.as_bytes(), 13, "Submodel", "duplicate [Submodel] name");
    let name = "S".repeat(21);
    let text =
        format!("{head}S Non-Driving\n[Submodel] {name}\nSubmodel_type Dynamic_clamp\n[End]\n");
    assert_error(text.as_bytes(), 8, "Submodel", "exceeds 20");
    let text = format!("{head}S Non-Driving\n[Submodel] S\nSubmodel_type Dynamic\n[End]\n");
    assert_error(
        text.as_bytes(),
        9,
        "Submodel",
        "unknown Submodel_type value",
    );
    let text = format!("{head}S Non-Driving\n[Submodel] S\nC_comp 1p NA NA\n[End]\n");
    assert_error(text.as_bytes(), 9, "Submodel", "unknown submodel parameter");
}

#[test]
fn add_submodel_rows_take_a_name_and_a_mode_that_fit_the_model_type() {
    let file = |model: &str, rows: &str| {
        format!(
            "[IBIS Ver] 7.2\n[File Name] f\n[File Rev] 1\n[Model] M\nModel_type {model}\n\
             C_comp 1p NA NA\n[Voltage Range] 3.3 NA NA\n[Add Submodel]\n{rows}\
             [Submodel] S\nSubmodel_type Dynamic_clamp\n[GND Clamp]\n-3.3 0 NA NA\n0 0 NA NA\n[End]\n"
        )
    };
    // The mode cannot conflict with the model type (section 6.1).
    for (kind, mode, reason) in [
        ("Input", "Driving", "Driving mode conflicts"),
        ("Input_diff", "Driving", "Driving mode conflicts"),
        ("Terminator", "Driving", "Driving mode conflicts"),
        ("Output", "Non-Driving", "Non-Driving mode conflicts"),
        ("Output_diff", "Non-Driving", "Non-Driving mode conflicts"),
    ] {
        let text = file(kind, &format!("S {mode}\n"));
        assert_error(text.as_bytes(), 9, "Add Submodel", reason);
    }
    for (kind, mode) in [
        ("I/O", "Driving"),
        ("I/O", "Non-Driving"),
        ("3-state_diff", "All"),
        ("Input", "Non-Driving"),
        ("Input", "All"),
        ("Output", "Driving"),
        ("Output", "All"),
        // An open output that is also an input has a non-driving state.
        ("I/O_open_drain", "Non-Driving"),
        ("I/O_open_sink", "Non-Driving"),
        ("I/O_open_source", "Non-Driving"),
    ] {
        let text = file(kind, &format!("S {mode}\n"));
        let parsed = parse(text.as_bytes()).unwrap();
        assert!(
            parsed.diagnostics.is_empty(),
            "{kind} {mode}: {:?}",
            parsed.diagnostics
        );
        assert!(
            parsed
                .violations
                .iter()
                .all(|v| v.kind != ViolationKind::UnknownSubmodel),
            "{kind} {mode}: {:?}",
            parsed.violations
        );
        assert_eq!(parsed.models[0].submodels[0].mode, mode_of(mode));
    }
    for (rows, reason) in [
        ("S\n", "expected a submodel name and mode"),
        ("S All extra\n", "expected a submodel name and mode"),
        ("S Sometimes\n", "expected Driving, Non-Driving or All"),
        ("S driving\n", "expected Driving, Non-Driving or All"),
    ] {
        let text = file("I/O", rows);
        assert_error(text.as_bytes(), 9, "Add Submodel", reason);
    }
    for (kind, line, reason) in [
        (
            "Series",
            6,
            "not defined for a Series or Series_switch model",
        ),
        (
            "Series_switch",
            6,
            "not defined for a Series or Series_switch model",
        ),
    ] {
        let text = file(kind, "S All\n");
        assert_error(text.as_bytes(), line + 2, "Add Submodel", reason);
    }
    let text = file("I/O", "S All\n[Add Submodel]\nS All\n");
    assert_error(
        text.as_bytes(),
        10,
        "Add Submodel",
        "duplicate [Add Submodel]",
    );
    assert_error(
        b"[IBIS Ver] 7.2\n[Add Submodel]\nS All\n[End]\n",
        2,
        "Add Submodel",
        "preceding [Model]",
    );
    // A bad row does not keep the good ones.
    let text = file("I/O", "S All\nT Sometimes\n");
    let parsed = parse(text.as_bytes()).unwrap_err().partial;
    let names: Vec<_> = parsed.models[0]
        .submodels
        .iter()
        .map(|added| added.name)
        .collect();
    assert_eq!(names, ["S"]);
}

#[test]
fn submodel_spec_and_pulse_tables_report_their_line() {
    let head = "[IBIS Ver] 7.2\n[Model] M\nModel_type I/O\nC_comp 1p NA NA\n\
                [Voltage Range] 3.3 NA NA\n[Add Submodel]\nS All\n\
                [Submodel] S\nSubmodel_type Dynamic_clamp\n";
    let spec = "[Submodel Spec]\nV_trigger_f 1.4 1.2 1.6\nV_trigger_r 3.6 2.9 4.3\n";
    let gnd_pulse = "[GND Pulse Table]\n0 0 0 0\n1n 0.9 0.8 1\n10n 0.9 0.8 1\n11n 0 0 0\n";
    let clamp = "[GND Clamp]\n-3.3 0 NA NA\n0 0 NA NA\n";
    for (keyword, text, line, reason) in [
        (
            "Submodel Spec",
            format!("{spec}{spec}"),
            13,
            "duplicate [Submodel Spec]",
        ),
        (
            "Submodel Spec",
            "[Submodel Spec]\nV_trigger_f 1.4 1.2\n".to_owned(),
            11,
            "typ, min and max",
        ),
        (
            "Submodel Spec",
            "[Submodel Spec]\nV_trigger_f NA 1.2 1.6\n".to_owned(),
            11,
            "numeric typ",
        ),
        (
            "Submodel Spec",
            "[Submodel Spec]\nV_trigger_f = 1.4 1.2 1.6\n".to_owned(),
            11,
            "unexpected =",
        ),
        (
            "Submodel Spec",
            "[Submodel Spec]\nV_trigger_r 3.6 2.9 4.3\nV_trigger_r 3.6 2.9 4.3\n".to_owned(),
            12,
            "duplicate",
        ),
        (
            "Submodel Spec",
            "[Submodel Spec]\nOff_delay 5n 4n 6n\n".to_owned(),
            11,
            "Off_delay is only for a Bus_hold",
        ),
        (
            "Submodel Spec",
            "[Submodel Spec]\nV_trigger_x 1.4 1.2 1.6\n".to_owned(),
            11,
            "unknown submodel spec parameter",
        ),
        (
            "GND Pulse Table",
            "[GND Pulse Table]\n0 0 0 0\n".to_owned(),
            10,
            "at least 2 rows",
        ),
        (
            "GND Pulse Table",
            format!(
                "[GND Pulse Table]\n{}",
                (0..=100)
                    .map(|k| format!("{k}n 0 0 0\n"))
                    .collect::<String>()
            ),
            111,
            "exceeds 100 rows",
        ),
        (
            "GND Pulse Table",
            "[GND Pulse Table]\n0 0 0 0\n1n 0.9 0.8 1\n1n 0 0 0\n".to_owned(),
            13,
            "must increase",
        ),
        (
            "GND Pulse Table",
            "[GND Pulse Table]\n0 0 0 0\n1n 0.9 0.8 1\n2n 0.5 0 0\n".to_owned(),
            10,
            "first and last typ offsets differ",
        ),
        (
            "GND Pulse Table",
            "[GND Pulse Table]\n0 0 NA NA\n1n 0 0.9 1\n2n 0 NA 0\n".to_owned(),
            10,
            "first and last max offsets differ",
        ),
        (
            "GND Pulse Table",
            format!("{gnd_pulse}{gnd_pulse}"),
            15,
            "duplicate [GND Pulse Table]",
        ),
        (
            "GND Clamp",
            format!("{clamp}{clamp}"),
            13,
            "duplicate [GND Clamp]",
        ),
    ] {
        let text = format!("{head}{text}{clamp}[End]\n");
        assert_error(text.as_bytes(), line, keyword, reason);
    }
    // A pulse table is started by its trigger, wherever the spec is.
    for text in [
        format!("{head}{spec}{gnd_pulse}"),
        format!("{head}{gnd_pulse}{spec}"),
    ] {
        let text = format!("{text}{clamp}[End]\n");
        let parsed = parse(text.as_bytes()).unwrap();
        assert!(parsed.diagnostics.is_empty(), "{:?}", parsed.diagnostics);
        assert!(parsed
            .violations
            .iter()
            .all(|v| v.item != "[GND Clamp]" && v.item != "Submodel_type"));
    }
    let text = format!("{head}{gnd_pulse}{clamp}[End]\n");
    assert_error(
        text.as_bytes(),
        8,
        "Submodel",
        "[GND Pulse Table] needs V_trigger_f",
    );
    // A trigger without its pulse table leaves the clamp static.
    let text = format!("{head}{spec}{clamp}[End]\n");
    let parsed = parse(text.as_bytes()).unwrap();
    assert!(parsed.diagnostics.is_empty(), "{:?}", parsed.diagnostics);
    // The submodel keywords need a [Submodel], and the model's a [Model].
    assert_error(
        b"[IBIS Ver] 7.2\n[Model] M\n[Submodel Spec]\nV_trigger_f 1 1 1\n[End]\n",
        3,
        "Submodel Spec",
        "preceding [Submodel]",
    );
    assert_error(
        b"[IBIS Ver] 7.2\n[Submodel] S\nSubmodel_type Bus_hold\n[POWER Pulse Table]\n0 0 0 0\n1n 0 0 0\n[End]\n",
        2,
        "Submodel",
        "needs V_trigger_r",
    );
    // Bus hold takes the Off_delay.
    let bus = "[IBIS Ver] 7.2\n[Submodel] S\nSubmodel_type Bus_hold\n[Submodel Spec]\nOff_delay 5n 4n 6n\n[End]\n";
    assert!(parse(bus.as_bytes()).unwrap().diagnostics.is_empty());
}

fn mode_of(mode: &str) -> SubmodelMode {
    match mode {
        "Driving" => SubmodelMode::Driving,
        "Non-Driving" => SubmodelMode::NonDriving,
        _ => SubmodelMode::All,
    }
}

#[test]
fn malformed_tables_report_their_line() {
    for (body, line, keyword, reason) in [
        ("[Pullup]\n", 6, "Pullup", "at least 2 rows"),
        ("[Pullup]\n0 0 NA NA\n", 6, "Pullup", "at least 2 rows"),
        (
            "[Pullup] stuff\n0 0 NA NA\n1 1 NA NA\n",
            6,
            "Pullup",
            "unexpected keyword argument",
        ),
        (
            "[Pullup]\nNA 0 NA NA\n1 1 NA NA\n",
            7,
            "Pullup",
            "expected a finite number",
        ),
        (
            "[Pullup]\n0 NA NA NA NA\n1 1 NA NA\n",
            7,
            "Pullup",
            "expected a voltage and typ, min and max currents",
        ),
        (
            "[Pullup]\n0 NA NA\n1 1 NA NA\n",
            7,
            "Pullup",
            "expected a voltage and typ, min and max currents",
        ),
        (
            "[Pullup]\n0 0 NA NA\n1 1 NA NA\n[Pullup]\n0 0 NA NA\n",
            9,
            "Pullup",
            "duplicate [Pullup]",
        ),
        (
            "[Pullup]\n0 0 NA NA\n1 1 NA NA\n[POWER Clamp]\n0 0 NA NA\n1 1 NA NA\n[Power_Clamp]\n0 0 NA NA\n",
            12,
            "Power_Clamp",
            "duplicate [Power_Clamp]",
        ),
        ("[Ramp]\n", 6, "Ramp", "expected dV/dt_r and dV/dt_f"),
        (
            "[Ramp]\ndV/dt_r 1/1n NA NA\n",
            6,
            "Ramp",
            "expected dV/dt_r and dV/dt_f",
        ),
        (
            "[Ramp]\ndV/dt_r 2.0E9 NA NA\ndV/dt_f 1/1n NA NA\n",
            7,
            "Ramp",
            "expected a numeric typ value",
        ),
        (
            "[Ramp]\ndV/dt_r 1/0n NA NA\ndV/dt_f 1/1n NA NA\n",
            7,
            "Ramp",
            "expected a numeric typ value",
        ),
        (
            "[Ramp]\ndV/dt_r -1/1n NA NA\ndV/dt_f 1/1n NA NA\n",
            7,
            "Ramp",
            "expected a numeric typ value",
        ),
        (
            "[Ramp]\ndV/dt_r 1/1n 2.0E9 NA\ndV/dt_f 1/1n NA NA\n",
            7,
            "Ramp",
            "expected a positive voltage/time",
        ),
        (
            "[Ramp]\ndV/dt_r 1/1n 1/1n\ndV/dt_f 1/1n NA NA\n",
            7,
            "Ramp",
            "expected typ, min and max columns",
        ),
        (
            "[Ramp]\ndV/dt_r NA 1/1n 2/1n\ndV/dt_f 1/1n NA NA\n",
            7,
            "Ramp",
            "expected a numeric typ value",
        ),
        (
            "[Ramp]\ndV/dt_r 1/1n NA NA\ndV/dt_f 1/1n NA NA\nR_load 50\n",
            9,
            "Ramp",
            "expected name = value",
        ),
        (
            "[Ramp]\ndV/dt_r 1/1n NA NA\ndV/dt_f 1/1n NA NA\nR_load = NA\n",
            9,
            "Ramp",
            "expected a finite number",
        ),
        (
            "[Ramp]\ndV/dt_r 1/1n NA NA\ndV/dt_f 1/1n NA NA\nR_load = 50\nR_load = 50\n",
            10,
            "Ramp",
            "duplicate declaration",
        ),
        (
            "[Ramp]\ndV/dt_r 1/1n NA NA\ndV/dt_f 1/1n NA NA\nT_load = 1\n",
            9,
            "Ramp",
            "unknown ramp parameter",
        ),
        (
            "[Ramp]\ndV/dt_r = 1/1n NA NA\ndV/dt_f 1/1n NA NA\n",
            7,
            "Ramp",
            "unexpected =",
        ),
        (
            "[Ramp] stuff\ndV/dt_r 1/1n NA NA\ndV/dt_f 1/1n NA NA\n",
            6,
            "Ramp",
            "unexpected keyword argument",
        ),
        (
            "[Rising Waveform]\nR_fixture = 50\n0 0 NA NA\n1n 1 NA NA\n",
            6,
            "Rising Waveform",
            "expected R_fixture and V_fixture",
        ),
        (
            "[Rising Waveform]\nV_fixture = 0\n0 0 NA NA\n1n 1 NA NA\n",
            6,
            "Rising Waveform",
            "expected R_fixture and V_fixture",
        ),
        (
            "[Rising Waveform]\nR_fixture = 50\nV_fixture = 0\n",
            6,
            "Rising Waveform",
            "at least 2 rows",
        ),
        (
            "[Rising Waveform]\nR_fixture = 50\nV_fixture = 0\n0 0 NA NA\n",
            6,
            "Rising Waveform",
            "at least 2 rows",
        ),
        (
            "[Rising Waveform]\nR_fixture 50\nV_fixture = 0\n0 0 NA NA\n1n 1 NA NA\n",
            7,
            "Rising Waveform",
            "expected name = value",
        ),
        (
            "[Rising Waveform]\nR_fixture = 50\nV_fixture = NA\n0 0 NA NA\n1n 1 NA NA\n",
            8,
            "Rising Waveform",
            "expected a finite number",
        ),
        (
            "[Rising Waveform]\nR_fixture = 50\nV_fixture = 0\nR_fixture = 50\n0 0 NA NA\n1n 1 NA NA\n",
            9,
            "Rising Waveform",
            "duplicate declaration",
        ),
        (
            "[Rising Waveform]\nR_fixture = 50\nV_fixture = 0\nFoo = 1\n0 0 NA NA\n1n 1 NA NA\n",
            9,
            "Rising Waveform",
            "Foo: unknown waveform parameter",
        ),
        (
            "[Rising Waveform]\nR_fixture = 50\nV_fixture = 0\nR_load = 50\n0 0 NA NA\n1n 1 NA NA\n",
            9,
            "Rising Waveform",
            "unknown waveform parameter",
        ),
        (
            "[Rising Waveform]\nR_fixture = 50\nV_fixture = 0\n0 0 NA NA\nR_dut = 1\n1n 1 NA NA\n",
            10,
            "Rising Waveform",
            "sub-parameter after the first data row",
        ),
        (
            "[Rising Waveform]\nR_fixture = 50\nV_fixture = 0\nNA 0 NA NA\n1n 1 NA NA\n",
            9,
            "Rising Waveform",
            "expected a finite number",
        ),
        (
            "[Rising Waveform]\nR_fixture = 50\nV_fixture = 0\n0 0 NA\n1n 1 NA NA\n",
            9,
            "Rising Waveform",
            "expected a time and typ, min and max voltages",
        ),
        (
            "[Rising Waveform]\nR_fixture = 50\nV_fixture = 0\n0 0 NA NA NA\n1n 1 NA NA\n",
            9,
            "Rising Waveform",
            "expected a time and typ, min and max voltages",
        ),
        (
            "[Rising Waveform] stuff\nR_fixture = 50\nV_fixture = 0\n0 0 NA NA\n1n 1 NA NA\n",
            6,
            "Rising Waveform",
            "unexpected keyword argument",
        ),
    ] {
        let text = format!("{MODEL}{body}[End]\n");
        assert_error(text.as_bytes(), line, keyword, reason);
    }
}

#[test]
fn a_first_table_is_kept_and_its_repeat_is_rejected_unread() {
    for (body, rows, (error_line, reason), again) in [
        ("", 0, (6, "expected at least 2 rows"), 7),
        ("0 0 NA NA\n", 1, (6, "expected at least 2 rows"), 8),
        (
            "NA 0 NA NA\n0 0 NA NA\n",
            1,
            (7, "expected a finite number"),
            9,
        ),
    ] {
        for (keyword, repeated, field) in [
            ("Pullup", "[PULLUP]", "pullup"),
            ("Pulldown", "[pulldown]", "pulldown"),
            ("GND Clamp", "[Gnd_Clamp]", "gnd clamp"),
            ("POWER Clamp", "[power clamp]", "power clamp"),
        ] {
            let text = format!("{MODEL}[{keyword}]\n{body}{repeated} stuff\nNA NA NA NA\n[End]\n");
            let file = parse(text.as_bytes()).unwrap_err().partial;
            let model = &file.models[0];
            let kept = match field {
                "pullup" => &model.pullup,
                "pulldown" => &model.pulldown,
                "gnd clamp" => &model.gnd_clamp,
                _ => &model.power_clamp,
            };
            assert_eq!(
                kept.as_ref().map(|table| (table.line, table.rows.len())),
                Some((6, rows)),
                "{keyword}"
            );
            let spelled = &repeated[1..repeated.len() - 1];
            assert_eq!(
                diagnostic_details(&file),
                [
                    (error_line, keyword, reason),
                    (again, spelled, &format!("duplicate [{spelled}]")),
                ],
                "{keyword}"
            );
        }
    }
    let text = format!(
        "{MODEL}[Ramp]\ndV/dt_r 1/1n NA NA\n[RAMP]\ndV/dt_r 2/1n NA NA\ndV/dt_f 2/1n NA NA\n\
         [ramp]\ndV/dt_r 3/1n NA NA\ndV/dt_f 3/1n NA NA\n[End]\n"
    );
    let file = parse(text.as_bytes()).unwrap_err().partial;
    let model = &file.models[0];
    let ramp = model.ramp.as_ref().unwrap();
    assert_eq!((ramp.line, ramp.dv_dt_r.value.typ), (8, Some(2.0 / N)));
    assert_eq!(
        diagnostic_details(&file),
        [
            (6, "Ramp", "expected dV/dt_r and dV/dt_f"),
            (11, "ramp", "duplicate [ramp]"),
        ]
    );
}

#[test]
fn tables_beyond_their_limits_report_the_first_extra_row_or_keyword() {
    let rows = |count: usize| {
        (0..count)
            .map(|v| format!("{v} 0 NA NA\n"))
            .collect::<String>()
    };
    let text = format!("{MODEL}[Pullup]\n{}[End]\n", rows(100));
    let file = parse(text.as_bytes()).unwrap();
    assert_eq!(file.models[0].pullup.as_ref().unwrap().rows.len(), 100);
    let text = format!("{MODEL}[Pullup]\n{}[End]\n", rows(101));
    assert_error(text.as_bytes(), 107, "Pullup", "table exceeds 100 rows");
    let file = parse(text.as_bytes()).unwrap_err().partial;
    assert_eq!(file.models[0].pullup.as_ref().unwrap().rows.len(), 100);

    let points = |count: usize| {
        (0..count)
            .map(|t| format!("{t}n 0 NA NA\n"))
            .collect::<String>()
    };
    let fixture = "[Rising Waveform]\nR_fixture = 50\nV_fixture = 0\n";
    let text = format!("{MODEL}{fixture}{}[End]\n", points(1000));
    let file = parse(text.as_bytes()).unwrap();
    assert_eq!(file.models[0].rising[0].points.len(), 1000);
    let text = format!("{MODEL}{fixture}{}[End]\n", points(1001));
    assert_error(
        text.as_bytes(),
        1009,
        "Rising Waveform",
        "table exceeds 1000 rows",
    );
    let file = parse(text.as_bytes()).unwrap_err().partial;
    assert_eq!(file.models[0].rising[0].points.len(), 1000);

    let waveform = |fixture: f64| {
        format!("[Rising Waveform]\nR_fixture = 50\nV_fixture = {fixture}\n0 0 NA NA\n1n 1 NA NA\n")
    };
    let many = (0..100).map(|i| waveform(i as f64)).collect::<String>();
    let text = format!("{MODEL}{many}[End]\n");
    let file = parse(text.as_bytes()).unwrap();
    assert_eq!(file.models[0].rising.len(), 100);
    let text = format!("{MODEL}{many}{}\n[End]\n", waveform(100.0));
    assert_error(
        text.as_bytes(),
        506,
        "Rising Waveform",
        "more than 100 [Rising Waveform]",
    );
    let file = parse(text.as_bytes()).unwrap_err().partial;
    assert_eq!(file.models[0].rising.len(), 100);
}

#[test]
fn table_keywords_normalize_but_subparameter_names_do_not() {
    let variant = TABLES
        .replace("[Pulldown]", "[PULLDOWN]")
        .replace("[POWER Clamp]", "[Power_Clamp]")
        .replace("[GND Clamp]", "[gnd clamp]")
        .replace("[Ramp]", "[rAmP]")
        .replace("[Rising Waveform]", "[rising_waveform]")
        .replace("[Falling Waveform]", "[FALLING_WAVEFORM]")
        .replace('\n', "\r\n");
    assert_eq!(
        parse(variant.as_bytes()).unwrap(),
        parse(TABLES.as_bytes()).unwrap()
    );
    for (from, to, line, keyword, reason) in [
        (
            "R_fixture = 50\nV_fixture = 0\n",
            "r_fixture = 50\nV_fixture = 0\n",
            56,
            "Rising Waveform",
            "unknown waveform parameter",
        ),
        (
            "dV/dt_r     2.4/1n",
            "dv/dt_r     2.4/1n",
            52,
            "Ramp",
            "unknown ramp parameter",
        ),
        (
            "R_load = 50\n",
            "r_load = 50\n",
            54,
            "Ramp",
            "unknown ramp parameter",
        ),
    ] {
        assert_error(TABLES.replace(from, to).as_bytes(), line, keyword, reason);
    }
}

#[test]
fn a_ramp_only_model_drives_an_edge_only_when_the_ramp_is_allowed() {
    // linear.ibs states a [Ramp] and no waveform.
    let file = parse(LINEAR.as_bytes()).unwrap();
    let model = file.models[0].model(&file.submodels);
    assert!(model.rising.is_empty() && model.falling.is_empty());
    assert_eq!(
        model.ramp,
        Some(Ramp {
            dv_dt_r: Corners {
                typ: Some(2.0 / N),
                min: None,
                max: None,
            },
            dv_dt_f: Corners {
                typ: Some(2.0 / N),
                min: None,
                max: None,
            },
            r_load: Some(50.0),
        })
    );
    for edge in [Edge::Rising, Edge::Falling] {
        assert_eq!(
            derive(&model, Corner::Typ, edge),
            Err(Error::NoWaveform),
            "{edge:?}"
        );
        let k = derive_with_ramp(&model, Corner::Typ, edge).unwrap();
        assert_eq!(k.method, Method::Ramp, "{edge:?}");
        assert!(k.pullup().iter().chain(k.pulldown()).all(|c| c.is_finite()));
    }
    // The tables are read in the corner before the ramp is.
    assert_eq!(
        derive_with_ramp(&model, Corner::Min, Edge::Rising),
        Err(Error::Missing(Missing::Table(TableKind::Pullup)))
    );
}

const PACKAGE: &str = include_str!("fixtures/package.ibs");
const BANDED: &str = include_str!("fixtures/package-banded.ibs");

fn located(line: usize, value: &str) -> Located<&str> {
    Located { line, value }
}

fn row(line: usize, entries: &[f64]) -> MatrixRow {
    MatrixRow {
        line,
        entries: entries.to_vec(),
    }
}

#[test]
fn a_package_model_is_read_with_its_pins_and_matrices() {
    // package.ibs: a Banded_matrix of bandwidth 0, a Full_matrix and a
    // Sparse_matrix, each completed by symmetry.
    let file = parse(PACKAGE.as_bytes()).unwrap();
    assert!(file.diagnostics.is_empty(), "{:?}", file.diagnostics);
    let component = &file.components[0];
    assert_eq!(component.package_model, Some(located(12, "example_pkg")));
    assert_eq!(component.interconnect, None);
    assert_eq!(file.package_models.len(), 1);
    let model = &file.package_models[0];
    assert_eq!((model.line, model.name), (61, "example_pkg"));
    assert_eq!(model.manufacturer, Some("Example Lab"));
    assert_eq!(model.oem, Some("Acme Package Co."));
    assert_eq!(
        model.description,
        Some("4-pin synthetic package in three matrix formats")
    );
    assert_eq!(
        model.pins,
        [
            located(67, "A"),
            located(68, "B"),
            located(69, "C"),
            located(70, "D")
        ]
    );
    assert_eq!(model.pin("C"), Some(2));
    assert_eq!(model.pin("E"), None);
    assert!(model.sections.is_none());
    let data = model.data.as_ref().unwrap();
    let resistance = data.resistance.as_ref().unwrap();
    assert_eq!(
        (resistance.line, resistance.format),
        (
            73,
            MatrixFormat::Banded {
                bandwidth: 0,
                wrap: false
            }
        )
    );
    assert_eq!(
        resistance.rows,
        [
            row(75, &[0.010, 0.0, 0.0, 0.0]),
            row(77, &[0.0, 0.015, 0.0, 0.0]),
            row(79, &[0.0, 0.0, 0.015, 0.0]),
            row(81, &[0.0, 0.0, 0.0, 0.010])
        ]
    );
    assert!(!resistance.coupled());
    assert_eq!(
        (data.inductance.line, data.inductance.format),
        (84, MatrixFormat::Full)
    );
    assert_eq!(
        data.inductance.rows,
        [
            row(85, &[1.0 * N, 0.2 * N, 0.1 * N, 0.05 * N]),
            row(87, &[0.2 * N, 1.1 * N, 0.2 * N, 0.1 * N]),
            row(89, &[0.1 * N, 0.2 * N, 1.2 * N, 0.2 * N]),
            row(91, &[0.05 * N, 0.1 * N, 0.2 * N, 1.3 * N]),
        ]
    );
    assert!(data.inductance.coupled());
    assert_eq!(data.inductance.entry(3, 0), Some(0.05 * N));
    assert_eq!(data.inductance.entry(0, 3), Some(0.05 * N));
    assert_eq!(data.inductance.entry(4, 0), None);
    assert_eq!(data.inductance.diagonal(1), Some(1.1 * N));
    assert_eq!(
        (data.capacitance.line, data.capacitance.format),
        (94, MatrixFormat::Sparse)
    );
    assert_eq!(
        data.capacitance.rows,
        [
            row(95, &[2.0 * P, -0.2 * P, 0.0, 0.0]),
            row(98, &[-0.2 * P, 2.1 * P, -0.2 * P, 0.0]),
            row(101, &[0.0, -0.2 * P, 2.2 * P, -0.2 * P]),
            row(104, &[0.0, 0.0, -0.2 * P, 2.3 * P]),
        ]
    );
    assert!(data.coupled);
    assert_eq!(data.diagonal(2), Some([0.015, 1.2 * N, 2.2 * P]));
    assert_eq!(data.diagonal(4), None);
}

#[test]
fn a_banded_matrix_ends_at_the_last_pin_or_circles_back() {
    // package-banded.ibs: a resistance matrix that ends at the last pin and
    // two that circle back from it to the first, so that row D also gives
    // the coupling of D to A.
    let file = parse(BANDED.as_bytes()).unwrap();
    assert!(file.diagnostics.is_empty(), "{:?}", file.diagnostics);
    let data = file.package_models[0].data.as_ref().unwrap();
    assert_eq!(
        data.resistance.as_ref().unwrap().format,
        MatrixFormat::Banded {
            bandwidth: 1,
            wrap: false
        }
    );
    assert_eq!(
        data.resistance.as_ref().unwrap().rows,
        [
            row(75, &[0.010, 0.001, 0.0, 0.0]),
            row(77, &[0.001, 0.015, 0.001, 0.0]),
            row(79, &[0.0, 0.001, 0.015, 0.001]),
            row(81, &[0.0, 0.0, 0.001, 0.010]),
        ]
    );
    assert_eq!(
        data.inductance.format,
        MatrixFormat::Banded {
            bandwidth: 1,
            wrap: true
        }
    );
    assert_eq!(
        data.inductance.rows,
        [
            row(86, &[1.0 * N, 0.2 * N, 0.0, 0.2 * N]),
            row(88, &[0.2 * N, 1.1 * N, 0.2 * N, 0.0]),
            row(90, &[0.0, 0.2 * N, 1.2 * N, 0.2 * N]),
            row(92, &[0.2 * N, 0.0, 0.2 * N, 1.3 * N]),
        ]
    );
    assert_eq!(data.inductance.entry(0, 3), Some(0.2 * N));
    assert_eq!(data.inductance.entry(3, 0), Some(0.2 * N));
    assert_eq!(data.capacitance.format, data.inductance.format);
    assert_eq!(data.capacitance.entry(3, 0), Some(-0.2 * P));
}

/// A file whose one package model lists `pins` names and holds `data` under
/// `[Model Data]`.
fn definition(pins: usize, numbers: &str, data: &str) -> String {
    format!(
        "[IBIS Ver] 7.2\n[Define Package Model] M\n[Manufacturer] Lab\n[OEM] OEM\n\
         [Description] test\n[Number Of Pins] {pins}\n[Pin Numbers]\n{numbers}\
         [Model Data]\n{data}[End Model Data]\n[End Package Model]\n[End]\n"
    )
}

/// A diagonal `Full_matrix` of three pins, the upper half only.
const FULL_C: &str =
    "[Capacitance Matrix] Full_matrix\n[Row] A\n1p 0p 0p\n[Row] B\n1p 0p\n[Row] C\n1p\n";
const NUMBERS: &str = "A\nB\nC\n";

#[test]
fn banded_rows_may_end_at_the_last_pin_or_circle_back_but_not_both() {
    // Three pins and bandwidth 1: rows A and B are the same either way; row
    // C has one entry, or two with the coupling of C to A.
    for (row_c, wrap, entries) in [
        ("1n\n", false, [0.0, 0.2 * N, 1.0 * N]),
        ("1n 0.3n\n", true, [0.3 * N, 0.2 * N, 1.0 * N]),
    ] {
        let data = format!(
            "[Inductance Matrix] Banded_matrix\n[Bandwidth] 1\n[Row] A\n1n 0.2n\n[Row] B\n1n 0.2n\n[Row] C\n{row_c}{FULL_C}"
        );
        let text = definition(3, NUMBERS, &data);
        let file = parse(text.as_bytes()).unwrap();
        let data = file.package_models[0].data.as_ref().unwrap();
        assert_eq!(
            data.inductance.format,
            MatrixFormat::Banded { bandwidth: 1, wrap }
        );
        assert_eq!(data.inductance.rows[2].entries, entries);
    }
    // Bandwidth 0 is a diagonal matrix, the same either way.
    let data = format!(
        "[Inductance Matrix] Banded_matrix\n[Bandwidth] 0\n[Row] A\n1n\n[Row] B\n1n\n[Row] C\n1n\n{FULL_C}"
    );
    let text = definition(3, NUMBERS, &data);
    let file = parse(text.as_bytes()).unwrap();
    let data = file.package_models[0].data.as_ref().unwrap();
    assert_eq!(
        data.inductance.format,
        MatrixFormat::Banded {
            bandwidth: 0,
            wrap: false
        }
    );
    assert!(!data.coupled);

    // Four pins and bandwidth 1: row D is the first that can circle back,
    // to A; the rows before it are the same in both forms.
    let numbers = "A\nB\nC\nD\n";
    let full_c = "[Capacitance Matrix] Full_matrix\n[Row] A\n1p 0p 0p 0p\n[Row] B\n1p 0p 0p\n[Row] C\n1p 0p\n[Row] D\n1p\n";
    let banded = |bandwidth: usize, rows: &str| {
        format!("[Inductance Matrix] Banded_matrix\n[Bandwidth] {bandwidth}\n{rows}{full_c}")
    };
    let rows = "[Row] A\n1n 0.2n\n[Row] B\n1n 0.2n\n[Row] C\n1n 0.2n\n[Row] D\n1n 0.2n\n";
    let text = definition(4, numbers, &banded(1, rows));
    let file = parse(text.as_bytes()).unwrap();
    assert_eq!(
        file.package_models[0]
            .data
            .as_ref()
            .unwrap()
            .inductance
            .format,
        MatrixFormat::Banded {
            bandwidth: 1,
            wrap: true
        }
    );
    let rows = "[Row] A\n1n 0.2n\n[Row] B\n1n 0.2n\n[Row] C\n1n 0.2n\n[Row] D\n1n\n";
    let text = definition(4, numbers, &banded(1, rows));
    let file = parse(text.as_bytes()).unwrap();
    assert_eq!(
        file.package_models[0]
            .data
            .as_ref()
            .unwrap()
            .inductance
            .format,
        MatrixFormat::Banded {
            bandwidth: 1,
            wrap: false
        }
    );

    // Five pins and bandwidth 2: rows D and E may circle back or end at the
    // last pin, but both the same way; and no row is longer than its band.
    let numbers = "A\nB\nC\nD\nE\n";
    let full_c = full_c
        .replace("1p 0p 0p 0p", "1p 0p 0p 0p 0p")
        .replace("[Row] B\n1p 0p 0p", "[Row] B\n1p 0p 0p 0p")
        .replace("[Row] C\n1p 0p\n", "[Row] C\n1p 0p 0p\n")
        .replace("[Row] D\n1p\n", "[Row] D\n1p 0p\n[Row] E\n1p\n");
    let banded =
        |rows: &str| format!("[Inductance Matrix] Banded_matrix\n[Bandwidth] 2\n{rows}{full_c}");
    let full = "[Row] A\n1n 0.2n 0.1n\n[Row] B\n1n 0.2n 0.1n\n[Row] C\n1n 0.2n 0.1n\n[Row] D\n1n 0.2n 0.1n\n[Row] E\n1n 0.2n 0.1n\n";
    let text = definition(5, numbers, &banded(full));
    let file = parse(text.as_bytes()).unwrap();
    let data = file.package_models[0].data.as_ref().unwrap();
    assert_eq!(
        data.inductance.format,
        MatrixFormat::Banded {
            bandwidth: 2,
            wrap: true
        }
    );
    assert_eq!(data.inductance.entry(4, 0), Some(0.2 * N));
    assert_eq!(data.inductance.entry(4, 1), Some(0.1 * N));
    assert_eq!(data.inductance.entry(0, 4), Some(0.2 * N));
    assert_eq!(data.inductance.entry(1, 4), Some(0.1 * N));
    assert_eq!(data.inductance.entry(3, 0), Some(0.1 * N));
    for (rows, line, reason) in [
        (
            "[Row] A\n1n 0.2n 0.1n\n[Row] B\n1n 0.2n 0.1n\n[Row] C\n1n 0.2n 0.1n\n[Row] D\n1n 0.2n 0.1n\n[Row] E\n1n\n",
            24,
            "rows disagree on circling back",
        ),
        (
            "[Row] A\n1n 0.2n 0.1n\n[Row] B\n1n 0.2n 0.1n\n[Row] C\n1n 0.2n 0.1n\n[Row] D\n1n 0.2n\n[Row] E\n1n 0.2n 0.1n\n",
            24,
            "rows disagree on circling back",
        ),
        (
            "[Row] A\n1n 0.2n 0.1n 0.05n\n[Row] B\n1n 0.2n 0.1n\n[Row] C\n1n 0.2n 0.1n\n[Row] D\n1n 0.2n 0.1n\n[Row] E\n1n 0.2n 0.1n\n",
            16,
            "expected 3 entries, found 4",
        ),
        (
            "[Row] A\n1n 0.2n 0.1n\n[Row] B\n1n 0.2n 0.1n\n[Row] C\n1n 0.2n 0.1n\n[Row] D\n1n 0.2n 0.1n\n[Row] E\n1n 0.2n\n",
            24,
            "expected 3 entries, found 2",
        ),
    ] {
        assert_error(definition(5, numbers, &banded(rows)).as_bytes(), line, "Row", reason);
    }
    // Bandwidth 2 among 3 pins: rows A and B fill their band, and row C
    // could circle back only further than (N - 1) / 2 allows.
    let rows = "[Row] A\n1n 0.2n 0.1n\n[Row] B\n1n 0.2n 0.1n\n[Row] C\n1n 0.2n 0.1n\n";
    assert_error(
        definition(
            3,
            NUMBERS,
            &format!("[Inductance Matrix] Banded_matrix\n[Bandwidth] 2\n{rows}{FULL_C}"),
        )
        .as_bytes(),
        18,
        "Row",
        "a bandwidth of 2 cannot circle back among 3 pins",
    );
}

#[test]
fn package_model_errors_name_their_lines() {
    // Edits of package.ibs: the line, the keyword and the message of an
    // error each edit causes.
    for (from, to, line, keyword, reason) in [
        ("[OEM] Acme Package Co.\n", "", 61, "Define Package Model", "expected [OEM]"),
        (
            "[Description] 4-pin synthetic package in three matrix formats\n",
            "",
            61,
            "Define Package Model",
            "expected [Description]",
        ),
        (
            "[Manufacturer] Example Lab\n[OEM]",
            "[OEM]",
            61,
            "Define Package Model",
            "expected [Manufacturer]",
        ),
        (
            "[Manufacturer] Example Lab\n[OEM]",
            "[Manufacturer] Example Lab\n[Manufacturer] Other\n[OEM]",
            63,
            "Manufacturer",
            "duplicate [Manufacturer]",
        ),
        (
            "[Description] 4-pin synthetic package in three matrix formats\n",
            "[Description] x\nextra\n",
            65,
            "Description",
            "unexpected data row",
        ),
        ("[Number Of Pins] 4", "[Number Of Pins] 0", 65, "Number Of Pins", "expected a positive integer"),
        ("[Number Of Pins] 4", "[Number Of Pins]", 65, "Number Of Pins", "expected a positive integer"),
        ("[Number Of Pins] 4\n", "[Number Of Pins] 4\nextra\n", 66, "Number Of Pins", "unexpected data row"),
        ("[Number Of Pins] 4\n", "[Number Of Pins] 4\n[Number Of Pins] 4\n", 66, "Number Of Pins", "duplicate [Number Of Pins]"),
        ("[Number Of Pins] 4\n", "[Number Of Pins] 3\n", 66, "Pin Numbers", "expected 3 pin names, found 4"),
        (
            "[Number Of Pins] 4\n[Pin Numbers]\nA\nB\nC\nD\n",
            "[Pin Numbers]\nA\nB\nC\nD\n[Number Of Pins] 4\n",
            70,
            "Number Of Pins",
            "expected [Number Of Pins] before [Pin Numbers]",
        ),
        ("[Pin Numbers]\n", "[Pin Numbers] x\n", 66, "Pin Numbers", "unexpected keyword argument"),
        ("[Pin Numbers]\nA\nB\nC\n", "[Pin Numbers]\nA\nB\nA\n", 69, "Pin Numbers", "pin name repeated"),
        ("[Pin Numbers]\nA\nB\n", "[Pin Numbers]\nA B\nB\n", 67, "Pin Numbers", "expected a pin name alone"),
        ("[Pin Numbers]\nA\nB\n", "[Pin Numbers]\nABCDEF\nB\n", 67, "Pin Numbers", "pin name exceeds 5 characters"),
        (
            "[Pin Numbers]\nA\nB\nC\nD\n[Model Data]\n",
            "[Model Data]\n",
            66,
            "Model Data",
            "expected a preceding [Pin Numbers]",
        ),
        (
            "[Pin Numbers]\nA\nB\nC\nD\n[Model Data]\n",
            "[Pin Numbers]\nA\nB\nC\nD\n[Number Of Sections] 2\n[Model Data]\n",
            72,
            "Model Data",
            "[Model Data] and [Number Of Sections] are mutually exclusive",
        ),
        (
            "[Pin Numbers]\nA\nB\nC\nD\n[Model Data]\n",
            "[Pin Numbers]\nA\nB\nC\nD\n[Number Of Sections] 0\n[Model Data]\n",
            71,
            "Number Of Sections",
            "expected a positive integer",
        ),
        ("[Model Data]\n", "[Model Data] x\n", 71, "Model Data", "unexpected keyword argument"),
        (
            "[End Model Data]\n",
            "[End Model Data]\n[Model Data]\n[End Model Data]\n",
            107,
            "Model Data",
            "duplicate [Model Data]",
        ),
        (
            "[End Model Data]\n",
            "[End Model Data]\n[End Model Data]\n",
            107,
            "End Model Data",
            "duplicate [End Model Data]",
        ),
        (
            "[End Model Data]\n",
            "[End Model Data]\n[Resistance Matrix] Full_matrix\n",
            107,
            "Resistance Matrix",
            "expected [Resistance Matrix] before [End Model Data]",
        ),
        (
            "[End Model Data]\n",
            "[End Model Data]\n[Row] A\n1n\n",
            107,
            "Row",
            "expected a matrix keyword before [Row]",
        ),
        (
            "[Resistance Matrix] Banded_matrix",
            "[Resistance Matrix] Diagonal_matrix",
            73,
            "Resistance Matrix",
            "expected Full_matrix, Banded_matrix or Sparse_matrix",
        ),
        ("[Resistance Matrix] Banded_matrix", "[Resistance Matrix]", 73, "Resistance Matrix", "expected Full_matrix, Banded_matrix or Sparse_matrix"),
        ("[Resistance Matrix] Banded_matrix", "[Resistance Matrix] Full_matrix Banded_matrix", 73, "Resistance Matrix", "expected Full_matrix, Banded_matrix or Sparse_matrix"),
        (
            "[Resistance Matrix] Banded_matrix\n[Bandwidth] 0\n[Row] A\n",
            "[Resistance Matrix] Banded_matrix\n5m\n[Bandwidth] 0\n[Row] A\n",
            74,
            "Resistance Matrix",
            "unexpected data row",
        ),
        ("[Bandwidth] 0\n", "", 73, "Resistance Matrix", "expected [Bandwidth] for Banded_matrix"),
        ("[Bandwidth] 0", "[Bandwidth] -1", 74, "Bandwidth", "expected a non-negative integer"),
        ("[Bandwidth] 0", "[Bandwidth] 1.5", 74, "Bandwidth", "expected a non-negative integer"),
        ("[Bandwidth] 0", "[Bandwidth] 4", 74, "Bandwidth", "bandwidth must be less than the 4 pins"),
        ("[Bandwidth] 0\n", "[Bandwidth] 0\nextra\n", 75, "Bandwidth", "unexpected data row"),
        ("[Bandwidth] 0\n", "[Bandwidth] 0\n[Bandwidth] 0\n", 75, "Bandwidth", "duplicate [Bandwidth]"),
        (
            "[Bandwidth] 0\n[Row] A\n10m\n",
            "[Row] A\n10m\n[Bandwidth] 0\n",
            76,
            "Bandwidth",
            "[Bandwidth] after [Row]",
        ),
        (
            "[Inductance Matrix] Full_matrix\n",
            "[Inductance Matrix] Full_matrix\n[Bandwidth] 1\n",
            85,
            "Bandwidth",
            "[Bandwidth] needs Banded_matrix",
        ),
        ("[Row] A\n10m\n", "[Row] Q\n10m\n", 75, "Row", "\"Q\" is not in [Pin Numbers]"),
        ("[Row] A\n10m\n", "[Row]\n10m\n", 75, "Row", "\"\" is not in [Pin Numbers]"),
        ("[Row] A\n10m\n", "[Row] A B\n10m\n", 75, "Row", "\"A B\" is not in [Pin Numbers]"),
        (
            "[Row] A\n10m\n[Row] B\n15m\n",
            "[Row] B\n10m\n[Row] A\n15m\n",
            75,
            "Row",
            "expected [Row] for A",
        ),
        (
            "[Row] A\n10m\n",
            "[Row] A\n10m\n[Row] A\n10m\n",
            77,
            "Row",
            "expected [Row] for B",
        ),
        (
            "[Row] D\n10m\n",
            "",
            82,
            "Inductance Matrix",
            "expected 4 [Row]s in the [Resistance Matrix] on line 73, found 3",
        ),
        ("[Row] A\n10m\n", "[Row] A\n10m 1m\n", 75, "Row", "expected 1 entries, found 2"),
        (
            "[Row] A\n1.0n 0.2n 0.1n 0.05n\n",
            "[Row] A\n1.0n 0.2n\n",
            85,
            "Row",
            "expected 4 entries, found 2",
        ),
        ("1.0n 0.2n 0.1n 0.05n", "1.0n 0.2n x 0.05n", 86, "Row", "expected a finite number"),
        ("A 2.0p\nB -0.2p\n", "A 2.0p B -0.2p\n", 96, "Row", "expected a pin name and a value"),
        ("[Row] B\nB 2.1p\nC -0.2p\n", "[Row] B\nA -0.2p\nB 2.1p\n", 99, "Row", "entry below the diagonal"),
        ("[Row] A\nA 2.0p\nB -0.2p\n", "[Row] A\nB -0.2p\n", 95, "Row", "expected the diagonal entry"),
        ("[Row] A\nA 2.0p\nB -0.2p\n", "[Row] A\nA 2.0p\nA 2.0p\n", 97, "Row", "entry repeated in this row"),
        ("B -0.2p\n", "Q -0.2p\n", 97, "Row", "pin is not in [Pin Numbers]"),
        (
            "[Capacitance Matrix] Sparse_matrix",
            "[Inductance Matrix] Full_matrix",
            94,
            "Inductance Matrix",
            "duplicate [Inductance Matrix]",
        ),
        (
            "[Inductance Matrix] Full_matrix\n[Row] A\n1.0n 0.2n 0.1n 0.05n\n[Row] B\n1.1n 0.2n 0.1n\n[Row] C\n1.2n 0.2n\n[Row] D\n1.3n\n",
            "",
            61,
            "Define Package Model",
            "expected [Inductance Matrix]",
        ),
        ("[End Model Data]\n", "", 61, "Define Package Model", "expected [End Model Data]"),
        ("[End Model Data]\n", "[End Model Data]\nextra\n", 107, "End Model Data", "unexpected data row"),
        ("[End Package Model]\n", "", 107, "End", "expected [End Package Model] before this keyword"),
        ("[End Package Model]\n", "[End Package Model] x\n", 107, "End Package Model", "unexpected keyword argument"),
        ("[End Package Model]\n", "[End Package Model]\nextra\n", 108, "End Package Model", "unexpected data row"),
        ("[Define Package Model] example_pkg\n", "[Define Package Model] example_pkg\nextra\n", 62, "Define Package Model", "unexpected data row"),
        (
            "[End]\n",
            "[Define Package Model] example_pkg\n[Number Of Sections] 1\n[End Package Model]\n[End]\n",
            108,
            "Define Package Model",
            "duplicate [Define Package Model] name",
        ),
    ] {
        assert_error(PACKAGE.replace(from, to).as_bytes(), line, keyword, reason);
    }
    // Names of 41 characters; 40 is the limit (§7).
    for (header, name, line, keyword) in [
        ("[OEM]", "Acme Package Co.", 63, "OEM"),
        ("[Package Model]", "example_pkg", 12, "Package Model"),
        (
            "[Define Package Model]",
            "example_pkg",
            61,
            "Define Package Model",
        ),
    ] {
        let from = format!("{header} {name}");
        let long = format!("{header} {}", "P".repeat(41));
        assert_error(
            PACKAGE.replace(&from, &long).as_bytes(),
            line,
            keyword,
            "name exceeds 40 characters",
        );
        let limit = format!("{header} {}", "P".repeat(40));
        let text = PACKAGE.replace(&from, &limit);
        let file = parse(text.as_bytes()).unwrap();
        assert!(
            file.diagnostics
                .iter()
                .all(|d| d.severity == Severity::Warning),
            "{header}: {:?}",
            file.diagnostics
        );
    }
    // The component's keyword follows the rules of its own. Its edits
    // reach past the keyword line, which also ends [Define Package Model].
    for (from, to, line, keyword, reason) in [
        (
            "[Package Model] example_pkg\n[Pin]",
            "[Package Model] example_pkg\nextra\n[Pin]",
            13,
            "Package Model",
            "unexpected data row",
        ),
        (
            "[Package Model] example_pkg\n[Pin]",
            "[Package Model]\n[Pin]",
            12,
            "Package Model",
            "missing keyword argument",
        ),
        (
            "[Package Model] example_pkg\n[Pin]",
            "[Package Model] example_pkg\n[Package Model] other\n[Pin]",
            13,
            "Package Model",
            "duplicate [Package Model]",
        ),
    ] {
        assert_error(PACKAGE.replace(from, to).as_bytes(), line, keyword, reason);
    }
    assert_error(
        b"[IBIS Ver] 7.2\n[Package Model] x\n[End]\n",
        2,
        "Package Model",
        "preceding [Component]",
    );
    // Neither [Model Data] nor [Number Of Sections].
    let text = PACKAGE.replace(
        "[Model Data]\n| A diagonal resistance matrix: a Banded_matrix of bandwidth 0.\n[Resistance Matrix] Banded_matrix\n[Bandwidth] 0\n[Row] A\n10m\n[Row] B\n15m\n[Row] C\n15m\n[Row] D\n10m\n| A Full inductance matrix: each row gives the diagonal and the upper half.\n[Inductance Matrix] Full_matrix\n[Row] A\n1.0n 0.2n 0.1n 0.05n\n[Row] B\n1.1n 0.2n 0.1n\n[Row] C\n1.2n 0.2n\n[Row] D\n1.3n\n| A Sparse capacitance matrix of Maxwell capacitances: one entry per line.\n[Capacitance Matrix] Sparse_matrix\n[Row] A\nA 2.0p\nB -0.2p\n[Row] B\nB 2.1p\nC -0.2p\n[Row] C\nC 2.2p\nD -0.2p\n[Row] D\nD 2.3p\n[End Model Data]\n",
        "",
    );
    assert_ne!(text, PACKAGE);
    assert_error(
        text.as_bytes(),
        61,
        "Define Package Model",
        "expected [Model Data] or [Number Of Sections]",
    );
    // The file without [End]: the block is cut short at its end.
    let text = PACKAGE.replace("[End Package Model]\n[End]\n", "");
    let err = parse(text.as_bytes()).unwrap_err();
    let errors: Vec<_> = err
        .partial
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| (d.line, d.keyword, d.message.as_str()))
        .collect();
    assert_eq!(
        errors,
        [
            (61, "Define Package Model", "expected [End Package Model]"),
            (106, "End", "missing [End]")
        ]
    );
    assert_eq!(err.partial.package_models.len(), 1);
    assert!(err.partial.package_models[0].data.is_some());
}

#[test]
fn the_keywords_of_a_block_need_an_open_block() {
    for keyword in [
        "[Number Of Sections] 1",
        "[Number Of Pins] 1",
        "[Pin Numbers]",
        "[Model Data]",
        "[End Model Data]",
        "[Resistance Matrix] Full_matrix",
        "[Inductance Matrix] Full_matrix",
        "[Capacitance Matrix] Full_matrix",
        "[Bandwidth] 1",
        "[Row] 1",
        "[End Package Model]",
    ] {
        assert_error(
            format!("[IBIS Ver] 7.2\n{keyword}\n[End]\n").as_bytes(),
            2,
            &keyword[1..keyword.find(']').unwrap()],
            "expected a preceding [Define Package Model]",
        );
    }
    // [OEM] and [Description] belong to other blocks the reader retains.
    for keyword in ["[OEM] x", "[Description] x"] {
        let text = format!("[IBIS Ver] 7.2\n{keyword}\n[End]\n");
        let file = parse(text.as_bytes()).unwrap();
        assert_eq!(file.package_models.len(), 0);
        assert_eq!(
            file.unknown[0].keyword,
            &keyword[1..keyword.find(']').unwrap()]
        );
    }
}

#[test]
fn a_block_cut_by_a_keyword_keeps_its_models_and_the_next_ones() {
    // A second definition left open ends at the [Component] after it; the
    // component is read as usual and the first model is complete.
    let block = "[Define Package Model] second\n[Manufacturer] Late\n[OEM] OEM\n\
                 [Description] x\n[Number Of Pins] 1\n[Number Of Sections] 1\n[Pin Numbers]\n\
                 A\n[End Package Model]\n[Define Package Model] third\n[Manufacturer] Late\n";
    let text = PACKAGE.replace(
        "[End Package Model]\n",
        &format!("[End Package Model]\n{block}"),
    );
    let err = parse(text.as_bytes()).unwrap_err();
    let file = &err.partial;
    assert_eq!(
        file.package_models
            .iter()
            .map(|m| m.name)
            .collect::<Vec<_>>(),
        ["example_pkg", "second", "third"]
    );
    assert_eq!(file.package_models[2].line, 117);
    let errors: Vec<_> = file
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| (d.line, d.keyword, d.message.as_str()))
        .collect();
    assert_eq!(errors[0], (117, "Define Package Model", "expected [OEM]"));
    assert_eq!(
        errors[1],
        (117, "Define Package Model", "expected [Description]")
    );
    assert_eq!(
        errors[2],
        (117, "Define Package Model", "expected [Number Of Pins]")
    );
    assert_eq!(
        errors[3],
        (117, "Define Package Model", "expected [Pin Numbers]")
    );
    assert_eq!(
        errors[4],
        (
            117,
            "Define Package Model",
            "expected [Model Data] or [Number Of Sections]"
        )
    );
    assert_eq!(
        errors[5],
        (
            119,
            "End",
            "expected [End Package Model] before this keyword"
        )
    );
}

#[test]
fn submodel_table_endpoints_and_structures_are_checked() {
    let fixture = include_str!("fixtures/submodel.ibs");
    let pulse = "[GND Pulse Table]\n0 0 NA 0\n1n 1 NA 1\n2n 0 NA 0\n";
    let file = |table: &str| {
        format!("[IBIS Ver] 7.2\n[Submodel] S\nSubmodel_type Dynamic_clamp\n{table}[End]\n")
    };
    // A whole min or max column may be NA; an endpoint of a stated one, or
    // of the typ column, may not.
    let spec = "[Submodel Spec]\nV_trigger_f 1 NA NA\n";
    assert!(parse(file(&format!("{spec}{pulse}")).as_bytes()).is_ok());
    let text = file(&pulse.replace("1n 1 NA 1\n2n 0 NA 0", "1n 1 1 1\n2n 0 NA 0"));
    assert_error(
        text.as_bytes(),
        5,
        "GND Pulse Table",
        "min value of an endpoint",
    );
    let text = file("[GND Clamp]\n-3.3 NA 0 0\n0 0 0 0\n");
    assert_error(text.as_bytes(), 5, "GND Clamp", "typ value of an endpoint");
    // A fall back has one output table, not both.
    let text = fixture.replace(
        "Submodel_type Fall_back\n",
        "Submodel_type Fall_back\n[Pullup]\n0 0 NA NA\n1 -1m NA NA\n",
    );
    let parsed = parse(text.as_bytes()).unwrap();
    assert!(parsed
        .violations
        .iter()
        .any(|v| v.kind == ViolationKind::NotPermitted && v.owner == Some("Fall_back_1")));
}

#[test]
fn duplicate_structural_submodel_keywords_report_the_second_line() {
    for kind in ["Bus_hold", "Fall_back"] {
        for keyword in ["Pullup", "Pulldown", "Ramp"] {
            let text = format!(
                "[IBIS Ver] 7.2\n[Submodel] S\nSubmodel_type {kind}\n\
                [{keyword}]\n| first table\n[{keyword}]\n| second table\n[End]\n"
            );
            assert_error(text.as_bytes(), 6, keyword, "duplicate");
        }
    }
}

#[test]
fn a_matrix_after_end_model_data_is_rejected_and_not_kept() {
    // [End Model Data] moved up to just before the capacitance matrix.
    let text = PACKAGE.replace("[End Model Data]\n", "").replace(
        "[Capacitance Matrix]",
        "[End Model Data]\n[Capacitance Matrix]",
    );
    let line = 1 + text
        .lines()
        .position(|l| l.starts_with("[Capacitance Matrix]"))
        .unwrap();
    assert_error(
        text.as_bytes(),
        line,
        "Capacitance Matrix",
        "before [End Model Data]",
    );
    // The capacitance matrix is required, so none of the model's are kept.
    let err = parse(text.as_bytes()).unwrap_err();
    assert!(err.partial.package_models[0].data.is_none());
}
