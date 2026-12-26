//! Synthetic IBIS 7.2 files exercising §§3.2–4, 5 and 6.1.

use ibis_si::model::Corners;
use ibis_si::parse::{parse, IbisFile, Severity};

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
    let file = parse(include_bytes!("fixtures/vendor-extension.ibs")).unwrap();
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
        .map(|d| {
            assert_eq!(d.severity, Severity::Warning);
            (d.line, d.keyword)
        })
        .collect();
    assert_eq!(
        warnings,
        [
            (14, "Vendor_Field"),
            (22, "Pullup"),
            (24, "Ramp"),
            (26, "Rising Waveform")
        ]
    );
    assert_eq!(file.unknown.len(), warnings.len());
    assert_eq!(file.unknown[1].rows[0].text, "0 0 NA NA");
    let text = include_str!("fixtures/vendor-extension.ibs");
    let variant = text
        .replace("[Comment_Char] !_char", "[cOmMent_ChAr] !_char")
        .replace("[End]", "[eNd]");
    assert_eq!(
        parse(variant.as_bytes()).unwrap(),
        parse(text.as_bytes()).unwrap()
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
