//! Differential comparison of the reader and checker with the IBIS Open Forum's
//! ibischk, run as an external black-box program. `IBISCHK` names the program;
//! `docs/ibischk.md` lists the intended disagreements.

use ibis_si::parse::{parse, Severity};
use std::{
    collections::{BTreeMap, BTreeSet},
    ffi::OsStr,
    fs,
    io::{self, Write},
    path::{Path, PathBuf},
    process::{Command, Stdio},
};

const LINEAR: &str = include_str!("fixtures/linear.ibs");
const PACKAGE: &str = include_str!("fixtures/package.ibs");
const SUBMODEL: &str = include_str!("fixtures/submodel.ibs");
const DISAGREEMENTS: &str = include_str!("../../docs/ibischk.md");

/// The `[Model Data]` of `package.ibs`: the part a variant of its matrices
/// replaces wholesale.
const PKG_DATA: &str = "[Pin Numbers]\nA\nB\nC\nD\n[Model Data]\n\
    | A diagonal resistance matrix: a Banded_matrix of bandwidth 0.\n[Resistance Matrix] Banded_matrix\n\
    [Bandwidth] 0\n[Row] A\n10m\n[Row] B\n15m\n[Row] C\n15m\n[Row] D\n10m\n\
    | A Full inductance matrix: each row gives the diagonal and the upper half.\n\
    [Inductance Matrix] Full_matrix\n[Row] A\n1.0n 0.2n 0.1n 0.05n\n[Row] B\n1.1n 0.2n 0.1n\n\
    [Row] C\n1.2n 0.2n\n[Row] D\n1.3n\n\
    | A Sparse capacitance matrix of Maxwell capacitances: one entry per line.\n\
    [Capacitance Matrix] Sparse_matrix\n[Row] A\nA 2.0p\nB -0.2p\n[Row] B\nB 2.1p\nC -0.2p\n\
    [Row] C\nC 2.2p\nD -0.2p\n[Row] D\nD 2.3p\n[End Model Data]\n";

/// Single edits of `package.ibs`, which ibischk passes unedited: its
/// `[Define Package Model]` in the three matrix formats of §7.
const PACKAGE_VARIANTS: &[(&str, &[(&str, &str)])] = &[
    ("pkg-oem-missing", &[("[OEM] Acme Package Co.\n", "")]),
    ("pkg-pins-zero", &[("[Number Of Pins] 4", "[Number Of Pins] 0")]),
    ("pkg-pins-rows", &[("[Number Of Pins] 4\n", "[Number Of Pins] 4\nextra\n")]),
    ("pkg-pin-count", &[("[Number Of Pins] 4", "[Number Of Pins] 3")]),
    (
        "pkg-pin-repeated",
        &[("[Pin Numbers]\nA\nB\nC\n", "[Pin Numbers]\nA\nB\nA\n")],
    ),
    ("pkg-end-missing", &[("[End Package Model]\n", "")]),
    ("pkg-end-argument", &[("[End Package Model]\n", "[End Package Model] stuff\n")]),
    (
        "pkg-inductance-missing",
        &[(
            "[Inductance Matrix] Full_matrix\n[Row] A\n1.0n 0.2n 0.1n 0.05n\n[Row] B\n1.1n 0.2n 0.1n\n\
              [Row] C\n1.2n 0.2n\n[Row] D\n1.3n\n",
            "",
        )],
    ),
    (
        "pkg-format-unknown",
        &[("[Inductance Matrix] Full_matrix", "[Inductance Matrix] Diagonal_matrix")],
    ),
    ("pkg-format-missing", &[("[Inductance Matrix] Full_matrix", "[Inductance Matrix]")]),
    (
        "pkg-format-case",
        &[("[Resistance Matrix] Banded_matrix", "[Resistance Matrix] banded_matrix")],
    ),
    ("pkg-bandwidth-missing", &[("[Bandwidth] 0\n", "")]),
    ("pkg-bandwidth-negative", &[("[Bandwidth] 0", "[Bandwidth] -1")]),
    (
        "pkg-bandwidth-on-full",
        &[(
            "[Inductance Matrix] Full_matrix\n",
            "[Inductance Matrix] Full_matrix\n[Bandwidth] 1\n",
        )],
    ),
    (
        "pkg-data-before-row",
        &[("[Resistance Matrix] Banded_matrix\n", "[Resistance Matrix] Banded_matrix\n5m\n")],
    ),
    ("pkg-row-unknown-pin", &[("[Row] A\n10m\n", "[Row] Q\n10m\n")]),
    (
        "pkg-row-out-of-order",
        &[("[Row] A\n10m\n[Row] B\n15m\n", "[Row] B\n10m\n[Row] A\n15m\n")],
    ),
    ("pkg-row-missing", &[("[Row] D\n10m\n", "")]),
    ("pkg-row-repeated", &[("[Row] A\n10m\n", "[Row] A\n10m\n[Row] A\n10m\n")]),
    ("pkg-banded-row-count", &[("[Row] A\n10m\n", "[Row] A\n10m 1m\n")]),
    ("pkg-diagonal-negative", &[("[Row] A\n10m\n", "[Row] A\n-10m\n")]),
    (
        "pkg-full-row-count",
        &[("[Row] A\n1.0n 0.2n 0.1n 0.05n\n", "[Row] A\n1.0n 0.2n\n")],
    ),
    ("pkg-sparse-two-per-line", &[("A 2.0p\nB -0.2p\n", "A 2.0p B -0.2p\n")]),
    ("pkg-sparse-unknown-pin", &[("B -0.2p\n", "Q -0.2p\n")]),
    (
        "pkg-sparse-diagonal-missing",
        &[("[Row] A\nA 2.0p\nB -0.2p\n", "[Row] A\nB -0.2p\n")],
    ),
    (
        "pkg-sparse-below-diagonal",
        &[("[Row] B\nB 2.1p\nC -0.2p\n", "[Row] B\nA -0.2p\nB 2.1p\n")],
    ),
    (
        "pkg-matrix-duplicate",
        &[(
            "[Row] C\n1.2n 0.2n\n[Row] D\n1.3n\n",
            "[Row] C\n1.2n 0.2n\n[Row] D\n1.3n\n[Inductance Matrix] Full_matrix\n[Row] A\n1n\n",
        )],
    ),
    (
        "pkg-model-data-twice",
        &[("[End Model Data]\n", "[End Model Data]\n[Model Data]\n[End Model Data]\n")],
    ),
    ("pkg-end-model-data-missing", &[("[End Model Data]\n", "")]),
    (
        "pkg-row-outside",
        &[("[End Package Model]\n", "[End Package Model]\n[Row] A\n1n\n")],
    ),
    (
        "pkg-keyword-unknown",
        &[("[Model Data]\n", "[Vendor Thing] x\n[Model Data]\n")],
    ),
    ("pkg-model-undefined", &[("[Package Model] example_pkg", "[Package Model] other_pkg")]),
    (
        "pkg-sections",
        &[(
            PKG_DATA,
            "[Number Of Sections] 2\n[Pin Numbers]\nA Len=0 L=1n/\nB Len=0 L=1n/\nC Len=0 L=1n/\n\
             D Len=0 L=1n/\n",
        )],
    ),
];

/// Edits of `submodel.ibs` that ibischk fails, each breaking a rule of §6.1
/// or §6.2 on `[Add Submodel]`, `[Submodel]`, `[Submodel Spec]` or a pulse
/// table.
const SUBMODEL_VARIANTS: &[(&str, &[(&str, &str)])] = &[
    // §6.1: the mode cannot conflict with the top-level model type, and
    // is not defined for a Series model.
    (
        "mode-conflict",
        &[
            ("Model_type I/O\n", "Model_type Output\n"),
            ("Dyn_clamp             All", "Dyn_clamp             Non-Driving"),
        ],
    ),
    (
        "driving-input",
        &[
            ("Model_type I/O\n", "Model_type Input\n"),
            ("Dyn_clamp             All", "Dyn_clamp             Driving"),
        ],
    ),
    ("series", &[("Model_type I/O\n", "Model_type Series\n")]),
    ("mode-unknown", &[("Dyn_clamp             All", "Dyn_clamp             Sometimes")]),
    (
        "add-three-items",
        &[(
            "Dyn_clamp             All       | the dynamic clamp, in every state\n",
            "Dyn_clamp All extra\n",
        )],
    ),
    (
        "add-twice",
        &[
            ("[Submodel] Dyn_clamp\n", "[Add Submodel]\nDyn_clamp All\n[Submodel] Dyn_clamp\n"),
        ],
    ),
    // §6.2: each name needs a [Submodel], once, with a listed type.
    ("missing", &[("[Submodel] Dyn_clamp\n", "[Submodel] Dyn_clamp2\n")]),
    (
        "duplicate",
        &[("[End]\n", "[Submodel] Dyn_clamp\nSubmodel_type Dynamic_clamp\n[End]\n")],
    ),
    ("type-unknown", &[("Submodel_type Dynamic_clamp\n", "Submodel_type Dynamic\n")]),
    ("type-missing", &[("Submodel_type Dynamic_clamp\n", "")]),
    ("c-comp-in-submodel", &[("Submodel_type Dynamic_clamp\n", "Submodel_type Dynamic_clamp\nC_comp 1p NA NA\n")]),
    ("voltage-range-in-submodel", &[(
        "Submodel_type Dynamic_clamp\n",
        "Submodel_type Dynamic_clamp\n[Voltage Range] 3.3 NA NA\n",
    )]),
    // §6.2: the [Submodel Spec] and the pulse tables.
    ("spec-three-columns", &[(
        "V_trigger_f               1.4        1.2        1.6",
        "V_trigger_f               1.4        1.2",
    )]),
    ("spec-off-delay", &[(
        "V_trigger_r               3.6        2.9        4.3  | Rising edge trigger\n",
        "V_trigger_r               3.6        2.9        4.3  | Rising edge trigger\nOff_delay                 5n         4n         6n\n",
    )]),
    ("spec-equals", &[("V_trigger_f               1.4", "V_trigger_f = 1.4")]),
    ("pulse-without-trigger", &[("V_trigger_f               1.4        1.2        1.6  | Falling edge trigger\n", "")]),
    ("pulse-first-last", &[(
        "   11e-9             0            0             0\n[GND Clamp]",
        "   11e-9           0.5          0.5           0.5\n[GND Clamp]",
    )]),
    ("pulse-time-decreases", &[(
        "    2e-9           0.9          0.8           1.0\n   10e-9",
        "    2e-9           0.9          0.8           1.0\n    1e-9",
    )]),
    ("pulse-twice", &[(
        "[GND Clamp]                                          | Table to be offset\n",
        "[GND Pulse Table]\n0 0 0 0\n1n 0 0 0\n[GND Clamp]                                          | Table to be offset\n",
    )]),
    ("clamp-twice", &[(
        "[POWER Pulse Table]                                 | POWER Clamp offset table\n",
        "[GND Clamp]\n-3.3 -165m NA NA\n0 0 NA NA\n[POWER Pulse Table]                                 | POWER Clamp offset table\n",
    )]),
    ("spec-twice", &[(
        "[GND Pulse Table]",
        "[Submodel Spec]\nV_trigger_r 3.6 2.9 4.3\n[GND Pulse Table]",
    )]),
    ("spec-in-model", &[(
        "[Voltage Range] 3.3 NA NA\n",
        "[Voltage Range] 3.3 NA NA\n[Submodel Spec]\nV_trigger_f 1.4 1.2 1.6\n",
    )]),
    // §6.2: the endpoints of a submodel's clamp and pulse tables.
    ("pulse-endpoints-na", &[
        ("[GND Pulse Table]                                    | GND Clamp offset table\n|    Time          V(typ)       V(min)        V(max)\n       0             0            0             0\n",
         "[GND Pulse Table]                                    | GND Clamp offset table\n|    Time          V(typ)       V(min)        V(max)\n       0             0           NA             0\n"),
    ]),
    ("pulse-typ-all-na", &[(
        "       0             0            0             0\n    1e-9             0            0             0\n    2e-9           0.9          0.8           1.0\n   10e-9           0.9          0.8           1.0\n   11e-9             0            0             0\n[GND Clamp]",
        "       0            NA            0             0\n    1e-9            NA            0             0\n    2e-9            NA          0.8           1.0\n   10e-9            NA          0.8           1.0\n   11e-9            NA            0             0\n[GND Clamp]",
    )]),
    ("clamp-endpoint-na", &[(
        "     5.0      0.000e+00     0.000e+00     0.000e+00\n",
        "     5.0      0.000e+00            NA     0.000e+00\n",
    )]),
    // §6.2: the structure of a bus hold and a fall back.
    ("bus-hold-no-ramp", &[(
        "[Ramp]\n|                       typ             min             max\ndV/dt_r                 2.0/0.50n       2.0/0.75n       2.0/0.35n\ndV/dt_f                 2.0/0.50n       2.0/0.75n       2.0/0.35n\nR_load = 500\n",
        "",
    )]),
    ("bus-hold-no-trigger", &[(
        "V_trigger_r               3.1        2.6        4.6  | Rising edge trigger\n",
        "",
    )]),
    ("bus-hold-two-sided-off-delay", &[(
        "V_trigger_r               3.1        2.6        4.6  | Rising edge trigger\n",
        "V_trigger_r               3.1        2.6        4.6  | Rising edge trigger\nOff_delay                 5n         4n         6n\n",
    )]),
    ("fall-back-two-sided", &[(
        "Submodel_type Fall_back\n",
        "Submodel_type Fall_back\n[Pullup]\n-5V 100uA 80uA 120uA\n0V 0 0 0\n5V -100uA -80uA -120uA\n",
    )]),
    ("bus-hold-duplicate-pullup", &[(
        "10v     -120uA     -90uA     -150uA\n",
        "10v     -120uA     -90uA     -150uA\n[Pullup]\n-5V 100uA 80uA 120uA\n0V 0 0 0\n5V -100uA -80uA -120uA\n",
    )]),
    ("bus-hold-duplicate-ramp", &[(
        "R_load = 500\n|",
        "R_load = 500\n[Ramp]\ndV/dt_r 2/1n NA NA\ndV/dt_f 2/1n NA NA\nR_load = 500\n|",
    )]),
    ("fall-back-duplicate-pulldown", &[(
        "5V       100uA      80uA      120uA\n[Ramp]",
        "5V       100uA      80uA      120uA\n[Pulldown]\n-5V -100uA -80uA -120uA\n0V 0 0 0\n5V 100uA 80uA 120uA\n[Ramp]",
    )]),
    ("fall-back-duplicate-ramp", &[(
        "R_load = 500\n[End]",
        "R_load = 500\n[Ramp]\ndV/dt_r 2/1n NA NA\ndV/dt_f 2/1n NA NA\nR_load = 500\n[End]",
    )]),
];

/// Single edits of `linear.ibs`, which ibischk passes unedited.
const VARIANTS: &[(&str, &[(&str, &str)])] = &[
    (
        "crlf",
        &[("\n", "\r\n")],
    ),
    (
        "tabs",
        &[("R_pkg 1m NA NA", "R_pkg\t1m\tNA\tNA")],
    ),
    (
        "keyword-case",
        &[
            ("[Model] Linear", "[MODEL] Linear"),
            ("[Voltage Range]", "[voltage range]"),
        ],
    ),
    (
        "keyword-underscore",
        &[("[Voltage Range]", "[Voltage_Range]")],
    ),
    (
        "leading-comment",
        &[("[IBIS Ver] 7.2\n", "| leading comment\n[IBIS Ver] 7.2\n")],
    ),
    (
        "text-before-version",
        &[("[IBIS Ver] 7.2\n", "text\n[IBIS Ver] 7.2\n")],
    ),
    (
        "version-duplicate",
        &[("[IBIS Ver] 7.2\n", "[IBIS Ver] 7.2\n[IBIS Ver] 7.2\n")],
    ),
    (
        "version-rows",
        &[("[IBIS Ver] 7.2\n", "[IBIS Ver] 7.2\nextra\n")],
    ),
    (
        "version-7-3",
        &[("[IBIS Ver] 7.2\n", "[IBIS Ver] 7.3\n")],
    ),
    (
        "version-9-9",
        &[("[IBIS Ver] 7.2\n", "[IBIS Ver] 9.9\n")],
    ),
    (
        "version-8-0",
        &[("[IBIS Ver] 7.2\n", "[IBIS Ver] 8.0\n")],
    ),
    (
        "version-1-1",
        &[("[IBIS Ver] 7.2\n", "[IBIS Ver] 1.1\n")],
    ),
    (
        "file-name-empty",
        &[("[File Name] linear.ibs", "[File Name]")],
    ),
    (
        "file-name-rows",
        &[("[File Name] linear.ibs\n", "[File Name] linear.ibs\nextra\n")],
    ),
    (
        "file-name-missing",
        &[("[File Name] linear.ibs\n", "")],
    ),
    (
        "date-long",
        &[("[File Rev] 1.0\n", "[File Rev] 1.0\n[Date] DDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDD\n")],
    ),
    (
        "date-length-limit",
        &[("[File Rev] 1.0\n", "[File Rev] 1.0\n[Date] DDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDD\n")],
    ),
    (
        "end-argument",
        &[("[End]", "[End] data")],
    ),
    (
        "end-rows",
        &[("[End]\n", "[End]\nextra\n")],
    ),
    (
        "end-missing",
        &[("[End]\n", "")],
    ),
    (
        "final-newline-missing",
        &[("[End]\n", "[End]")],
    ),
    (
        "keyword-indented",
        &[("\n[Model] Linear", "\n  [Model] Linear")],
    ),
    (
        "keyword-space-after-bracket",
        &[("\n[Model] Linear", "\n[ Model] Linear")],
    ),
    (
        "keyword-double-underscore",
        &[("[Voltage Range]", "[Voltage__Range]")],
    ),
    (
        "keyword-bracket-missing",
        &[("\n[Model] Linear", "\n[Model Linear")],
    ),
    (
        "non-ascii",
        &[("Example Lab", "Example L\u{e9}b")],
    ),
    (
        "control-character",
        &[("[File Rev] 1.0\n", "[File Rev] 1.0\u{1}\n")],
    ),
    (
        "comment-line-over-1024",
        &[(
            "[File Rev] 1.0\n",
            "[File Rev] 1.0\n| xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx\
             xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx\
             xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx\
             xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx\
             xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx\
             xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx\
             xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx\
             xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx\
             xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx\
             xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx\n",
        )],
    ),
    (
        "comment-char-redeclared",
        &[
            ("[File Rev] 1.0\n", "[File Rev] 1.0\n[Comment Char] |_char | no change\n"),
        ],
    ),
    (
        "comment-char-new",
        &[
            ("[File Rev] 1.0\n", "[File Rev] 1.0\n[Comment Char] !_char\n"),
            ("| V    typ   min  max", "! V    typ   min  max"),
            ("| V    typ    min  max", "! V    typ    min  max"),
            ("| variable  typ    min  max", "! variable  typ    min  max"),
        ],
    ),
    (
        "comment-char-invalid",
        &[("[File Rev] 1.0\n", "[File Rev] 1.0\n[Comment Char] -_char\n")],
    ),
    (
        "comment-char-malformed",
        &[("[File Rev] 1.0\n", "[File Rev] 1.0\n[Comment Char] !_xhar\n")],
    ),
    (
        "comment-char-rows",
        &[("[File Rev] 1.0\n", "[File Rev] 1.0\n[Comment Char] !_char\nmore\n")],
    ),
    (
        "comment-char-then-old-comment",
        &[
            ("[File Rev] 1.0\n", "[File Rev] 1.0\n[Comment Char] !_char | comment\n"),
            ("| V    typ   min  max", "! V    typ   min  max"),
            ("| V    typ    min  max", "! V    typ    min  max"),
            ("| variable  typ    min  max", "! variable  typ    min  max"),
        ],
    ),
    (
        "comment-char-then-new-comment",
        &[
            ("[File Rev] 1.0\n", "[File Rev] 1.0\n[Comment Char] !_char ! comment\n"),
            ("| V    typ   min  max", "! V    typ   min  max"),
            ("| V    typ    min  max", "! V    typ    min  max"),
            ("| variable  typ    min  max", "! variable  typ    min  max"),
        ],
    ),
    (
        "component-name-missing",
        &[("[Component] Driver", "[Component]")],
    ),
    (
        "component-rows",
        &[("[Component] Driver\n", "[Component] Driver\nextra\n")],
    ),
    (
        "si-location-duplicate",
        &[
            ("[Component] Driver\n", "[Component] Driver\nSi_location Die\nSi_location Pin\n"),
        ],
    ),
    (
        "si-location-two-words",
        &[("[Component] Driver\n", "[Component] Driver\nSi_location Die Pin\n")],
    ),
    (
        "component-parameter-unknown",
        &[("[Component] Driver\n", "[Component] Driver\nMode on\n")],
    ),
    (
        "component-name-long",
        &[("[Component] Driver", "[Component] CCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCC")],
    ),
    (
        "component-name-length-limit",
        &[("[Component] Driver", "[Component] CCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCC")],
    ),
    (
        "si-location-invalid",
        &[("[Component] Driver\n", "[Component] Driver\nSi_location Board\n")],
    ),
    (
        "si-location-case",
        &[("[Component] Driver\n", "[Component] Driver\nSi_location die\n")],
    ),
    (
        "si-location-equals",
        &[("[Component] Driver\n", "[Component] Driver\nSi_location=Die\n")],
    ),
    (
        "si-location-equals-spaces",
        &[
            ("[Component] Driver\n", "[Component] Driver\nSi_location = Die\n"),
        ],
    ),
    (
        "timing-location-invalid",
        &[
            ("[Component] Driver\n", "[Component] Driver\nTiming_location Board\n"),
        ],
    ),
    (
        "manufacturer-name-missing",
        &[("[Manufacturer] Example Lab", "[Manufacturer]")],
    ),
    (
        "manufacturer-rows",
        &[("[Manufacturer] Example Lab\n", "[Manufacturer] Example Lab\nextra\n")],
    ),
    (
        "manufacturer-missing",
        &[("[Manufacturer] Example Lab\n", "")],
    ),
    (
        "manufacturer-name-long",
        &[("[Manufacturer] Example Lab", "[Manufacturer] MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMM")],
    ),
    (
        "manufacturer-name-length-limit",
        &[("[Manufacturer] Example Lab", "[Manufacturer] MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMM")],
    ),
    (
        "package-typ-na",
        &[("R_pkg 1m NA NA", "R_pkg NA 1m 2m")],
    ),
    (
        "package-two-columns",
        &[("R_pkg 1m NA NA", "R_pkg 1m 2m")],
    ),
    (
        "package-four-columns",
        &[("R_pkg 1m NA NA", "R_pkg 1m 2m 3m 4m")],
    ),
    (
        "package-number-bad",
        &[("C_pkg 1p NA NA", "C_pkg 1p NA bogus")],
    ),
    (
        "package-duplicate",
        &[
            ("C_pkg 1p NA NA\n", "C_pkg 1p NA NA\n[Package]\nR_pkg 2m NA NA\n"),
        ],
    ),
    (
        "package-parameter-duplicate",
        &[("C_pkg 1p NA NA\n", "C_pkg 1p NA NA\nC_pkg 2p NA NA\n")],
    ),
    (
        "package-parameter-unknown",
        &[("C_pkg 1p NA NA\n", "C_pkg 1p NA NA\nT_pkg 1n NA NA\n")],
    ),
    (
        "package-argument",
        &[("[Package]\n", "[Package] stuff\n")],
    ),
    (
        "package-empty",
        &[("R_pkg 1m NA NA\nL_pkg 1n NA NA\nC_pkg 1p NA NA\n", "")],
    ),
    (
        "package-parameter-missing",
        &[("R_pkg 1m NA NA\n", "")],
    ),
    (
        "package-case-and-units",
        &[
            ("R_pkg 1m NA NA", "r_PKG 1mOhm NA NA"),
            ("C_pkg 1p NA NA", "C_pkg 1E-12 NA NA"),
        ],
    ),
    (
        "r-pkg-equals",
        &[("R_pkg 1m NA NA", "R_pkg = 1m NA NA")],
    ),
    (
        "pin-four-columns",
        &[("A OUT Linear", "A OUT Linear X")],
    ),
    (
        "pin-two-columns",
        &[("A OUT Linear", "A OUT")],
    ),
    (
        "pin-name-long",
        &[("A OUT Linear", "ABCDEF OUT Linear")],
    ),
    (
        "pin-name-length-limit",
        &[("A OUT Linear", "ABCDE OUT Linear")],
    ),
    (
        "pin-names-case-sensitive",
        &[("A OUT Linear\n", "A OUT Linear\na RETURN Linear\n")],
    ),
    (
        "signal-name-long",
        &[("A OUT Linear", "A SSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSS Linear")],
    ),
    (
        "signal-name-length-limit",
        &[("A OUT Linear", "A SSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSS Linear")],
    ),
    (
        "pin-model-name-long",
        &[("A OUT Linear", "A OUT MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMM")],
    ),
    (
        "pin-duplicate",
        &[("A OUT Linear\n", "A OUT Linear\nA RETURN Linear\n")],
    ),
    (
        "pin-header-four-columns",
        &[
            ("[Pin] signal_name model_name", "[Pin] signal_name model_name R_pin"),
        ],
    ),
    (
        "pin-header-duplicate",
        &[
            ("[Pin] signal_name model_name", "[Pin] signal_name model_name R_pin R_pin L_pin"),
        ],
    ),
    (
        "pin-header-unknown",
        &[("[Pin] signal_name model_name", "[Pin] signal_name model_name X_pin")],
    ),
    (
        "pin-header-case",
        &[
            ("[Pin] signal_name model_name", "[Pin] Signal_Name Model_Name"),
        ],
    ),
    (
        "pin-overrides",
        &[
            ("[Pin] signal_name model_name", "[Pin] signal_name model_name R_pin L_pin C_pin"),
            ("A OUT Linear", "A OUT Linear 2m 2n 2p"),
        ],
    ),
    (
        "pin-overrides-reordered",
        &[
            ("[Pin] signal_name model_name", "[Pin] signal_name model_name C_pin L_pin R_pin"),
            ("A OUT Linear", "A OUT Linear 2p 2n 2m"),
        ],
    ),
    (
        "pin-overrides-na",
        &[
            ("[Pin] signal_name model_name", "[Pin] signal_name model_name R_pin L_pin C_pin"),
            ("A OUT Linear", "A OUT Linear NA NA NA"),
        ],
    ),
    (
        "pin-number-bad",
        &[
            ("[Pin] signal_name model_name", "[Pin] signal_name model_name R_pin L_pin C_pin"),
            ("A OUT Linear", "A OUT Linear 1e- 2n 2p"),
        ],
    ),
    (
        "pin-model-unknown",
        &[("A OUT Linear", "A OUT Nope")],
    ),
    (
        "pin-table-missing",
        &[("[Pin] signal_name model_name\nA OUT Linear\n", "")],
    ),
    (
        "pin-table-empty",
        &[("A OUT Linear\n", "")],
    ),
    (
        "selector",
        &[
            ("A OUT Linear", "A OUT Pick"),
            (
                "[Model] Linear",
                "[Model Selector] Pick\nLinear Fast buffer\n[Model] Linear",
            ),
        ],
    ),
    (
        "selector-one-field",
        &[
            ("A OUT Linear", "A OUT Pick"),
            ("[Model] Linear", "[Model Selector] Pick\nLinear\n[Model] Linear"),
        ],
    ),
    (
        "selector-description-spaces",
        &[
            ("A OUT Linear", "A OUT Pick"),
            (
                "[Model] Linear",
                "[Model Selector] Pick\nLinear Fast buffer with slew control\n[Model] Linear",
            ),
        ],
    ),
    (
        "selector-name-missing",
        &[
            ("A OUT Linear", "A OUT Pick"),
            ("[Model] Linear", "[Model Selector]\nLinear Fast buffer\n[Model] Linear"),
        ],
    ),
    (
        "selector-empty",
        &[
            ("A OUT Linear", "A OUT Pick"),
            ("[Model] Linear", "[Model Selector] Pick\n[Model] Linear"),
        ],
    ),
    (
        "selector-model-unknown",
        &[
            ("A OUT Linear", "A OUT Pick"),
            ("[Model] Linear", "[Model Selector] Pick\nNope Fast buffer\n[Model] Linear"),
        ],
    ),
    (
        "selector-name-long",
        &[(
            "[Model] Linear",
            "[Model Selector] PPPPPPPPPPPPPPPPPPPPPPPPPPPPPPPPPPPPPPPPP\nLinear Fast buffer\n[Model] Linear",
        )],
    ),
    (
        "selector-name-length-limit",
        &[(
            "[Model] Linear",
            "[Model Selector] PPPPPPPPPPPPPPPPPPPPPPPPPPPPPPPPPPPPPPPP\nLinear Fast buffer\n[Model] Linear",
        )],
    ),
    (
        "selector-model-long",
        &[
            ("A OUT Linear", "A OUT Pick"),
            (
                "[Model] Linear",
                "[Model Selector] Pick\nMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMM Fast buffer\n[Model] MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMM",
            ),
        ],
    ),
    (
        "selector-model-length-limit",
        &[
            ("A OUT Linear", "A OUT Pick"),
            (
                "[Model] Linear",
                "[Model Selector] Pick\nMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMM Fast buffer\n[Model] MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMM",
            ),
        ],
    ),
    (
        "model-name-missing",
        &[("[Model] Linear", "[Model]")],
    ),
    (
        "model-name-long",
        &[("[Model] Linear", "[Model] MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMM")],
    ),
    (
        "model-name-length-limit",
        &[
            ("[Model] Linear", "[Model] MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMM"),
            ("A OUT Linear", "A OUT MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMM"),
        ],
    ),
    (
        "model-type-duplicate",
        &[("Model_type I/O\n", "Model_type I/O\nModel_type Output\n")],
    ),
    (
        "model-type-two-words",
        &[("Model_type I/O", "Model_type 3 state")],
    ),
    (
        "model-type-missing",
        &[("Model_type I/O\n", "")],
    ),
    (
        "model-type-rows",
        &[("Model_type I/O\n", "Model_type I/O\nextra\n")],
    ),
    (
        "model-type-invalid",
        &[("Model_type I/O", "Model_type Foo")],
    ),
    (
        "model-type-case",
        &[("Model_type I/O", "Model_type i/o")],
    ),
    (
        "model-type-equals",
        &[("Model_type I/O", "Model_type = I/O")],
    ),
    (
        "model-type-name-case",
        &[("Model_type I/O", "model_type I/O")],
    ),
    (
        "polarity-invalid",
        &[("Model_type I/O\n", "Model_type I/O\nPolarity Foo\n")],
    ),
    (
        "enable-invalid",
        &[("Model_type I/O\n", "Model_type I/O\nEnable Foo\n")],
    ),
    (
        "model-parameter-unknown",
        &[("C_comp 1p NA NA\n", "C_comp 1p NA NA\nFoo = 1\n")],
    ),
    (
        "c-comp-typ-na",
        &[("C_comp 1p NA NA", "C_comp NA NA NA")],
    ),
    (
        "c-comp-value-missing",
        &[("C_comp 1p NA NA", "C_comp")],
    ),
    (
        "c-comp-four-columns",
        &[("C_comp 1p NA NA", "C_comp 1p 2p 3p 4p")],
    ),
    (
        "c-comp-duplicate",
        &[("C_comp 1p NA NA\n", "C_comp 1p NA NA\nC_comp 2p NA NA\n")],
    ),
    (
        "c-comp-missing",
        &[("C_comp 1p NA NA\n", "")],
    ),
    (
        "c-comp-equals",
        &[("C_comp 1p NA NA", "C_comp  =  1p NA NA")],
    ),
    (
        "c-comp-name-case",
        &[("C_comp 1p NA NA", "C_COMP 1p NA NA")],
    ),
    (
        "vinl-text",
        &[("Vinl = 0.8", "Vinl = abc")],
    ),
    (
        "vinl-two-values",
        &[("Vinl = 0.8", "Vinl 0.8 1.0")],
    ),
    (
        "vinl-value-missing",
        &[("Vinl = 0.8", "Vinl =")],
    ),
    (
        "vinh-without-equals",
        &[("Vinh = 2.0", "Vinh 2.0")],
    ),
    (
        "vinh-name-case",
        &[("Vinh = 2.0", "VINH = 2.0")],
    ),
    (
        "rref-without-equals",
        &[("Rref = 1MOhm", "Rref 1MOhm")],
    ),
    (
        "vinl-overflow",
        &[("Vinl = 0.8", "Vinl = 1e309")],
    ),
    (
        "voltage-range-typ-na",
        &[("[Voltage Range] 3.3 NA NA", "[Voltage Range] NA 3.0 3.6")],
    ),
    (
        "voltage-range-two-columns",
        &[("[Voltage Range] 3.3 NA NA", "[Voltage Range] 3.3 NA")],
    ),
    (
        "voltage-range-number-bad",
        &[("[Voltage Range] 3.3 NA NA", "[Voltage Range] 3.3 3.0 x")],
    ),
    (
        "voltage-range-duplicate",
        &[
            ("[Voltage Range] 3.3 NA NA\n", "[Voltage Range] 3.3 NA NA\n[Voltage Range] 3.3 NA NA\n"),
        ],
    ),
    (
        "voltage-range-rows",
        &[("[Voltage Range] 3.3 NA NA\n", "[Voltage Range] 3.3 NA NA\nextra\n")],
    ),
    (
        "voltage-range-missing",
        &[("[Voltage Range] 3.3 NA NA\n", "")],
    ),
    (
        "voltage-range-outside-model",
        &[
            ("[Voltage Range] 3.3 NA NA\n", ""),
            ("[Component] Driver", "[Voltage Range] 3.3 NA NA\n[Component] Driver"),
        ],
    ),
    (
        "temperature-and-references",
        &[(
            "[Voltage Range] 3.3 NA NA\n",
            "[Voltage Range] 3.3 NA NA\n[Temperature Range] 0 40 85\n[Pullup Reference] 3.3 NA NA\n\
             [Pulldown Reference] 0 NA NA\n[POWER Clamp Reference] 3.3 NA NA\n[GND Clamp Reference] 0 NA NA\n",
        )],
    ),
    (
        "ramp-missing",
        &[
            ("[Ramp]\n| variable  typ    min  max\ndV/dt_r     2.0/1n  NA   NA\ndV/dt_f     2.0/1n  NA   NA\nR_load = 50\n", ""),
        ],
    ),
    (
        "ramp-empty",
        &[(
            "dV/dt_r     2.0/1n  NA   NA\ndV/dt_f     2.0/1n  NA   NA\nR_load = 50\n",
            "",
        )],
    ),
    (
        "pullup-one-row",
        &[
            ("-3.6  90m   NA   NA\n-1.8  45m   NA   NA\n0     0     NA   NA\n1     -25m  NA   NA\n2     -50m  NA   NA\n3.6   -90m  NA   NA\n7.2   -180m NA   NA\n", "0     0     NA   NA\n"),
        ],
    ),
    (
        "keyword-unknown",
        &[("[File Rev] 1.0\n", "[File Rev] 1.0\n[Vendor_Info] stuff\nmore stuff\n")],
    ),
    (
        "pullup-argument",
        &[("[Pullup]\n", "[Pullup] stuff\n")],
    ),
    (
        "pullup-outside-model",
        &[(
            "[Pin] signal_name model_name\n",
            "[Pullup]\n0 0 NA NA\n1 1 NA NA\n[Pin] signal_name model_name\n",
        )],
    ),
    (
        "pullup-duplicate",
        &[(
            "[Pulldown]\n",
            "[Pullup]\n0 0 NA NA\n1 1 NA NA\n[Pulldown]\n",
        )],
    ),
    (
        "pullup-three-columns",
        &[(
            "0     0     NA   NA\n1     -25m  NA   NA\n",
            "0     0     NA\n1     -25m  NA   NA\n",
        )],
    ),
    (
        "pullup-five-columns",
        &[(
            "0     0     NA   NA\n1     -25m  NA   NA\n",
            "0     0     NA   NA   1\n1     -25m  NA   NA\n",
        )],
    ),
    (
        "pullup-na-voltage",
        &[(
            "0     0     NA   NA\n1     -25m  NA   NA\n",
            "NA    0     NA   NA\n1     -25m  NA   NA\n",
        )],
    ),
    (
        "pullup-row-bad-number",
        &[(
            "0     0     NA   NA\n1     -25m  NA   NA\n",
            "0     x     NA   NA\n1     -25m  NA   NA\n",
        )],
    ),
    (
        "pullup-interior-typ-na",
        &[("1     -25m  NA   NA", "1     NA    NA   NA")],
    ),
    (
        "pullup-endpoint-na",
        &[("7.2   -180m NA   NA", "7.2   NA    NA   NA")],
    ),
    (
        "pullup-descending",
        &[(
            "-3.6  90m   NA   NA\n-1.8  45m   NA   NA\n0     0     NA   NA\n1     -25m  NA   NA\n\
             2     -50m  NA   NA\n3.6   -90m  NA   NA\n7.2   -180m NA   NA\n",
            "7.2   -180m NA   NA\n3.6   -90m  NA   NA\n2     -50m  NA   NA\n1     -25m  NA   NA\n\
             0     0     NA   NA\n-1.8  45m   NA   NA\n-3.6  90m   NA   NA\n",
        )],
    ),
    (
        "pullup-voltage-unordered",
        &[(
            "1     -25m  NA   NA\n2     -50m  NA   NA\n",
            "2     -50m  NA   NA\n1     -25m  NA   NA\n",
        )],
    ),
    (
        "pullup-voltage-repeated",
        &[("2     -50m  NA   NA\n", "1     -25m  NA   NA\n")],
    ),
    (
        "table-keyword-case",
        &[
            ("[Pullup]", "[pULLUP]"),
            ("[Pulldown]", "[PULLDOWN]"),
            ("[POWER Clamp]", "[Power_Clamp]"),
            ("[GND Clamp]", "[gnd clamp]"),
            ("[Ramp]", "[rAmP]"),
        ],
    ),
    (
        "table-rows-tabs-and-units",
        &[
            (
                "0     0     NA   NA\n1     -25m  NA   NA\n",
                "0V\t0A\tNA\tNA\n1V\t-25mA\tNA\tNA\n",
            ),
            ("dV/dt_r     2.0/1n  NA   NA", "dV/dt_r     2.0V/1ns  NA   NA"),
        ],
    ),
    (
        "file-rev-missing",
        &[("[File Rev] 1.0\n", "")],
    ),
    (
        "package-missing",
        &[("[Package]\nR_pkg 1m NA NA\nL_pkg 1n NA NA\nC_pkg 1p NA NA\n", "")],
    ),
    (
        "pin-model-case",
        &[("A OUT Linear", "A OUT linear")],
    ),
    (
        "pin-model-reserved",
        &[("A OUT Linear\n", "A OUT Linear\nB VDD power\nC NC NC\nD GND Gnd\nE CC CIRCUITCALL\n")],
    ),
    (
        "c-comp-one-split",
        &[("C_comp 1p NA NA", "C_comp_pullup 1p NA NA")],
    ),
    (
        "ramp-missing-input",
        &[
            ("Model_type I/O", "Model_type Input"),
            ("[Ramp]\n| variable  typ    min  max\ndV/dt_r     2.0/1n  NA   NA\ndV/dt_f     2.0/1n  NA   NA\nR_load = 50\n", ""),
        ],
    ),
    (
        "ramp-argument",
        &[("[Ramp]\n", "[Ramp] stuff\n")],
    ),
    (
        "ramp-outside-model",
        &[(
            "[Pin] signal_name model_name\n",
            "[Ramp]\ndV/dt_r 1/1n NA NA\ndV/dt_f 1/1n NA NA\n[Pin] signal_name model_name\n",
        )],
    ),
    (
        "ramp-duplicate",
        &[(
            "[Ramp]\n",
            "[Ramp]\ndV/dt_r 1/1n NA NA\ndV/dt_f 1/1n NA NA\n[Ramp]\n",
        )],
    ),
    (
        "ramp-missing-dvdt-f",
        &[("dV/dt_f     2.0/1n  NA   NA\n", "")],
    ),
    (
        "ramp-typ-na",
        &[("dV/dt_r     2.0/1n  NA   NA", "dV/dt_r     NA       NA   NA")],
    ),
    (
        "ramp-two-columns",
        &[("dV/dt_r     2.0/1n  NA   NA", "dV/dt_r     2.0/1n  NA")],
    ),
    (
        "ramp-four-columns",
        &[(
            "dV/dt_r     2.0/1n  NA   NA",
            "dV/dt_r     2.0/1n  1.0/1n  3.0/1n 4.0/1n",
        )],
    ),
    (
        "ramp-single-number",
        &[("dV/dt_r     2.0/1n  NA   NA", "dV/dt_r     2.0E9    NA   NA")],
    ),
    (
        "ramp-rate-equals",
        &[("dV/dt_r     2.0/1n  NA   NA", "dV/dt_r = 2.0/1n  NA   NA")],
    ),
    (
        "ramp-rate-zero-time",
        &[("dV/dt_r     2.0/1n  NA   NA", "dV/dt_r     2.0/0n  NA   NA")],
    ),
    (
        "ramp-rate-negative",
        &[("dV/dt_r     2.0/1n  NA   NA", "dV/dt_r     -2.0/1n  NA   NA")],
    ),
    (
        "ramp-rate-min-max",
        &[(
            "dV/dt_r     2.0/1n  NA   NA",
            "dV/dt_r     2.0/1n  1.0/1n  3.0/1n",
        )],
    ),
    (
        "ramp-load-without-equals",
        &[("R_load = 50", "R_load 50")],
    ),
    (
        "ramp-load-na",
        &[("R_load = 50", "R_load = NA")],
    ),
    (
        "ramp-load-duplicate",
        &[("R_load = 50\n", "R_load = 50\nR_load = 50\n")],
    ),
    (
        "ramp-unknown-parameter",
        &[("R_load = 50\n", "R_load = 50\nT_load = 1\n")],
    ),
];

/// The `[Pin]` rows of the `[Diff Pin]` variants, in place of the one of
/// `linear.ibs`.
const DIFF_PINS: &str = "A OUT Linear\nZ OUTN Linear\nC CLK Linear\n";
const DIFF_FOUR: &str = "[Diff Pin] inv_pin vdiff tdelay_typ\n";
const DIFF_SIX: &str = "[Diff Pin] inv_pin vdiff tdelay_typ tdelay_min tdelay_max\n";

/// Name, header line and rows of each `[Diff Pin]` variant.
const DIFF_VARIANTS: &[(&str, &str, &str)] = &[
    ("diff-four-na", DIFF_FOUR, "A Z NA NA\n"),
    ("diff-six-signed", DIFF_SIX, "A Z -150mV -1ns 0ns -2ns\n"),
    ("diff-six-header-four-row", DIFF_SIX, "A Z 150mV 1ns\n"),
    ("diff-four-header-six-row", DIFF_FOUR, "A Z 0V 1ns NA NA\n"),
    (
        "diff-header-min-only",
        "[Diff Pin] inv_pin vdiff tdelay_typ tdelay_min\n",
        "A Z 0V 1ns\n",
    ),
    (
        "diff-header-name",
        "[Diff Pin] inv vdiff tdelay_typ\n",
        "A Z 0V 1ns\n",
    ),
    (
        "diff-header-case",
        "[Diff Pin] Inv_Pin Vdiff Tdelay_typ\n",
        "A Z 0V 1ns\n",
    ),
    ("diff-empty", DIFF_FOUR, ""),
    ("diff-row-three", DIFF_FOUR, "A Z 0V\n"),
    ("diff-row-five", DIFF_SIX, "A Z 0V 1ns NA\n"),
    ("diff-number-bad", DIFF_FOUR, "A Z abc 1ns\n"),
    ("diff-number-nine", DIFF_FOUR, "A Z 0.150000V 1ns\n"),
    ("diff-number-ten", DIFF_FOUR, "A Z 0.1500000V 1ns\n"),
    ("diff-missing-mate", DIFF_FOUR, "A Q 0V 1ns\n"),
    ("diff-unknown-pin", DIFF_FOUR, "Q Z 0V 1ns\n"),
    ("diff-pin-case", DIFF_FOUR, "a Z 0V 1ns\n"),
    ("diff-self", DIFF_FOUR, "A A 0V 1ns\n"),
    ("diff-reuse-pin", DIFF_FOUR, "A Z 0V 1ns\nA C 0V 1ns\n"),
    ("diff-reuse-inv-pin", DIFF_FOUR, "A Z 0V 1ns\nC Z 0V 1ns\n"),
    ("diff-reversed", DIFF_FOUR, "A Z 0V 1ns\nZ A 0V 1ns\n"),
    ("diff-repeated", DIFF_FOUR, "A Z 0V 1ns\nA Z 0V 1ns\n"),
    (
        "diff-twice",
        DIFF_FOUR,
        "A Z 0V 1ns\n[Diff Pin] inv_pin vdiff tdelay_typ\nA Z 0V 1ns\n",
    ),
];

/// What a tool says about one file.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Outcome {
    accepted: bool,
    /// The line of the first error, when the tool reports one.
    line: Option<usize>,
}

impl Outcome {
    /// The wording of the disagreement table. `reference` selects ibischk's verbs.
    fn describe(self, reference: bool) -> String {
        let verb = match (reference, self.accepted) {
            (true, true) => "passes",
            (true, false) => "fails",
            (false, true) => "accepts",
            (false, false) => "rejects",
        };
        match self.line {
            Some(line) if !self.accepted => format!("{verb} at line {line}"),
            _ => verb.to_owned(),
        }
    }

    fn agrees_with(self, reference: Outcome) -> bool {
        self.accepted == reference.accepted
            && (self.accepted || reference.line.is_none() || reference.line == self.line)
    }
}

struct Case {
    name: String,
    path: PathBuf,
    bytes: Vec<u8>,
}

/// Each variant's name and text, as `base` with `edits` applied.
fn edited(base: &str, name: &str, edits: &[(&str, &str)]) -> (String, String) {
    let mut text = base.to_owned();
    for (from, to) in edits {
        assert!(
            text.contains(from),
            "{name}: {from:?} is not in the base file"
        );
        text = text.replace(from, to);
    }
    (name.to_owned(), text)
}

/// The `linear.ibs` variants: the tables, then the `[Diff Pin]` cases.
fn linear_variants() -> Vec<(String, String)> {
    let mut variants: Vec<_> = VARIANTS
        .iter()
        .map(|(name, edits)| edited(LINEAR, name, edits))
        .collect();
    for (name, header, rows) in DIFF_VARIANTS {
        let pins = format!("{DIFF_PINS}{header}{rows}");
        variants.push(edited(LINEAR, name, &[("A OUT Linear\n", &pins)]));
    }
    for model in ["POWER", "GND", "NC", "CIRCUITCALL"] {
        let pins = format!("A OUT Linear\nZ X {model}\n{DIFF_FOUR}A Z 0V 1ns\n");
        let name = format!("diff-reserved-{}", model.to_ascii_lowercase());
        variants.push(edited(LINEAR, &name, &[("A OUT Linear\n", &pins)]));
    }
    let before = format!("{DIFF_FOUR}A Z 0V 1ns\n[Pin]");
    variants.push(edited(
        LINEAR,
        "diff-before-pin",
        &[("A OUT Linear\n", DIFF_PINS), ("[Pin]", &before)],
    ));
    variants
}

/// The `package.ibs` variants: its `[Define Package Model]` edited.
fn package_variants() -> Vec<(String, String)> {
    PACKAGE_VARIANTS
        .iter()
        .map(|(name, edits)| edited(PACKAGE, name, edits))
        .collect()
}

/// The fixtures, then one file per variant under its base's name, so that
/// `[File Name]` stays true: `linear:<variant>` and `package:<variant>`.
fn cases() -> Vec<Case> {
    let mut cases = Vec::new();
    let mut paths: Vec<_> =
        fs::read_dir(Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures"))
            .unwrap()
            .map(|entry| entry.unwrap().path())
            .filter(|path| path.extension() == Some(OsStr::new("ibs")))
            .collect();
    paths.sort();
    // The README's simulate example.
    paths.push(Path::new(env!("CARGO_MANIFEST_DIR")).join("examples/link.ibs"));
    for path in paths {
        cases.push(Case {
            name: path.file_name().unwrap().to_str().unwrap().to_owned(),
            bytes: fs::read(&path).unwrap(),
            path,
        });
    }
    let root = Path::new(env!("CARGO_TARGET_TMPDIR")).join("ibischk");
    for (stem, variants) in [
        ("linear", linear_variants()),
        ("package", package_variants()),
    ] {
        for (name, text) in variants {
            assert_ne!(text, LINEAR, "{name}: no edit applied");
            assert_ne!(text, PACKAGE, "{name}: no edit applied");
            fs::create_dir_all(root.join(&name)).unwrap();
            let path = root.join(&name).join(format!("{stem}.ibs"));
            fs::write(&path, &text).unwrap();
            cases.push(Case {
                name: format!("{stem}:{name}"),
                path,
                bytes: text.into_bytes(),
            });
        }
    }
    // The 94 rows after the last [Pullup] row make 101.
    let extra: String = (8..102).map(|v| format!("{v} 0 NA NA\n")).collect();
    let text = LINEAR.replace(
        "7.2   -180m NA   NA\n",
        &format!("7.2   -180m NA   NA\n{extra}"),
    );
    fs::create_dir_all(root.join("pullup-101-rows")).unwrap();
    let path = root.join("pullup-101-rows").join("linear.ibs");
    fs::write(&path, &text).unwrap();
    cases.push(Case {
        name: "linear:pullup-101-rows".to_owned(),
        path,
        bytes: text.into_bytes(),
    });
    for (name, edits) in SUBMODEL_VARIANTS {
        let mut text = SUBMODEL.to_owned();
        for (from, to) in edits.iter() {
            assert!(
                text.contains(from),
                "{name}: {from:?} is not in submodel.ibs"
            );
            text = text.replace(from, to);
        }
        assert_ne!(text, SUBMODEL, "{name}: no edit applied");
        fs::create_dir_all(root.join(name)).unwrap();
        let path = root.join(name).join("submodel.ibs");
        fs::write(&path, &text).unwrap();
        cases.push(Case {
            name: format!("submodel:{name}"),
            path,
            bytes: text.into_bytes(),
        });
    }
    let names: BTreeSet<_> = cases.iter().map(|case| &case.name).collect();
    assert_eq!(names.len(), cases.len(), "two cases share a name");
    cases
}

/// The verdict of `inspect`: the reader's first error, or else the first
/// line among its violations and the checker's findings. A reader error wins
/// because it stops the file from being read at all.
fn ours(bytes: &[u8]) -> Outcome {
    let (error, file) = match parse(bytes) {
        Ok(file) => (None, file),
        Err(error) => {
            let line = error
                .partial
                .diagnostics
                .iter()
                .find(|d| d.severity == Severity::Error)
                .map(|d| d.line);
            (line, *error.partial)
        }
    };
    let line = error.or_else(|| {
        let violation = file.violations.first().map(|v| v.line);
        let finding = file.check().findings.items.first().map(|f| f.line);
        violation.into_iter().chain(finding).min()
    });
    Outcome {
        accepted: line.is_none(),
        line,
    }
}

/// Runs ibischk on one file and returns its banner and verdict.
fn ibischk(program: &OsStr, path: &Path) -> (String, Outcome) {
    let output = Command::new(program)
        .arg(path)
        .env("LC_ALL", "C")
        .stdin(Stdio::null())
        .output()
        .unwrap_or_else(|err| panic!("could not run {program:?}: {err}"));
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    let mut verdict = None;
    let mut line = None;
    for text in stdout.lines() {
        match text {
            "File Passed" => verdict = Some(true),
            "File Failed" => verdict = Some(false),
            _ if line.is_none() && text.starts_with("ERROR") => {
                line = Some(
                    text.strip_prefix("ERROR (line")
                        .and_then(|rest| rest.split_once(')'))
                        .and_then(|(digits, _)| digits.trim().parse().ok()),
                );
            }
            _ => {}
        }
    }
    let line = line.flatten();
    let accepted = match verdict {
        Some(accepted) => {
            assert!(
                output.status.success(),
                "ibischk {} on {}:\n{stdout}\n{stderr}",
                output.status,
                path.display()
            );
            accepted
        }
        // A version it cannot read stops ibischk before its verdict.
        None if line.is_some() => false,
        None => panic!(
            "ibischk gave no verdict on {} (status {}):\n{stdout}\n{stderr}",
            path.display(),
            output.status
        ),
    };
    let banner = stdout.lines().next().unwrap_or_default().to_owned();
    (banner, Outcome { accepted, line })
}

/// The rows of the disagreement table, in file order.
fn listed() -> Vec<(String, String, String, String)> {
    let mut rows = Vec::new();
    for line in DISAGREEMENTS.lines().filter(|line| line.starts_with("| `")) {
        let cells: Vec<_> = line[2..].splitn(4, '|').map(str::trim).collect();
        let [case, reference, ours, basis] = cells[..] else {
            panic!("malformed disagreement row: {line}");
        };
        rows.push((
            case.trim_matches('`').to_owned(),
            reference.to_owned(),
            ours.to_owned(),
            basis.trim_end_matches('|').trim().to_owned(),
        ));
    }
    rows
}

#[test]
fn inspect_agrees_with_ibischk_except_as_listed() {
    let Some(program) = std::env::var_os("IBISCHK") else {
        writeln!(
            io::stderr().lock(),
            "SKIP inspect_agrees_with_ibischk_except_as_listed (IBISCHK unset; set it to the ibischk program, see docs/ibischk.md)"
        )
        .unwrap();
        return;
    };

    let cases = cases();
    let rows = listed();
    let mut disagreements = BTreeMap::new();
    let mut both_accept = 0;
    let mut both_reject = 0;
    let mut banner = String::new();
    for case in &cases {
        let (version, reference) = ibischk(&program, &case.path);
        banner = version;
        let ours = ours(&case.bytes);
        if ours.agrees_with(reference) {
            if ours.accepted {
                both_accept += 1;
            } else {
                both_reject += 1;
            }
        } else {
            disagreements.insert(
                case.name.clone(),
                (reference.describe(true), ours.describe(false)),
            );
        }
    }

    let mut problems = Vec::new();
    let mut listed_cases = BTreeSet::new();
    for (case, reference, ours, basis) in &rows {
        if !listed_cases.insert(case) {
            problems.push(format!("{case}: listed more than once"));
        }
        if !basis.contains('\u{a7}') {
            problems.push(format!("{case}: the basis cites no specification section"));
        }
        match disagreements.get(case) {
            Some((expected_reference, expected_ours)) => {
                if reference != expected_reference || ours != expected_ours {
                    problems.push(format!(
                        "{case}: listed as ibischk {reference}, ibis-si {ours}, \
                         but ibischk {expected_reference}, ibis-si {expected_ours}"
                    ));
                }
            }
            None => problems.push(format!(
                "{case}: listed as a disagreement, but the tools now agree; remove the row"
            )),
        }
    }
    for (case, (reference, ours)) in &disagreements {
        if !listed_cases.contains(case) {
            problems.push(format!(
                "{case}: ibischk {reference}, ibis-si {ours}: not listed in docs/ibischk.md"
            ));
        }
    }
    if both_accept == 0 || both_reject == 0 {
        problems.push(format!(
            "the comparison is empty: {both_accept} files accepted by both, \
             {both_reject} rejected by both"
        ));
    }

    writeln!(
        io::stderr().lock(),
        "ibischk {banner}: {} files compared, {} agree ({} accepted and {} rejected by both), {} disagree",
        cases.len(),
        cases.len() - disagreements.len(),
        both_accept,
        both_reject,
        disagreements.len()
    )
    .unwrap();
    assert!(
        problems.is_empty(),
        "{} problem(s) with the disagreement table in docs/ibischk.md:\n{}",
        problems.len(),
        problems.join("\n")
    );
}
