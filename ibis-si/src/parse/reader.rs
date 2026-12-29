//! IBIS 7.2 §§3.3–4 (keyword hierarchy and header), 5 (component,
//! package, pin and selector), 6.1 and 9 (model statement, corners and
//! tables). The keywords of a `[Define Package Model]` go to
//! [`super::package`].

use super::lexer::{number, optional, optional_number};
use super::package;
use super::require::{self, Stated, C_COMP, PACKAGE, RESERVED_MODELS, SUBMODEL_TABLES};
use super::{
    AddedSubmodelRow, Component, Corner, Corners, Diagnostic, DiffPin, FixtureSection, IbisFile,
    IvRow, IvSection, Located, ModelSection, ModelSelector, Package, PackageModel, Pin,
    PulseSection, RampSection, Row, Section, Selection, Severity, SpecSection, SubmodelMode,
    SubmodelSection, WaveformRow, WaveformSection,
};
use std::collections::{HashMap, HashSet};

type Diagnostics<'a> = Vec<Diagnostic<'a>>;

fn key(keyword: &str) -> String {
    keyword.to_ascii_lowercase().replace('_', " ")
}

/// The versions §2 of [IBIS 8.0](https://ibis.org/ver8.0/ver8_0.pdf) names
/// for the file format. §4 asks for "the number of an approved IBIS
/// version: 1.1… 8.0"; §2 calls 1.0 the first valid format, of which 1.1
/// is "conceptually the same".
const VERSIONS: [&str; 18] = [
    "1.0", "1.1", "2.0", "2.1", "3.0", "3.1", "3.2", "4.0", "4.1", "4.2", "5.0", "5.1", "6.0",
    "6.1", "7.0", "7.1", "7.2", "8.0",
];

/// §4 limits the `[Date]` argument, and §§5 and 6.1 the component,
/// manufacturer, model and selector names, to this many characters; §7 the
/// package model, `[Manufacturer]` and `[OEM]` names of a definition.
pub(super) const NAME_LENGTH: usize = 40;
/// §5 `[Pin]`: "5 characters max"; §7 says the same of `[Pin Numbers]`.
pub(super) const PIN_NAME_LENGTH: usize = 5;
/// §5 `[Diff Pin]`: the column headers on the keyword line. The last two are
/// listed together or not at all.
const DIFF_COLUMNS: [&str; 5] = ["inv_pin", "vdiff", "tdelay_typ", "tdelay_min", "tdelay_max"];
/// §5 `[Diff Pin]`: "9 characters max" for `vdiff` and the delays.
const DIFF_NUMBER_LENGTH: usize = 9;
/// §5 `[Diff Pin]`: the threshold in volts that `NA` in `vdiff` stands for.
const DIFF_THRESHOLD: f64 = 0.2;

/// §5: the allowed values of `Si_location` and `Timing_location`.
const LOCATIONS: [&str; 2] = ["Die", "Pin"];
/// §6.2 `[Submodel]`: "must not contain more than 20 characters".
const SUBMODEL_NAME_LENGTH: usize = 20;
/// §6.2 `[Submodel]`: the values of `Submodel_type`.
const SUBMODEL_TYPES: [&str; 3] = ["Dynamic_clamp", "Bus_hold", "Fall_back"];
/// §6.1 `[Add Submodel]`: "not defined for Series or Series_switch model types".
const NO_SUBMODEL: [&str; 2] = ["Series", "Series_switch"];
/// §6.1 `[Add Submodel]`: the model types that never drive, so a `Driving`
/// submodel would conflict with them.
const NEVER_DRIVES: [&str; 4] = ["Input", "Input_ECL", "Input_diff", "Terminator"];
/// §6.1 `[Add Submodel]`: "an Open or Output type", which has no
/// non-driving state for a `Non-Driving` submodel.
const ALWAYS_DRIVES: [&str; 6] = [
    "Output",
    "Output_diff",
    "Output_ECL",
    "Open_drain",
    "Open_sink",
    "Open_source",
];
/// §6.1: the values of `Model_type`, `Polarity` and `Enable`.
const MODEL_TYPES: [&str; 21] = [
    "Input",
    "Output",
    "I/O",
    "3-state",
    "Open_drain",
    "I/O_open_drain",
    "Open_sink",
    "I/O_open_sink",
    "Open_source",
    "I/O_open_source",
    "Input_ECL",
    "Output_ECL",
    "I/O_ECL",
    "3-state_ECL",
    "Terminator",
    "Series",
    "Series_switch",
    "Input_diff",
    "Output_diff",
    "I/O_diff",
    "3-state_diff",
];
const POLARITIES: [&str; 2] = ["Non-Inverting", "Inverting"];
const ENABLES: [&str; 2] = ["Active-High", "Active-Low"];

/// §6.1: the rows of an I-V table, and of a V-T table.
const IV_ROWS: std::ops::RangeInclusive<usize> = 2..=100;
const WAVEFORM_ROWS: std::ops::RangeInclusive<usize> = 2..=1000;
/// §6.2: the rows of a `[GND Pulse Table]` or `[POWER Pulse Table]`.
const PULSE_ROWS: std::ops::RangeInclusive<usize> = 2..=100;
/// §6.1: the waveforms of one edge in a `[Model]`.
const WAVEFORMS: usize = 100;

pub(super) fn assign<T>(slot: &mut Option<T>, value: T) -> Result<(), &'static str> {
    if slot.is_some() {
        return Err("duplicate declaration");
    }
    *slot = Some(value);
    Ok(())
}

/// A name longer than `max` characters is rejected with `reason` (§§4–6.1).
pub(super) fn within_limit(
    text: &str,
    max: usize,
    reason: &'static str,
) -> Result<(), &'static str> {
    if text.chars().count() > max {
        Err(reason)
    } else {
        Ok(())
    }
}

/// §3.2 rule 1: content is case-sensitive, so `value` shall match exactly.
fn choice<'a>(
    value: &'a str,
    allowed: &[&str],
    reason: &'static str,
) -> Result<&'a str, &'static str> {
    if allowed.contains(&value) {
        Ok(value)
    } else {
        Err(reason)
    }
}

// Unknown sections end the previous table but do not change its enclosing
// component or model. A new top-level declaration always changes the owner.
enum Owner {
    File,
    Component(usize),
    Model(usize),
    /// The tables of a `[Submodel]` belong to it, not to the `[Model]` before.
    Submodel(usize),
    /// A top-level declaration kept as text, outside any component or model.
    Retained,
    /// A retained `[Interconnect Model Set]`, which holds a `[Manufacturer]`
    /// of its own.
    Definition,
}

/// Closes a `[Define Package Model]` block that a keyword outside it cut
/// short at `end`, its line and keyword.
fn cut<'a>(
    open: package::Definition<'a>,
    end: (usize, &'a str),
    models: &mut Vec<PackageModel<'a>>,
    diagnostics: &mut Diagnostics<'a>,
) {
    models.push(package::finish(open, Some(end), diagnostics));
}

/// The diagnostic of a section the reader keeps as text.
fn retained<'a>(section: &Section<'a>) -> Diagnostic<'a> {
    Diagnostic {
        severity: Severity::Warning,
        line: section.line,
        keyword: section.keyword,
        message: "unsupported keyword, retained as text".into(),
    }
}

pub(super) fn read<'a>(sections: Vec<Section<'a>>, file: &mut IbisFile<'a>) {
    let mut owner = Owner::File;
    // The `[Define Package Model]` block being read, if any.
    let mut definition: Option<package::Definition> = None;
    // What each entry of `file.components`, `file.models` and `file.submodels`
    // states.
    let mut components: Vec<Stated> = Vec::new();
    let mut models: Vec<Stated> = Vec::new();
    let mut submodels: Vec<Stated> = Vec::new();
    let diagnostics = &mut file.diagnostics;
    let mut sections = sections
        .into_iter()
        .map(|section| (key(section.keyword), section))
        .peekable();
    if !sections.peek().is_some_and(|(name, _)| name == "ibis ver") {
        diagnostics.push(Diagnostic::error(
            1,
            "IBIS Ver",
            "expected [IBIS Ver] first",
        ));
    }
    for (name, section) in sections {
        let argument = section.argument;
        let line = section.line;
        let keyword = section.keyword;
        let error = |message| Diagnostic::error(line, keyword, message);
        if package::read(
            &mut definition,
            &mut file.package_models,
            &name,
            &section,
            diagnostics,
        ) {
            continue;
        }
        // Set by the arm for a keyword the reader does not know, which is
        // retained and, as anywhere else, ends no block.
        let mut unknown = false;
        match name.as_str() {
            "ibis ver" | "file name" | "file rev" => {
                section.require_argument(diagnostics);
                section.reject_rows(diagnostics);
                let result = match name.as_str() {
                    "ibis ver" if file.version.is_empty() => {
                        file.version = argument;
                        if argument.is_empty() || VERSIONS.contains(&argument) {
                            Ok(())
                        } else {
                            Err("not an approved IBIS version")
                        }
                    }
                    "ibis ver" => Err("duplicate [IBIS Ver]"),
                    "file name" => assign(&mut file.file_name, argument),
                    _ => assign(&mut file.file_rev, argument),
                };
                if let Err(reason) = result {
                    diagnostics.push(error(reason));
                }
            }
            "date" | "source" | "notes" | "disclaimer" | "copyright" => {
                if name == "date" {
                    if let Err(reason) =
                        within_limit(argument, NAME_LENGTH, "argument exceeds 40 characters")
                    {
                        diagnostics.push(error(reason));
                    }
                }
                file.metadata.push(section);
            }
            "component" => {
                section.require_name(diagnostics);
                let mut component = Component {
                    line,
                    name: argument,
                    ..Component::default()
                };
                section.parameters(diagnostics, |p| match p.name {
                    "Si_location" => {
                        let value = choice(single(p.plain()?)?, &LOCATIONS, "expected Die or Pin")?;
                        assign(&mut component.si_location, value)
                    }
                    "Timing_location" => {
                        let value = choice(single(p.plain()?)?, &LOCATIONS, "expected Die or Pin")?;
                        assign(&mut component.timing_location, value)
                    }
                    _ => Err("unknown component parameter"),
                });
                owner = Owner::Component(file.components.len());
                file.components.push(component);
                components.push(Stated::new());
            }
            "manufacturer" if matches!(owner, Owner::Definition) => {
                diagnostics.push(retained(&section));
                file.unknown.push(section);
            }
            "manufacturer" | "package" | "pin" | "diff pin" => {
                let Owner::Component(index) = owner else {
                    diagnostics.push(error("expected a preceding [Component]"));
                    continue;
                };
                let component = &mut file.components[index];
                let stated = &mut components[index];
                let first = stated.insert(match name.as_str() {
                    "manufacturer" => "[Manufacturer]",
                    "package" => "[Package]",
                    "diff pin" => "[Diff Pin]",
                    _ => "[Pin]",
                });
                if name == "package" {
                    stated.extend(PACKAGE.into_iter().filter(|p| given(&section, p)));
                }
                let result = match name.as_str() {
                    "manufacturer" => {
                        section.require_name(diagnostics);
                        section.reject_rows(diagnostics);
                        assign(&mut component.manufacturer, argument)
                    }
                    "package" => assign(&mut component.package, section.package(diagnostics)),
                    "diff pin" if first => {
                        component.diff_pins = diff_pins(&section, &component.pins, diagnostics);
                        Ok(())
                    }
                    "diff pin" => Err("duplicate [Diff Pin]"),
                    _ if component.pins.is_empty() => {
                        component.pins = pins(&section, diagnostics);
                        Ok(())
                    }
                    _ => Err("duplicate [Pin]"),
                };
                if let Err(reason) = result {
                    diagnostics.push(error(reason));
                }
            }
            // Section 7.2 ranks the model above [Package] and [Pin]; the
            // component notes its name for `IbisFile::package` to resolve.
            "package model" => {
                let Owner::Component(index) = owner else {
                    diagnostics.push(error("expected a preceding [Component]"));
                    continue;
                };
                section.require_name(diagnostics);
                section.reject_rows(diagnostics);
                let named = Located {
                    line,
                    value: argument,
                };
                let component = &mut file.components[index];
                if assign(&mut component.package_model, named).is_err() {
                    diagnostics.push(error("duplicate [Package Model]"));
                }
            }
            // Both hand the package to a model the reader does not read
            // (§7.2); the component notes the first.
            "pin mapping" | "interconnect model group" => {
                if let Owner::Component(index) = owner {
                    file.components[index].interconnect.get_or_insert(Located {
                        line,
                        value: section.keyword,
                    });
                }
                diagnostics.push(retained(&section));
                file.unknown.push(section);
            }
            "model selector" => {
                owner = Owner::File;
                file.model_selectors.push(section.selector(diagnostics));
            }
            "model" => {
                section.require_name(diagnostics);
                let mut model = ModelSection {
                    line,
                    name: argument,
                    ..ModelSection::default()
                };
                section.parameters(diagnostics, |p| model.set(p));
                let mut stated = Stated::new();
                if given(&section, "Model_type") {
                    stated.insert("Model_type");
                }
                if C_COMP.iter().any(|name| given(&section, name)) {
                    stated.insert("C_comp");
                }
                models.push(stated);
                owner = Owner::Model(file.models.len());
                file.models.push(model);
            }
            "add submodel" => {
                let Owner::Model(index) = owner else {
                    diagnostics.push(error("expected a preceding [Model]"));
                    continue;
                };
                if !models[index].insert("[Add Submodel]") {
                    diagnostics.push(error("duplicate [Add Submodel]"));
                    continue;
                }
                section.require_rows(diagnostics);
                section.reject_argument(diagnostics);
                let kind = file.models[index].model_type;
                if kind.is_some_and(|kind| NO_SUBMODEL.contains(&kind)) {
                    diagnostics.push(error(
                        "[Add Submodel] is not defined for a Series or Series_switch model",
                    ));
                    continue;
                }
                for row in &section.rows {
                    match added_submodel(row, kind) {
                        Ok(added) => file.models[index].submodels.push(added),
                        Err(reason) => {
                            diagnostics.push(Diagnostic::error(row.line, section.keyword, reason));
                        }
                    }
                }
            }
            "voltage range"
            | "temperature range"
            | "pullup reference"
            | "pulldown reference"
            | "power clamp reference"
            | "gnd clamp reference" => {
                let Owner::Model(index) = owner else {
                    diagnostics.push(error("expected a preceding [Model]"));
                    continue;
                };
                section.reject_rows(diagnostics);
                let model = &mut file.models[index];
                let slot = match name.as_str() {
                    "voltage range" => &mut model.voltage_range,
                    "temperature range" => &mut model.temperature_range,
                    "pullup reference" => &mut model.pullup_reference,
                    "pulldown reference" => &mut model.pulldown_reference,
                    "power clamp reference" => &mut model.power_clamp_reference,
                    _ => &mut model.gnd_clamp_reference,
                };
                if let Err(reason) = corners(argument).and_then(|values| assign(slot, values)) {
                    diagnostics.push(error(reason));
                }
            }
            "pullup" | "pulldown" | "gnd clamp" | "power clamp" | "ramp" | "rising waveform"
            | "falling waveform" => {
                if let Owner::Submodel(index) = owner {
                    // A dynamic clamp's clamp tables are read; the tables a
                    // bus hold or a fall back submodel holds are kept as text.
                    match name.as_str() {
                        "gnd clamp" | "power clamp" => {
                            let keyword = section.keyword;
                            submodels[index]
                                .insert(SUBMODEL_TABLES[usize::from(name == "power clamp")]);
                            let submodel = &mut file.submodels[index];
                            let slot = match name.as_str() {
                                "gnd clamp" => &mut submodel.gnd_clamp,
                                _ => &mut submodel.power_clamp,
                            };
                            if slot.is_some() {
                                let message = format!("duplicate [{keyword}]");
                                diagnostics.push(Diagnostic::error(line, keyword, message));
                            } else {
                                let table = iv_table(&section, diagnostics);
                                let rows = table.rows.iter().map(|r| (r.line, r.current));
                                endpoints(keyword, rows, diagnostics);
                                *slot = Some(table);
                            }
                        }
                        _ => {
                            // The structure a bus hold or a fall back must
                            // have is checked from the keywords present.
                            let unique = match name.as_str() {
                                "pullup" => Some("[Pullup]"),
                                "pulldown" => Some("[Pulldown]"),
                                "ramp" => Some("[Ramp]"),
                                _ => None,
                            };
                            if unique.is_some_and(|item| !submodels[index].insert(item)) {
                                let keyword = section.keyword;
                                let message = format!("duplicate [{keyword}]");
                                diagnostics.push(Diagnostic::error(line, keyword, message));
                            }
                            diagnostics.push(retained(&section));
                            file.unknown.push(section);
                        }
                    }
                    continue;
                }
                let Owner::Model(index) = owner else {
                    diagnostics.push(error("expected a preceding [Model]"));
                    continue;
                };
                let keyword = section.keyword;
                let model = &mut file.models[index];
                let slot = match name.as_str() {
                    "pullup" => Some(&mut model.pullup),
                    "pulldown" => Some(&mut model.pulldown),
                    "gnd clamp" => Some(&mut model.gnd_clamp),
                    "power clamp" => Some(&mut model.power_clamp),
                    _ => None,
                };
                if let Some(slot) = slot {
                    if slot.is_some() {
                        let message = format!("duplicate [{keyword}]");
                        diagnostics.push(Diagnostic::error(line, keyword, message));
                    } else {
                        *slot = Some(iv_table(&section, diagnostics));
                    }
                    continue;
                }
                if name == "ramp" {
                    models[index].insert("[Ramp]");
                }
                match name.as_str() {
                    "ramp" if model.ramp.is_some() => {
                        let message = format!("duplicate [{keyword}]");
                        diagnostics.push(Diagnostic::error(line, keyword, message));
                    }
                    "ramp" => model.ramp = ramp(&section, diagnostics),
                    edge => {
                        let list = if edge == "rising waveform" {
                            &mut model.rising
                        } else {
                            &mut model.falling
                        };
                        if list.len() < WAVEFORMS {
                            list.extend(waveform(&section, diagnostics));
                        } else {
                            let message =
                                format!("more than {WAVEFORMS} [{keyword}] in this [Model]");
                            diagnostics.push(Diagnostic::error(line, keyword, message));
                        }
                    }
                }
            }
            // These change what a buffer does electrically. They are kept
            // as text, but their [Model] or [Component] notes them.
            "external model" | "driver schedule" | "rgnd" | "rpower" | "rac" | "cac" => {
                if let Owner::Model(index) = owner {
                    let model = &mut file.models[index];
                    model.unread_behaviour.get_or_insert(section.keyword);
                }
                diagnostics.push(retained(&section));
                file.unknown.push(section);
            }
            // These replace the thresholds a receiver is measured at. A
            // [Model Spec] may state other things only, which leave them be.
            "model spec" | "receiver thresholds" => {
                let thresholds = section.keyword.eq_ignore_ascii_case("receiver thresholds")
                    || section
                        .rows
                        .iter()
                        .any(|row| row.text.starts_with("Vinl") || row.text.starts_with("Vinh"));
                if let Owner::Model(index) = owner {
                    if thresholds {
                        let model = &mut file.models[index];
                        model.unread_thresholds.get_or_insert(section.keyword);
                    }
                }
                diagnostics.push(retained(&section));
                file.unknown.push(section);
            }
            "circuit call" => {
                if let Owner::Component(index) = owner {
                    let component = &mut file.components[index];
                    component.circuit_call.get_or_insert(line);
                }
                diagnostics.push(retained(&section));
                file.unknown.push(section);
            }
            "submodel" => {
                section.require_name_within(
                    diagnostics,
                    SUBMODEL_NAME_LENGTH,
                    "submodel name exceeds 20 characters",
                );
                let mut submodel = SubmodelSection {
                    line,
                    name: argument,
                    ..SubmodelSection::default()
                };
                section.parameters(diagnostics, |p| match p.name {
                    "Submodel_type" => {
                        let value = choice(
                            single(p.plain()?)?,
                            &SUBMODEL_TYPES,
                            "unknown Submodel_type value",
                        )?;
                        assign(&mut submodel.submodel_type, value)
                    }
                    _ => Err("unknown submodel parameter"),
                });
                if !argument.is_empty() && file.submodels.iter().any(|s| s.name == argument) {
                    diagnostics.push(error("duplicate [Submodel] name"));
                }
                let mut stated = Stated::new();
                if given(&section, "Submodel_type") {
                    stated.insert("Submodel_type");
                }
                submodels.push(stated);
                owner = Owner::Submodel(file.submodels.len());
                file.submodels.push(submodel);
            }
            "submodel spec" | "gnd pulse table" | "power pulse table" => {
                let Owner::Submodel(index) = owner else {
                    diagnostics.push(error("expected a preceding [Submodel]"));
                    continue;
                };
                let keyword = section.keyword;
                let submodel = &mut file.submodels[index];
                if name == "submodel spec" {
                    if submodel.spec.is_some() {
                        diagnostics.push(error("duplicate [Submodel Spec]"));
                        continue;
                    }
                    section.reject_argument(diagnostics);
                    // A trigger row that is present but malformed has its own
                    // diagnostic, and still counts as stated for a pulse table.
                    for row in &section.rows {
                        match section.parameter(row).name {
                            "V_trigger_r" => {
                                submodels[index].insert("V_trigger_r");
                            }
                            "V_trigger_f" => {
                                submodels[index].insert("V_trigger_f");
                            }
                            "Off_delay" => {
                                submodels[index].insert("Off_delay");
                            }
                            _ => {}
                        }
                    }
                    let bus_hold = |kind: Option<&str>| kind.is_none_or(|kind| kind == "Bus_hold");
                    let mut spec = SpecSection {
                        line,
                        ..SpecSection::default()
                    };
                    section.parameters(diagnostics, |p| {
                        let value = Located {
                            line: p.line,
                            value: triple(p.plain()?, number)?,
                        };
                        match p.name {
                            "V_trigger_r" => assign(&mut spec.v_trigger_r, value),
                            "V_trigger_f" => assign(&mut spec.v_trigger_f, value),
                            "Off_delay" if bus_hold(submodel.submodel_type) => {
                                assign(&mut spec.off_delay, value)
                            }
                            "Off_delay" => Err("Off_delay is only for a Bus_hold submodel"),
                            _ => Err("unknown submodel spec parameter"),
                        }
                    });
                    submodel.spec = Some(spec);
                    continue;
                }
                let slot = match name.as_str() {
                    "gnd pulse table" => &mut submodel.gnd_pulse,
                    _ => &mut submodel.power_pulse,
                };
                submodels[index]
                    .insert(SUBMODEL_TABLES[2 + usize::from(name == "power pulse table")]);
                if slot.is_some() {
                    let message = format!("duplicate [{keyword}]");
                    diagnostics.push(Diagnostic::error(line, keyword, message));
                } else {
                    *slot = Some(pulse_table(&section, diagnostics));
                }
            }
            "test data" | "test load" | "external circuit" => {
                owner = Owner::Retained;
                diagnostics.push(retained(&section));
                file.unknown.push(section);
            }
            "define package model" => {
                section.require_name(diagnostics);
                section.reject_rows(diagnostics);
                if let Some(open) = definition.take() {
                    diagnostics.push(error("expected [End Package Model] before this keyword"));
                    cut(open, (line, keyword), &mut file.package_models, diagnostics);
                }
                if file
                    .package_models
                    .iter()
                    .any(|model| model.name == argument)
                {
                    diagnostics.push(error("duplicate [Define Package Model] name"));
                }
                definition = Some(package::Definition::new(&section));
                owner = Owner::File;
                continue;
            }
            "interconnect model set" => {
                owner = Owner::Definition;
                diagnostics.push(retained(&section));
                file.unknown.push(section);
            }
            "end" => section.reject_argument(diagnostics),
            _ => {
                unknown = true;
                diagnostics.push(retained(&section));
                file.unknown.push(section);
            }
        }
        // Any other keyword outside the block ends it before its
        // [End Package Model].
        if !unknown {
            if let Some(open) = definition.take() {
                diagnostics.push(error("expected [End Package Model] before this keyword"));
                cut(open, (line, keyword), &mut file.package_models, diagnostics);
            }
        }
    }
    if let Some(open) = definition.take() {
        diagnostics.push(Diagnostic::error(
            open.line(),
            "Define Package Model",
            "expected [End Package Model]",
        ));
        file.package_models
            .push(package::finish(open, None, diagnostics));
    }
    // A model the file does not define may sit in an external .pkg file,
    // which is not read; a component naming one keeps its [Package] values.
    for component in &file.components {
        if let Some(named) = &component.package_model {
            if !file
                .package_models
                .iter()
                .any(|model| model.name == named.value)
            {
                diagnostics.push(Diagnostic {
                    severity: Severity::Warning,
                    line: named.line,
                    keyword: "Package Model",
                    message: format!(
                        "package model {:?} is not defined in this file; external .pkg files are not read",
                        named.value
                    ),
                });
            }
        }
    }
    // §6.2: a pulse table is started by its trigger, which the [Submodel
    // Spec] states before or after it.
    for (submodel, stated) in file.submodels.iter().zip(&submodels) {
        for (pulse, trigger, keyword, needed) in [
            (
                &submodel.gnd_pulse,
                stated.contains("V_trigger_f"),
                "GND Pulse Table",
                "V_trigger_f",
            ),
            (
                &submodel.power_pulse,
                stated.contains("V_trigger_r"),
                "POWER Pulse Table",
                "V_trigger_r",
            ),
        ] {
            if pulse.is_some() && !trigger {
                let message = format!("[{keyword}] needs {needed} in the [Submodel Spec]");
                diagnostics.push(Diagnostic::error(submodel.line, "Submodel", message));
            }
        }
    }
    file.violations = require::violations(file, &components, &models, &submodels);
}

impl<'a> Section<'a> {
    fn package(&self, diagnostics: &mut Diagnostics<'a>) -> Package {
        self.reject_argument(diagnostics);
        self.require_rows(diagnostics);
        let mut package = Package::default();
        self.parameters(diagnostics, |p| match p.name {
            "R_pkg" => assign(&mut package.r_pkg, corners(p.plain()?)?),
            "L_pkg" => assign(&mut package.l_pkg, corners(p.plain()?)?),
            "C_pkg" => assign(&mut package.c_pkg, corners(p.plain()?)?),
            _ => Err("unknown package parameter"),
        });
        package
    }

    fn selector(&self, diagnostics: &mut Diagnostics<'a>) -> ModelSelector<'a> {
        self.require_name(diagnostics);
        self.require_rows(diagnostics);
        let mut entries = Vec::new();
        for row in &self.rows {
            if let Some((model, description)) = row.text.split_once([' ', '\t']) {
                if let Err(reason) =
                    within_limit(model, NAME_LENGTH, "model name exceeds 40 characters")
                {
                    diagnostics.push(Diagnostic::error(row.line, self.keyword, reason));
                    continue;
                }
                entries.push(Selection {
                    line: row.line,
                    model,
                    description: description.trim_start(),
                });
            } else {
                diagnostics.push(Diagnostic::error(
                    row.line,
                    self.keyword,
                    "expected a model name and description",
                ));
            }
        }
        ModelSelector {
            line: self.line,
            name: self.argument,
            entries,
        }
    }

    fn require_rows(&self, diagnostics: &mut Diagnostics<'a>) {
        if self.rows.is_empty() {
            diagnostics.push(Diagnostic::error(self.line, self.keyword, "empty table"));
        }
    }

    pub(super) fn require_argument(&self, diagnostics: &mut Diagnostics<'a>) {
        if self.argument.is_empty() {
            diagnostics.push(Diagnostic::error(
                self.line,
                self.keyword,
                "missing keyword argument",
            ));
        }
    }

    fn require_name(&self, diagnostics: &mut Diagnostics<'a>) {
        self.require_name_within(diagnostics, NAME_LENGTH, "name exceeds 40 characters");
    }

    fn require_name_within(
        &self,
        diagnostics: &mut Diagnostics<'a>,
        max: usize,
        reason: &'static str,
    ) {
        self.require_argument(diagnostics);
        if let Err(reason) = within_limit(self.argument, max, reason) {
            diagnostics.push(Diagnostic::error(self.line, self.keyword, reason));
        }
    }

    pub(super) fn reject_argument(&self, diagnostics: &mut Diagnostics<'a>) {
        if !self.argument.is_empty() {
            diagnostics.push(Diagnostic::error(
                self.line,
                self.keyword,
                "unexpected keyword argument",
            ));
        }
    }

    pub(super) fn reject_rows(&self, diagnostics: &mut Diagnostics<'a>) {
        for row in &self.rows {
            diagnostics.push(Diagnostic::error(
                row.line,
                self.keyword,
                "unexpected data row",
            ));
        }
    }

    /// A sub-parameter row, split at its first space, tab or `=`.
    fn parameter(&self, row: &Row<'a>) -> Parameter<'a> {
        let (name, rest) = row
            .text
            .split_at(row.text.find([' ', '\t', '=']).unwrap_or(row.text.len()));
        let rest = rest.trim_start();
        let (equals, value) = match rest.strip_prefix('=') {
            Some(value) => (true, value),
            None => (false, rest),
        };
        Parameter {
            line: row.line,
            name,
            value: value.trim_start(),
            equals,
        }
    }

    fn parameters(
        &self,
        diagnostics: &mut Diagnostics<'a>,
        mut set: impl FnMut(Parameter<'a>) -> Result<(), &'static str>,
    ) {
        for row in &self.rows {
            let parameter = self.parameter(row);
            if let Err(reason) = set(parameter) {
                diagnostics.push(Diagnostic::error(
                    row.line,
                    self.keyword,
                    format!("{}: {reason}", parameter.name),
                ));
            }
        }
    }
}

/// A sub-parameter row, split at its first space, tab or `=`. The name is
/// data, so it is case-sensitive (§3.2 rule 1).
#[derive(Clone, Copy)]
struct Parameter<'a> {
    line: usize,
    name: &'a str,
    value: &'a str,
    equals: bool,
}

impl<'a> Parameter<'a> {
    /// The value of a sub-parameter the specification writes `name = value`.
    fn assigned(&self) -> Result<&'a str, &'static str> {
        if self.equals {
            Ok(self.value)
        } else {
            Err("expected name = value")
        }
    }

    /// The value of a sub-parameter the specification writes `name value`.
    fn plain(&self) -> Result<&'a str, &'static str> {
        if self.equals {
            Err("unexpected =")
        } else {
            Ok(self.value)
        }
    }
}

fn single(value: &str) -> Result<&str, &'static str> {
    if value.is_empty() || value.contains([' ', '\t']) {
        return Err("expected one value");
    }
    Ok(value)
}

/// A typ/min/max triple whose typ is numeric; `NA` in either other column
/// is `None`. `column` parses one value of the kind the row holds.
fn triple(
    value: &str,
    column: fn(&str) -> Result<f64, &'static str>,
) -> Result<Corners, &'static str> {
    let mut fields = value.split_ascii_whitespace();
    let typ =
        column(fields.next().unwrap_or_default()).map_err(|_| "expected a numeric typ value")?;
    let (Some(min), Some(max), None) = (fields.next(), fields.next(), fields.next()) else {
        return Err("expected typ, min and max columns");
    };
    Ok(Corners {
        typ: Some(typ),
        min: optional(min, column)?,
        max: optional(max, column)?,
    })
}

fn corners(value: &str) -> Result<Corners, &'static str> {
    triple(value, number)
}

/// A row of an I-V or a waveform table (§6.1): its numeric axis, then the
/// typ, min and max columns, where `NA` is `None` in any of them; the
/// checker reports an `NA` endpoint. A row that does not hold exactly
/// those four columns fails with `wrong_width`, before any number is read.
fn table_row(text: &str, wrong_width: &'static str) -> Result<(f64, Corners), &'static str> {
    let mut fields = text.split_ascii_whitespace();
    let (Some(axis), Some(typ), Some(min), Some(max), None) = (
        fields.next(),
        fields.next(),
        fields.next(),
        fields.next(),
        fields.next(),
    ) else {
        return Err(wrong_width);
    };
    Ok((
        number(axis)?,
        Corners {
            typ: optional_number(typ)?,
            min: optional_number(min)?,
            max: optional_number(max)?,
        },
    ))
}

/// A `[Ramp]` rate, written `voltage/time` (§6.1), in volts per second.
fn slew(token: &str) -> Result<f64, &'static str> {
    token
        .split_once('/')
        .and_then(|(voltage, time)| Some((number(voltage).ok()?, number(time).ok()?)))
        .filter(|(voltage, time)| *voltage > 0.0 && *time > 0.0)
        .and_then(|(voltage, time)| (voltage / time).is_finite().then_some(voltage / time))
        .ok_or("expected a positive voltage/time")
}

/// The rows of a table up to `limit`, reporting the first one beyond it.
fn within<'a, 's>(
    section: &'s Section<'a>,
    limit: usize,
    diagnostics: &mut Diagnostics<'a>,
) -> impl Iterator<Item = &'s Row<'a>> {
    if let Some(row) = section.rows.get(limit) {
        diagnostics.push(Diagnostic::error(
            row.line,
            section.keyword,
            format!("table exceeds {limit} rows"),
        ));
    }
    section.rows.iter().take(limit)
}

/// Reads a `[Pullup]`, `[Pulldown]`, `[GND Clamp]` or `[POWER Clamp]` table
/// (§6.1): rows of `voltage typ min max`, the voltage in the keyword's own
/// reference. Returns a table with the rows read even if parsing reports errors.
fn iv_table<'a>(section: &Section<'a>, diagnostics: &mut Diagnostics<'a>) -> IvSection {
    section.reject_argument(diagnostics);
    let keyword = section.keyword;
    if *IV_ROWS.start() > section.rows.len() {
        let message = format!("expected at least {} rows", IV_ROWS.start());
        diagnostics.push(Diagnostic::error(section.line, keyword, message));
    }
    let mut rows = Vec::new();
    for row in within(section, *IV_ROWS.end(), diagnostics) {
        match table_row(row.text, "expected a voltage and typ, min and max currents") {
            Ok((voltage, current)) => rows.push(IvRow {
                line: row.line,
                voltage,
                current,
            }),
            Err(reason) => diagnostics.push(Diagnostic::error(row.line, keyword, reason)),
        }
    }
    IvSection {
        line: section.line,
        rows,
    }
}

/// A `[Ramp]` (§6.1): `dV/dt_r` and `dV/dt_f` are required and `R_load`
/// is optional. A `[Ramp]` without both rates is not kept; an absent one
/// is reported at the keyword, a malformed one at its row.
fn ramp<'a>(section: &Section<'a>, diagnostics: &mut Diagnostics<'a>) -> Option<RampSection> {
    section.reject_argument(diagnostics);
    let mut rates = [None, None];
    let mut r_load = None;
    section.parameters(diagnostics, |p| match p.name {
        "dV/dt_r" => assign(
            &mut rates[0],
            Located {
                line: p.line,
                value: triple(p.plain()?, slew)?,
            },
        ),
        "dV/dt_f" => assign(
            &mut rates[1],
            Located {
                line: p.line,
                value: triple(p.plain()?, slew)?,
            },
        ),
        "R_load" => assign(
            &mut r_load,
            Located {
                line: p.line,
                value: number(p.assigned()?)?,
            },
        ),
        _ => Err("unknown ramp parameter"),
    });
    let [dv_dt_r, dv_dt_f] = rates;
    if dv_dt_r.is_none() || dv_dt_f.is_none() {
        if !given(section, "dV/dt_r") || !given(section, "dV/dt_f") {
            let message = "expected dV/dt_r and dV/dt_f";
            diagnostics.push(Diagnostic::error(section.line, section.keyword, message));
        }
        return None;
    }
    Some(RampSection {
        line: section.line,
        dv_dt_r: dv_dt_r?,
        dv_dt_f: dv_dt_f?,
        r_load,
    })
}

/// Whether a section has a sub-parameter row named `name`.
fn given(section: &Section, name: &str) -> bool {
    section
        .rows
        .iter()
        .any(|row| section.parameter(row).name == name)
}

/// The fixture sub-parameters of a waveform while it is read (§6.1), each
/// written `name = value`.
#[derive(Default)]
struct FixtureValues {
    r_fixture: Option<Located<f64>>,
    v_fixture: Option<Located<f64>>,
    v_fixture_min: Option<Located<Option<f64>>>,
    v_fixture_max: Option<Located<Option<f64>>>,
    r_dut: Option<Located<Option<f64>>>,
    c_dut: Option<Located<Option<f64>>>,
    l_dut: Option<Located<Option<f64>>>,
    c_fixture: Option<Located<Option<f64>>>,
    l_fixture: Option<Located<Option<f64>>>,
}

/// A fixture field and the rule its value follows: `R_fixture` and
/// `V_fixture` are numbers, the others may also be `NA`.
enum Slot<'a> {
    Required(&'a mut Option<Located<f64>>),
    Optional(&'a mut Option<Located<Option<f64>>>),
}

impl FixtureValues {
    /// The field of the fixture parameter `name`; `None` for any other name.
    fn field(&mut self, name: &str) -> Option<Slot<'_>> {
        Some(match name {
            "R_fixture" => Slot::Required(&mut self.r_fixture),
            "V_fixture" => Slot::Required(&mut self.v_fixture),
            "V_fixture_min" => Slot::Optional(&mut self.v_fixture_min),
            "V_fixture_max" => Slot::Optional(&mut self.v_fixture_max),
            "R_dut" => Slot::Optional(&mut self.r_dut),
            "C_dut" => Slot::Optional(&mut self.c_dut),
            "L_dut" => Slot::Optional(&mut self.l_dut),
            "C_fixture" => Slot::Optional(&mut self.c_fixture),
            "L_fixture" => Slot::Optional(&mut self.l_fixture),
            _ => return None,
        })
    }
}

impl Slot<'_> {
    /// Stores the value of the `name = value` row `p` in the field. A value
    /// that fails its rule leaves the field as it was.
    fn store(self, p: Parameter) -> Result<(), &'static str> {
        let value = p.assigned()?;
        let line = p.line;
        match self {
            Slot::Required(slot) => assign(
                slot,
                Located {
                    line,
                    value: number(value)?,
                },
            ),
            Slot::Optional(slot) => assign(
                slot,
                Located {
                    line,
                    value: optional_number(value)?,
                },
            ),
        }
    }
}

/// A `[Rising Waveform]` or `[Falling Waveform]` (§6.1): the fixture
/// sub-parameters, `R_fixture` and `V_fixture` required, before rows of
/// `time V(typ) V(min) V(max)`. A waveform without its fixture is not kept;
/// an absent one of the two is reported at the keyword, a malformed one at
/// its row.
fn waveform<'a>(
    section: &Section<'a>,
    diagnostics: &mut Diagnostics<'a>,
) -> Option<WaveformSection> {
    section.reject_argument(diagnostics);
    let keyword = section.keyword;
    let mut fixture = FixtureValues::default();
    let mut points = Vec::new();
    let mut data_rows = 0;
    for row in &section.rows {
        let p = section.parameter(row);
        if let Some(slot) = fixture.field(p.name) {
            if data_rows > 0 {
                let message = "sub-parameter after the first data row";
                diagnostics.push(Diagnostic::error(row.line, keyword, message));
            } else if let Err(reason) = slot.store(p) {
                let message = format!("{}: {reason}", p.name);
                diagnostics.push(Diagnostic::error(row.line, keyword, message));
            }
            continue;
        }
        if p.equals {
            let message = format!("{}: unknown waveform parameter", p.name);
            diagnostics.push(Diagnostic::error(row.line, keyword, message));
            continue;
        }
        data_rows += 1;
        if data_rows > *WAVEFORM_ROWS.end() {
            if data_rows == *WAVEFORM_ROWS.end() + 1 {
                let message = format!("table exceeds {} rows", WAVEFORM_ROWS.end());
                diagnostics.push(Diagnostic::error(row.line, keyword, message));
            }
            continue;
        }
        match table_row(row.text, "expected a time and typ, min and max voltages") {
            Ok((time, voltage)) => points.push(WaveformRow {
                line: row.line,
                time,
                voltage,
            }),
            Err(reason) => diagnostics.push(Diagnostic::error(row.line, keyword, reason)),
        }
    }
    let FixtureValues {
        r_fixture,
        v_fixture,
        v_fixture_min,
        v_fixture_max,
        r_dut,
        c_dut,
        l_dut,
        c_fixture,
        l_fixture,
    } = fixture;
    let (Some(r_fixture), Some(v_fixture)) = (r_fixture, v_fixture) else {
        if !given(section, "R_fixture") || !given(section, "V_fixture") {
            let message = "expected R_fixture and V_fixture";
            diagnostics.push(Diagnostic::error(section.line, keyword, message));
        }
        return None;
    };
    if *WAVEFORM_ROWS.start() > data_rows {
        let message = format!("expected at least {} rows", WAVEFORM_ROWS.start());
        diagnostics.push(Diagnostic::error(section.line, keyword, message));
    }
    Some(WaveformSection {
        line: section.line,
        fixture: FixtureSection {
            r_fixture,
            v_fixture,
            v_fixture_min: optional_value(v_fixture_min),
            v_fixture_max: optional_value(v_fixture_max),
            r_dut: optional_value(r_dut),
            c_dut: optional_value(c_dut),
            l_dut: optional_value(l_dut),
            c_fixture: optional_value(c_fixture),
            l_fixture: optional_value(l_fixture),
        },
        points,
    })
}

/// The optional fixture value that was given, `None` when absent or `NA`.
fn optional_value(value: Option<Located<Option<f64>>>) -> Option<Located<f64>> {
    value.and_then(|located| {
        located.value.map(|value| Located {
            line: located.line,
            value,
        })
    })
}

/// A `[GND Pulse Table]` or `[POWER Pulse Table]` (§6.2): rows of
/// `time V(typ) V(min) V(max)`, 2 to 100 of them, with increasing times and
/// the first offset of each column equal to the last, as the pulse returns
/// its clamp to where it was. A malformed row is reported and not kept.
fn pulse_table<'a>(section: &Section<'a>, diagnostics: &mut Diagnostics<'a>) -> PulseSection {
    section.reject_argument(diagnostics);
    let keyword = section.keyword;
    if *PULSE_ROWS.start() > section.rows.len() {
        let message = format!("expected at least {} rows", PULSE_ROWS.start());
        diagnostics.push(Diagnostic::error(section.line, keyword, message));
    }
    let mut points = Vec::new();
    let mut data_rows = 0;
    for row in &section.rows {
        data_rows += 1;
        if data_rows > *PULSE_ROWS.end() {
            if data_rows == *PULSE_ROWS.end() + 1 {
                let message = format!("table exceeds {} rows", PULSE_ROWS.end());
                diagnostics.push(Diagnostic::error(row.line, keyword, message));
            }
            continue;
        }
        match table_row(row.text, "expected a time and typ, min and max offsets") {
            Ok((time, voltage)) => {
                if points
                    .last()
                    .is_some_and(|last: &WaveformRow| time <= last.time)
                {
                    diagnostics.push(Diagnostic::error(
                        row.line,
                        keyword,
                        "time values must increase",
                    ));
                    continue;
                }
                points.push(WaveformRow {
                    line: row.line,
                    time,
                    voltage,
                });
            }
            Err(reason) => diagnostics.push(Diagnostic::error(row.line, keyword, reason)),
        }
    }
    if let (Some(first), Some(last)) = (points.first(), points.last()) {
        for (column, a, b) in [
            ("typ", first.voltage.typ, last.voltage.typ),
            ("min", first.voltage.min, last.voltage.min),
            ("max", first.voltage.max, last.voltage.max),
        ] {
            if a != b {
                let message = format!("the first and last {column} offsets differ");
                diagnostics.push(Diagnostic::error(section.line, keyword, message));
            }
        }
    }
    let rows = points.iter().map(|point| (point.line, point.voltage));
    endpoints(keyword, rows, diagnostics);
    PulseSection {
        line: section.line,
        points,
    }
}

/// The endpoints of a submodel's clamp or pulse table: the first and last
/// rows state a typ value, and a min or max value unless the whole column is
/// `NA` (§6.2). The checker, which reports them for a `[Model]`, does not
/// read a submodel's tables.
fn endpoints<'a>(
    keyword: &'a str,
    rows: impl Iterator<Item = (usize, Corners)>,
    diagnostics: &mut Diagnostics<'a>,
) {
    let rows: Vec<_> = rows.collect();
    let (Some(&first), Some(&last)) = (rows.first(), rows.last()) else {
        return;
    };
    for (column, corner) in [
        ("typ", Corner::Typ),
        ("min", Corner::Min),
        ("max", Corner::Max),
    ] {
        let stated = corner == Corner::Typ || rows.iter().any(|r| r.1.get(corner).is_some());
        for (line, values) in [first, last] {
            if stated && values.get(corner).is_none() {
                let message = format!("the {column} value of an endpoint is NA");
                diagnostics.push(Diagnostic::error(line, keyword, message));
            }
        }
    }
}

impl<'a> ModelSection<'a> {
    fn set(&mut self, p: Parameter<'a>) -> Result<(), &'static str> {
        match p.name {
            "Model_type" => {
                let value = choice(
                    single(p.plain()?)?,
                    &MODEL_TYPES,
                    "unknown Model_type value",
                )?;
                assign(&mut self.model_type, value)
            }
            "Polarity" => {
                let value = choice(
                    single(p.plain()?)?,
                    &POLARITIES,
                    "expected Non-Inverting or Inverting",
                )?;
                assign(&mut self.polarity, value)
            }
            "Enable" => {
                let value = choice(
                    single(p.plain()?)?,
                    &ENABLES,
                    "expected Active-High or Active-Low",
                )?;
                assign(&mut self.enable, value)
            }
            "Vinl" => assign(&mut self.vinl, number(p.assigned()?)?),
            "Vinh" => assign(&mut self.vinh, number(p.assigned()?)?),
            "Vmeas" => assign(&mut self.vmeas, number(p.assigned()?)?),
            "Cref" => assign(&mut self.cref, number(p.assigned()?)?),
            "Rref" => assign(&mut self.rref, number(p.assigned()?)?),
            "Vref" => assign(&mut self.vref, number(p.assigned()?)?),
            "C_comp" => assign(&mut self.c_comp, corners(p.plain()?)?),
            "C_comp_pullup" => assign(&mut self.c_comp_pullup, corners(p.plain()?)?),
            "C_comp_pulldown" => assign(&mut self.c_comp_pulldown, corners(p.plain()?)?),
            "C_comp_power_clamp" => assign(&mut self.c_comp_power_clamp, corners(p.plain()?)?),
            "C_comp_gnd_clamp" => assign(&mut self.c_comp_gnd_clamp, corners(p.plain()?)?),
            _ => Err("unknown model parameter"),
        }
    }
}

fn pins<'a>(section: &Section<'a>, diagnostics: &mut Diagnostics<'a>) -> Vec<Pin<'a>> {
    section.require_rows(diagnostics);
    let columns: Vec<_> = section.argument.split_ascii_whitespace().collect();
    let valid = matches!(columns.as_slice(), ["signal_name", "model_name", ..])
        && (columns.len() == 2
            || (columns.len() == 5
                && ["R_pin", "L_pin", "C_pin"]
                    .iter()
                    .all(|c| columns[2..].contains(c))));
    if !valid {
        diagnostics.push(Diagnostic::error(
            section.line,
            section.keyword,
            "expected signal_name model_name and optional R_pin, L_pin, C_pin headers",
        ));
        return Vec::new();
    }
    let mut pins = Vec::new();
    for row in &section.rows {
        let mut fields = row.text.split_ascii_whitespace();
        let error = |message| Diagnostic::error(row.line, section.keyword, message);
        let (Some(name), Some(signal), Some(model)) = (fields.next(), fields.next(), fields.next())
        else {
            diagnostics.push(error("expected three columns or six with pin headers"));
            continue;
        };
        let remaining = fields.clone().count();
        if remaining != 0 && (remaining != 3 || columns.len() != 5) {
            diagnostics.push(error("expected three columns or six with pin headers"));
            continue;
        }
        for (text, max, reason) in [
            (name, PIN_NAME_LENGTH, "pin name exceeds 5 characters"),
            (signal, NAME_LENGTH, "signal name exceeds 40 characters"),
            (model, NAME_LENGTH, "model name exceeds 40 characters"),
        ] {
            if let Err(reason) = within_limit(text, max, reason) {
                diagnostics.push(error(reason));
            }
        }
        if pins.iter().any(|pin: &Pin<'a>| pin.name == name) {
            diagnostics.push(error("pin name repeated in this [Pin]"));
            continue;
        }
        let mut pin = Pin {
            line: row.line,
            name,
            signal,
            model,
            r_pin: None,
            l_pin: None,
            c_pin: None,
        };
        for (column, value) in columns[2..].iter().zip(fields) {
            let slot = match *column {
                "R_pin" => &mut pin.r_pin,
                "L_pin" => &mut pin.l_pin,
                _ => &mut pin.c_pin,
            };
            match optional_number(value) {
                Ok(number) => *slot = number,
                Err(reason) => diagnostics.push(error(reason)),
            }
        }
        pins.push(pin);
    }
    pins
}

/// A `[Diff Pin]` (§5): rows of `pin inv_pin vdiff tdelay_typ`, optionally
/// followed by `tdelay_min tdelay_max`, naming pins of the preceding `[Pin]`.
/// A pin belongs to at most one pair and may not use a reserved model. A row
/// that breaks a rule is reported and not kept.
fn diff_pins<'a>(
    section: &Section<'a>,
    pins: &[Pin<'a>],
    diagnostics: &mut Diagnostics<'a>,
) -> Vec<DiffPin<'a>> {
    section.require_rows(diagnostics);
    let columns: Vec<_> = section.argument.split_ascii_whitespace().collect();
    if columns != DIFF_COLUMNS && columns != DIFF_COLUMNS[..3] {
        diagnostics.push(Diagnostic::error(
            section.line,
            section.keyword,
            "expected inv_pin vdiff tdelay_typ and optional tdelay_min tdelay_max headers",
        ));
        return Vec::new();
    }
    let models: HashMap<_, _> = pins.iter().map(|pin| (pin.name, pin.model)).collect();
    let mut paired = HashSet::new();
    let mut pairs = Vec::new();
    for row in &section.rows {
        match diff_pin(row, columns.len(), &models) {
            Ok(pair) if paired.contains(pair.pin) || paired.contains(pair.inv_pin) => {
                diagnostics.push(Diagnostic::error(
                    row.line,
                    section.keyword,
                    "pin already belongs to a differential pair",
                ));
            }
            Ok(pair) => {
                paired.extend([pair.pin, pair.inv_pin]);
                pairs.push(pair);
            }
            Err(reason) => {
                diagnostics.push(Diagnostic::error(row.line, section.keyword, reason));
            }
        }
    }
    pairs
}

/// One row of a `[Diff Pin]` with `headers` column names on its keyword line.
/// `models` maps each declared pin to its model name.
fn diff_pin<'a>(
    row: &Row<'a>,
    headers: usize,
    models: &HashMap<&str, &str>,
) -> Result<DiffPin<'a>, &'static str> {
    let fields: Vec<_> = row.text.split_ascii_whitespace().collect();
    let (pin, inv_pin, vdiff, typ, min, max) = match fields[..] {
        [pin, inv_pin, vdiff, typ] => (pin, inv_pin, vdiff, typ, "NA", "NA"),
        [pin, inv_pin, vdiff, typ, min, max] if headers == DIFF_COLUMNS.len() => {
            (pin, inv_pin, vdiff, typ, min, max)
        }
        [_, _, _, _, _, _] => return Err("six columns need tdelay_min and tdelay_max headers"),
        _ => return Err("expected four or six columns"),
    };
    for name in [pin, inv_pin] {
        within_limit(name, PIN_NAME_LENGTH, "pin name exceeds 5 characters")?;
        let model = models.get(name).ok_or("pin is not declared in [Pin]")?;
        if RESERVED_MODELS
            .iter()
            .any(|word| word.eq_ignore_ascii_case(model))
        {
            return Err("pin has a reserved model name");
        }
    }
    if pin == inv_pin {
        return Err("a pin cannot pair with itself");
    }
    let value = |token| {
        within_limit(token, DIFF_NUMBER_LENGTH, "number exceeds 9 characters")?;
        optional_number(token)
    };
    let typ = value(typ)?.unwrap_or(0.0);
    Ok(DiffPin {
        line: row.line,
        pin,
        inv_pin,
        vdiff: value(vdiff)?.map_or(DIFF_THRESHOLD, f64::abs),
        tdelay_typ: typ,
        tdelay_min: value(min)?.unwrap_or(0.0),
        tdelay_max: value(max)?.unwrap_or(typ),
    })
}

/// One row of an `[Add Submodel]` (§6.1): a submodel name and its mode under
/// a top-level model of type `kind`, which the mode cannot conflict with.
fn added_submodel<'a>(
    row: &Row<'a>,
    kind: Option<&str>,
) -> Result<AddedSubmodelRow<'a>, &'static str> {
    let mut fields = row.text.split_ascii_whitespace();
    let (Some(name), Some(mode), None) = (fields.next(), fields.next(), fields.next()) else {
        return Err("expected a submodel name and mode");
    };
    Ok(AddedSubmodelRow {
        line: row.line,
        name,
        mode: submodel_mode(mode, kind)?,
    })
}

/// §6.1 `[Add Submodel]`: the mode `text` of a submodel under a model of
/// type `kind`. A model that never drives takes no `Driving` submodel, an
/// Open or Output type no `Non-Driving` one; without a `Model_type` the
/// conflict cannot be decided.
fn submodel_mode(text: &str, kind: Option<&str>) -> Result<SubmodelMode, &'static str> {
    let mode = match text {
        "Driving" => SubmodelMode::Driving,
        "Non-Driving" => SubmodelMode::NonDriving,
        "All" => SubmodelMode::All,
        _ => return Err("expected Driving, Non-Driving or All"),
    };
    let conflict = match (mode, kind) {
        (SubmodelMode::Driving, Some(kind)) if NEVER_DRIVES.contains(&kind) => {
            "Driving mode conflicts with an Input or Terminator model type"
        }
        (SubmodelMode::NonDriving, Some(kind)) if ALWAYS_DRIVES.contains(&kind) => {
            "Non-Driving mode conflicts with an Output or Open model type"
        }
        _ => return Ok(mode),
    };
    Err(conflict)
}
