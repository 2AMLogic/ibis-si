//! IBIS 7.2 §§3.3–4 (keyword hierarchy and header), 5 (component,
//! package, pin and selector), 6.1 and 9 (model statement and corners).

use super::lexer::{number, optional_number};
use super::{
    Component, Corners, Diagnostic, IbisFile, ModelSection, ModelSelector, Package, Pin, Section,
    Selection, Severity,
};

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
/// manufacturer, model and selector names, to this many characters.
const NAME_LENGTH: usize = 40;
/// §5 `[Pin]`: "5 characters max".
const PIN_NAME_LENGTH: usize = 5;

/// §5: the allowed values of `Si_location` and `Timing_location`.
const LOCATIONS: [&str; 2] = ["Die", "Pin"];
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

fn assign<T>(slot: &mut Option<T>, value: T) -> Result<(), &'static str> {
    if slot.is_some() {
        return Err("duplicate declaration");
    }
    *slot = Some(value);
    Ok(())
}

/// A name longer than `max` characters is rejected with `reason` (§§4–6.1).
fn within_limit(text: &str, max: usize, reason: &'static str) -> Result<(), &'static str> {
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
}

pub(super) fn read<'a>(sections: Vec<Section<'a>>, file: &mut IbisFile<'a>) {
    let mut owner = Owner::File;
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
        let error = |message| Diagnostic::error(line, section.keyword, message);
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
                section.require_argument(diagnostics);
                if let Err(reason) =
                    within_limit(argument, NAME_LENGTH, "name exceeds 40 characters")
                {
                    diagnostics.push(error(reason));
                }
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
            }
            "manufacturer" | "package" | "pin" => {
                let Owner::Component(index) = owner else {
                    diagnostics.push(error("expected a preceding [Component]"));
                    continue;
                };
                let component = &mut file.components[index];
                let result = match name.as_str() {
                    "manufacturer" => {
                        section.require_argument(diagnostics);
                        if let Err(reason) =
                            within_limit(argument, NAME_LENGTH, "name exceeds 40 characters")
                        {
                            diagnostics.push(error(reason));
                        }
                        section.reject_rows(diagnostics);
                        assign(&mut component.manufacturer, argument)
                    }
                    "package" => assign(&mut component.package, section.package(diagnostics)),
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
            "model selector" => {
                owner = Owner::File;
                file.model_selectors.push(section.selector(diagnostics));
            }
            "model" => {
                section.require_argument(diagnostics);
                if let Err(reason) =
                    within_limit(argument, NAME_LENGTH, "name exceeds 40 characters")
                {
                    diagnostics.push(error(reason));
                }
                let mut model = ModelSection {
                    line,
                    name: argument,
                    ..ModelSection::default()
                };
                section.parameters(diagnostics, |p| model.set(p));
                owner = Owner::Model(file.models.len());
                file.models.push(model);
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
            "end" => section.reject_argument(diagnostics),
            _ => {
                diagnostics.push(Diagnostic {
                    severity: Severity::Warning,
                    line,
                    keyword: section.keyword,
                    message: "unsupported keyword, retained as text".into(),
                });
                file.unknown.push(section);
            }
        }
    }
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
        self.require_argument(diagnostics);
        if let Err(reason) = within_limit(self.argument, NAME_LENGTH, "name exceeds 40 characters")
        {
            diagnostics.push(Diagnostic::error(self.line, self.keyword, reason));
        }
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

    fn require_argument(&self, diagnostics: &mut Diagnostics<'a>) {
        if self.argument.is_empty() {
            diagnostics.push(Diagnostic::error(
                self.line,
                self.keyword,
                "missing keyword argument",
            ));
        }
    }

    fn reject_argument(&self, diagnostics: &mut Diagnostics<'a>) {
        if !self.argument.is_empty() {
            diagnostics.push(Diagnostic::error(
                self.line,
                self.keyword,
                "unexpected keyword argument",
            ));
        }
    }

    fn reject_rows(&self, diagnostics: &mut Diagnostics<'a>) {
        for row in &self.rows {
            diagnostics.push(Diagnostic::error(
                row.line,
                self.keyword,
                "unexpected data row",
            ));
        }
    }

    fn parameters(
        &self,
        diagnostics: &mut Diagnostics<'a>,
        mut set: impl FnMut(Parameter<'a>) -> Result<(), &'static str>,
    ) {
        for row in &self.rows {
            let (name, rest) = row
                .text
                .split_at(row.text.find([' ', '\t', '=']).unwrap_or(row.text.len()));
            let rest = rest.trim_start();
            let (equals, value) = match rest.strip_prefix('=') {
                Some(value) => (true, value),
                None => (false, rest),
            };
            let parameter = Parameter {
                name,
                value: value.trim_start(),
                equals,
            };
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

fn corners(value: &str) -> Result<Corners, &'static str> {
    let mut fields = value.split_ascii_whitespace();
    let typ =
        number(fields.next().unwrap_or_default()).map_err(|_| "expected a numeric typ value")?;
    let (Some(min), Some(max), None) = (fields.next(), fields.next(), fields.next()) else {
        return Err("expected typ, min and max columns");
    };
    Ok(Corners {
        typ: Some(typ),
        min: optional_number(min)?,
        max: optional_number(max)?,
    })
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
