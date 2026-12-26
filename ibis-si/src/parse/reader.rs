//! IBIS 7.2 §§3.3–4 (keyword hierarchy and header), 5 (component,
//! package, pin and selector), 6.1 and 9 (model statement and corners).

use super::lexer::{key, number, optional_number};
use super::{
    Component, Corners, Diagnostic, IbisFile, ModelSection, ModelSelector, Package, Pin, Section,
    Selection, Severity,
};

type Diagnostics<'a> = Vec<Diagnostic<'a>>;

fn assign<T>(slot: &mut Option<T>, value: T) -> Result<(), &'static str> {
    if slot.is_some() {
        return Err("duplicate declaration");
    }
    *slot = Some(value);
    Ok(())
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
    if !sections
        .first()
        .is_some_and(|s| key(s.keyword) == "ibis ver")
    {
        diagnostics.push(Diagnostic::error(
            1,
            "IBIS Ver",
            "expected [IBIS Ver] first",
        ));
    }
    for section in sections {
        let name = key(section.keyword);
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
                        Ok(())
                    }
                    "ibis ver" => Err("duplicate [IBIS Ver]"),
                    "file name" => assign(&mut file.file_name, argument),
                    _ => assign(&mut file.file_rev, argument),
                };
                if let Err(reason) = result {
                    diagnostics.push(error(reason));
                }
            }
            "date" | "source" | "notes" | "disclaimer" | "copyright" => file.metadata.push(section),
            "component" => {
                section.require_argument(diagnostics);
                let mut component = Component {
                    line,
                    name: argument,
                    ..Component::default()
                };
                section.parameters(diagnostics, |field, value| match field {
                    "si_location" => assign(&mut component.si_location, single(value)?),
                    "timing_location" => assign(&mut component.timing_location, single(value)?),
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
                let mut model = ModelSection {
                    line,
                    name: argument,
                    ..ModelSection::default()
                };
                section.parameters(diagnostics, |field, value| model.set(field, value));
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
        self.parameters(diagnostics, |field, value| match field {
            "r_pkg" => assign(&mut package.r_pkg, corners(value)?),
            "l_pkg" => assign(&mut package.l_pkg, corners(value)?),
            "c_pkg" => assign(&mut package.c_pkg, corners(value)?),
            _ => Err("unknown package parameter"),
        });
        package
    }

    fn selector(&self, diagnostics: &mut Diagnostics<'a>) -> ModelSelector<'a> {
        self.require_argument(diagnostics);
        self.require_rows(diagnostics);
        let mut entries = Vec::new();
        for row in &self.rows {
            if let Some((model, description)) = row.text.split_once([' ', '\t']) {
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
        mut set: impl FnMut(&str, &'a str) -> Result<(), &'static str>,
    ) {
        for row in &self.rows {
            let (field, value) = row
                .text
                .split_at(row.text.find([' ', '\t', '=']).unwrap_or(row.text.len()));
            let value = value.trim_start();
            let value = value.strip_prefix('=').unwrap_or(value).trim_start();
            if let Err(reason) = set(&field.to_ascii_lowercase(), value) {
                diagnostics.push(Diagnostic::error(
                    row.line,
                    self.keyword,
                    format!("{field}: {reason}"),
                ));
            }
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
    fn set(&mut self, field: &str, value: &'a str) -> Result<(), &'static str> {
        match field {
            "model_type" => assign(&mut self.model_type, single(value)?),
            "polarity" => assign(&mut self.polarity, single(value)?),
            "enable" => assign(&mut self.enable, single(value)?),
            "vinl" => assign(&mut self.vinl, number(value)?),
            "vinh" => assign(&mut self.vinh, number(value)?),
            "vmeas" => assign(&mut self.vmeas, number(value)?),
            "cref" => assign(&mut self.cref, number(value)?),
            "rref" => assign(&mut self.rref, number(value)?),
            "vref" => assign(&mut self.vref, number(value)?),
            "c_comp" => assign(&mut self.c_comp, corners(value)?),
            "c_comp_pullup" => assign(&mut self.c_comp_pullup, corners(value)?),
            "c_comp_pulldown" => assign(&mut self.c_comp_pulldown, corners(value)?),
            "c_comp_power_clamp" => assign(&mut self.c_comp_power_clamp, corners(value)?),
            "c_comp_gnd_clamp" => assign(&mut self.c_comp_gnd_clamp, corners(value)?),
            _ => Err("unknown model parameter"),
        }
    }
}

fn pins<'a>(section: &Section<'a>, diagnostics: &mut Diagnostics<'a>) -> Vec<Pin<'a>> {
    section.require_rows(diagnostics);
    let header = section.argument.to_ascii_lowercase();
    let columns: Vec<_> = header.split_ascii_whitespace().collect();
    let valid = matches!(columns.as_slice(), ["signal_name", "model_name", ..])
        && (columns.len() == 2
            || (columns.len() == 5
                && ["r_pin", "l_pin", "c_pin"]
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
                "r_pin" => &mut pin.r_pin,
                "l_pin" => &mut pin.l_pin,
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
