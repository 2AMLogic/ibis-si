//! Structural reader for the IBIS Open Forum's [IBIS 7.2](https://ibis.org/ver7.2/ver7_2.pdf),
//! §§3.2–4 (syntax, hierarchy and header), 5 (components and selectors),
//! 6.1 (model attributes, voltage references and tables) and 7 (package
//! models).
//!
//! [`parse`] borrows names and text from the input. It checks the file
//! envelope and the syntax of supported sections:
//!
//! - `[IBIS Ver]` names a version the specification lists, 1.0 to 8.0 (§4;
//!   the list is §2 of [IBIS 8.0](https://ibis.org/ver8.0/ver8_0.pdf)).
//!   Every version is then read with the same keywords.
//! - Component, manufacturer, model and selector names and the `[Date]`
//!   argument have at most 40 characters, pin names at most 5, and a pin
//!   name is not repeated within a `[Pin]` (§§4, 5 and 6.1).
//! - A `[Diff Pin]` lists `inv_pin vdiff tdelay_typ`, and optionally both
//!   `tdelay_min` and `tdelay_max`. Its rows have four columns, or six under
//!   the longer header, with numbers of at most 9 characters. Both pins are
//!   declared by the component's preceding `[Pin]` (§5). As project rules,
//!   neither has a reserved model and no pin is in two rows.
//! - Sub-parameter names and values are case-sensitive (§3.2 rule 1).
//!   `Vinh`, `Vinl`, `Vmeas`, `Cref`, `Rref` and `Vref` are written
//!   `name = value`; the other sub-parameters take no `=` (§§5 and 6.1).
//! - `Model_type`, `Polarity` and `Enable` take the values §6.1 lists;
//!   `Si_location` and `Timing_location` are `Die` or `Pin` (§5).
//! - The four I-V tables hold 2 to 100 rows of `voltage typ min max`, and
//!   `[Rising Waveform]` and `[Falling Waveform]` 2 to 1000 rows of
//!   `time typ min max`, at most 100 of an edge in a `[Model]` (§6.1). The
//!   voltage and time are numbers. `NA` is `None` in any other column; an
//!   `NA` endpoint is left to the checker. An I-V voltage keeps its
//!   keyword's own reference, as [`crate::model`] stores it.
//! - A waveform gives `R_fixture` and `V_fixture` before its first row.
//!   `V_fixture_min`, `V_fixture_max`, `R_dut`, `C_dut`, `L_dut`,
//!   `C_fixture` and `L_fixture` are optional; each is written
//!   `name = value`, and `NA` in an optional one is absent. A `[Ramp]`
//!   gives `dV/dt_r` and `dV/dt_f` as typ, min and max positive
//!   `voltage/time` rates, and may give `R_load = ohms`.
//! - Each table keyword is read once under its `[Model]`. A `[Submodel]`
//!   and the tables that follow it are kept as text and belong to no model.
//!   (§6.2) is read with its `Submodel_type`, `[Submodel Spec]`, clamp
//!   tables and pulse tables, and the `[Add Submodel]` rows of a `[Model]`
//!   name one. Its other tables are kept as text.
//! - A `[Define Package Model]` (§7) gives its pins under `[Pin Numbers]`
//!   and its resistance, inductance and capacitance matrices under
//!   `[Model Data]`, each read from `Full_matrix`, `Banded_matrix`
//!   (circling back or not) or `Sparse_matrix` data and completed by
//!   symmetry. A definition that lacks a required keyword, or a matrix
//!   whose rows do not fit its format or its pins, is an error on its
//!   line. A model that describes its stubs in sections under
//!   `[Number Of Sections]` is kept, with a warning and no matrices. A
//!   keyword the reader does not know ends no definition, as it ends no
//!   component.
//!
//! [`IbisFile::violations`] lists what the file lacks of the items §§4 to 6.1
//! require, and the `[Pin]`, `[Model Selector]` and `[Add Submodel]` entries
//! that name no model or submodel, and what a bus hold or fall back
//! submodel lacks or may not hold (§6.2). A violation is not a
//! [`Diagnostic`]:
//! [`parse`] still returns the file. It does not require a `[Component]` or a
//! `[Model]`, and it leaves version-specific keyword sets and electrical
//! checks to later stages.
//! A [`ModelSection`] records what the file says, with line numbers,
//! including unavailable corners. [`ModelSection::model`] is the
//! [`crate::model::Model`] the checker reads; [`IbisFile::check`] runs the
//! checker on every model and adds the line of each finding and skip.
//! [`IbisFile::package`] resolves a pin's package for [`crate::link`] in
//! the order of precedence of §7.2: the diagonals of the matrices of the
//! component's `[Package Model]` for a pin the model lists, else the
//! pin's `[Pin]` values and the component's `[Package]`. The result says
//! which gave the values, and that the coupling between pins is left out.
//! A component with `[Pin Mapping]` or `[Interconnect Model Group]` is
//! refused, as is a `[Package Model]` the file does not define, or defines
//! in a form that is not read.
//!
//! All lists are complete in memory. JSON serialization previews the first
//! [`MAX_ITEMS`] entries of each list and includes its total and limit.

mod lexer;
mod package;
mod reader;
mod require;

use crate::check::{check_model, DrivenState, Edge, Finding, Skip, Subject, TableKind};
use crate::model::{
    AddedSubmodel, Corner, Corners, Fixture, IvPoint, Model, ModelType, PulseTable, Ramp, Submodel,
    SubmodelMode, SubmodelType, UnresolvedSubmodel, Waveform, WaveformPoint,
};
use serde::{Serialize, Serializer};
use std::fmt;

/// Maximum number of items per list in an inspection, including nested lists.
pub const MAX_ITEMS: usize = 16;

#[derive(Serialize)]
struct Preview<'a, T> {
    total: usize,
    limit: usize,
    items: &'a [T],
}

impl<'a, T> Preview<'a, T> {
    fn new(items: &'a [T], total: usize) -> Self {
        Self {
            total,
            limit: MAX_ITEMS,
            items: &items[..items.len().min(MAX_ITEMS)],
        }
    }
}

fn preview<T: Serialize, S: Serializer>(items: &[T], serializer: S) -> Result<S::Ok, S::Error> {
    Preview::new(items, items.len()).serialize(serializer)
}

/// Read an ASCII .ibs file. Errors include the partial file and all diagnostics.
/// Unsupported keywords alone produce warnings and a successful result.
///
/// ```
/// use ibis_si::parse::parse;
///
/// let input = include_bytes!("../../tests/fixtures/board.ibs");
/// let file = parse(input).unwrap();
/// let pin = &file.components[0].pins[0];
/// assert_eq!(pin.model, file.model_selectors[0].name);
/// assert_eq!(file.models[0].voltage_range.unwrap().typ, Some(3.3));
/// ```
pub fn parse(input: &[u8]) -> Result<IbisFile<'_>, ParseError<'_>> {
    let mut file = IbisFile::default();
    let sections = lexer::sections(input, &mut file.diagnostics);
    reader::read(sections, &mut file);
    file.diagnostics.sort_by_key(|d| d.line);
    if file
        .diagnostics
        .iter()
        .any(|d| d.severity == Severity::Error)
    {
        Err(ParseError {
            partial: Box::new(file),
        })
    } else {
        Ok(file)
    }
}

#[derive(Debug, Default, PartialEq, Serialize)]
pub struct IbisFile<'a> {
    pub version: &'a str,
    pub file_name: Option<&'a str>,
    pub file_rev: Option<&'a str>,
    /// Free-form header sections such as `[Notes]` and `[Copyright]`.
    #[serde(serialize_with = "preview")]
    pub metadata: Vec<Section<'a>>,
    #[serde(serialize_with = "preview")]
    pub components: Vec<Component<'a>>,
    #[serde(serialize_with = "preview")]
    pub model_selectors: Vec<ModelSelector<'a>>,
    /// The `[Submodel]` sections (§6.2) in file order.
    #[serde(serialize_with = "preview")]
    pub submodels: Vec<SubmodelSection<'a>>,
    #[serde(serialize_with = "preview")]
    pub models: Vec<ModelSection<'a>>,
    /// The `[Define Package Model]` blocks (§7) in file order.
    #[serde(serialize_with = "preview")]
    pub package_models: Vec<PackageModel<'a>>,
    #[serde(serialize_with = "preview")]
    pub unknown: Vec<Section<'a>>,
    #[serde(serialize_with = "preview")]
    pub diagnostics: Vec<Diagnostic<'a>>,
    /// Missing required items and unknown model names, in line order, as
    /// [`parse`] found them.
    #[serde(serialize_with = "preview")]
    pub violations: Vec<Violation<'a>>,
}

impl IbisFile<'_> {
    /// Checks every model in file order with [`check_model`] and adds the
    /// line each finding and skip reports, as [`ModelSection::line_of`]
    /// gives it. The lists are then sorted by line. Each model contributes
    /// at most [`crate::check::MAX_FINDINGS`] entries to a list, while
    /// `total` counts them all.
    pub fn check(&self) -> Check {
        let mut check = Check::default();
        for section in &self.models {
            let report = check_model(&section.model(&self.submodels));
            check.findings.total += report.total_findings;
            check
                .findings
                .items
                .extend(report.findings.into_iter().map(|item| WithLine {
                    line: section.line_of(item.subject, item.index),
                    item,
                }));
            check.skipped.total += report.total_skipped;
            check
                .skipped
                .items
                .extend(report.skipped.into_iter().map(|item| WithLine {
                    line: section.line_of(item.subject, None),
                    item,
                }));
        }
        check.findings.items.sort_by_key(|entry| entry.line);
        check.skipped.items.sort_by_key(|entry| entry.line);
        check
    }
}

/// What [`IbisFile::check`] reports on every model of a file.
#[derive(Debug, Default, PartialEq, Serialize)]
pub struct Check {
    #[serde(serialize_with = "capped")]
    pub findings: Capped<WithLine<Finding>>,
    #[serde(serialize_with = "capped")]
    pub skipped: Capped<WithLine<Skip>>,
}

/// A list that holds fewer items than its `total` when a cap applies.
#[derive(Debug, PartialEq, Serialize)]
pub struct Capped<T> {
    pub total: usize,
    pub items: Vec<T>,
}

impl<T> Default for Capped<T> {
    fn default() -> Self {
        Self {
            total: 0,
            items: Vec::new(),
        }
    }
}

/// A checker finding or skip with the one-based line it reports.
#[derive(Debug, PartialEq, Serialize)]
pub struct WithLine<T> {
    pub line: usize,
    #[serde(flatten)]
    pub item: T,
}

fn capped<T: Serialize, S: Serializer>(list: &Capped<T>, serializer: S) -> Result<S::Ok, S::Error> {
    Preview::new(&list.items, list.total).serialize(serializer)
}

#[derive(Debug)]
pub struct ParseError<'a> {
    pub partial: Box<IbisFile<'a>>,
}

impl fmt::Display for ParseError<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if let Some(d) = self
            .partial
            .diagnostics
            .iter()
            .find(|d| d.severity == Severity::Error)
        {
            write!(f, "line {} [{}] {}", d.line, d.keyword, d.message)
        } else {
            f.write_str("invalid IBIS file")
        }
    }
}

impl std::error::Error for ParseError<'_> {}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Severity {
    Warning,
    Error,
}

#[derive(Debug, PartialEq, Serialize)]
pub struct Diagnostic<'a> {
    pub severity: Severity,
    /// One-based physical line. File-level errors use 'file' as the keyword.
    pub line: usize,
    pub keyword: &'a str,
    pub message: String,
}

impl<'a> Diagnostic<'a> {
    fn error(line: usize, keyword: &'a str, message: impl Into<String>) -> Self {
        Self {
            severity: Severity::Error,
            line,
            keyword,
            message: message.into(),
        }
    }
}

/// A requirement of IBIS 7.2 that the file does not meet.
#[derive(Debug, PartialEq, Serialize)]
pub struct Violation<'a> {
    /// One-based physical line. A missing item reports the `[Component]` or
    /// `[Model]` line that should hold it, or line 1 for a file-level one.
    /// An unknown model reports its `[Pin]` or `[Model Selector]` row.
    pub line: usize,
    pub kind: ViolationKind,
    /// The missing keyword, in brackets, or sub-parameter; the model or
    /// submodel name that no `[Model]` or `[Submodel]` has.
    pub item: &'a str,
    /// The component, model, selector or submodel concerned; `None` for the file.
    pub owner: Option<&'a str>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum ViolationKind {
    Missing,
    UnknownModel,
    /// An `[Add Submodel]` row names no `[Submodel]` of the file.
    UnknownSubmodel,
    /// A `[Submodel]` states something its `Submodel_type` does not permit
    /// beside what else it states (§6.2).
    NotPermitted,
}

/// Text of an untyped section, stripped of comments and surrounding whitespace.
#[derive(Debug, PartialEq, Serialize)]
pub struct Section<'a> {
    pub line: usize,
    pub keyword: &'a str,
    pub argument: &'a str,
    #[serde(serialize_with = "preview")]
    pub rows: Vec<Row<'a>>,
}

#[derive(Debug, PartialEq, Serialize)]
pub struct Row<'a> {
    pub line: usize,
    pub text: &'a str,
}

/// A value and the one-based line it was read from.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Located<T> {
    pub line: usize,
    pub value: T,
}

/// One row of an I-V table: the voltage in the keyword's own reference and
/// the current into the component, `NA` as `None`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct IvRow {
    pub line: usize,
    pub voltage: f64,
    pub current: Corners,
}

/// A `[Pullup]`, `[Pulldown]`, `[GND Clamp]` or `[POWER Clamp]` table,
/// rows in file order.
#[derive(Debug, PartialEq, Serialize)]
pub struct IvSection {
    pub line: usize,
    #[serde(serialize_with = "preview")]
    pub rows: Vec<IvRow>,
}

/// A `[Ramp]`: the rates in volts per second, `NA` as `None`, and `R_load`
/// in ohms.
#[derive(Debug, PartialEq, Serialize)]
pub struct RampSection {
    pub line: usize,
    pub dv_dt_r: Located<Corners>,
    pub dv_dt_f: Located<Corners>,
    pub r_load: Option<Located<f64>>,
}

/// The fixture of a waveform: `R_fixture` in ohms, the voltages in volts,
/// `R_dut` in ohms, inductances in henries and capacitances in farads. An
/// absent or `NA` optional value is `None`.
#[derive(Debug, PartialEq, Serialize)]
pub struct FixtureSection {
    pub r_fixture: Located<f64>,
    pub v_fixture: Located<f64>,
    /// `V_fixture_min`; `v_fixture` applies to the min corner if absent.
    pub v_fixture_min: Option<Located<f64>>,
    /// `V_fixture_max`; `v_fixture` applies to the max corner if absent.
    pub v_fixture_max: Option<Located<f64>>,
    pub r_dut: Option<Located<f64>>,
    pub c_dut: Option<Located<f64>>,
    pub l_dut: Option<Located<f64>>,
    pub c_fixture: Option<Located<f64>>,
    pub l_fixture: Option<Located<f64>>,
}

/// One row of a V-T table: the time in seconds and the voltage at the
/// measurement node, `NA` as `None`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct WaveformRow {
    pub line: usize,
    pub time: f64,
    pub voltage: Corners,
}

/// A `[Rising Waveform]` or `[Falling Waveform]`, points in file order.
#[derive(Debug, PartialEq, Serialize)]
pub struct WaveformSection {
    pub line: usize,
    pub fixture: FixtureSection,
    #[serde(serialize_with = "preview")]
    pub points: Vec<WaveformRow>,
}

/// A `[GND Pulse Table]` or `[POWER Pulse Table]` of a submodel (§6.2):
/// rows of `time V(typ) V(min) V(max)`, the offset in the keyword's own
/// sign, points in file order.
#[derive(Debug, PartialEq, Serialize)]
pub struct PulseSection {
    pub line: usize,
    #[serde(serialize_with = "preview")]
    pub points: Vec<WaveformRow>,
}

/// A `[Submodel Spec]` (§6.2): `V_trigger_r`, `V_trigger_f` and `Off_delay`
/// as typ, min and max, where `NA` in the min or max column stands for the
/// typ value.
#[derive(Debug, Default, PartialEq, Serialize)]
pub struct SpecSection {
    pub line: usize,
    pub v_trigger_r: Option<Located<Corners>>,
    pub v_trigger_f: Option<Located<Corners>>,
    pub off_delay: Option<Located<Corners>>,
}

/// One `[Add Submodel]` row (§6.1): the submodel's name and its mode.
#[derive(Debug, PartialEq, Serialize)]
pub struct AddedSubmodelRow<'a> {
    pub line: usize,
    pub name: &'a str,
    pub mode: SubmodelMode,
}

/// A `[Submodel]` (§6.2): its type, its specification and the tables of a
/// dynamic clamp, with line numbers. The other tables a bus hold or a fall
/// back submodel may hold are kept as text in [`IbisFile::unknown`].
#[derive(Debug, Default, PartialEq, Serialize)]
pub struct SubmodelSection<'a> {
    pub line: usize,
    pub name: &'a str,
    pub submodel_type: Option<&'a str>,
    pub spec: Option<SpecSection>,
    pub gnd_clamp: Option<IvSection>,
    pub power_clamp: Option<IvSection>,
    pub gnd_pulse: Option<PulseSection>,
    pub power_pulse: Option<PulseSection>,
}

impl SubmodelSection<'_> {
    /// The line of the submodel's `[Submodel]` keyword or of the table
    /// `kind` names: a clamp table or, for a pulse table, the pulse of the
    /// same clamp.
    pub fn line_of(&self, kind: TableKind) -> usize {
        match kind {
            TableKind::GndClamp => self
                .gnd_clamp
                .as_ref()
                .map_or(self.line, |table| table.line),
            TableKind::PowerClamp => self
                .power_clamp
                .as_ref()
                .map_or(self.line, |table| table.line),
            _ => self.line,
        }
    }

    /// The [`Submodel`] that [`crate::buffer`] reads, as the file states it;
    /// `None` without a `Submodel_type` the specification lists.
    pub fn submodel(&self) -> Option<Submodel> {
        let table = |section: &Option<IvSection>| {
            section.as_ref().map(|table| {
                table
                    .rows
                    .iter()
                    .map(|row| IvPoint {
                        voltage: row.voltage,
                        current: row.current,
                    })
                    .collect()
            })
        };
        let pulse = |section: &Option<PulseSection>| {
            section.as_ref().map(|table| {
                table
                    .points
                    .iter()
                    .map(|point| WaveformPoint {
                        time: point.time,
                        voltage: point.voltage,
                    })
                    .collect::<PulseTable>()
            })
        };
        Submodel {
            name: self.name.to_owned(),
            kind: SubmodelType::of(self.submodel_type)?,
            v_trigger_r: self
                .spec
                .as_ref()
                .and_then(|s| s.v_trigger_r)
                .map(|v| v.value),
            v_trigger_f: self
                .spec
                .as_ref()
                .and_then(|s| s.v_trigger_f)
                .map(|v| v.value),
            gnd_clamp: table(&self.gnd_clamp),
            power_clamp: table(&self.power_clamp),
            gnd_pulse: pulse(&self.gnd_pulse),
            power_pulse: pulse(&self.power_pulse),
        }
        .into()
    }
}

#[derive(Debug, Default, PartialEq, Serialize)]
pub struct Component<'a> {
    pub line: usize,
    pub name: &'a str,
    pub si_location: Option<&'a str>,
    pub timing_location: Option<&'a str>,
    pub manufacturer: Option<&'a str>,
    pub package: Option<Package>,
    /// The `[Package Model]` keyword: its line and the name of the package
    /// model it gives (§5). Section 7.2 ranks the model above `[Package]`
    /// and `[Pin]`; [`IbisFile::package`] resolves the name.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub package_model: Option<Located<&'a str>>,
    /// The `[Pin Mapping]` or `[Interconnect Model Group]` keyword with its
    /// line, when the component has one. Both hand the package to a model
    /// the reader does not read, which §7.2 ranks above every other form.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub interconnect: Option<Located<&'a str>>,
    /// The line of a `[Circuit Call]`, which connects pins to an
    /// `[External Circuit]` the reader does not read.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub circuit_call: Option<usize>,
    #[serde(serialize_with = "preview")]
    pub pins: Vec<Pin<'a>>,
    /// The `[Diff Pin]` pairs in file order, empty without the keyword.
    #[serde(serialize_with = "preview")]
    pub diff_pins: Vec<DiffPin<'a>>,
}

/// The package between a pin and its die for [`crate::link`], and where its
/// values come from.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct PinPackage<'a> {
    /// The values, in SI units.
    pub values: crate::link::Package,
    /// The package description that gave them.
    pub origin: PackageOrigin<'a>,
}

/// The package description that gave a [`PinPackage`] its values (IBIS 7.2
/// §7.2, which ranks the forms in this order).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum PackageOrigin<'a> {
    /// The pin's own `R_pin`, `L_pin` or `C_pin` where it states one, else
    /// the component's `[Package]`.
    Lumped,
    /// The diagonals of the matrices of the package model `name` (§7): the
    /// pin is listed in its `[Pin Numbers]`. The coupling between pins
    /// that the matrices state off the diagonal is left out; `coupled`
    /// says whether they state any.
    Model { name: &'a str, coupled: bool },
}

impl<'a> IbisFile<'a> {
    /// The package between `pin` of `component` and its die in `corner`,
    /// for [`crate::link`]. The first of these that applies gives every
    /// value (IBIS 7.2 §7.2):
    ///
    /// - The component's `[Package Model]`, when the file defines it with
    ///   `[Model Data]` (§7), gives a pin it lists the diagonals of its
    ///   matrices in every corner alike: `L_ii` in series, `C_ii` from the
    ///   pin to ground and `R_ii` in series, zero without a
    ///   `[Resistance Matrix]`. The coupling between pins is left out, and
    ///   the result's [`PinPackage::origin`] says so. A pin the model does
    ///   not list takes its values as without a package model.
    /// - The pin's own `R_pin`, `L_pin` or `C_pin` where it states one,
    ///   else the same parameter of the component's `[Package]` in the
    ///   column of the corner, typ with [`Corner::Typ`], min with
    ///   [`Corner::Min`] and max with [`Corner::Max`] (§5: the `[Pin]`
    ///   values override the defaults, and `NA` in columns 4 to 6 keeps
    ///   them; the `[Package]` columns are typ, min and max). A parameter
    ///   neither states is zero: the specification gives no default for
    ///   it. `NA` in the corner's column is not read as zero, and typ is
    ///   not substituted.
    ///
    /// A value that is negative or not finite is [`PackageError::Invalid`].
    /// A component with `[Pin Mapping]` or `[Interconnect Model Group]` is
    /// refused, since the model it names is not read and ranks above the
    /// rest; so is a `[Package Model]` the file does not define, or that
    /// describes its stubs in sections under `[Number Of Sections]`.
    pub fn package(
        &self,
        component: &Component<'a>,
        pin: &Pin<'_>,
        corner: Corner,
    ) -> Result<PinPackage<'a>, PackageError<'a>> {
        if let Some(keyword) = &component.interconnect {
            return Err(PackageError::Interconnect {
                line: keyword.line,
                keyword: keyword.value,
            });
        }
        let lumped =
            || lumped(component, pin, corner).map(|values| (values, PackageOrigin::Lumped));
        let (values, origin) = match &component.package_model {
            None => lumped()?,
            Some(named) => {
                let model = self
                    .package_models
                    .iter()
                    .find(|model| model.name == named.value)
                    .ok_or(PackageError::UndefinedModel {
                        line: named.line,
                        name: named.value,
                    })?;
                let unsupported = || PackageError::UnsupportedModel {
                    line: model
                        .sections
                        .as_ref()
                        .map_or(model.line, |sections| sections.line),
                    name: model.name,
                };
                let data = model.data.as_ref().ok_or_else(unsupported)?;
                match model.pin(pin.name) {
                    None => lumped()?,
                    Some(index) => {
                        let [r_ohm, l_h, c_f] = data.diagonal(index).ok_or_else(unsupported)?;
                        (
                            crate::link::Package { r_ohm, l_h, c_f },
                            PackageOrigin::Model {
                                name: model.name,
                                coupled: data.coupled,
                            },
                        )
                    }
                }
            }
        };
        if [values.r_ohm, values.l_h, values.c_f]
            .into_iter()
            .all(|x| x.is_finite() && x >= 0.0)
        {
            Ok(PinPackage { values, origin })
        } else {
            Err(PackageError::Invalid)
        }
    }

    /// The [`Self::package`] of each pin of `pair` in `corner`, the
    /// non-inverting pin first.
    pub fn diff_pin_packages(
        &self,
        component: &Component<'a>,
        pair: &DiffPin<'_>,
        corner: Corner,
    ) -> Result<[PinPackage<'a>; 2], PackageError<'a>> {
        let package = |name: &str| {
            let pin = component
                .pins
                .iter()
                .find(|pin| pin.name == name)
                .ok_or(PackageError::UnknownPin)?;
            self.package(component, pin, corner)
        };
        Ok([package(pair.pin)?, package(pair.inv_pin)?])
    }
}

/// The package from the pin's own values and the component's `[Package]`
/// (§5), the two forms §7.2 ranks below a package model. The error borrows
/// nothing; its lifetime is the caller's to choose.
fn lumped<'e>(
    component: &Component<'_>,
    pin: &Pin<'_>,
    corner: Corner,
) -> Result<crate::link::Package, PackageError<'e>> {
    let unstated = Package::default();
    let package = component.package.as_ref().unwrap_or(&unstated);
    let resolve =
        |pin: Option<f64>, package: Option<Corners>, name: &'static str| match (pin, package) {
            (Some(value), _) => Ok(value),
            (None, None) => Ok(0.0),
            (None, Some(corners)) => corners.get(corner).ok_or(PackageError::Missing {
                parameter: name,
                corner,
            }),
        };
    let r_ohm = resolve(pin.r_pin, package.r_pkg, "R_pkg")?;
    let l_h = resolve(pin.l_pin, package.l_pkg, "L_pkg")?;
    let c_f = resolve(pin.c_pin, package.c_pkg, "C_pkg")?;
    Ok(crate::link::Package { r_ohm, l_h, c_f })
}

impl DiffPin<'_> {
    /// The launch delay of `pin` relative to `inv_pin` in `corner`, in
    /// seconds: the typ, min or max column.
    pub fn tdelay(&self, corner: Corner) -> f64 {
        match corner {
            Corner::Typ => self.tdelay_typ,
            Corner::Min => self.tdelay_min,
            Corner::Max => self.tdelay_max,
        }
    }
}

/// Why a pin's package cannot be read for the link.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum PackageError<'a> {
    /// The component has `[keyword]` on `line`: `[Pin Mapping]` or
    /// `[Interconnect Model Group]`, which the reader does not read and
    /// which §7.2 ranks above `[Package]`, `[Pin]` and `[Package Model]`.
    Interconnect { line: usize, keyword: &'a str },
    /// The `[Package Model]` on `line` names `name`, which no
    /// `[Define Package Model]` of the file defines. External `.pkg` files
    /// are not read.
    UndefinedModel { line: usize, name: &'a str },
    /// The package model `name` describes its stubs in sections under
    /// `[Number Of Sections]` on `line`, or lacks its matrices, so the
    /// reader has no entries to take its values from.
    UnsupportedModel { line: usize, name: &'a str },
    /// `[Package]` states the parameter, but its column in the corner is `NA`.
    Missing {
        parameter: &'static str,
        corner: Corner,
    },
    /// A value is negative or not finite.
    Invalid,
    /// A pin of the pair is not in the component's `[Pin]` list.
    UnknownPin,
}

impl fmt::Display for PackageError<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Interconnect { line, keyword } => write!(
                f,
                "the component has [{keyword}] on line {line}, which overrides [Package], [Pin] and [Package Model] and is not read"
            ),
            Self::UndefinedModel { line, name } => write!(
                f,
                "the [Package Model] on line {line} names {name:?}, which no [Define Package Model] of the file defines; external .pkg files are not read"
            ),
            Self::UnsupportedModel { line, name } => write!(
                f,
                "the package model {name:?} describes its stubs in sections or lacks its matrices (line {line}), which is not read"
            ),
            Self::Missing { parameter, corner } => {
                write!(f, "{parameter} is NA in the {corner:?} corner")
            }
            Self::Invalid => f.write_str("a package value is negative or not finite"),
            Self::UnknownPin => f.write_str("a pin of the pair is not in [Pin]"),
        }
    }
}

impl std::error::Error for PackageError<'_> {}

/// A `[Define Package Model]` (§7): the pins it models and its data.
#[derive(Debug, Default, PartialEq, Serialize)]
pub struct PackageModel<'a> {
    pub line: usize,
    pub name: &'a str,
    pub manufacturer: Option<&'a str>,
    pub oem: Option<&'a str>,
    pub description: Option<&'a str>,
    /// The pins under `[Pin Numbers]`, the first the lowest. The row and
    /// the column `i` (from zero) of each matrix belong to the pin at `i`.
    #[serde(serialize_with = "preview")]
    pub pins: Vec<Located<&'a str>>,
    /// The matrices under `[Model Data]`, once both required ones are read.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub data: Option<PackageMatrices>,
    /// The `[Number Of Sections]` keyword and its argument: the stubs are
    /// then described in sections under `[Pin Numbers]`, which this reader
    /// does not read.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sections: Option<Located<usize>>,
}

impl PackageModel<'_> {
    /// The index of the pin named `name` in `[Pin Numbers]`, from zero.
    pub fn pin(&self, name: &str) -> Option<usize> {
        self.pins.iter().position(|pin| pin.value == name)
    }
}

/// The resistance, inductance and capacitance matrices of a `[Model Data]`
/// (§7): symmetric, with a row and a column for each pin of the model's
/// `[Pin Numbers]`, in ohms, henries and farads. The capacitances are
/// Maxwell capacitances, their off-diagonal entries negative.
#[derive(Debug, PartialEq, Serialize)]
pub struct PackageMatrices {
    /// `[Resistance Matrix]`, all zero when the file has none.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub resistance: Option<Matrix>,
    pub inductance: Matrix,
    pub capacitance: Matrix,
    /// Whether any matrix has an entry off the diagonal that is not zero:
    /// the model couples pins, and [`IbisFile::package`] leaves that
    /// coupling out, taking the diagonals alone.
    pub coupled: bool,
}

impl PackageMatrices {
    /// The diagonals for the pin at `index`: series resistance in ohms,
    /// zero without a `[Resistance Matrix]`, series inductance in henries
    /// and capacitance to ground in farads. `None` when a matrix lacks the
    /// row.
    pub fn diagonal(&self, index: usize) -> Option<[f64; 3]> {
        Some([
            self.resistance
                .as_ref()
                .map_or(Some(0.0), |matrix| matrix.diagonal(index))?,
            self.inductance.diagonal(index)?,
            self.capacitance.diagonal(index)?,
        ])
    }
}

/// One matrix of a `[Model Data]`, complete: the format its keyword named,
/// and each row with every entry, those the file gave and their mirrors.
#[derive(Debug, PartialEq, Serialize)]
pub struct Matrix {
    /// The line of the matrix keyword.
    pub line: usize,
    pub format: MatrixFormat,
    #[serde(serialize_with = "preview")]
    pub rows: Vec<MatrixRow>,
}

impl Matrix {
    /// The entry for the pins at `row` and `column`, both from zero.
    pub fn entry(&self, row: usize, column: usize) -> Option<f64> {
        self.rows.get(row)?.entries.get(column).copied()
    }

    /// The entry on the diagonal for the pin at `index`.
    pub fn diagonal(&self, index: usize) -> Option<f64> {
        self.entry(index, index)
    }

    /// Whether an entry off the diagonal is not zero.
    pub fn coupled(&self) -> bool {
        self.rows.iter().enumerate().any(|(row, entries)| {
            entries
                .entries
                .iter()
                .enumerate()
                .any(|(column, value)| row != column && *value != 0.0)
        })
    }
}

/// A `[Row]` of a matrix.
#[derive(Debug, PartialEq, Serialize)]
pub struct MatrixRow {
    /// The line of the `[Row]` keyword.
    pub line: usize,
    /// Every entry of the row, the one on the diagonal first.
    #[serde(serialize_with = "preview")]
    pub entries: Vec<f64>,
}

/// The format a matrix keyword names (§7).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum MatrixFormat {
    Full,
    /// `Banded_matrix` of `[Bandwidth]` `bandwidth`. The rows either end
    /// at the last pin, or circle back to the first pins (`wrap`).
    Banded {
        bandwidth: usize,
        wrap: bool,
    },
    Sparse,
}

/// Default pin parasitics in ohms, henries and farads.
#[derive(Debug, Default, PartialEq, Serialize)]
pub struct Package {
    pub r_pkg: Option<Corners>,
    pub l_pkg: Option<Corners>,
    pub c_pkg: Option<Corners>,
}

/// A missing override (including NA) uses the corresponding package value.
#[derive(Debug, PartialEq, Serialize)]
pub struct Pin<'a> {
    pub line: usize,
    pub name: &'a str,
    pub signal: &'a str,
    pub model: &'a str,
    pub r_pin: Option<f64>,
    pub l_pin: Option<f64>,
    pub c_pin: Option<f64>,
}

/// One `[Diff Pin]` pair (IBIS 7.2 §5), with what each `NA` stands for filled
/// in. The models of the two pins, not the columns given, decide which of the
/// values apply.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct DiffPin<'a> {
    pub line: usize,
    /// The non-inverting pin.
    pub pin: &'a str,
    /// The inverting pin.
    pub inv_pin: &'a str,
    /// The receiver threshold magnitude in volts; 0.2 for `NA`.
    pub vdiff: f64,
    /// The launch time of `pin` relative to `inv_pin` in seconds, signed;
    /// 0 for `NA`.
    pub tdelay_typ: f64,
    /// The minimum-magnitude delay in seconds; 0 for `NA` or four columns.
    pub tdelay_min: f64,
    /// The maximum-magnitude delay in seconds; `tdelay_typ` for `NA` or four
    /// columns.
    pub tdelay_max: f64,
}

#[derive(Debug, PartialEq, Serialize)]
pub struct ModelSelector<'a> {
    pub line: usize,
    pub name: &'a str,
    /// The first entry is the default.
    #[serde(serialize_with = "preview")]
    pub entries: Vec<Selection<'a>>,
}

#[derive(Debug, PartialEq, Serialize)]
pub struct Selection<'a> {
    pub line: usize,
    pub model: &'a str,
    pub description: &'a str,
}

/// Attributes and tables from §6.1 in base units and degrees Celsius. No
/// defaults applied. The checker reads neither the `C_comp_*` values nor
/// `[Ramp]`; the buffer module reads `[Ramp]` through [`ModelSection::model`].
#[derive(Debug, Default, PartialEq, Serialize)]
pub struct ModelSection<'a> {
    pub line: usize,
    pub name: &'a str,
    pub model_type: Option<&'a str>,
    pub polarity: Option<&'a str>,
    pub enable: Option<&'a str>,
    pub vinl: Option<f64>,
    pub vinh: Option<f64>,
    pub vmeas: Option<f64>,
    pub cref: Option<f64>,
    pub rref: Option<f64>,
    pub vref: Option<f64>,
    pub c_comp: Option<Corners>,
    pub c_comp_pullup: Option<Corners>,
    pub c_comp_pulldown: Option<Corners>,
    pub c_comp_power_clamp: Option<Corners>,
    pub c_comp_gnd_clamp: Option<Corners>,
    pub voltage_range: Option<Corners>,
    pub temperature_range: Option<Corners>,
    pub pullup_reference: Option<Corners>,
    pub pulldown_reference: Option<Corners>,
    pub power_clamp_reference: Option<Corners>,
    pub gnd_clamp_reference: Option<Corners>,
    pub pulldown: Option<IvSection>,
    pub pullup: Option<IvSection>,
    pub gnd_clamp: Option<IvSection>,
    pub power_clamp: Option<IvSection>,
    pub ramp: Option<RampSection>,
    #[serde(serialize_with = "preview")]
    pub rising: Vec<WaveformSection>,
    #[serde(serialize_with = "preview")]
    pub falling: Vec<WaveformSection>,
    /// The first keyword under this `[Model]` that replaces or adds to its
    /// electrical behaviour and that the reader does not read: `[External
    /// Model]`, `[Driver Schedule]`, `[Rgnd]`,
    /// `[Rpower]`, `[Rac]` or `[Cac]`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unread_behaviour: Option<&'a str>,
    /// The `[Model Spec]` or `[Receiver Thresholds]` keyword under this
    /// `[Model]` that states receiver thresholds. The reader keeps the
    /// section as text, so `vinl` and `vinh` do not reflect it.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unread_thresholds: Option<&'a str>,
    /// The `[Add Submodel]` rows in file order.
    #[serde(serialize_with = "preview")]
    pub submodels: Vec<AddedSubmodelRow<'a>>,
}

impl<'a> ModelSection<'a> {
    /// The [`Model`] used by the checker and buffer solver, with attributes,
    /// tables, waveform fixtures and the `[Ramp]` as stated in the file,
    /// and the `[Submodel]` of each `[Add Submodel]` row among `submodels`
    /// that has a `Submodel_type`. A row that names none, or one without a
    /// type, adds nothing; the file's violations and diagnostics say so.
    pub fn model(&self, submodels: &[SubmodelSection<'a>]) -> Model {
        let table = |section: &Option<IvSection>| {
            section.as_ref().map(|table| {
                table
                    .rows
                    .iter()
                    .map(|row| IvPoint {
                        voltage: row.voltage,
                        current: row.current,
                    })
                    .collect()
            })
        };
        let waveform = |section: &WaveformSection| {
            let fixture = &section.fixture;
            let optional = |value: &Option<Located<f64>>| value.map(|v| v.value);
            Waveform {
                fixture: Fixture {
                    r_fixture: fixture.r_fixture.value,
                    v_fixture: fixture.v_fixture.value,
                    v_fixture_min: optional(&fixture.v_fixture_min),
                    v_fixture_max: optional(&fixture.v_fixture_max),
                    r_dut: optional(&fixture.r_dut),
                    l_fixture: optional(&fixture.l_fixture),
                    c_fixture: optional(&fixture.c_fixture),
                    l_dut: optional(&fixture.l_dut),
                    c_dut: optional(&fixture.c_dut),
                },
                points: section
                    .points
                    .iter()
                    .map(|point| WaveformPoint {
                        time: point.time,
                        voltage: point.voltage,
                    })
                    .collect(),
            }
        };
        Model {
            name: self.name.to_owned(),
            model_type: ModelType::of(self.model_type),
            c_comp: self.c_comp,
            c_comp_pullup: self.c_comp_pullup,
            c_comp_pulldown: self.c_comp_pulldown,
            c_comp_power_clamp: self.c_comp_power_clamp,
            c_comp_gnd_clamp: self.c_comp_gnd_clamp,
            voltage_range: self.voltage_range,
            pullup_reference: self.pullup_reference,
            pulldown_reference: self.pulldown_reference,
            power_clamp_reference: self.power_clamp_reference,
            gnd_clamp_reference: self.gnd_clamp_reference,
            pulldown: table(&self.pulldown),
            pullup: table(&self.pullup),
            gnd_clamp: table(&self.gnd_clamp),
            power_clamp: table(&self.power_clamp),
            ramp: self.ramp.as_ref().map(|ramp| Ramp {
                dv_dt_r: ramp.dv_dt_r.value,
                dv_dt_f: ramp.dv_dt_f.value,
                r_load: ramp.r_load.map(|load| load.value),
            }),
            rising: self.rising.iter().map(waveform).collect(),
            falling: self.falling.iter().map(waveform).collect(),
            submodels: self
                .submodels
                .iter()
                .filter_map(|added| {
                    let section = submodels
                        .iter()
                        .find(|section| section.name == added.name)?;
                    Some(AddedSubmodel {
                        mode: added.mode,
                        submodel: section.submodel()?,
                    })
                })
                .collect(),
            unresolved_submodels: self
                .submodels
                .iter()
                .filter(|added| {
                    !submodels
                        .iter()
                        .find(|section| section.name == added.name)
                        .is_some_and(|section| section.submodel().is_some())
                })
                .map(|added| UnresolvedSubmodel {
                    name: added.name.to_owned(),
                    mode: added.mode,
                })
                .collect(),
        }
    }

    /// The one-based line a checker finding or skip about `subject`
    /// reports:
    ///
    /// - [`Subject::Model`]: the `[Model]` keyword.
    /// - [`Subject::Table`]: the row at `index`, or the table's keyword
    ///   line without an index.
    /// - [`Subject::State`]: the keyword line of the state's output table,
    ///   `[Pullup]` for high and `[Pulldown]` for low, and that of the
    ///   clamp table that comes first in the file for off. `index` counts
    ///   the combined grid there and is not a source row.
    /// - [`Subject::Waveform`]: the point at `index`, or the keyword line
    ///   of that waveform without an index.
    ///
    /// A subject whose table does not exist reports the `[Model]` line.
    pub fn line_of(&self, subject: Subject, index: Option<usize>) -> usize {
        let iv = |table: Option<&IvSection>| match (table, index) {
            (Some(table), Some(index)) => table.rows.get(index).map_or(table.line, |row| row.line),
            (Some(table), None) => table.line,
            (None, _) => self.line,
        };
        let table = |kind| {
            iv(match kind {
                TableKind::Pulldown => self.pulldown.as_ref(),
                TableKind::Pullup => self.pullup.as_ref(),
                TableKind::GndClamp => self.gnd_clamp.as_ref(),
                TableKind::PowerClamp => self.power_clamp.as_ref(),
            })
        };
        match subject {
            Subject::Model => self.line,
            Subject::Table(kind) => table(kind),
            Subject::State(state) => {
                let output = match state {
                    DrivenState::High => Some(TableKind::Pullup),
                    DrivenState::Low => Some(TableKind::Pulldown),
                    DrivenState::Off => None,
                };
                output.map_or_else(
                    || {
                        self.gnd_clamp
                            .iter()
                            .chain(&self.power_clamp)
                            .map(|table| table.line)
                            .min()
                            .unwrap_or(self.line)
                    },
                    table,
                )
            }
            Subject::Waveform { edge, number } => {
                let list = match edge {
                    Edge::Rising => &self.rising,
                    Edge::Falling => &self.falling,
                };
                list.get(number).map_or(self.line, |waveform| match index {
                    Some(index) => waveform
                        .points
                        .get(index)
                        .map_or(waveform.line, |point| point.line),
                    None => waveform.line,
                })
            }
        }
    }
}
