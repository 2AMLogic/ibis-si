//! Structural reader for the IBIS Open Forum's [IBIS 7.2](https://ibis.org/ver7.2/ver7_2.pdf),
//! §§3.2–4 (syntax, hierarchy and header), 5 (components and selectors),
//! and 6.1 (model attributes and voltage references).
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
//! - Sub-parameter names and values are case-sensitive (§3.2 rule 1).
//!   `Vinh`, `Vinl`, `Vmeas`, `Cref`, `Rref` and `Vref` are written
//!   `name = value`; the other sub-parameters take no `=` (§§5 and 6.1).
//! - `Model_type`, `Polarity` and `Enable` take the values §6.1 lists;
//!   `Si_location` and `Timing_location` are `Die` or `Pin` (§5).
//!
//! It leaves cross-references, required section coverage, version-specific
//! keyword sets and electrical checks to later stages.
//! A [`ModelSection`] records what the file says, including unavailable
//! corners. The checker's [`crate::model::Model`] needs I-V and V-T tables
//! which this reader currently preserves as [`Section`]s.
//!
//! All lists are complete in memory. JSON serialization previews the first
//! [`MAX_ITEMS`] entries of each list and includes its total and limit.

mod lexer;
mod reader;

use crate::model::Corners;
use serde::{Serialize, Serializer};
use std::fmt;

/// Maximum number of items per list in an inspection, including nested lists.
pub const MAX_ITEMS: usize = 16;

fn preview<T: Serialize, S: Serializer>(items: &[T], serializer: S) -> Result<S::Ok, S::Error> {
    #[derive(Serialize)]
    struct Preview<'a, T> {
        total: usize,
        limit: usize,
        items: &'a [T],
    }
    Preview {
        total: items.len(),
        limit: MAX_ITEMS,
        items: &items[..items.len().min(MAX_ITEMS)],
    }
    .serialize(serializer)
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
    #[serde(serialize_with = "preview")]
    pub models: Vec<ModelSection<'a>>,
    #[serde(serialize_with = "preview")]
    pub unknown: Vec<Section<'a>>,
    #[serde(serialize_with = "preview")]
    pub diagnostics: Vec<Diagnostic<'a>>,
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

#[derive(Debug, Default, PartialEq, Serialize)]
pub struct Component<'a> {
    pub line: usize,
    pub name: &'a str,
    pub si_location: Option<&'a str>,
    pub timing_location: Option<&'a str>,
    pub manufacturer: Option<&'a str>,
    pub package: Option<Package>,
    #[serde(serialize_with = "preview")]
    pub pins: Vec<Pin<'a>>,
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

/// Attributes from §6.1 in base units and degrees Celsius. No defaults applied.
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
}
