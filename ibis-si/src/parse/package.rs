//! IBIS 7.2 §7: a `[Define Package Model]` block, its `[Pin Numbers]` and
//! the matrices of its `[Model Data]`. The reader hands [`read`] each
//! keyword of the block as it meets it; [`finish`] closes the block.

use super::lexer::number;
use super::reader::{assign, within_limit, NAME_LENGTH, PIN_NAME_LENGTH};
use super::require::Stated;
use super::{
    Diagnostic, Located, Matrix, MatrixFormat, MatrixRow, PackageMatrices, PackageModel, Row,
    Section, Severity,
};

type Diagnostics<'a> = Vec<Diagnostic<'a>>;

fn error<'a>(diagnostics: &mut Diagnostics<'a>, section: &Section<'a>, message: impl Into<String>) {
    diagnostics.push(Diagnostic::error(section.line, section.keyword, message));
}

fn row_error<'a>(
    diagnostics: &mut Diagnostics<'a>,
    section: &Section<'a>,
    row: &Row<'a>,
    message: impl Into<String>,
) {
    diagnostics.push(Diagnostic::error(row.line, section.keyword, message));
}

/// The second declaration of a keyword §7 gives once in a block.
fn duplicate<'a>(diagnostics: &mut Diagnostics<'a>, section: &Section<'a>, item: &str) {
    error(diagnostics, section, format!("duplicate {item}"));
}

/// A keyword argument written as a decimal integer (§7).
fn integer(argument: &str) -> Option<usize> {
    if argument.is_empty() || !argument.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    argument.parse().ok()
}

/// The keywords of a block (§7, Table 16), normalized as the reader's.
#[derive(Clone, Copy, PartialEq)]
enum Keyword {
    Manufacturer,
    Oem,
    Description,
    Sections,
    Pins,
    PinNumbers,
    ModelData,
    EndModelData,
    Matrix(Kind),
    Bandwidth,
    Row,
    End,
}

impl Keyword {
    fn of(name: &str) -> Option<Self> {
        Some(match name {
            "manufacturer" => Self::Manufacturer,
            "oem" => Self::Oem,
            "description" => Self::Description,
            "number of sections" => Self::Sections,
            "number of pins" => Self::Pins,
            "pin numbers" => Self::PinNumbers,
            "model data" => Self::ModelData,
            "end model data" => Self::EndModelData,
            "resistance matrix" => Self::Matrix(Kind::Resistance),
            "inductance matrix" => Self::Matrix(Kind::Inductance),
            "capacitance matrix" => Self::Matrix(Kind::Capacitance),
            "bandwidth" => Self::Bandwidth,
            "row" => Self::Row,
            "end package model" => Self::End,
            _ => return None,
        })
    }

    /// The keyword in brackets, for diagnostics.
    fn item(self) -> &'static str {
        match self {
            Self::Manufacturer => "[Manufacturer]",
            Self::Oem => "[OEM]",
            Self::Description => "[Description]",
            Self::Sections => "[Number Of Sections]",
            Self::Pins => "[Number Of Pins]",
            Self::PinNumbers => "[Pin Numbers]",
            Self::ModelData => "[Model Data]",
            Self::EndModelData => "[End Model Data]",
            Self::Matrix(kind) => kind.item(),
            Self::Bandwidth => "[Bandwidth]",
            Self::Row => "[Row]",
            Self::End => "[End Package Model]",
        }
    }
}

/// The keywords §7, Table 16 note 1 requires of every block.
const REQUIRED: [Keyword; 5] = [
    Keyword::Manufacturer,
    Keyword::Oem,
    Keyword::Description,
    Keyword::Pins,
    Keyword::PinNumbers,
];

/// One of the three matrices.
#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Resistance,
    Inductance,
    Capacitance,
}

impl Kind {
    fn item(self) -> &'static str {
        match self {
            Self::Resistance => "[Resistance Matrix]",
            Self::Inductance => "[Inductance Matrix]",
            Self::Capacitance => "[Capacitance Matrix]",
        }
    }
}

/// How the rows of a matrix are written.
enum Form {
    Full,
    /// `Banded_matrix`: its `[Bandwidth]` once read, whether that keyword
    /// was met, and whether the rows circle back, once a row showed it.
    Banded {
        bandwidth: Option<usize>,
        given: bool,
        wrap: Option<bool>,
    },
    Sparse,
}

/// A block while it is read.
pub(super) struct Definition<'a> {
    /// The model as read so far.
    model: PackageModel<'a>,
    /// The required keywords stated so far, whether or not read.
    stated: Stated,
    /// `[Number Of Pins]`.
    pins: Option<usize>,
    /// The `[Model Data]` block, from its keyword to the end of the model.
    data: Option<Data<'a>>,
}

/// The `[Model Data]` block: the matrices read and the one being read.
#[derive(Default)]
struct Data<'a> {
    current: Option<Current<'a>>,
    resistance: Option<Matrix>,
    inductance: Option<Matrix>,
    capacitance: Option<Matrix>,
    /// The matrix keywords stated, whether or not their data was read.
    stated: Stated,
    /// Whether `[End Model Data]` was met.
    closed: bool,
}

/// The matrix whose `[Row]`s are being read.
struct Current<'a> {
    kind: Kind,
    /// The line and the keyword of the matrix keyword.
    line: usize,
    keyword: &'a str,
    form: Form,
    rows: Vec<MatrixRow>,
    /// Whether a `[Row]` was met, after which `[Bandwidth]` is too late.
    row_given: bool,
}

impl<'a> Definition<'a> {
    /// The block that starts at `section`, whose argument names the model.
    pub(super) fn new(section: &Section<'a>) -> Self {
        Self {
            model: PackageModel {
                line: section.line,
                name: section.argument,
                ..PackageModel::default()
            },
            stated: Stated::new(),
            pins: None,
            data: None,
        }
    }

    pub(super) fn line(&self) -> usize {
        self.model.line
    }
}

/// Reads the keyword `name` of `section` as part of the block in
/// `definition`, and tells whether it is one of the block's keywords
/// (§7, Table 16). Without an open block, a keyword that exists only in a
/// block is an error on its line; `[Manufacturer]`, `[OEM]` and
/// `[Description]` are left to the reader, as other blocks have them too.
/// `[End Package Model]` closes the block and moves its model to `models`.
pub(super) fn read<'a>(
    definition: &mut Option<Definition<'a>>,
    models: &mut Vec<PackageModel<'a>>,
    name: &str,
    section: &Section<'a>,
    diagnostics: &mut Diagnostics<'a>,
) -> bool {
    let Some(keyword) = Keyword::of(name) else {
        return false;
    };
    let item = keyword.item();
    if keyword == Keyword::End {
        section.reject_argument(diagnostics);
        section.reject_rows(diagnostics);
        match definition.take() {
            Some(open) => models.push(finish(
                open,
                Some((section.line, section.keyword)),
                diagnostics,
            )),
            None => error(
                diagnostics,
                section,
                "expected a preceding [Define Package Model]",
            ),
        }
        return true;
    }
    let Some(open) = definition.as_mut() else {
        if matches!(
            keyword,
            Keyword::Manufacturer | Keyword::Oem | Keyword::Description
        ) {
            return false;
        }
        error(
            diagnostics,
            section,
            "expected a preceding [Define Package Model]",
        );
        return true;
    };
    match keyword {
        Keyword::Manufacturer | Keyword::Oem | Keyword::Description => {
            let slot = match keyword {
                Keyword::Manufacturer => &mut open.model.manufacturer,
                Keyword::Oem => &mut open.model.oem,
                _ => &mut open.model.description,
            };
            section.require_argument(diagnostics);
            section.reject_rows(diagnostics);
            if assign(slot, section.argument).is_err() {
                duplicate(diagnostics, section, item);
            }
            open.stated.insert(item);
            if matches!(keyword, Keyword::Manufacturer | Keyword::Oem) {
                if let Err(reason) =
                    within_limit(section.argument, NAME_LENGTH, "name exceeds 40 characters")
                {
                    error(diagnostics, section, reason);
                }
            }
        }
        Keyword::Sections => {
            section.reject_rows(diagnostics);
            if !open.stated.insert(item) {
                duplicate(diagnostics, section, item);
            }
            if open.stated.contains("[Pin Numbers]") {
                error(
                    diagnostics,
                    section,
                    format!("expected {item} before [Pin Numbers]"),
                );
            }
            match integer(section.argument).filter(|count| *count > 0) {
                Some(count) => {
                    open.model.sections = Some(Located {
                        line: section.line,
                        value: count,
                    })
                }
                None => error(diagnostics, section, "expected a positive integer"),
            }
            diagnostics.push(Diagnostic {
                severity: Severity::Warning,
                line: section.line,
                keyword: section.keyword,
                message: "stubs described in sections are not read; the model has no matrices"
                    .into(),
            });
        }
        Keyword::Pins => {
            section.reject_rows(diagnostics);
            if !open.stated.insert(item) {
                duplicate(diagnostics, section, item);
            }
            if open.stated.contains("[Pin Numbers]") {
                error(
                    diagnostics,
                    section,
                    format!("expected {item} before [Pin Numbers]"),
                );
            }
            match integer(section.argument).filter(|count| *count > 0) {
                Some(count) => open.pins = Some(count),
                None => error(diagnostics, section, "expected a positive integer"),
            }
        }
        Keyword::PinNumbers => {
            if !open.stated.insert(item) {
                duplicate(diagnostics, section, item);
                return true;
            }
            section.reject_argument(diagnostics);
            if open.pins.is_none() {
                error(
                    diagnostics,
                    section,
                    "expected a preceding [Number Of Pins]",
                );
            }
            // With sections, each row describes a stub, not a pin name.
            if open.model.sections.is_some() {
                return true;
            }
            for row in &section.rows {
                let name = row.text;
                if name.split_ascii_whitespace().count() != 1 {
                    row_error(diagnostics, section, row, "expected a pin name alone");
                    continue;
                }
                if let Err(reason) =
                    within_limit(name, PIN_NAME_LENGTH, "pin name exceeds 5 characters")
                {
                    row_error(diagnostics, section, row, reason);
                }
                if open.model.pins.iter().any(|pin| pin.value == name) {
                    row_error(
                        diagnostics,
                        section,
                        row,
                        "pin name repeated in this [Pin Numbers]",
                    );
                    continue;
                }
                open.model.pins.push(Located {
                    line: row.line,
                    value: name,
                });
            }
            if let Some(count) = open.pins {
                if section.rows.len() != count {
                    error(
                        diagnostics,
                        section,
                        format!("expected {count} pin names, found {}", section.rows.len()),
                    );
                }
            }
        }
        Keyword::ModelData => {
            section.reject_argument(diagnostics);
            section.reject_rows(diagnostics);
            if !open.stated.insert(item) {
                duplicate(diagnostics, section, item);
            } else if open.model.sections.is_some() {
                error(
                    diagnostics,
                    section,
                    format!("{item} and [Number Of Sections] are mutually exclusive"),
                );
            } else if !open.stated.contains("[Pin Numbers]") {
                error(diagnostics, section, "expected a preceding [Pin Numbers]");
            } else {
                open.data = Some(Data::default());
            }
        }
        Keyword::EndModelData => {
            section.reject_argument(diagnostics);
            section.reject_rows(diagnostics);
            let Some(data) = open.data.as_mut() else {
                error(diagnostics, section, "expected a preceding [Model Data]");
                return true;
            };
            if data.closed {
                duplicate(diagnostics, section, item);
                return true;
            }
            data.close_current(
                open.model.pins.len(),
                Some((section.line, section.keyword)),
                diagnostics,
            );
            data.closed = true;
        }
        Keyword::Matrix(kind) => {
            let form = match section
                .argument
                .split_ascii_whitespace()
                .collect::<Vec<_>>()[..]
            {
                ["Full_matrix"] => Some(Form::Full),
                ["Banded_matrix"] => Some(Form::Banded {
                    bandwidth: None,
                    given: false,
                    wrap: None,
                }),
                ["Sparse_matrix"] => Some(Form::Sparse),
                _ => None,
            };
            section.reject_rows(diagnostics);
            if form.is_none() {
                error(
                    diagnostics,
                    section,
                    "expected Full_matrix, Banded_matrix or Sparse_matrix",
                );
            }
            let Some(data) = open.data.as_mut() else {
                error(
                    diagnostics,
                    section,
                    format!("expected [Model Data] before {item}"),
                );
                return true;
            };
            if data.closed {
                error(
                    diagnostics,
                    section,
                    format!("expected {item} before [End Model Data]"),
                );
                return true;
            }
            data.close_current(
                open.model.pins.len(),
                Some((section.line, section.keyword)),
                diagnostics,
            );
            if !data.stated.insert(item) {
                duplicate(diagnostics, section, item);
                return true;
            }
            data.current = form.map(|form| Current {
                kind,
                line: section.line,
                keyword: section.keyword,
                form,
                rows: Vec::new(),
                row_given: false,
            });
        }
        Keyword::Bandwidth => {
            section.reject_rows(diagnostics);
            let Some(data) = open.data.as_mut() else {
                error(
                    diagnostics,
                    section,
                    "expected [Model Data] before [Bandwidth]",
                );
                return true;
            };
            let Some(current) = data.current.as_mut() else {
                error(
                    diagnostics,
                    section,
                    "expected a matrix keyword before [Bandwidth]",
                );
                return true;
            };
            if current.row_given {
                error(diagnostics, section, "[Bandwidth] after [Row]");
                return true;
            }
            let Form::Banded {
                bandwidth, given, ..
            } = &mut current.form
            else {
                error(diagnostics, section, "[Bandwidth] needs Banded_matrix");
                return true;
            };
            if *given {
                duplicate(diagnostics, section, item);
                return true;
            }
            *given = true;
            match integer(section.argument) {
                Some(value) => {
                    let pins = open.model.pins.len();
                    if pins > 0 && value >= pins {
                        error(
                            diagnostics,
                            section,
                            format!("bandwidth must be less than the {pins} pins"),
                        );
                    } else {
                        *bandwidth = Some(value);
                    }
                }
                None => error(diagnostics, section, "expected a non-negative integer"),
            }
        }
        Keyword::Row => {
            let Definition { model, data, .. } = open;
            let Some(data) = data.as_mut() else {
                error(diagnostics, section, "expected [Model Data] before [Row]");
                return true;
            };
            let Some(current) = data.current.as_mut() else {
                error(
                    diagnostics,
                    section,
                    "expected a matrix keyword before [Row]",
                );
                return true;
            };
            let first = current.rows.is_empty();
            current.row_given = true;
            let index = current.rows.len();
            let Some(expected) = model.pins.get(index) else {
                error(
                    diagnostics,
                    section,
                    format!(
                        "more [Row]s than the {} pins of [Pin Numbers]",
                        model.pins.len()
                    ),
                );
                return true;
            };
            if section.argument != expected.value {
                if model.pins.iter().any(|pin| pin.value == section.argument) {
                    error(
                        diagnostics,
                        section,
                        format!("expected [Row] for {}", expected.value),
                    );
                } else {
                    error(
                        diagnostics,
                        section,
                        format!("{:?} is not in [Pin Numbers]", section.argument),
                    );
                }
                return true;
            }
            let n = model.pins.len();
            let entries = match &mut current.form {
                Form::Full => Some(full(section, index, n, diagnostics)),
                Form::Sparse => Some(sparse(section, index, &model.pins, diagnostics)),
                Form::Banded {
                    bandwidth: Some(bandwidth),
                    wrap,
                    ..
                } => Some(banded(section, index, n, *bandwidth, wrap, diagnostics)),
                // A malformed [Bandwidth] was reported on its own line.
                Form::Banded { given: true, .. } => None,
                Form::Banded { .. } => {
                    if first {
                        diagnostics.push(Diagnostic::error(
                            current.line,
                            current.keyword,
                            "expected [Bandwidth] for Banded_matrix",
                        ));
                    }
                    None
                }
            };
            if let Some(entries) = entries {
                current.rows.push(MatrixRow {
                    line: section.line,
                    entries,
                });
            }
        }
        Keyword::End => unreachable!("[End Package Model] is handled above"),
    }
    true
}

/// Closes the block: reports on the `[Define Package Model]` line the
/// keywords it lacks, and keeps the matrices when both required ones were
/// read. `end` is the line and keyword that closed it, for a matrix it cut
/// short. Returns the model for the file.
pub(super) fn finish<'a>(
    open: Definition<'a>,
    end: Option<(usize, &'a str)>,
    diagnostics: &mut Diagnostics<'a>,
) -> PackageModel<'a> {
    let Definition {
        mut model,
        stated,
        data,
        ..
    } = open;
    let line = model.line;
    let missing = |diagnostics: &mut Diagnostics<'a>, item: &str| {
        if !stated.contains(item) {
            diagnostics.push(Diagnostic::error(
                line,
                "Define Package Model",
                format!("expected {item}"),
            ));
        }
    };
    REQUIRED
        .into_iter()
        .for_each(|keyword| missing(diagnostics, keyword.item()));
    if !stated.contains("[Model Data]") && model.sections.is_none() {
        missing(diagnostics, "[Model Data] or [Number Of Sections]");
    }
    if let Some(mut data) = data {
        if !data.closed {
            missing(diagnostics, "[End Model Data]");
        }
        data.close_current(model.pins.len(), end, diagnostics);
        for item in ["[Inductance Matrix]", "[Capacitance Matrix]"] {
            if !data.stated.contains(item) {
                missing(diagnostics, item);
            }
        }
        if let (Some(inductance), Some(capacitance)) = (data.inductance, data.capacitance) {
            let resistance = data.resistance;
            let coupled = resistance.as_ref().is_some_and(Matrix::coupled)
                || inductance.coupled()
                || capacitance.coupled();
            model.data = Some(PackageMatrices {
                resistance,
                inductance,
                capacitance,
                coupled,
            });
        }
    }
    model
}

impl<'a> Data<'a> {
    fn slot(&mut self, kind: Kind) -> &mut Option<Matrix> {
        match kind {
            Kind::Resistance => &mut self.resistance,
            Kind::Inductance => &mut self.inductance,
            Kind::Capacitance => &mut self.capacitance,
        }
    }

    /// Moves the matrix being read to its slot, cut by `end` when it is
    /// not `[End Model Data]`. A matrix with fewer rows than pins is
    /// reported where it ends, after the errors of its rows, and names its
    /// keyword.
    fn close_current(
        &mut self,
        pins: usize,
        end: Option<(usize, &'a str)>,
        diagnostics: &mut Diagnostics<'a>,
    ) {
        let Some(current) = self.current.take() else {
            return;
        };
        if current.rows.len() != pins {
            let found = current.rows.len();
            let (line, keyword, message) = match end {
                Some((end_line, end_keyword)) => (
                    end_line,
                    end_keyword,
                    format!(
                        "expected {pins} [Row]s in the {} on line {}, found {found}",
                        current.kind.item(),
                        current.line
                    ),
                ),
                None => (
                    current.line,
                    current.keyword,
                    format!("expected {pins} [Row]s, found {found}"),
                ),
            };
            diagnostics.push(Diagnostic::error(line, keyword, message));
        }
        let format = match current.form {
            Form::Full => MatrixFormat::Full,
            Form::Sparse => MatrixFormat::Sparse,
            Form::Banded {
                bandwidth, wrap, ..
            } => MatrixFormat::Banded {
                bandwidth: bandwidth.unwrap_or(0),
                wrap: wrap.unwrap_or(false),
            },
        };
        let mut rows = current.rows;
        symmetrize(&mut rows);
        *self.slot(current.kind) = Some(Matrix {
            line: current.line,
            format,
            rows,
        });
    }
}

/// Completes a matrix by symmetry (§7): an entry given above the diagonal,
/// or circling back below it, stands for its mirror.
fn symmetrize(rows: &mut [MatrixRow]) {
    for i in 0..rows.len() {
        for j in 0..rows.len() {
            if rows[i].entries[j] != 0.0 {
                rows[j].entries[i] = rows[i].entries[j];
            }
        }
    }
}

/// The numbers on the lines of a `[Row]`, each malformed one reported on
/// its line.
fn numbers<'a>(section: &Section<'a>, diagnostics: &mut Diagnostics<'a>) -> Vec<f64> {
    let mut values = Vec::new();
    for row in &section.rows {
        for token in row.text.split_ascii_whitespace() {
            match number(token) {
                Ok(value) => values.push(value),
                Err(reason) => row_error(diagnostics, section, row, reason),
            }
        }
    }
    values
}

/// A `Full_matrix` row for the pin at `index` (§7): the diagonal and the
/// half above it, `n - index` entries.
fn full<'a>(
    section: &Section<'a>,
    index: usize,
    n: usize,
    diagnostics: &mut Diagnostics<'a>,
) -> Vec<f64> {
    let values = numbers(section, diagnostics);
    let expected = n - index;
    if values.len() != expected {
        error(
            diagnostics,
            section,
            format!("expected {expected} entries, found {}", values.len()),
        );
    }
    let mut entries = vec![0.0; n];
    for (column, value) in values.into_iter().take(expected).enumerate() {
        entries[index + column] = value;
    }
    entries
}

/// A `Banded_matrix` row of bandwidth `b` for the pin at `index` (§7): the
/// diagonal and up to `b` entries to its right. Where the band runs past
/// the last pin, the row either ends there or keeps `b + 1` entries, the
/// last ones coupling back to the first pins; `wrap` records which, once a
/// row shows it, and the rows shall agree.
fn banded<'a>(
    section: &Section<'a>,
    index: usize,
    n: usize,
    b: usize,
    wrap: &mut Option<bool>,
    diagnostics: &mut Diagnostics<'a>,
) -> Vec<f64> {
    let values = numbers(section, diagnostics);
    let count = values.len();
    let ends = (n - 1 - index).min(b) + 1;
    let circles = b + 1;
    let past = index + b > n - 1;
    let may_circle = past && 2 * b < n;
    let take = match count {
        // Before the last pins both forms give the same entries.
        _ if !past && count == ends => ends,
        _ if past && count == ends => {
            agree(wrap, false, section, diagnostics);
            ends
        }
        _ if past && count == circles && may_circle => {
            agree(wrap, true, section, diagnostics);
            circles
        }
        _ => {
            let message = if past && count == circles && !may_circle {
                format!("a bandwidth of {b} cannot circle back among {n} pins")
            } else {
                // Until a row shows the form, either count would do.
                let expected = match (*wrap, past && may_circle) {
                    (Some(true), _) => circles.to_string(),
                    (None, true) => format!("{ends} or {circles}"),
                    _ => ends.to_string(),
                };
                format!("expected {expected} entries, found {count}")
            };
            error(diagnostics, section, message);
            ends
        }
    };
    let mut entries = vec![0.0; n];
    for (offset, value) in values.into_iter().take(take).enumerate() {
        entries[(index + offset) % n] = value;
    }
    entries
}

/// Records that a banded row circles back (`true`) or ends at the last pin,
/// as the rows before it shall have.
fn agree<'a>(
    wrap: &mut Option<bool>,
    circles: bool,
    section: &Section<'a>,
    diagnostics: &mut Diagnostics<'a>,
) {
    if wrap.is_some_and(|previous| previous != circles) {
        error(diagnostics, section, "rows disagree on circling back");
    }
    *wrap = Some(circles);
}

/// A `Sparse_matrix` row for the pin at `index` (§7): lines of a pin name
/// and the entry in that pin's column, none below the diagonal, with the
/// diagonal among them.
fn sparse<'a>(
    section: &Section<'a>,
    index: usize,
    pins: &[Located<&'a str>],
    diagnostics: &mut Diagnostics<'a>,
) -> Vec<f64> {
    let n = pins.len();
    let mut entries = vec![0.0; n];
    let mut seen = vec![false; n];
    for row in &section.rows {
        let mut fields = row.text.split_ascii_whitespace();
        let (Some(pin), Some(value), None) = (fields.next(), fields.next(), fields.next()) else {
            row_error(diagnostics, section, row, "expected a pin name and a value");
            continue;
        };
        let Some(column) = pins.iter().position(|p| p.value == pin) else {
            row_error(diagnostics, section, row, "pin is not in [Pin Numbers]");
            continue;
        };
        if column < index {
            row_error(diagnostics, section, row, "entry below the diagonal");
            continue;
        }
        if seen[column] {
            row_error(diagnostics, section, row, "entry repeated in this row");
            continue;
        }
        match number(value) {
            Ok(value) => {
                seen[column] = true;
                entries[column] = value;
            }
            Err(reason) => row_error(diagnostics, section, row, reason),
        }
    }
    if !seen[index] {
        error(diagnostics, section, "expected the diagonal entry");
    }
    entries
}
