//! Semantic checks of a buffer's I-V and V-T tables.
//!
//! Implemented from the IBIS Open Forum's *I/O Buffer Information
//! Specification*, Version 7.2: section 6.1 (`[Voltage Range]`, the
//! `[... Reference]` keywords, the four I-V table keywords and their
//! "Monotonicity Requirements", `[Rising Waveform]`, `[Falling Waveform]`)
//! and section 9, Table 17 "Voltage Ranges".
//!
//! # One voltage convention
//!
//! Every table is converted to the ground-referenced pad voltage `V_pad`,
//! keeping current positive into the component:
//!
//! | Table           | Pad voltage              | Reference if the keyword is absent |
//! |-----------------|--------------------------|------------------------------------|
//! | `[Pulldown]`    | `V_pad = V_ref + V_table`| 0 V with `[Voltage Range]`         |
//! | `[GND Clamp]`   | `V_pad = V_ref + V_table`| 0 V with `[Voltage Range]`         |
//! | `[Pullup]`      | `V_pad = V_ref - V_table`| `[Voltage Range]`                  |
//! | `[POWER Clamp]` | `V_pad = V_ref - V_table`| `[Voltage Range]`                  |
//!
//! `V_ref` is taken from the column of the corner being checked. For ECL,
//! both output tables use `V_pad = Vcc - V_table` with the same Vcc from
//! `[Pullup Reference]` or `[Voltage Range]`. The clamps keep their own rails.
//!
//! Without `[Voltage Range]`, section 6.1 requires all four reference
//! keywords. A table whose reference is absent cannot be placed at the pad, so
//! nothing that depends on it is computed. An absent keyword is also reported
//! once against [`Subject::Model`].
//!
//! # Driven states and monotonicity
//!
//! The high state is `[Pullup]` plus both clamps and the low state is
//! `[Pulldown]` plus both clamps. An absent clamp carries no current. A side
//! with no output table (open drain, open source) is the clamps alone when a
//! waveform needs its level; a model with neither output table is checked as
//! the clamps-only [`DrivenState::Off`].
//!
//! The *combined grid* of a state is the ascending union of the pad voltages
//! of its tables, limited to the output table's range (never extrapolated).
//! Outside its own table a clamp holds its end current. The first departure
//! of more than 1 pA from the starting current sets the direction. Either
//! direction is valid. A reversal is a departure of more than 1 pA back from
//! the furthest current reached so far, however many grid steps it takes, and
//! is reported once until the current regains that extremum.
//! [`Finding::index`] of a [`FindingKind::NonMonotonic`] is the zero-based
//! position **in the combined grid** of the first point beyond the tolerance,
//! and `limit` is the extremum.
//!
//! All other table findings give the zero-based row **of the source table**.
//!
//! # Voltage coverage
//!
//! Section 9, Table 17 gives the range each table must span, here in pad
//! volts with `S` the difference of the supply-side and ground-side
//! references (`G`, `P`):
//!
//! | Table           | Lowest     | Highest    | `G`, `P`                |
//! |-----------------|------------|------------|-------------------------|
//! | `[Pulldown]`    | `G - S`    | `P + S`    | pulldown, pullup        |
//! | `[Pullup]`      | `G - S`    | `P + S`    | pulldown, pullup        |
//! | `[GND Clamp]`   | `G - S`    | `G + S`    | GND clamp, POWER clamp  |
//! | `[POWER Clamp]` | `P`        | `P + S`    | GND clamp, POWER clamp  |
//!
//! For ECL models the two output tables need only span `Vcc - 2.2 V` to
//! `Vcc`. Otherwise coverage needs both references even if the opposite
//! table is absent.
//!
//! # `NA` and missing data
//!
//! An `NA` current is never read as zero. The row is left out of that
//! column's curve, so the current is interpolated between its numeric
//! neighbours. The specification requires numbers in the first and last rows:
//! an `NA` there is reported as [`FindingKind::MissingEndpoint`], and the
//! curve covers only the numeric rows. A column with a non-finite voltage or
//! current, or with different currents at one voltage, has no curve. A min or
//! max column that is entirely
//! `NA` is recorded in [`Report::skipped`], with everything that depends on
//! it; typ is not substituted. An `NA` min or max voltage reference likewise
//! skips what depends on it. `NA` in `V_fixture_min` or `V_fixture_max` means
//! `V_fixture`, as the specification states.
//!
//! # DC levels of waveforms
//!
//! At DC capacitances are open and inductances short, so the fixture is
//! `V_fixture` behind `R_fixture`, and the die sits `R_dut` further in:
//! `I(V_die) = (V_fixture - V_die) / (R_fixture + R_dut)`. The waveform is
//! measured between the two resistances, at `V_fixture - I * R_fixture`.
//! A rising waveform must start at the low level and end at the high level; a
//! falling one the reverse. Each endpoint is checked independently. Times
//! must increase strictly, with one check per waveform across all corners.
//! The allowed error is
//! [`WAVEFORM_TOLERANCE_FRACTION`] of the output supply span
//! (pullup reference minus pulldown reference) of that corner. ECL uses
//! the 2.2 V output table span for this tolerance because both tables
//! share a reference.

pub(crate) mod curve;

use crate::model::{Corner, Corners, Fixture, IvPoint, Model, Waveform};
use curve::{Combined, Curve, VOLTAGE_EPS};
use serde::{Deserialize, Serialize};

/// Most entries kept in [`Report::findings`], and in [`Report::skipped`].
pub const MAX_FINDINGS: usize = 100;

/// Allowed waveform-to-I-V disagreement, as a fraction of the supply span
/// or the ECL output table span.
pub const WAVEFORM_TOLERANCE_FRACTION: f64 = 0.02;

/// Current differences of this magnitude or less are ignored.
const CURRENT_EPS: f64 = 1e-12;

/// Required span of ECL output tables below the pullup reference.
const ECL_SPAN: f64 = 2.2;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum TableKind {
    Pulldown,
    Pullup,
    GndClamp,
    PowerClamp,
}

impl TableKind {
    const ALL: [TableKind; 4] = [
        TableKind::Pulldown,
        TableKind::Pullup,
        TableKind::GndClamp,
        TableKind::PowerClamp,
    ];

    /// The pad voltage of a table row, from the reference of `corner`.
    pub fn pad_voltage(self, model: &Model, reference: f64, voltage: f64) -> f64 {
        match self {
            TableKind::Pulldown if !model.ecl() => reference + voltage,
            TableKind::GndClamp => reference + voltage,
            _ => reference - voltage,
        }
    }

    /// The table's rows, or `None` if the keyword is absent.
    pub fn table(self, model: &Model) -> Option<&[IvPoint]> {
        match self {
            TableKind::Pulldown => model.pulldown.as_deref(),
            TableKind::Pullup => model.pullup.as_deref(),
            TableKind::GndClamp => model.gnd_clamp.as_deref(),
            TableKind::PowerClamp => model.power_clamp.as_deref(),
        }
    }

    /// The reference keyword in force, or `None` if there is none.
    fn keyword(self, model: &Model) -> Option<Corners> {
        match self {
            TableKind::Pulldown if model.ecl() => model.pullup_reference.or(model.voltage_range),
            TableKind::Pulldown => model
                .pulldown_reference
                .or(model.voltage_range.map(|_| ZERO)),
            TableKind::GndClamp => model
                .gnd_clamp_reference
                .or(model.voltage_range.map(|_| ZERO)),
            TableKind::Pullup => model.pullup_reference.or(model.voltage_range),
            TableKind::PowerClamp => model.power_clamp_reference.or(model.voltage_range),
        }
    }

    /// The table's reference in `corner`, or `None` if the keyword is absent
    /// or its column is `NA`.
    pub fn reference(self, model: &Model, corner: Corner) -> Option<f64> {
        finite(self.keyword(model)?.get(corner))
    }
}

const ZERO: Corners = Corners {
    typ: Some(0.0),
    min: Some(0.0),
    max: Some(0.0),
};

fn finite(value: Option<f64>) -> Option<f64> {
    value.filter(|v| v.is_finite())
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum DrivenState {
    High,
    Low,
    /// Clamps only.
    Off,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Edge {
    Rising,
    Falling,
}

/// What a finding or skip is about.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Subject {
    Model,
    Table(TableKind),
    State(DrivenState),
    /// `number` is the zero-based position among the waveforms of that edge.
    Waveform {
        edge: Edge,
        number: usize,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum FindingKind {
    /// A table has fewer than two usable rows. `measured` rows, `limit` 2.
    TooFewPoints,
    /// An input or intermediate result is infinite or not a number.
    NonFinite,
    /// `measured` voltage repeats an earlier row's.
    DuplicateVoltage,
    /// `measured` voltage runs against the table's direction, or waveform
    /// time fails to increase from `limit`.
    OutOfOrder,
    /// First or last current of a column is `NA`.
    MissingEndpoint,
    /// A required voltage reference is absent.
    MissingReference,
    /// Supply-side reference is not above the ground side. `measured` span.
    BadReference,
    /// Table starts at `measured` pad volts, above the required `limit`.
    CoverageLow,
    /// Table ends at `measured` pad volts, below the required `limit`.
    CoverageHigh,
    /// Combined current `measured` has turned back against the established
    /// direction from the extremum `limit`.
    NonMonotonic,
    /// `R_fixture` is not positive, `R_dut` is negative, or a fixture value is
    /// not finite.
    BadFixture,
    /// The fixture's load line does not meet the curve inside the output
    /// table. `measured` is the source voltage.
    NoDcSolution,
    /// The load line meets the curve more than once.
    AmbiguousDcSolution,
    /// First or last value of a waveform column is missing.
    MissingWaveformEndpoint,
    /// Waveform starts at `measured`; the I-V tables give `limit`.
    StartMismatch,
    /// Waveform ends at `measured`; the I-V tables give `limit`.
    EndMismatch,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Finding {
    pub model: String,
    /// `None` when the finding concerns all columns, such as a voltage row.
    pub corner: Option<Corner>,
    pub subject: Subject,
    pub kind: FindingKind,
    /// See the module documentation for what the index counts.
    pub index: Option<usize>,
    pub measured: Option<f64>,
    pub limit: Option<f64>,
    /// Allowed `|measured - limit|`, for waveform mismatches.
    pub tolerance: Option<f64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum SkipReason {
    /// The model has no I-V table.
    NoTables,
    /// No output table drives this state.
    NotDriven,
    /// The corner's column is entirely `NA`.
    ColumnNotAvailable,
    /// The corner's voltage reference is `NA`.
    ReferenceNotAvailable,
    /// A needed table is unusable. For waveforms this can affect just one
    /// endpoint; the other endpoint is checked independently.
    UnusableTable,
    /// The waveform column is entirely `NA`.
    WaveformNotAvailable,
}

/// A check that did not run.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Skip {
    pub model: String,
    pub corner: Option<Corner>,
    pub subject: Subject,
    pub reason: SkipReason,
}

/// Result of [`check_model`]. Both lists are sorted by corner (all-column
/// entries first), then subject, then kind or reason, and then keep the order
/// of discovery; each holds at most [`MAX_FINDINGS`] entries.
#[derive(Clone, Debug, Default, PartialEq, Serialize)]
pub struct Report {
    pub findings: Vec<Finding>,
    /// Number of findings, including any beyond the cap.
    pub total_findings: usize,
    pub skipped: Vec<Skip>,
    /// Number of skips, including any beyond the cap.
    pub total_skipped: usize,
}

impl Report {
    /// True when every check ran and none found anything.
    pub fn is_clean(&self) -> bool {
        self.total_findings == 0 && self.total_skipped == 0
    }
}

/// The reported prefix of the sorted results, and the totals, while checking.
struct Checker<'a> {
    model: &'a Model,
    report: Report,
}

/// Inserts after all entries of equal or lower key, keeping at most
/// [`MAX_FINDINGS`].
fn insert_capped<T, K: Ord>(list: &mut Vec<T>, item: T, key: impl Fn(&T) -> K) {
    let new = key(&item);
    let at = list.partition_point(|old| key(old) <= new);
    if at < MAX_FINDINGS {
        list.truncate(MAX_FINDINGS - 1);
        list.insert(at, item);
    }
}

impl Checker<'_> {
    fn finding(
        &mut self,
        corner: Option<Corner>,
        subject: Subject,
        kind: FindingKind,
        index: Option<usize>,
        values: (Option<f64>, Option<f64>),
    ) {
        self.add(Finding {
            model: self.model.name.clone(),
            corner,
            subject,
            kind,
            index,
            measured: values.0,
            limit: values.1,
            tolerance: None,
        });
    }

    fn add(&mut self, finding: Finding) {
        self.report.total_findings += 1;
        insert_capped(&mut self.report.findings, finding, |f| {
            (f.corner, f.subject, f.kind)
        });
    }

    fn skip(&mut self, corner: Option<Corner>, subject: Subject, reason: SkipReason) {
        self.report.total_skipped += 1;
        let skip = Skip {
            model: self.model.name.clone(),
            corner,
            subject,
            reason,
        };
        insert_capped(&mut self.report.skipped, skip, |s| {
            (s.corner, s.subject, s.reason)
        });
    }

    /// Checks that do not depend on a corner: row count and the voltage column.
    fn voltages(&mut self, kind: TableKind, table: &[IvPoint]) {
        let subject = Subject::Table(kind);
        let mut rows: Vec<(usize, f64)> = Vec::new();
        for (i, point) in table.iter().enumerate() {
            if point.voltage.is_finite() {
                rows.push((i, point.voltage));
            } else {
                self.finding(None, subject, FindingKind::NonFinite, Some(i), (None, None));
            }
        }
        if rows.len() < 2 {
            let count = Some(rows.len() as f64);
            self.finding(
                None,
                subject,
                FindingKind::TooFewPoints,
                None,
                (count, Some(2.0)),
            );
            return;
        }
        // A table may be listed in either direction; its ends say which.
        let descending = rows[rows.len() - 1].1 < rows[0].1;
        for pair in rows.windows(2) {
            let ((_, previous), (i, v)) = (pair[0], pair[1]);
            if v != previous && (v < previous) != descending {
                let values = (Some(v), Some(previous));
                self.finding(None, subject, FindingKind::OutOfOrder, Some(i), values);
            }
        }
        rows.sort_by(|a, b| a.1.total_cmp(&b.1));
        for pair in rows.windows(2) {
            if pair[1].1 - pair[0].1 <= VOLTAGE_EPS {
                let values = (Some(pair[1].1), Some(pair[0].1));
                let index = Some(pair[1].0);
                self.finding(None, subject, FindingKind::DuplicateVoltage, index, values);
            }
        }
    }

    fn require_reference(
        &mut self,
        kind: TableKind,
        corner: Corner,
        subject: Subject,
    ) -> Option<f64> {
        let keyword = kind.keyword(self.model);
        let value = keyword.and_then(|k| k.get(corner));
        if let Some(reference) = finite(value) {
            return Some(reference);
        }
        if value.is_none() && corner != Corner::Typ && keyword.is_some_and(|k| k.typ.is_some()) {
            self.skip(Some(corner), subject, SkipReason::ReferenceNotAvailable);
        } else {
            let error = if value.is_some() {
                FindingKind::NonFinite
            } else {
                FindingKind::MissingReference
            };
            self.finding(Some(corner), subject, error, None, (None, None));
        }
        None
    }

    /// One column of one table as a pad-voltage curve.
    fn curve(&mut self, kind: TableKind, corner: Corner) -> Option<Curve> {
        let model = self.model;
        let table = kind.table(model)?;
        let subject = Subject::Table(kind);
        let at = Some(corner);
        let reference = self.require_reference(kind, corner, subject);
        // Unusable for every corner; already reported by `voltages`.
        if table.iter().filter(|p| p.voltage.is_finite()).count() < 2 {
            self.skip(at, subject, SkipReason::UnusableTable);
            return None;
        }
        if corner != Corner::Typ && table.iter().all(|p| p.current.get(corner).is_none()) {
            self.skip(at, subject, SkipReason::ColumnNotAvailable);
            return None;
        }
        for i in [0, table.len() - 1] {
            if table[i].current.get(corner).is_none() {
                let kind = FindingKind::MissingEndpoint;
                self.finding(at, subject, kind, Some(i), (None, None));
            }
        }
        // A bad sample is not interpolated across the way an `NA` is.
        let mut usable = true;
        for (i, point) in table.iter().enumerate() {
            if point.current.get(corner).is_some_and(|c| !c.is_finite()) {
                self.finding(at, subject, FindingKind::NonFinite, Some(i), (None, None));
                usable = false;
            }
        }
        let reference = reference?;
        if !usable || table.iter().any(|p| !p.voltage.is_finite()) {
            self.skip(at, subject, SkipReason::UnusableTable);
            return None;
        }
        let mut points = Vec::new();
        for (i, point) in table.iter().enumerate() {
            let pad = kind.pad_voltage(model, reference, point.voltage);
            if !pad.is_finite() {
                self.finding(at, subject, FindingKind::NonFinite, Some(i), (None, None));
                return None;
            }
            if let Some(current) = finite(point.current.get(corner)) {
                points.push((pad, current));
            }
        }
        let curve = Curve::new(points);
        if curve.is_none() {
            self.skip(at, subject, SkipReason::UnusableTable);
        }
        curve
    }

    /// Table 17 of section 9, in ground-referenced pad volts.
    fn required_range(&mut self, kind: TableKind, corner: Corner, own: f64) -> Option<(f64, f64)> {
        use TableKind::*;
        if self.model.ecl() && matches!(kind, Pulldown | Pullup) {
            return Some((own - ECL_SPAN, own));
        }
        let opposite = match kind {
            Pulldown => Pullup,
            Pullup => Pulldown,
            GndClamp => PowerClamp,
            PowerClamp => GndClamp,
        };
        let subject = Subject::Table(kind);
        // A present table reports its own reference in curve(). Otherwise
        // this coverage check is the only consumer of the missing rail.
        let other = if opposite.table(self.model).is_some() {
            opposite.reference(self.model, corner)?
        } else {
            self.require_reference(opposite, corner, subject)?
        };
        let (g, p) = match kind {
            Pulldown | GndClamp => (own, other),
            Pullup | PowerClamp => (other, own),
        };
        let span = p - g;
        if !span.is_finite() {
            let error = FindingKind::NonFinite;
            self.finding(Some(corner), subject, error, None, (None, None));
            return None;
        }
        if span <= 0.0 {
            let values = (Some(span), Some(0.0));
            let kind = FindingKind::BadReference;
            self.finding(Some(corner), subject, kind, None, values);
            return None;
        }
        Some(match kind {
            Pulldown | Pullup => (g - span, p + span),
            GndClamp => (g - span, g + span),
            PowerClamp => (p, p + span),
        })
    }

    fn coverage(&mut self, kind: TableKind, corner: Corner) {
        let model = self.model;
        let (Some(table), Some(own)) = (kind.table(model), kind.reference(model, corner)) else {
            return;
        };
        let Some((need_low, need_high)) = self.required_range(kind, corner, own) else {
            return;
        };
        let subject = Subject::Table(kind);
        if !need_low.is_finite() || !need_high.is_finite() {
            let error = FindingKind::NonFinite;
            self.finding(Some(corner), subject, error, None, (None, None));
            return;
        }
        let (low, high) = table
            .iter()
            .filter(|row| row.voltage.is_finite())
            .map(|row| kind.pad_voltage(model, own, row.voltage))
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), pad| {
                (f64::min(low, pad), f64::max(high, pad))
            });
        if !low.is_finite() || !high.is_finite() {
            return;
        }
        if low > need_low + VOLTAGE_EPS {
            let values = (Some(low), Some(need_low));
            let kind = FindingKind::CoverageLow;
            self.finding(Some(corner), subject, kind, None, values);
        }
        if high < need_high - VOLTAGE_EPS {
            let values = (Some(high), Some(need_high));
            let kind = FindingKind::CoverageHigh;
            self.finding(Some(corner), subject, kind, None, values);
        }
    }

    fn monotonicity(
        &mut self,
        corner: Corner,
        name: DrivenState,
        state: &Result<Combined, FindingKind>,
    ) {
        let subject = Subject::State(name);
        let curve = match state {
            Ok(curve) => curve,
            Err(kind) => {
                self.finding(Some(corner), subject, *kind, None, (None, None));
                return;
            }
        };
        let grid = curve.points();
        let Some(&(_, first)) = grid.first() else {
            return;
        };
        // `extremum` is the furthest current reached once a direction is set,
        // and the starting current before that.
        let mut extremum = first;
        let mut direction = None;
        let mut reversed = false;
        for (i, &(_, current)) in grid.iter().enumerate().skip(1) {
            let change = current - extremum;
            let Some(increasing) = direction else {
                if change.abs() > CURRENT_EPS {
                    direction = Some(change > 0.0);
                    extremum = current;
                }
                continue;
            };
            let advance = if increasing { change } else { -change };
            if advance >= 0.0 {
                extremum = current;
                reversed = false;
            } else if advance < -CURRENT_EPS && !reversed {
                reversed = true;
                let values = (Some(current), Some(extremum));
                let kind = FindingKind::NonMonotonic;
                self.finding(Some(corner), subject, kind, Some(i), values);
            }
        }
    }

    fn waveform_times(&mut self, subject: Subject, waveform: &Waveform) {
        for (index, point) in waveform.points.iter().enumerate() {
            if !point.time.is_finite() {
                let error = FindingKind::NonFinite;
                self.finding(None, subject, error, Some(index), (None, None));
            }
        }
        for (i, pair) in waveform.points.windows(2).enumerate() {
            let (previous, time) = (pair[0].time, pair[1].time);
            if previous.is_finite() && time.is_finite() && time <= previous {
                let values = (Some(time), Some(previous));
                self.finding(None, subject, FindingKind::OutOfOrder, Some(i + 1), values);
            }
        }
    }

    fn waveform(
        &mut self,
        corner: Corner,
        edge: Edge,
        number: usize,
        waveform: &Waveform,
        high: Option<&Result<Combined, FindingKind>>,
        low: Option<&Result<Combined, FindingKind>>,
    ) {
        let subject = Subject::Waveform { edge, number };
        let at = Some(corner);
        let points = &waveform.points;
        if points.len() < 2 {
            let values = (Some(points.len() as f64), Some(2.0));
            self.finding(at, subject, FindingKind::TooFewPoints, None, values);
            return;
        }
        if corner != Corner::Typ && points.iter().all(|p| p.voltage.get(corner).is_none()) {
            self.skip(at, subject, SkipReason::WaveformNotAvailable);
            return;
        }
        let Some(source) = Source::new(&waveform.fixture, corner) else {
            self.finding(at, subject, FindingKind::BadFixture, None, (None, None));
            return;
        };
        if self.model.pulldown.is_none() && self.model.pullup.is_none() {
            self.skip(at, subject, SkipReason::NotDriven);
            return;
        }
        let span = if self.model.ecl() {
            Some(ECL_SPAN)
        } else {
            TableKind::Pullup
                .reference(self.model, corner)
                .zip(TableKind::Pulldown.reference(self.model, corner))
                .map(|(p, g)| p - g)
        };
        let Some(span) = span.filter(|s| s.is_finite() && *s > 0.0) else {
            self.skip(at, subject, SkipReason::UnusableTable);
            return;
        };
        if high.is_none() || low.is_none() {
            self.skip(at, subject, SkipReason::UnusableTable);
        }
        let tolerance = WAVEFORM_TOLERANCE_FRACTION * span;
        let (start, end) = match edge {
            Edge::Rising => (low, high),
            Edge::Falling => (high, low),
        };
        let last = points.len() - 1;
        for (index, state, mismatch) in [
            (0, start, FindingKind::StartMismatch),
            (last, end, FindingKind::EndMismatch),
        ] {
            let voltage = points[index].voltage.get(corner);
            let Some(measured) = finite(voltage) else {
                let kind = if voltage.is_none() {
                    FindingKind::MissingWaveformEndpoint
                } else {
                    FindingKind::NonFinite
                };
                self.finding(at, subject, kind, Some(index), (None, None));
                continue;
            };
            let level = match state {
                Some(Ok(curve)) => source.level(curve),
                Some(Err(kind)) => Err(*kind),
                None => continue,
            };
            match level {
                Ok(level) => {
                    if (measured - level).abs() > tolerance {
                        self.add(Finding {
                            model: self.model.name.clone(),
                            corner: at,
                            subject,
                            kind: mismatch,
                            index: Some(index),
                            measured: Some(measured),
                            limit: Some(level),
                            tolerance: Some(tolerance),
                        });
                    }
                }
                Err(kind) => {
                    let values = (Some(source.voltage), None);
                    self.finding(at, subject, kind, Some(index), values);
                }
            }
        }
    }

    fn corner(&mut self, corner: Corner) {
        let [pulldown, pullup, gnd, power] = TableKind::ALL.map(|kind| {
            self.coverage(kind, corner);
            self.curve(kind, corner)
        });
        let model = self.model;
        // A clamp that exists but cannot be used makes every level unknown.
        let clamps_usable = (model.gnd_clamp.is_none() || gnd.is_some())
            && (model.power_clamp.is_none() || power.is_some());
        let clamps: Vec<Curve> = [gnd, power].into_iter().flatten().collect();
        let has_output = model.pulldown.is_some() || model.pullup.is_some();
        let has_tables = TableKind::ALL.iter().any(|k| k.table(model).is_some());

        let state = |present: bool, device: Option<Curve>| {
            let usable = clamps_usable && has_output && (!present || device.is_some());
            usable.then(|| Combined::new(device, &clamps))
        };
        let high = state(model.pullup.is_some(), pullup);
        let low = state(model.pulldown.is_some(), pulldown);

        for (name, present, state) in [
            (DrivenState::High, model.pullup.is_some(), &high),
            (DrivenState::Low, model.pulldown.is_some(), &low),
        ] {
            let subject = Subject::State(name);
            match state {
                _ if !present => {
                    if has_tables {
                        self.skip(Some(corner), subject, SkipReason::NotDriven);
                    }
                }
                Some(state) => self.monotonicity(corner, name, state),
                None => self.skip(Some(corner), subject, SkipReason::UnusableTable),
            }
        }
        if !has_output && has_tables {
            if clamps_usable {
                let off = Combined::new(None, &clamps);
                self.monotonicity(corner, DrivenState::Off, &off);
            } else {
                let subject = Subject::State(DrivenState::Off);
                self.skip(Some(corner), subject, SkipReason::UnusableTable);
            }
        }

        for (edge, waveforms) in [
            (Edge::Rising, &model.rising),
            (Edge::Falling, &model.falling),
        ] {
            for (number, waveform) in waveforms.iter().enumerate() {
                self.waveform(corner, edge, number, waveform, high.as_ref(), low.as_ref());
            }
        }
    }
}

/// The Thevenin equivalent of a fixture at DC.
struct Source {
    voltage: f64,
    r_fixture: f64,
    r_total: f64,
}

impl Source {
    fn new(fixture: &Fixture, corner: Corner) -> Option<Self> {
        let voltage = match corner {
            Corner::Typ => None,
            Corner::Min => fixture.v_fixture_min,
            Corner::Max => fixture.v_fixture_max,
        }
        .unwrap_or(fixture.v_fixture);
        let r_dut = fixture.r_dut.unwrap_or(0.0);
        let r_total = fixture.r_fixture + r_dut;
        let valid =
            voltage.is_finite() && fixture.r_fixture > 0.0 && r_dut >= 0.0 && r_total.is_finite();
        valid.then_some(Self {
            voltage,
            r_fixture: fixture.r_fixture,
            r_total,
        })
    }

    /// Voltage at the measurement node with the buffer on `curve`.
    fn level(&self, curve: &Combined) -> Result<f64, FindingKind> {
        let die = curve.solve(self.voltage, self.r_total)?;
        let fraction = self.r_fixture / self.r_total;
        let level = self.voltage * (1.0 - fraction) + die * fraction;
        level
            .is_finite()
            .then_some(level)
            .ok_or(FindingKind::NonFinite)
    }
}

/// The DC level at the measurement node of `fixture` with the buffer in
/// `state`, from the I-V tables. Returns `None` for missing model data, an
/// unusable table or reference, or a load line without a single finite
/// solution. A released high or low state requires the opposite output
/// table to exist. [`DrivenState::Off`] can also use a clamps-only model.
pub fn dc_level(
    model: &Model,
    corner: Corner,
    state: DrivenState,
    fixture: &Fixture,
) -> Option<f64> {
    let has_output = model.pullup.is_some() || model.pulldown.is_some();
    let has_clamps = model.gnd_clamp.is_some() || model.power_clamp.is_some();
    if !has_output && !(state == DrivenState::Off && has_clamps) {
        return None;
    }
    let mut checker = Checker {
        model,
        report: Report::default(),
    };
    let device = match state {
        DrivenState::High => Some(TableKind::Pullup),
        DrivenState::Low => Some(TableKind::Pulldown),
        DrivenState::Off => None,
    }
    .filter(|kind| kind.table(model).is_some());
    let mut clamps = Vec::new();
    for kind in [TableKind::GndClamp, TableKind::PowerClamp] {
        if kind.table(model).is_some() {
            clamps.push(checker.curve(kind, corner)?);
        }
    }
    let device = match device {
        Some(kind) => Some(checker.curve(kind, corner)?),
        None => None,
    };
    let curve = Combined::new(device, &clamps).ok()?;
    Source::new(fixture, corner)?.level(&curve).ok()
}

/// Checks one model in all three corners.
pub fn check_model(model: &Model) -> Report {
    let mut checker = Checker {
        model,
        report: Report::default(),
    };
    for kind in TableKind::ALL {
        if let Some(table) = kind.table(model) {
            checker.voltages(kind, table);
        }
    }
    for (edge, waveforms) in [
        (Edge::Rising, &model.rising),
        (Edge::Falling, &model.falling),
    ] {
        for (number, waveform) in waveforms.iter().enumerate() {
            checker.waveform_times(Subject::Waveform { edge, number }, waveform);
        }
    }
    if TableKind::ALL.iter().all(|k| k.table(model).is_none()) {
        checker.skip(None, Subject::Model, SkipReason::NoTables);
    } else if model.voltage_range.is_none()
        && [
            model.pullup_reference,
            model.pulldown_reference,
            model.power_clamp_reference,
            model.gnd_clamp_reference,
        ]
        .contains(&None)
    {
        let kind = FindingKind::MissingReference;
        checker.finding(None, Subject::Model, kind, None, (None, None));
    }
    for corner in Corner::ALL {
        checker.corner(corner);
    }
    checker.report
}
