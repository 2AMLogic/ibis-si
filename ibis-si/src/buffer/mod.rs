//! Behavioural buffer: the switching coefficients of an edge from its V-T
//! waveforms, and the pad voltage the buffer produces in a load.
//!
//! # Model
//!
//! With every current positive into the component, the buffer is its two
//! output tables behind time-varying coefficients, in parallel with the clamp
//! tables and the die capacitance:
//!
//! ```text
//! I_pad(v, t) = Ku(t) · I_pullup(v) + Kd(t) · I_pulldown(v)
//!            + I_gnd_clamp(v) + I_power_clamp(v) + C_comp · dv/dt
//! ```
//!
//! `Ku = 1, Kd = 0` is the high state and `Ku = 0, Kd = 1` the low state, so
//! the I-V tables are the fully on and off characteristics and the
//! coefficients carry the switching between them. The tables are read in pad
//! volts under the one voltage convention of [`crate::check`]. Outside its own
//! table a clamp holds its end current, and an output table is never
//! extrapolated.
//!
//! The die capacitance is `C_comp`, or the sum of the four `C_comp_*` splits
//! when `C_comp` is absent; section 6.1 forbids using both. It is one fixed
//! capacitance: the splits are not switched with their tables.
//!
//! # Derivation
//!
//! [`derive`] solves the coefficients of one edge in one corner from the
//! first one or two `[Rising Waveform]` or `[Falling Waveform]` tables of
//! that edge, and [`derive_with_ramp`] from the `[Ramp]` when there is
//! none (see "From the ramp" below):
//!
//! - **Two waveforms and two output tables** ([`Method::TwoWaveforms`]).
//!   Each waveform gives one linear equation in `Ku(t)` and `Kd(t)`: the
//!   current its fixture draws from the pad, less the clamp currents and the
//!   current into `C_comp`, equals the scaled output tables at the pad
//!   voltage. The pair is solved per interval. This is the 2EQ/2UK algorithm
//!   of A. Muranyi, “IBIS algorithms”, IBIS Summit, Munich, March 2006
//!   (<https://ibis.org/summits/mar06/muranyi1.pdf>), and the independent
//!   table multipliers of B. Ross, “IBIS algorithms revisited”, IBIS Summit,
//!   Anaheim, June 2003 (<https://ibis.org/summits/jun03a/ross.pdf>). The
//!   die current includes `C_comp · dv/dt`, as in X. Chen, “IBIS algorithm
//!   including reactive loads”, Asian IBIS Summit, Beijing, September 2007
//!   (<https://ibis.org/summits/sep07a/chen.pdf>). Section 6.1 says two
//!   tables per edge are in most cases necessary, and the IBIS Modeling
//!   Cookbook §3.2.2 recommends 50 Ω to Vcc and to ground.
//! - **One waveform and two output tables** ([`Method::Complementary`]).
//!   One equation cannot give two unknowns, so the coefficients are
//!   constrained to sum to one, `Kd(t) = 1 − Ku(t)`: the dependent
//!   multipliers of Ross (2003) and the constraint of X. Chen, “Study of
//!   solving IBIS single VT”, Asian IBIS Summit, Shanghai, November 2008
//!   (<https://ibis.org/summits/nov08a/chen.pdf>). That paper observes that
//!   a two-waveform solution is not complementary, the pull-down turning
//!   off before the pull-up turns on, and reports the constraint losing
//!   accuracy when the load differs from the waveform's fixture. The result
//!   states the method.
//! - **One output table** ([`Method::OneTable`]). An open-drain or
//!   open-source model has one coefficient, solved from the first waveform.
//!   The absent table's coefficient is zero.
//!
//! # Discretization
//!
//! A waveform is piecewise linear between its points. The coefficients are
//! solved at the midpoint of each interval of the union of the waveforms'
//! time grids, restricted to the time they share: the pad voltage is the mean
//! of the interval's ends and `dv/dt` its slope. Both are exact on a linear
//! segment, so the coefficients are second-order accurate for a smooth
//! waveform. [`Coefficients::times`] holds the midpoints.
//!
//! # Undetermined intervals
//!
//! Two equations do not determine two unknowns wherever the two pad voltages
//! give the same pair of output currents, as where both waveforms rest at one
//! voltage, or where the output tables carry no current comparable with the
//! measured one. Such an interval is undetermined. Its coefficients are
//! interpolated linearly between the nearest determined intervals, or held
//! from the nearest one at either end, and [`Coefficients::interpolated`]
//! counts them. [`Error::Underdetermined`] is returned when no interval is
//! determined or when both fixtures have the same effective resistance,
//! voltage and capacitance in the chosen corner. An interval is undetermined
//! when the two rows are nearly parallel, their determinant below
//! [`CONDITION_EPS`] of the product of their largest entries, or when the
//! output tables carry less than `CONDITION_EPS` of the measured current, so
//! that no coefficient of magnitude at most `1 / CONDITION_EPS` supplies it.
//!
//! # `NA`, missing data and fixtures
//!
//! As in the checker, `NA` is never read as zero and typ is never substituted
//! for an absent corner. A corner whose column is entirely `NA` in an output
//! table, a waveform or the die capacitance, or whose voltage reference is
//! `NA`, gives [`Error::Missing`]. A row that is `NA` in the corner is left
//! out and the curve or waveform interpolated across it. `V_fixture_min` and
//! `V_fixture_max` fall back to `V_fixture`.
//!
//! The fixture is solved as `V_fixture` behind `R_fixture`, with `C_fixture`
//! and `C_dut` at the pad. A fixture that states `R_dut`, `L_fixture` or
//! `L_dut` gives [`Error::UnsupportedFixture`] rather than being solved as if
//! it did not.
//!
//! # Replay
//!
//! [`drive`] steps the edge into a [`Load`]: a voltage behind a resistance,
//! with a shunt capacitance, all in parallel with `C_comp`. Sample 0 is the DC
//! level of the load in the edge's start state, the low state for a rising
//! edge and the high state for a falling one. With capacitance, each step
//! uses the implicit midpoint rule. It evaluates the coefficients at the
//! midpoint time, the tables and load at the midpoint voltage, and the
//! capacitor current as `C Δv / Δt`. The tables make the equation piecewise
//! linear, so the solver can use their breakpoints to find the root. With
//! zero total capacitance, each subsequent sample solves
//! the resistive equilibrium using the coefficients at that sample's time.
//! A sample with no solution inside the output tables, or more than one,
//! gives an error naming the sample.
//!
//! Capacitive replay into a source fixture matches its piecewise-linear
//! waveform to rounding when it starts at the waveform's initial voltage,
//! its uniform steps coincide with the derivation intervals, and each
//! interval is determined and has a unique root. On a different replay grid
//! there is discretization error.
//! Interpolated coefficients in undetermined intervals can change the
//! waveform or leave no in-range solution. Coefficients are interpolated
//! linearly in time and held outside the derived range.
//!
//! # From the ramp
//!
//! [`derive_with_ramp`] is `derive()` with one fallback: an edge with no
//! waveform table takes its rate from the model's `[Ramp]` (IBIS 7.2 §6.1)
//! and reports [`Method::Ramp`]. A waveform that is present is always
//! preferred, and one that is present but unusable gives its error: a
//! table whose corner column is entirely `NA` gives [`Error::Missing`]
//! and does not fall back to the ramp. Without the fallback, `derive()`
//! keeps returning [`Error::NoWaveform`].
//!
//! The rate is `dV/dt` from the 20% to the 80% point of the swing into
//! `R_load`, which is [`RAMP_LOAD_OHM`] when absent (§9, "Ramp Rates"). It
//! includes the effect of `C_comp` and excludes the package. The file
//! does not state the load's voltage; §9 implies it from `Model_type`:
//! ground for a rising edge and the supply for a falling one of an
//! `Output`, `I/O` or `3-state` model; the supply for open-drain and
//! open-sink models and ground for open-source ones, on either edge; and
//! `Vcc − 2 V` for ECL. A vendor's suggested termination voltage cannot
//! be read from `[Ramp]`, so a model measured into another voltage is
//! approximated. A `Model_type` that drives nothing, or none stated, is
//! read from the output tables present. The reader keeps the rate alone,
//! not the stated `dV`: the swing is the one the I-V tables give into the
//! load, which may differ from the vendor's, so the edge holds the rate
//! and not the vendor's duration.
//!
//! The assumed shape is a trapezoid of the pad voltage into that load,
//! between the DC levels the I-V tables give for the edge's start and end
//! states: the start level for one grid interval, a linear swing of
//! `|ΔV| / rate` over [`RAMP_STEPS`] equal intervals with the tables'
//! breakpoints added, and the end level for one grid interval. `start_s`
//! is zero and the swing begins one grid interval later. With two output
//! tables the coefficients are complementary, as in
//! [`Method::Complementary`]; with one, its coefficient is solved alone,
//! as in [`Method::OneTable`]. Replayed into the ramp's own load, the
//! edge rests at both DC levels and reproduces the stated rate between
//! the 20% and 80% points exactly on the derivation grid. On a finer one
//! the corners of the trapezoid, where the assumed slope changes, spread
//! over one grid interval: `tests/ramp.rs` finds the replayed rate within
//! 0.2% of the stated one on a 1 ps grid, worst where `C_comp · rate` is
//! a third of the output tables' current span, and the pad running half a
//! percent of the swing past its end level before it settles.
//!
//! The rate already includes the current into `C_comp`, which the
//! derivation subtracts once. Because the swing is taken linear to the
//! end level, each coefficient is the DC one at its pad voltage plus
//! `C_comp · rate` over that span, and so leaves the end states by as
//! much; a rate needing more than [`RAMP_CURRENT_FRACTION`] of the span
//! somewhere on the swing gives [`Error::ImplausibleRamp`] rather than a
//! waveform the model cannot drive. An absent `[Ramp]` is
//! [`Error::NoRamp`]; a rate that is `NA` in the corner is
//! [`Error::Missing`]; a rate or `R_load` that is not finite and positive
//! names its field in [`Error::InvalidRamp`]; a load line that meets the
//! I-V tables at no single voltage in the start or end state is
//! [`Error::RampLevel`]; and start and end levels that coincide are
//! [`Error::RampSwing`].
//!
//! ```
//! use ibis_si::buffer::{derive, derive_with_ramp, drive, Error, Load, Method, RAMP_LOAD_OHM};
//! use ibis_si::check::Edge;
//! use ibis_si::model::{Corner, Corners, IvPoint, Model, ModelType, Ramp};
//!
//! // The buffer above with a [Ramp] and no waveform: 1.5 V/ns rising
//! // into 50 ohms to ground, which swings the pad from 0 V to 1.83 V.
//! let iv = |f: fn(f64) -> f64| {
//!     [-3.6, 0.0, 1.8, 3.6, 7.2]
//!         .iter()
//!         .map(|&v| IvPoint { voltage: v, current: Corners::uniform(f(v)) })
//!         .collect()
//! };
//! let model = Model {
//!     model_type: ModelType::PushPull,
//!     voltage_range: Some(Corners::uniform(3.3)),
//!     c_comp: Some(Corners::uniform(3e-12)),
//!     pullup: Some(iv(|v| -v / 40.0)),
//!     pulldown: Some(iv(|v| v / 25.0)),
//!     ramp: Some(Ramp {
//!         dv_dt_r: Corners::uniform(1.5e9),
//!         dv_dt_f: Corners::uniform(1.2e9),
//!         r_load: None,
//!     }),
//!     ..Model::default()
//! };
//! assert_eq!(derive(&model, Corner::Typ, Edge::Rising), Err(Error::NoWaveform));
//! let coefficients = derive_with_ramp(&model, Corner::Typ, Edge::Rising)?;
//! assert_eq!(coefficients.method, Method::Ramp);
//!
//! // Into the ramp's own load the pad rests at both DC levels and crosses
//! // the 20% and 80% points 0.6 × 1.83 V / 1.5 V/ns apart.
//! let load = Load { volts: 0.0, r_ohm: RAMP_LOAD_OHM, c_f: None };
//! let wave = drive(&model, &coefficients, load, 1e-12, 3000)?;
//! let high = 3.3 * 50.0 / 90.0;
//! assert_eq!(wave.volts[0], 0.0);
//! assert!((wave.volts[2999] - high).abs() < 1e-9);
//! let crossing = |level: f64| {
//!     wave.volts.windows(2).position(|w| w[1] >= level).unwrap() as f64 * 1e-12
//! };
//! assert!((crossing(0.8 * high) - crossing(0.2 * high) - 0.6 * high / 1.5e9).abs() < 4e-12);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! ```
//! use ibis_si::buffer::{derive, drive, Load, Method};
//! use ibis_si::check::Edge;
//! use ibis_si::model::{Corner, Corners, Fixture, IvPoint, Model, Waveform, WaveformPoint};
//!
//! let iv = |f: fn(f64) -> f64| {
//!     [-3.3, 0.0, 6.6]
//!         .iter()
//!         .map(|&v| IvPoint { voltage: v, current: Corners::uniform(f(v)) })
//!         .collect()
//! };
//! // A 3.3 V push-pull buffer, 40 ohm up and 25 ohm down, 2 pF at the die,
//! // and one rising waveform into 50 ohms to ground.
//! let model = Model {
//!     voltage_range: Some(Corners::uniform(3.3)),
//!     c_comp: Some(Corners::uniform(2e-12)),
//!     pullup: Some(iv(|v| -v / 40.0)),
//!     pulldown: Some(iv(|v| v / 25.0)),
//!     rising: vec![Waveform {
//!         fixture: Fixture { r_fixture: 50.0, ..Fixture::default() },
//!         points: [(0.0, 0.0), (2e-9, 1.2), (4e-9, 3.3 * 50.0 / 90.0)]
//!             .map(|(time, voltage)| WaveformPoint {
//!                 time,
//!                 voltage: Corners::uniform(voltage),
//!             })
//!             .to_vec(),
//!     }],
//!     ..Model::default()
//! };
//! let coefficients = derive(&model, Corner::Typ, Edge::Rising)?;
//! assert_eq!(coefficients.method, Method::Complementary);
//!
//! // Driven back into its own fixture, on the waveform's own time grid,
//! // the buffer reproduces the waveform.
//! let load = Load { volts: 0.0, r_ohm: 50.0, c_f: None };
//! let wave = drive(&model, &coefficients, load, 2e-9, 3)?;
//! assert!((wave.volts[1] - 1.2).abs() < 1e-9);
//! assert!((wave.volts[2] - 3.3 * 50.0 / 90.0).abs() < 1e-9);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! Results are deterministic: the same model and corner give the same
//! coefficients and waveform. A derivation or a run above [`MAX_SAMPLES`]
//! samples returns [`Error::SampleLimit`] before allocating waveform storage.
//!
//! [`crate::link::Netlist::drive`] puts the same solve on a link node, where
//! the incoming waves and the node's other elements take the load's place,
//! and reports the midpoint voltage of each interval directly. A buffer in
//! its non-driving state, as a [`crate::link::Receiver`], reads only its
//! clamp tables and die capacitance: the output tables are not needed, and
//! as the clamps hold their end current, its node has a solution wherever
//! its voltage goes. The clamp tables of a `Dynamic_clamp` submodel (IBIS
//! 7.2 §6.2) are read there too, with the pulse table that shifts them;
//! the model's `[Add Submodel]` rows are no part of the derivation above,
//! since §6.1 takes the V-T data with every submodel removed, and
//! [`crate::link`] refuses the submodels that would apply to a driver.

mod derive;
mod drive;
mod junction;
mod pulse;
mod ramp;

pub(crate) use junction::scan;
use pulse::Pulse;

use crate::check::curve::Curve;
use crate::check::{DrivenState, Edge, TableKind};
use crate::model::{Corner, IvPoint, Model, SubmodelType};
use serde::{Deserialize, Serialize};
use std::fmt;

/// Maximum total input rows of the waveforms used in a derivation, or
/// samples in a driven waveform.
pub const MAX_SAMPLES: usize = 1_000_000;

/// Relative size below which a determinant, or an output-table current
/// against the measured current, leaves an interval undetermined.
pub const CONDITION_EPS: f64 = 1e-3;

/// Equal time intervals across the swing of a `[Ramp]` edge, before the
/// tables' breakpoints are added.
pub const RAMP_STEPS: usize = 20;

/// The `[Ramp]` load resistance in ohms when `R_load` is absent (IBIS 7.2
/// §6.1).
pub const RAMP_LOAD_OHM: f64 = 50.0;

/// A `[Ramp]` rate is refused when `C_comp · dV/dt` exceeds this fraction
/// of the output tables' current span somewhere on the swing.
pub const RAMP_CURRENT_FRACTION: f64 = 1.0;

/// The voltage below the pullup supply that the `[Ramp]` load of an ECL
/// model returns to (IBIS 7.2 §9).
const ECL_RETURN_DROP: f64 = 2.0;

/// How the coefficients of an edge were obtained.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Method {
    /// Two waveforms: each interval solves both coefficients.
    TwoWaveforms,
    /// One waveform and two output tables: `Kd(t) = 1 − Ku(t)` is assumed.
    Complementary,
    /// One output table: the first waveform solves its coefficient and the
    /// absent table's is zero.
    OneTable,
    /// The `[Ramp]` rate: a linear swing of the pad into the ramp's load
    /// between the I-V tables' DC levels, complementary with two output
    /// tables and with the one table's coefficient alone. See the module
    /// documentation for the shape and the load.
    Ramp,
}

/// What is `NA` in the corner, or absent.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Missing {
    /// The corner's current column of the table is entirely `NA`.
    Table(TableKind),
    /// The corner's value of the table's voltage reference is `NA`, or the
    /// reference keyword is absent.
    Reference(TableKind),
    /// The corner's voltage column of a waveform is entirely `NA`.
    Waveform,
    /// `C_comp` and every `C_comp_*` split is absent, or `NA` in the corner.
    Capacitance,
    /// The corner's voltage column of a submodel's `[GND Pulse Table]` or
    /// `[POWER Pulse Table]`, or its trigger voltage, is entirely `NA`.
    Pulse(TableKind),
    /// The corner's column of a `[Ramp]` rate.
    Ramp(RampField),
}

/// A field of a `[Ramp]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum RampField {
    /// `dV/dt_r`.
    RisingRate,
    /// `dV/dt_f`.
    FallingRate,
    /// `R_load`.
    Load,
}

impl fmt::Display for RampField {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::RisingRate => f.write_str("dV/dt_r"),
            Self::FallingRate => f.write_str("dV/dt_f"),
            Self::Load => f.write_str("R_load"),
        }
    }
}

impl fmt::Display for Missing {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Table(kind) => write!(f, "the corner's column of {kind:?}"),
            Self::Reference(kind) => write!(f, "the corner's reference of {kind:?}"),
            Self::Waveform => f.write_str("the corner's column of a waveform"),
            Self::Capacitance => f.write_str("the die capacitance"),
            Self::Pulse(kind) => write!(
                f,
                "the corner's column of a {kind:?} pulse table, or its trigger"
            ),
            Self::Ramp(field) => write!(f, "the corner's {field} of the ramp"),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub enum Error {
    /// The edge has no waveform.
    NoWaveform,
    /// The edge has no waveform and the model no `[Ramp]`.
    NoRamp,
    /// A `[Ramp]` rate or its `R_load` is not finite and positive.
    InvalidRamp(RampField),
    /// The `[Ramp]` rate needs a current into `C_comp` above
    /// `RAMP_CURRENT_FRACTION` of the output tables' current span
    /// somewhere on the swing.
    ImplausibleRamp,
    /// The `[Ramp]` load line meets the output tables at no single voltage
    /// with the buffer in the named state.
    RampLevel(DrivenState),
    /// The edge's start and end DC levels into the `[Ramp]` load coincide.
    RampSwing,
    /// The model has neither a pullup nor a pulldown table.
    NoOutputTable,
    /// Something the corner needs is `NA` or absent.
    Missing(Missing),
    /// The waveform needs two or more points with finite, strictly
    /// increasing times and finite voltages in the corner.
    InvalidWaveform(usize),
    /// The interval midpoints cannot be represented as strictly increasing times.
    InvalidTimeGrid,
    /// The table has fewer than two distinct usable voltages, or different
    /// currents at one voltage.
    InvalidTable(TableKind),
    /// A submodel's `[GND Pulse Table]` or `[POWER Pulse Table]` has fewer
    /// than two points with finite, increasing times in the corner.
    InvalidPulse(TableKind),
    /// A submodel applies to the driving buffer and is not simulated: its
    /// name.
    Submodel(String),
    /// `C_comp` is negative.
    InvalidCapacitance,
    /// The waveform's fixture has a non-positive `R_fixture` or a value
    /// that is negative or not finite.
    InvalidFixture(usize),
    /// The waveform's fixture states `R_dut`, `L_fixture` or `L_dut`.
    UnsupportedFixture(usize),
    /// A pad voltage of the waveform lies outside an output table. With the
    /// ramp it is a voltage of the swing.
    TableRange(usize),
    /// No interval determines the coefficients: the fixtures do not differ,
    /// or the waveforms share no time interval.
    Underdetermined,
    /// The pad voltage has no solution inside the output tables at the sample.
    NoSolution(usize),
    /// The pad voltage has more than one solution at the sample.
    AmbiguousSolution(usize),
    /// An input or an intermediate value is infinite or not a number.
    NonFinite,
    /// The load needs a finite positive resistance and finite, nonnegative
    /// other values.
    InvalidLoad,
    /// The step must be finite and positive, and the run must have a sample
    /// and a finite duration.
    InvalidStep,
    /// More than [`MAX_SAMPLES`] samples were requested.
    SampleLimit,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoWaveform => f.write_str("the edge has no waveform"),
            Self::NoRamp => f.write_str("the edge has no waveform and the model no ramp"),
            Self::InvalidRamp(field) => {
                write!(f, "the ramp's {field} is not finite and positive")
            }
            Self::ImplausibleRamp => f.write_str(
                "the ramp rate needs more current into C_comp than the output tables can switch",
            ),
            Self::RampLevel(state) => write!(
                f,
                "the ramp's load line meets the output tables at no single voltage in the {state:?} state"
            ),
            Self::RampSwing => f.write_str("the edge's DC levels into the ramp's load coincide"),
            Self::NoOutputTable => f.write_str("the model has neither a pullup nor a pulldown table"),
            Self::Missing(missing) => write!(f, "{missing} is NA or absent"),
            Self::InvalidWaveform(i) => write!(
                f,
                "waveform {i} needs finite, increasing times and finite voltages"
            ),
            Self::InvalidTimeGrid => f.write_str("the interval midpoints must be strictly increasing"),
            Self::InvalidTable(kind) => {
                write!(f, "the {kind:?} table has fewer than two usable points")
            }
            Self::InvalidPulse(kind) => {
                write!(f, "the {kind:?} pulse table has fewer than two usable points")
            }
            Self::Submodel(name) => write!(
                f,
                "the submodel {name} applies to this driving buffer and is not simulated"
            ),
            Self::InvalidCapacitance => f.write_str("C_comp is negative"),
            Self::InvalidFixture(i) => write!(f, "the fixture of waveform {i} is invalid"),
            Self::UnsupportedFixture(i) => {
                write!(f, "the fixture of waveform {i} states R_dut, L_fixture or L_dut")
            }
            Self::TableRange(i) => write!(
                f,
                "a pad voltage of waveform {i} lies outside an output table"
            ),
            Self::Underdetermined => f.write_str(
                "no interval determines the coefficients: the fixtures do not differ, or the waveforms share no time",
            ),
            Self::NoSolution(k) => write!(
                f,
                "the pad voltage has no solution inside the output tables at sample {k}"
            ),
            Self::AmbiguousSolution(k) => {
                write!(f, "the pad voltage has several solutions at sample {k}")
            }
            Self::NonFinite => f.write_str("an input or intermediate value is not finite"),
            Self::InvalidLoad => f.write_str("the load is invalid"),
            Self::InvalidStep => f.write_str("the step or the number of samples is invalid"),
            Self::SampleLimit => write!(f, "more than {MAX_SAMPLES} time samples"),
        }
    }
}

impl std::error::Error for Error {}

/// A Thévenin load at the pad: `volts` behind `r_ohm`, with `c_f` in
/// parallel. All values are in SI units; `r_ohm` is positive and `c_f`, when
/// present, is not negative.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Load {
    pub volts: f64,
    pub r_ohm: f64,
    pub c_f: Option<f64>,
}

/// The switching coefficients of one edge in one corner.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Coefficients {
    pub corner: Corner,
    pub edge: Edge,
    pub method: Method,
    /// The first time the waveforms share: the edge's reference time.
    pub start_s: f64,
    times: Vec<f64>,
    pullup: Vec<f64>,
    pulldown: Vec<f64>,
    /// Intervals whose coefficients were interpolated or held, because the
    /// waveforms do not determine them there.
    pub interpolated: usize,
}

impl Coefficients {
    /// Midpoints of the intervals, strictly increasing.
    pub fn times(&self) -> &[f64] {
        &self.times
    }

    /// The time of the last interval, in the trace's own time as
    /// [`Self::start_s`] is. From it [`Self::at`] holds the last solved
    /// coefficients.
    pub fn end_s(&self) -> f64 {
        self.times.last().copied().unwrap_or(self.start_s)
    }

    /// `Ku(t)` at each of [`Self::times`].
    pub fn pullup(&self) -> &[f64] {
        &self.pullup
    }

    /// `Kd(t)` at each of [`Self::times`].
    pub fn pulldown(&self) -> &[f64] {
        &self.pulldown
    }

    /// The coefficients before the edge, by the model's definition: the low
    /// state for a rising edge and the high state for a falling one.
    pub fn start_state(&self) -> (f64, f64) {
        match self.edge {
            Edge::Rising => (0.0, 1.0),
            Edge::Falling => (1.0, 0.0),
        }
    }

    /// `(Ku, Kd)` at `time`: linear between the intervals, held at either end.
    pub fn at(&self, time: f64) -> (f64, f64) {
        let times = &self.times;
        let i = times.partition_point(|t| *t <= time);
        if i == 0 {
            return (self.pullup[0], self.pulldown[0]);
        }
        if i >= times.len() {
            let last = times.len() - 1;
            return (self.pullup[last], self.pulldown[last]);
        }
        let fraction = interval_fraction(time, times[i - 1], times[i]);
        (
            self.pullup[i - 1] + (self.pullup[i] - self.pullup[i - 1]) * fraction,
            self.pulldown[i - 1] + (self.pulldown[i] - self.pulldown[i - 1]) * fraction,
        )
    }
}

/// Fractional position of a value between two distinct finite endpoints.
pub(crate) fn interval_fraction(value: f64, start: f64, end: f64) -> f64 {
    let width = end - start;
    if width.is_finite() {
        (value - start) / width
    } else {
        (value * 0.5 - start * 0.5) / (end * 0.5 - start * 0.5)
    }
}

/// The pad voltage of one driven edge.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Transient {
    /// The time of `volts[0]`, the edge's reference time.
    pub start_s: f64,
    pub step_s: f64,
    /// `volts[k]` is the pad voltage at `start_s + k · step_s`. `volts[0]`
    /// is the DC level of the load in the edge's start state.
    pub volts: Vec<f64>,
}

/// Solve `Ku(t)` and `Kd(t)` of `edge` in `corner` from the model's V-T
/// waveforms. See the module documentation for the methods, the time grid and
/// undetermined intervals.
pub fn derive(model: &Model, corner: Corner, edge: Edge) -> Result<Coefficients, Error> {
    let tables = Tables::new(model, corner)?;
    derive::derive(model, &tables, corner, edge)
}

/// As `derive()`, but an edge with no waveform takes its rate from the
/// model's `[Ramp]` and reports [`Method::Ramp`]. A waveform that is
/// present is preferred, and one that is present but unusable is an error,
/// not a fallback. See the module documentation for the shape assumed,
/// the load and the errors.
pub fn derive_with_ramp(model: &Model, corner: Corner, edge: Edge) -> Result<Coefficients, Error> {
    let tables = Tables::new(model, corner)?;
    derive::derive(model, &tables, corner, edge).or_else(|error| match error {
        Error::NoWaveform => ramp::derive(model, &tables, corner, edge),
        error => Err(error),
    })
}

/// Step `edge` into `load` from the edge's reference time, for `samples`
/// spaced `step_s`. Sample 0 is the DC level of the load in the edge's start
/// state.
pub fn drive(
    model: &Model,
    coefficients: &Coefficients,
    load: Load,
    step_s: f64,
    samples: usize,
) -> Result<Transient, Error> {
    drive::drive(model, coefficients, load, step_s, samples)
}

/// The model's tables in one corner, as pad-voltage curves. A buffer that
/// is not driving holds the clamp tables alone.
pub(crate) struct Tables {
    pullup: Option<Curve>,
    pulldown: Option<Curve>,
    clamps: Vec<Curve>,
    /// The dynamic clamps its `[Submodel]`s add in the non-driving state,
    /// each at the offset in force this interval.
    pulses: Vec<Pulse>,
    pub(crate) c_comp: f64,
}

/// The buffer current into the tables at one pad voltage.
pub(crate) struct Currents {
    pullup: Option<f64>,
    pulldown: Option<f64>,
    clamps: f64,
}

/// Why a pad voltage has no currents.
pub(crate) enum Outside {
    Table,
    NonFinite,
}

/// Why a node the tables drive has no pad voltage.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Failure {
    /// No pad voltage inside the output tables balances the node.
    NoSolution,
    /// More than one does.
    Ambiguous,
    /// A table current or a residual is not finite.
    NonFinite,
}

impl Tables {
    pub(crate) fn new(model: &Model, corner: Corner) -> Result<Self, Error> {
        let pullup = table_curve(model, TableKind::Pullup, corner)?;
        let pulldown = table_curve(model, TableKind::Pulldown, corner)?;
        if pullup.is_none() && pulldown.is_none() {
            return Err(Error::NoOutputTable);
        }
        let mut clamps = Vec::new();
        for kind in [TableKind::GndClamp, TableKind::PowerClamp] {
            clamps.extend(table_curve(model, kind, corner)?);
        }
        Ok(Self {
            pullup,
            pulldown,
            clamps,
            pulses: Vec::new(),
            c_comp: die_capacitance(model, corner)?,
        })
    }

    fn outputs(&self) -> impl Iterator<Item = &Curve> {
        [&self.pullup, &self.pulldown].into_iter().flatten()
    }

    /// The clamp tables and die capacitance of a buffer in its non-driving
    /// state, in one corner: an input model, or an I/O or three-state buffer
    /// that is off. Its output tables, if any, are not read. The range is
    /// unbounded, and outside the clamps they hold their end current. The
    /// `Dynamic_clamp` submodels the model uses in this state (§6.1) add
    /// their clamps, shifted by their pulse tables once triggered; the
    /// others are for [`crate::link`] to refuse.
    pub(crate) fn clamps(model: &Model, corner: Corner) -> Result<Self, Error> {
        let mut clamps = Vec::new();
        for kind in [TableKind::GndClamp, TableKind::PowerClamp] {
            clamps.extend(table_curve(model, kind, corner)?);
        }
        let pulses = model
            .submodels(false)
            .filter(|added| added.submodel.kind == SubmodelType::DynamicClamp)
            .map(|added| Pulse::new(model, &added.submodel, corner))
            .collect::<Result<Vec<_>, _>>()?
            .into_iter()
            .flatten()
            .collect();
        Ok(Self {
            pullup: None,
            pulldown: None,
            clamps,
            pulses,
            c_comp: die_capacitance(model, corner)?,
        })
    }

    /// The pad voltages every present output table covers.
    pub(crate) fn range(&self) -> (f64, f64) {
        let low = self
            .outputs()
            .map(|c| c.first().0)
            .fold(f64::NEG_INFINITY, f64::max);
        let high = self
            .outputs()
            .map(|c| c.last().0)
            .fold(f64::INFINITY, f64::min);
        (low, high)
    }

    /// Every distinct table point strictly inside the common range.
    pub(crate) fn grid(&self, low: f64, high: f64) -> Vec<f64> {
        let mut grid: Vec<f64> = self
            .outputs()
            .chain(self.clamps.iter())
            .flat_map(|c| c.points().iter().map(|p| p.0))
            .chain(self.pulses.iter().flat_map(Pulse::points))
            .filter(|v| *v > low && *v < high)
            .collect();
        grid.sort_by(f64::total_cmp);
        grid.dedup();
        grid
    }

    /// The currents at pad voltage `v`, which every present output table covers.
    pub(crate) fn at(&self, v: f64) -> Result<Currents, Outside> {
        if self
            .outputs()
            .any(|c| !(c.first().0..=c.last().0).contains(&v))
        {
            return Err(Outside::Table);
        }
        let read = |c: &Option<Curve>| {
            c.as_ref()
                .map(|c| c.at(v).map_err(|_| Outside::NonFinite))
                .transpose()
        };
        let mut clamps = 0.0;
        for c in &self.clamps {
            clamps += c.at(v).map_err(|_| Outside::NonFinite)?;
        }
        for pulse in &self.pulses {
            clamps += pulse.at(v).map_err(|_| Outside::NonFinite)?;
        }
        if !clamps.is_finite() {
            return Err(Outside::NonFinite);
        }
        Ok(Currents {
            pullup: read(&self.pullup)?,
            pulldown: read(&self.pulldown)?,
            clamps,
        })
    }

    /// Bring the dynamic clamps into the interval whose midpoint is `time_s`,
    /// from the triggers recorded so far. True if an offset moved, so the
    /// grid of table points no longer matches the tables.
    pub(crate) fn retime(&mut self, time_s: f64) -> bool {
        let mut moved = false;
        for pulse in &mut self.pulses {
            moved |= pulse.retime(time_s);
        }
        moved
    }

    /// The first trigger reached along the trial voltage segment, as a
    /// fraction of that segment. Probing it does not start any pulse.
    pub(crate) fn next_crossing(&self, before: f64, after: f64) -> Option<f64> {
        self.pulses
            .iter()
            .filter_map(|p| p.crossing(before, after))
            .min_by(f64::total_cmp)
    }

    /// Fire all triggers reached at this fraction of the trial segment.
    /// Return whether the grid needs rebuilding for the midpoint solve.
    pub(crate) fn fire_at(
        &mut self,
        before: f64,
        after: f64,
        fraction: f64,
        crossing_s: f64,
        time_s: f64,
    ) -> bool {
        // Symmetric dies can return slightly different voltages from the
        // coupled linear solve. Group coincident crossings to its roundoff.
        let through = fraction * (1.0 + 16.0 * f64::EPSILON);
        let mut moved = false;
        for pulse in &mut self.pulses {
            if pulse.crossing(before, after).is_some_and(|f| f <= through) {
                moved |= pulse.fire(crossing_s, time_s);
            }
        }
        moved
    }
}

/// One table in the corner, as a pad-voltage curve of its numeric rows.
fn table_curve(model: &Model, kind: TableKind, corner: Corner) -> Result<Option<Curve>, Error> {
    let Some(table) = kind.table(model) else {
        return Ok(None);
    };
    curve(model, kind, table, kind.reference(model, corner), corner).map(Some)
}

/// An I-V table read against `reference` in `corner`, as a pad-voltage
/// curve of its numeric rows.
fn curve(
    model: &Model,
    kind: TableKind,
    table: &[IvPoint],
    reference: Option<f64>,
    corner: Corner,
) -> Result<Curve, Error> {
    let mut rows = Vec::with_capacity(table.len());
    for point in table {
        if !point.voltage.is_finite() {
            return Err(Error::NonFinite);
        }
        if let Some(current) = point.current.get(corner) {
            if !current.is_finite() {
                return Err(Error::NonFinite);
            }
            rows.push((point.voltage, current));
        }
    }
    if table.is_empty() {
        return Err(Error::InvalidTable(kind));
    }
    if rows.is_empty() {
        return Err(Error::Missing(Missing::Table(kind)));
    }
    let reference = reference.ok_or(Error::Missing(Missing::Reference(kind)))?;
    let points = rows
        .into_iter()
        .map(|(voltage, current)| {
            let pad = kind.pad_voltage(model, reference, voltage);
            pad.is_finite()
                .then_some((pad, current))
                .ok_or(Error::NonFinite)
        })
        .collect::<Result<_, _>>()?;
    Curve::new(points).ok_or(Error::InvalidTable(kind))
}

/// `C_comp`, or the sum of the `C_comp_*` splits when it is absent.
fn die_capacitance(model: &Model, corner: Corner) -> Result<f64, Error> {
    let value = match model.c_comp {
        Some(c_comp) => c_comp.get(corner),
        None => {
            let mut total = 0.0;
            let mut any = false;
            for split in [
                model.c_comp_pullup,
                model.c_comp_pulldown,
                model.c_comp_power_clamp,
                model.c_comp_gnd_clamp,
            ]
            .into_iter()
            .flatten()
            {
                total += split
                    .get(corner)
                    .ok_or(Error::Missing(Missing::Capacitance))?;
                any = true;
            }
            any.then_some(total)
        }
    };
    let c_comp = value.ok_or(Error::Missing(Missing::Capacitance))?;
    if !c_comp.is_finite() {
        Err(Error::NonFinite)
    } else if c_comp < 0.0 {
        Err(Error::InvalidCapacitance)
    } else {
        Ok(c_comp)
    }
}
