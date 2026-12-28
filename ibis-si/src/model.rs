//! In-memory buffer model, as much of an IBIS `[Model]` as [`crate::check`]
//! and [`crate::buffer`] read (IBIS Version 7.2, section 6.1).
//!
//! Values are stored exactly as a `.ibs` file states them: table voltages keep
//! their keyword's own reference, currents are positive into the component,
//! and every `NA` is `None`. All quantities are in volts, amperes, ohms,
//! farads and seconds.

use serde::{Deserialize, Serialize};

/// One of the three IBIS columns.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Corner {
    Typ,
    Min,
    Max,
}

impl Corner {
    pub const ALL: [Corner; 3] = [Corner::Typ, Corner::Min, Corner::Max];
}

/// A typ/min/max triple; `None` is `NA`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize)]
pub struct Corners {
    pub typ: Option<f64>,
    pub min: Option<f64>,
    pub max: Option<f64>,
}

impl Corners {
    /// Three numeric columns.
    pub fn new(typ: f64, min: f64, max: f64) -> Self {
        Self {
            typ: Some(typ),
            min: Some(min),
            max: Some(max),
        }
    }

    /// The same value in all three columns.
    pub fn uniform(value: f64) -> Self {
        Self::new(value, value, value)
    }

    /// The value in one column.
    pub fn get(&self, corner: Corner) -> Option<f64> {
        match corner {
            Corner::Typ => self.typ,
            Corner::Min => self.min,
            Corner::Max => self.max,
        }
    }
}

/// One row of an I-V table.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IvPoint {
    /// The voltage column, in the keyword's own reference.
    pub voltage: f64,
    /// Current into the component.
    pub current: Corners,
}

/// An I-V table, rows in file order.
pub type IvTable = Vec<IvPoint>;

/// The test load of a waveform. A reactive element is zero if absent, as
/// section 6.1 defaults it. [`crate::buffer`] solves `c_fixture` and `c_dut`
/// as capacitance at the pad and refuses a fixture that states any of the
/// other three.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Fixture {
    pub r_fixture: f64,
    pub v_fixture: f64,
    /// `V_fixture_min`; `v_fixture` applies to the min corner if absent.
    pub v_fixture_min: Option<f64>,
    /// `V_fixture_max`; `v_fixture` applies to the max corner if absent.
    pub v_fixture_max: Option<f64>,
    /// `R_dut`; zero if absent.
    pub r_dut: Option<f64>,
    /// `L_fixture` in henries; zero if absent.
    pub l_fixture: Option<f64>,
    /// `C_fixture` in farads; zero if absent.
    pub c_fixture: Option<f64>,
    /// `L_dut` in henries; zero if absent.
    pub l_dut: Option<f64>,
    /// `C_dut` in farads; zero if absent.
    pub c_dut: Option<f64>,
}

/// One row of a V-T table.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WaveformPoint {
    pub time: f64,
    pub voltage: Corners,
}

/// A `[Rising Waveform]` or `[Falling Waveform]`, rows in file order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Waveform {
    pub fixture: Fixture,
    pub points: Vec<WaveformPoint>,
}

/// The parts of a `[Model]` that the checker and the buffer module read. An
/// absent keyword is `None` or an empty list.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Model {
    pub name: String,
    /// True for the `*_ECL` model types. Both output tables then use the
    /// pullup supply as their reference and span 2.2 V below it.
    pub ecl: bool,
    /// `C_comp` in farads. It wins over the four `C_comp_*` splits, which
    /// section 6.1 forbids using at the same time.
    pub c_comp: Option<Corners>,
    pub c_comp_pullup: Option<Corners>,
    pub c_comp_pulldown: Option<Corners>,
    pub c_comp_power_clamp: Option<Corners>,
    pub c_comp_gnd_clamp: Option<Corners>,
    pub voltage_range: Option<Corners>,
    pub pullup_reference: Option<Corners>,
    pub pulldown_reference: Option<Corners>,
    pub power_clamp_reference: Option<Corners>,
    pub gnd_clamp_reference: Option<Corners>,
    pub pulldown: Option<IvTable>,
    pub pullup: Option<IvTable>,
    pub gnd_clamp: Option<IvTable>,
    pub power_clamp: Option<IvTable>,
    pub rising: Vec<Waveform>,
    pub falling: Vec<Waveform>,
}
