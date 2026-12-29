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

/// A `[Ramp]`: `dV/dt_r` and `dV/dt_f` in volts per second, `NA` as
/// `None`, and `R_load` in ohms as stated. [`crate::buffer`] takes an
/// absent `r_load` as [`crate::buffer::RAMP_LOAD_OHM`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Ramp {
    pub dv_dt_r: Corners,
    pub dv_dt_f: Corners,
    pub r_load: Option<f64>,
}

/// The `Model_type` of a `[Model]` (section 6.1), grouped by how the buffer
/// drives its pad. [`crate::buffer`] reads the voltage of the `[Ramp]`
/// load from it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum ModelType {
    /// No `Model_type`.
    #[default]
    Unstated,
    /// `Input`, `Input_diff`, `Terminator`, `Series` or `Series_switch`:
    /// the model drives nothing.
    Passive,
    /// `Output`, `I/O`, `3-state`, `Output_diff`, `I/O_diff` or
    /// `3-state_diff`: a push-pull buffer.
    PushPull,
    /// `Open_drain`, `I/O_open_drain`, `Open_sink` or `I/O_open_sink`: a
    /// pull-down table alone, pulled up by its load.
    OpenDrain,
    /// `Open_source` or `I/O_open_source`: a pull-up table alone.
    OpenSource,
    /// `Input_ECL`, `Output_ECL`, `I/O_ECL` or `3-state_ECL`: both output
    /// tables are supply-relative.
    Ecl,
}

impl ModelType {
    /// The group of the `Model_type` value `kind`, or [`Self::Unstated`]
    /// when the keyword is absent. A value section 6.1 does not list is
    /// read as [`Self::Passive`].
    pub fn of(kind: Option<&str>) -> Self {
        match kind {
            None => Self::Unstated,
            Some("Output" | "I/O" | "3-state" | "Output_diff" | "I/O_diff" | "3-state_diff") => {
                Self::PushPull
            }
            Some("Open_drain" | "I/O_open_drain" | "Open_sink" | "I/O_open_sink") => {
                Self::OpenDrain
            }
            Some("Open_source" | "I/O_open_source") => Self::OpenSource,
            Some("Input_ECL" | "Output_ECL" | "I/O_ECL" | "3-state_ECL") => Self::Ecl,
            Some(_) => Self::Passive,
        }
    }
}

/// A `[Rising Waveform]` or `[Falling Waveform]`, rows in file order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Waveform {
    pub fixture: Fixture,
    pub points: Vec<WaveformPoint>,
}

/// A `[GND Pulse Table]` or `[POWER Pulse Table]` of a `Dynamic_clamp`
/// submodel (IBIS 7.2 §6.2): the offset of the submodel's clamp voltages
/// against the time since its trigger, rows in file order. The offset keeps
/// the keyword's own sign: it is added to the `[GND Clamp]` voltages and
/// subtracted from the `[POWER Clamp]` voltages, which moves either clamp
/// by the same offset in pad volts (§6.2, "directly measured offsets").
pub type PulseTable = Vec<WaveformPoint>;

/// The `Submodel_type` of a `[Submodel]` (IBIS 7.2 §6.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum SubmodelType {
    /// A clamp that grows stronger for a time after the die voltage
    /// crosses a trigger.
    DynamicClamp,
    /// A weak latch that holds the last state.
    BusHold,
    /// A driver that weakens during its transition.
    FallBack,
}

impl SubmodelType {
    /// The type of the `Submodel_type` value `kind`, or `None` when the
    /// keyword is absent or names none of the three (§6.2).
    pub fn of(kind: Option<&str>) -> Option<Self> {
        match kind {
            Some("Dynamic_clamp") => Some(Self::DynamicClamp),
            Some("Bus_hold") => Some(Self::BusHold),
            Some("Fall_back") => Some(Self::FallBack),
            _ => None,
        }
    }
}

/// The mode of an `[Add Submodel]` row (IBIS 7.2 §6.1): the buffer states
/// the submodel is used in.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum SubmodelMode {
    Driving,
    NonDriving,
    All,
}

impl SubmodelMode {
    /// Whether the submodel is used by a buffer that is driving.
    pub fn driving(self) -> bool {
        matches!(self, Self::Driving | Self::All)
    }

    /// Whether the submodel is used by a buffer in its non-driving state.
    pub fn non_driving(self) -> bool {
        matches!(self, Self::NonDriving | Self::All)
    }
}

/// A `[Submodel]` (IBIS 7.2 §6.2) as [`crate::buffer`] reads a
/// `Dynamic_clamp`: its trigger voltages and clamp tables. The tables of a
/// `Bus_hold` or `Fall_back` submodel are not read; [`crate::link`] refuses
/// those submodels where they apply. An absent keyword is `None`.
#[derive(Clone, Debug, PartialEq)]
pub struct Submodel {
    pub name: String,
    pub kind: SubmodelType,
    /// `V_trigger_r` of the `[Submodel Spec]`: the die voltage a rising
    /// edge crosses to start the `[POWER Pulse Table]`. `NA` in the min or
    /// max column stands for the typ value (§6.2).
    pub v_trigger_r: Option<Corners>,
    /// `V_trigger_f`: the die voltage a falling edge crosses to start the
    /// `[GND Pulse Table]`.
    pub v_trigger_f: Option<Corners>,
    pub gnd_clamp: Option<IvTable>,
    pub power_clamp: Option<IvTable>,
    pub gnd_pulse: Option<PulseTable>,
    pub power_pulse: Option<PulseTable>,
}

/// An `[Add Submodel]` row (IBIS 7.2 §6.1): a submodel and the buffer
/// states it is used in.
#[derive(Clone, Debug, PartialEq)]
pub struct AddedSubmodel {
    pub mode: SubmodelMode,
    pub submodel: Submodel,
}

/// An `[Add Submodel]` row whose `[Submodel]` is absent or has no
/// `Submodel_type` the specification lists. It is kept so that a simulation
/// refuses the model rather than leave out what it declares.
#[derive(Clone, Debug, PartialEq)]
pub struct UnresolvedSubmodel {
    pub name: String,
    pub mode: SubmodelMode,
}

/// The parts of a `[Model]` that the checker and the buffer module read. An
/// absent keyword is `None` or an empty list.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Model {
    pub name: String,
    /// The `Model_type`; [`Self::ecl`] and the `[Ramp]` load's voltage
    /// follow it.
    pub model_type: ModelType,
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
    /// The `[Ramp]`, as stated: no default is applied to `R_load`.
    pub ramp: Option<Ramp>,
    pub rising: Vec<Waveform>,
    pub falling: Vec<Waveform>,
    /// The `[Add Submodel]` rows in file order, each with its `[Submodel]`.
    /// The checker does not read them; [`crate::buffer`] derives
    /// coefficients without them, as §6.1 takes the V-T data with every
    /// submodel removed, and [`crate::link`] adds the ones that apply to a
    /// buffer's state.
    pub submodels: Vec<AddedSubmodel>,
    /// The `[Add Submodel]` rows that name no usable `[Submodel]`.
    pub unresolved_submodels: Vec<UnresolvedSubmodel>,
}

impl Model {
    /// True for the `*_ECL` model types. Both output tables then use the
    /// pullup supply as their reference and span 2.2 V below it.
    pub fn ecl(&self) -> bool {
        self.model_type == ModelType::Ecl
    }

    /// The submodels used in the buffer's `driving` state, or in its
    /// non-driving state when `driving` is false.
    pub fn submodels(&self, driving: bool) -> impl Iterator<Item = &AddedSubmodel> {
        self.submodels.iter().filter(move |added| {
            if driving {
                added.mode.driving()
            } else {
                added.mode.non_driving()
            }
        })
    }

    /// The first unresolved row that applies to the buffer in its `driving`
    /// state, or in its non-driving state when `driving` is false.
    pub fn unresolved_submodel(&self, driving: bool) -> Option<&UnresolvedSubmodel> {
        self.unresolved_submodels.iter().find(|added| {
            if driving {
                added.mode.driving()
            } else {
                added.mode.non_driving()
            }
        })
    }

    /// The first submodel that applies to the buffer in its `driving` state,
    /// or in its non-driving state when `driving` is false, and that
    /// [`crate::link`] does not simulate: a bus hold or a fall back in
    /// either state, a dynamic clamp on a buffer that is driving, or a
    /// dynamic clamp missing all four clamp and pulse tables.
    pub fn unsimulated_submodel(&self, driving: bool) -> Option<&AddedSubmodel> {
        self.submodels(driving).find(|added| {
            let sub = &added.submodel;
            driving
                || sub.kind != SubmodelType::DynamicClamp
                || (sub.gnd_clamp.is_none()
                    && sub.power_clamp.is_none()
                    && sub.gnd_pulse.is_none()
                    && sub.power_pulse.is_none())
        })
    }
}
