//! Fixed-step transients for a chain of lossless lines with at most one stub.
//!
//! The JSON fields use SI units. All elements at a node connect in parallel
//! to ground. Omit loads for an open end, or set `r_ohm` to zero for a short.
//! Waves, capacitor voltages and inductor currents start at zero.
//!
//! ```
//! use ibis_si::link::simulate_json;
//!
//! let link = r#"{
//!   "step_s": 1e-10, "samples": 21,
//!   "nodes": [
//!     {"name":"tx", "source":{"volts":1.0, "r_ohm":50}},
//!     {"name":"rx", "r_ohm":50}
//!   ],
//!   "lines": [{"from":"tx", "to":"rx", "z_ohm":50, "delay_s":1e-9}]
//! }"#;
//! let bytes = simulate_json(link)?;
//! let wave: serde_json::Value = serde_json::from_slice(&bytes)?;
//! assert_eq!(wave["volts"]["rx"][10], 0.5);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! Sample k represents the interval starting at k × step_s. Sources change
//! at its left edge and hold their value throughout. Node voltages use the
//! implicit midpoint rule. To measure step arrival, use the start of the
//! first interval reaching half the voltage swing. A delay of (n + f) steps
//! mixes the outgoing waves n and n+1 steps ago with weights 1−f and f.
//! This spreads a fractional edge and can dissipate energy. Choose a step
//! no longer than the shortest line delay.
//!
//! The solver uses Bergeron's method of characteristics for the lines and
//! Kirchhoff's current law at each junction. See F. H. Branin, “Transient
//! analysis of lossless transmission lines”, Proc. IEEE (1967), and H. W.
//! Dommel, “Digital computer solution of electromagnetic transients in single-
//! and multiphase networks”, IEEE Trans. Power Apparatus and Systems (1969).
//!
//! # IBIS driver
//!
//! [`Netlist::drive`] adds an IBIS buffer in parallel with whatever its node
//! already holds, as a [`Driver`]: the model's tables under the switching
//! coefficients of one edge that [`crate::buffer::derive`] solved, with the
//! die capacitance. The buffer is a Rust object, not JSON, and a driven
//! netlist may be one node with no line: the buffer and its load alone.
//!
//! ```
//! use ibis_si::buffer::derive;
//! use ibis_si::check::Edge;
//! use ibis_si::link::{Driver, Line, Netlist, Node};
//! use ibis_si::model::{Corner, Corners, Fixture, IvPoint, Model, Waveform, WaveformPoint};
//!
//! let iv = |f: fn(f64) -> f64| {
//!     [-3.3, 0.0, 6.6]
//!         .iter()
//!         .map(|&v| IvPoint { voltage: v, current: Corners::uniform(f(v)) })
//!         .collect()
//! };
//! let model = Model {
//!     voltage_range: Some(Corners::uniform(3.3)),
//!     c_comp: Some(Corners::uniform(2e-12)),
//!     pullup: Some(iv(|v| -v / 40.0)),
//!     pulldown: Some(iv(|v| v / 25.0)),
//!     rising: vec![Waveform {
//!         fixture: Fixture { r_fixture: 50.0, ..Fixture::default() },
//!         points: [(0.0, 0.0), (2e-9, 1.2), (4e-9, 3.3 * 50.0 / 90.0)]
//!             .map(|(time, voltage)| WaveformPoint { time, voltage: Corners::uniform(voltage) })
//!             .to_vec(),
//!     }],
//!     ..Model::default()
//! };
//! let coefficients = derive(&model, Corner::Typ, Edge::Rising)?;
//! // The buffer drives a 50 ohm line into an open receiver, one edge from 1 ns.
//! let netlist = Netlist {
//!     step_s: 5e-10,
//!     samples: 16,
//!     nodes: vec![
//!         Node { name: "tx".into(), ..Node::default() },
//!         Node { name: "rx".into(), ..Node::default() },
//!     ],
//!     lines: vec![Line { from: "tx".into(), to: "rx".into(), z_ohm: 50.0, delay_s: 5e-9 }],
//! };
//! let wave = netlist.drive(Driver { node: "tx", model: &model, coefficients: &coefficients, start_s: 1e-9 })?;
//! // Both ends start at the low state's DC level, 0 V into an open line, and the receiver doubles the first wave 5 ns later.
//! assert!(wave.volts["tx"][..2].iter().all(|&v| v == 0.0));
//! assert!(wave.volts["rx"][..12].iter().all(|&v| v == 0.0));
//! assert!((wave.volts["rx"][12] - 2.0 * wave.volts["tx"][2]).abs() < 1e-12);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! The run starts in the DC operating point with no source active and the
//! buffer in its edge's start state, the low state for a rising edge. A
//! lossless line is a short at DC, so every node sits at one voltage, which
//! the buffer and the resistive loads set. Each line holds the waves
//! `(v ∓ i·Z)/2` of the current it carries, capacitors are charged and an
//! inductor biased. A short, an ideal source or an inductor pins that
//! voltage to zero; a driven link allows at most one of them, since the
//! current between two of them would be undetermined.
//!
//! The buffer holds its start state until `start_s`, then follows the
//! coefficient trace. Each interval solves its node like
//! [`crate::buffer::drive`]: the output tables scaled by the coefficients
//! at the interval's midpoint time, the clamps unscaled, the die
//! capacitance as `(2C/Δt)(v − v_previous)`, against the incoming waves and
//! the node's other elements. The pad voltage must lie inside the output
//! tables; a sample without one, or with several, fails with its time.
//!
//! # Bit patterns
//!
//! [`Netlist::drive_pattern`] drives a node with a [`PatternDriver`]: the
//! same tables under the coefficients of both edges of one corner, switched
//! by a bit pattern at a unit interval. The run starts from the DC
//! operating point of the first bit's state, solved as above. Bit `k`
//! occupies `[k · ui_s, (k + 1) · ui_s)`. At each change of bit, the
//! boundary is the stimulus time and corresponds to that edge's own
//! [`Coefficients::start_s`]. [IBIS 7.2 §6.1] uses the first row of each
//! waveform table as the stimulus reference, allows a lead-in delay, and
//! calls for the first and last voltages to represent the DC values before
//! and after switching.
//!
//! The first edge plays exactly as it does with [`Netlist::drive`]. When
//! the previous trace has ended by the next bit boundary, its last value
//! is held up to that boundary and the new trace plays from its reference
//! time. The coefficients jump by the new first value minus the old last
//! value if those values differ. Before the first edge, the comparison is
//! with the ideal coefficients of the starting bit.
//!
//! If the previous trace is still playing at the boundary, it continues
//! through the new edge's lead-in. The lead-in ends at the last initial
//! midpoint before either coefficient departs from its ideal starting
//! value by more than `1e-9`. With fewer than two such initial midpoints,
//! or a wholly flat trace, the reference time is used. Switches occur in
//! bit order. If unequal lead-ins would reverse their order, the later
//! switch occurs at the earlier switch's time.
//!
//! At that switch, playback continues from the reached coefficient pair.
//! The solver finds the first matching level on the new trace after its
//! lead-in, using `(Ku − Kd)/2` as the level for rising and `(Kd − Ku)/2`
//! for falling. A level below the start of the new trace uses the end of
//! its lead-in. Any difference between the reached pair and the matched
//! pair is faded linearly to zero by [`Coefficients::end_s`]. If the new
//! trace never reaches the level with playback time remaining, the solver
//! interpolates from the reached pair to the new trace's last pair over
//! its post-delay duration. This keeps the coefficients continuous at an
//! overlapping switch and lets the new edge settle at its measured end.
//!
//! The overlap rule adapts A. Muranyi's [over-clocking algorithm], which
//! separates the buffer delay and resumes the opposite V-T curve at the
//! reached voltage (slides 6, 9 and 14). Here the matching and interpolation
//! are performed in coefficient space so each sample can solve its pad
//! voltage against the actual link and the nonlinear output tables.
//!
//! ```
//! # use ibis_si::buffer::derive;
//! # use ibis_si::check::Edge;
//! use ibis_si::link::{Driver, Line, Netlist, Node, PatternDriver};
//! # use ibis_si::model::{Corner, Corners, Fixture, IvPoint, Model, Waveform, WaveformPoint};
//! # let iv = |f: fn(f64) -> f64| {
//! #     [-3.3, 0.0, 6.6]
//! #         .iter()
//! #         .map(|&v| IvPoint { voltage: v, current: Corners::uniform(f(v)) })
//! #         .collect()
//! # };
//! # let edge = |points: [(f64, f64); 3]| Waveform {
//! #     fixture: Fixture { r_fixture: 50.0, ..Fixture::default() },
//! #     points: points
//! #         .map(|(time, voltage)| WaveformPoint { time, voltage: Corners::uniform(voltage) })
//! #         .to_vec(),
//! # };
//! # let model = Model {
//! #     voltage_range: Some(Corners::uniform(3.3)),
//! #     c_comp: Some(Corners::uniform(2e-12)),
//! #     pullup: Some(iv(|v| -v / 40.0)),
//! #     pulldown: Some(iv(|v| v / 25.0)),
//! #     rising: vec![edge([(0.0, 0.0), (2e-9, 1.2), (4e-9, 3.3 * 50.0 / 90.0)])],
//! #     falling: vec![edge([(0.0, 3.3 * 50.0 / 90.0), (2e-9, 1.2), (4e-9, 0.0)])],
//! #     ..Model::default()
//! # };
//! # let netlist = Netlist {
//! #     step_s: 5e-10, samples: 16,
//! #     nodes: vec![Node { name: "tx".into(), ..Node::default() }, Node { name: "rx".into(), ..Node::default() }],
//! #     lines: vec![Line { from: "tx".into(), to: "rx".into(), z_ohm: 50.0, delay_s: 5e-9 }],
//! # };
//! let rising = derive(&model, Corner::Typ, Edge::Rising)?;
//! let falling = derive(&model, Corner::Typ, Edge::Falling)?;
//! // One transition is the single edge, sample for sample.
//! let bits = [false, true];
//! let wave = netlist.drive_pattern(PatternDriver {
//!     node: "tx", model: &model, rising: &rising, falling: &falling, bits: &bits, ui_s: 2e-9,
//! })?;
//! let single = netlist.drive(Driver { node: "tx", model: &model, coefficients: &rising, start_s: 2e-9 })?;
//! assert_eq!(wave.volts["tx"], single.volts["tx"]);
//! // Closely spaced edges can switch direction before a trace ends.
//! let bits = [false, true, false, true];
//! let wave = netlist.drive_pattern(PatternDriver {
//!     node: "tx", model: &model, rising: &rising, falling: &falling, bits: &bits, ui_s: 1e-9,
//! })?;
//! assert!(wave.volts["tx"][..2].iter().all(|&v| v == 0.0));
//! assert!(wave.volts["tx"].iter().all(|v| v.is_finite()));
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! The pattern has 1 to [`MAX_BITS`] bits and a finite, positive unit
//! interval; the coefficients share a corner and are the rising and the
//! falling edge. Output-table and numerical failures during a sample report
//! its index and midpoint time.
//!
//! [IBIS 7.2 §6.1]: https://ibis.org/ver7.2/ver7_2.pdf#page=105
//! [over-clocking algorithm]: https://ibis.org/summits/jun03b/muranyi2.pdf
//! [`Coefficients::start_s`]: crate::buffer::Coefficients::start_s
//! [`Coefficients::end_s`]: crate::buffer::Coefficients::end_s

mod solver;

use solver::Trace;
use std::{collections::BTreeMap, fmt};

use serde::{Deserialize, Serialize};

use crate::buffer::Coefficients;
use crate::model::Model;

/// Maximum number of voltage values in one report, across all nodes.
pub const MAX_SAMPLES: usize = 1_000_000;

/// Maximum number of bits in a pattern driving a link.
pub const MAX_BITS: usize = 1_000_000;

/// A connected chain or tee with 2 to 64 distinct nodes, or with a
/// [`Driver`], 1 to 64.
#[derive(Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Netlist {
    pub step_s: f64,
    /// Intervals per node, starting at zero. See [`MAX_SAMPLES`].
    pub samples: usize,
    pub nodes: Vec<Node>,
    pub lines: Vec<Line>,
}

/// A connection point with optional parallel loads and a Thévenin driver.
#[derive(Debug, Default, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Node {
    /// Nonblank, at most 64 UTF-8 bytes.
    pub name: String,
    pub source: Option<Source>,
    /// Resistance in ohms, including zero for a short.
    pub r_ohm: Option<f64>,
    /// Positive shunt capacitance in farads.
    pub c_f: Option<f64>,
    /// Positive shunt inductance in henries.
    pub l_h: Option<f64>,
}

/// A step or rectangular pulse through a series resistance. The source
/// voltage is zero outside `[start, stop)`. Zero resistance clamps the node.
#[derive(Debug, Clone, Copy, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Source {
    pub volts: f64,
    pub r_ohm: f64,
    /// First active sample, default zero.
    #[serde(default)]
    pub start: usize,
    /// First inactive sample after the pulse. Omit for a step.
    pub stop: Option<usize>,
}

/// An IBIS buffer driving one node: the model's tables under the switching
/// coefficients of one edge, in the corner the coefficients name. Its die
/// capacitance and whatever the node already holds connect in parallel.
#[derive(Clone, Copy, Debug)]
pub struct Driver<'a> {
    /// The driven node, by name.
    pub node: &'a str,
    pub model: &'a Model,
    /// What [`crate::buffer::derive`] solved from `model`, for one edge.
    pub coefficients: &'a Coefficients,
    /// The simulation time at which the coefficient trace begins, standing
    /// for the trace's own reference time. Before it the buffer holds the
    /// edge's start state. Finite and not negative.
    pub start_s: f64,
}

/// An IBIS buffer driving one node with a bit pattern: the model's tables
/// under the switching coefficients of both edges of one corner that
/// [`crate::buffer::derive`] solved. The module documentation describes
/// playback for separated and overlapping edges.
#[derive(Clone, Copy, Debug)]
pub struct PatternDriver<'a> {
    /// The driven node, by name.
    pub node: &'a str,
    pub model: &'a Model,
    /// The rising edge, in the corner the tables are read in.
    pub rising: &'a Coefficients,
    /// The falling edge, in the same corner.
    pub falling: &'a Coefficients,
    /// The bits in order, 1 for the high state: 1 to [`MAX_BITS`] of them.
    pub bits: &'a [bool],
    /// The unit interval in seconds: finite and positive.
    pub ui_s: f64,
}

/// Bidirectional line between two named nodes.
#[derive(Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Line {
    pub from: String,
    pub to: String,
    /// Positive characteristic impedance in ohms.
    pub z_ohm: f64,
    /// One-way transit time, at least one step.
    pub delay_s: f64,
}

/// One uniformly sampled voltage trace per node in lexical name order.
#[derive(Debug, Serialize)]
pub struct Waveform {
    pub step_s: f64,
    pub volts: BTreeMap<String, Vec<f64>>,
}

#[derive(Debug)]
pub enum Error {
    Json(serde_json::Error),
    Invalid(&'static str),
    SampleLimit,
    /// More than [`MAX_BITS`] bits in a pattern.
    BitLimit,
    /// The driver's tables in the coefficients' corner: [`crate::buffer::Error`].
    Buffer(crate::buffer::Error),
    /// The initial state gives the driver's node no pad voltage inside its
    /// output tables, or more than one.
    NoOperatingPoint,
    /// The driver's node has no pad voltage inside its output tables at the
    /// sample. The sample is the interval starting at `sample · step_s`, and
    /// `time_s` is the midpoint at which the tables were read.
    NoSolution {
        sample: usize,
        time_s: f64,
    },
    /// The driver's node has more than one pad voltage at the sample, with
    /// the same meaning for `sample` and `time_s`.
    AmbiguousSolution {
        sample: usize,
        time_s: f64,
    },
    /// A numerical failure during a sample, with the same meaning for
    /// `sample` and `time_s` as [`Self::NoSolution`].
    NumericalFailure {
        sample: usize,
        time_s: f64,
        reason: &'static str,
    },
    /// An intermediate value is not finite while setting up the link.
    NonFinite,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Json(err) => err.fmt(f),
            Self::Invalid(reason) => f.write_str(reason),
            Self::SampleLimit => write!(f, "waveform exceeds {MAX_SAMPLES} voltage samples"),
            Self::BitLimit => write!(f, "a pattern has more than {MAX_BITS} bits"),
            Self::Buffer(err) => write!(f, "the driver's buffer: {err}"),
            Self::NoOperatingPoint => f.write_str(
                "the driver's node has no single pad voltage inside the output tables in the initial state",
            ),
            Self::NoSolution { sample, time_s } => write!(
                f,
                "the driver's node has no pad voltage inside the output tables at sample {sample}, time {time_s} s"
            ),
            Self::AmbiguousSolution { sample, time_s } => write!(
                f,
                "the driver's node has several pad voltages at sample {sample}, time {time_s} s"
            ),
            Self::NumericalFailure { sample, time_s, reason } => {
                write!(f, "{reason} at sample {sample}, time {time_s} s")
            }
            Self::NonFinite => f.write_str("an intermediate value is not finite"),
        }
    }
}

impl std::error::Error for Error {}

/// Run a JSON netlist (up to 64 KiB) and encode the complete [`Waveform`].
pub fn simulate_json(input: &str) -> Result<Vec<u8>, Error> {
    if input.len() > 64 * 1024 {
        return Err(Error::Invalid("netlist exceeds 64 KiB"));
    }
    let net: Netlist = serde_json::from_str(input).map_err(Error::Json)?;
    serde_json::to_vec(&net.simulate()?).map_err(Error::Json)
}

impl Netlist {
    /// Validate the link and simulate all requested intervals. Returns
    /// [`Error::SampleLimit`] before allocating histories for an oversized run.
    pub fn simulate(&self) -> Result<Waveform, Error> {
        self.run(None)
    }

    /// Simulate all requested intervals with the buffer of `driver` at its
    /// node, from the DC operating point of the edge's start state. See the
    /// module documentation for the start time and the failing samples.
    pub fn drive(&self, driver: Driver<'_>) -> Result<Waveform, Error> {
        let trace = Trace::edge(driver.coefficients, driver.start_s);
        self.run(Some((driver.node, driver.model, trace)))
    }

    /// Simulate all requested intervals with the buffer of `driver` at its
    /// node, from the DC operating point of its first bit's state. See the
    /// module documentation for the rule at each bit boundary.
    pub fn drive_pattern(&self, driver: PatternDriver<'_>) -> Result<Waveform, Error> {
        let trace = Trace::pattern(&driver)?;
        self.run(Some((driver.node, driver.model, trace)))
    }

    fn run(&self, driver: Option<(&str, &Model, Trace<'_>)>) -> Result<Waveform, Error> {
        let mut link = solver::Link::new(self, driver)?;
        let mut traces: Vec<_> = self
            .nodes
            .iter()
            .map(|_| Vec::with_capacity(self.samples))
            .collect();
        for k in 0..self.samples {
            for (trace, voltage) in traces.iter_mut().zip(link.step(k)?) {
                trace.push(voltage);
            }
        }
        Ok(Waveform {
            step_s: self.step_s,
            volts: self
                .nodes
                .iter()
                .map(|n| n.name.clone())
                .zip(traces)
                .collect(),
        })
    }
}
