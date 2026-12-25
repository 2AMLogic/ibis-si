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

mod solver;

use std::{collections::BTreeMap, fmt};

use serde::{Deserialize, Serialize};

/// Maximum number of voltage values in one report, across all nodes.
pub const MAX_SAMPLES: usize = 1_000_000;

/// A connected chain or tee with 2 to 64 distinct nodes.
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
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Json(err) => err.fmt(f),
            Self::Invalid(reason) => f.write_str(reason),
            Self::SampleLimit => write!(f, "waveform exceeds {MAX_SAMPLES} voltage samples"),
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
        let mut link = solver::Link::new(self)?;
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
