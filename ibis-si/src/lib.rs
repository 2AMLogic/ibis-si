//! `ibis-si`: IBIS buffer models and channel signal integrity.
//!
//! [`parse`] reads the structure of an IBIS file and reports source lines.
//! The [`check`] module validates I-V and V-T tables in an in-memory
//! buffer [`model`]. The [`buffer`] module derives the switching coefficients
//! of an edge from its V-T waveforms, or from its `[Ramp]` when it has none,
//! and replays the edge into a load. The
//! [`link`] module simulates ideal and lossy transmission lines, driven by
//! Thévenin sources or by an IBIS buffer playing a single edge or a bit
//! pattern, and reports the frequency band and error of each lossy
//! line's fit.
//! Receiver buffers load the link through their packages, and passive
//! N-port rational-admittance channels, fitted elsewhere, join its nodes.
//! The [`pattern`] module generates pseudo-random bit patterns. The
//! [`eye`] module measures the eye of a bit pattern or estimates the worst case
//! from a pulse response, and the [`equalize`] module applies transmit and
//! receive equalization to a pulse response and searches settings for the best
//! eye. [`eye::mask`] checks an eye against a mask, including the USB 2.0
//! high-speed templates. The [`request`] module runs one link from a JSON
//! request that names the `.ibs` files, the driver, the receivers and the
//! netlist, as the `simulate` command reads it.

pub mod buffer;
pub mod check;
pub mod equalize;
pub mod eye;
pub mod link;
pub mod model;
pub mod parse;
pub mod pattern;
pub mod request;
