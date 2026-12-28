//! `ibis-si`: IBIS buffer models and channel signal integrity.
//!
//! [`parse`] reads the structure of an IBIS file and reports source lines.
//! The [`check`] module validates I-V and V-T tables in an in-memory
//! buffer [`model`]. The [`buffer`] module derives the switching coefficients
//! of an edge from its V-T waveforms and replays the edge into a load. The
//! [`link`] module simulates lossless transmission lines, driven by Thévenin
//! sources, by a buffer's derived coefficients or by a bit pattern of them.
//! The [`pattern`] module generates pseudo-random bit patterns. The
//! [`eye`] module computes the worst-case eye of a pulse response.

pub mod buffer;
pub mod check;
pub mod eye;
pub mod link;
pub mod model;
pub mod parse;
pub mod pattern;
