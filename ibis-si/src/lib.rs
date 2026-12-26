//! `ibis-si`: IBIS buffer models and channel signal integrity.
//!
//! The [`check`] module validates I-V and V-T tables in an in-memory
//! buffer [`model`]. The [`link`] module simulates lossless transmission lines.

pub mod check;
pub mod link;
pub mod model;
