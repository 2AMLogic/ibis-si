//! `ibis-si`: IBIS buffer models and channel signal integrity.
//!
//! The [`check`] module validates I-V and V-T tables in an in-memory
//! buffer [`model`]. The [`eye`] module computes the worst-case eye of a
//! pulse response. The [`link`] module simulates lossless transmission lines.

pub mod check;
pub mod eye;
pub mod link;
pub mod model;
