//! `ibis-si`: IBIS buffer models and channel signal integrity.
//!
//! This release holds the in-memory buffer model ([`model`]) and the semantic
//! checker for its I-V and V-T tables ([`check`]). It does not yet parse
//! `.ibs` files or simulate in the time domain.

pub mod check;
pub mod model;
