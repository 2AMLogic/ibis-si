//! Netlist and model fixtures shared by the link simulation tests.

#![allow(dead_code)] // Each integration test target uses a subset of these fixtures.

use ibis_si::link::{Node, Package, Receiver};
use ibis_si::model::{Corner, Corners, IvPoint, Model};

/// A node with nothing but a name.
pub fn node(name: &str) -> Node {
    Node {
        name: name.into(),
        ..Node::default()
    }
}

/// A table of `(pad voltage, current)` rows with one current in every
/// corner.
pub fn table(points: &[(f64, f64)]) -> Vec<IvPoint> {
    points
        .iter()
        .map(|&(v, i)| IvPoint {
            voltage: v,
            current: Corners::uniform(i),
        })
        .collect()
}

/// A receiver that holds nothing: no clamps, no die capacitance, with the
/// given rails.
pub fn bare(voltage_range: f64) -> Model {
    Model {
        voltage_range: Some(Corners::uniform(voltage_range)),
        c_comp: Some(Corners::uniform(0.0)),
        ..Model::default()
    }
}

pub fn receiver<'a>(node: &'a str, model: &'a Model, package: Option<Package>) -> Receiver<'a> {
    Receiver {
        node,
        model,
        corner: Corner::Typ,
        package,
        vinl: None,
        vinh: None,
    }
}

/// The largest distance between two traces.
pub fn gap(a: &[f64], b: &[f64]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(x, y)| (x - y).abs())
        .fold(0.0, f64::max)
}
