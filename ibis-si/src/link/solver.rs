use std::collections::BTreeMap;

use super::{
    Crossings, Driver, Error, Line, Netlist, Node, Overshoot, Package, Receiver, ReceiverReport,
    Source, MAX_SAMPLES,
};
use crate::buffer::Missing as BufferMissing;
use crate::buffer::{scan, Coefficients, Failure, Outside, Tables};
use crate::check::TableKind;
use crate::model::{Corner, Model};
use Error::Invalid;

pub(super) struct Link<'a> {
    nodes: Vec<Junction<'a>>,
    lines: Vec<Delay>,
    dt: f64,
    /// Each receiver's node and what its report reads.
    receivers: Vec<(usize, Reading)>,
}

/// The rails and thresholds a receiver's report reads.
/// Every node's pin trace, and the die trace of each node whose buffer sits
/// behind a series element.
pub(super) struct Traces {
    pub(super) pins: Vec<Vec<f64>>,
    pub(super) dies: Vec<Option<Vec<f64>>>,
}

pub(super) struct Reading {
    low: f64,
    high: f64,
    vinl: Option<f64>,
    vinh: Option<f64>,
}

/// Which end of the link a buffer goes to, for the error messages.
#[derive(Clone, Copy)]
enum Role {
    Driver,
    Receiver,
}

impl Role {
    fn unknown(self) -> &'static str {
        match self {
            Self::Driver => "unknown driver node",
            Self::Receiver => "unknown receiver node",
        }
    }

    fn pinned(self) -> &'static str {
        match self {
            Self::Driver => "a driver cannot be at a short or an ideal source",
            Self::Receiver => "a receiver cannot be at a short or an ideal source",
        }
    }
}

/// A buffer on its way to a node: the driver's, or a receiver's. The
/// coefficients outlive the link; the names and models need only outlive
/// the call.
struct Placed<'a, 'b> {
    name: &'b str,
    model: &'b Model,
    corner: Corner,
    coefficients: Option<&'a Coefficients>,
    start_s: f64,
    package: Option<Package>,
    role: Role,
}

/// A buffer's tables outside their range: the driver's output tables end,
/// which leaves no operating point.
fn outside(outside: Outside) -> Error {
    match outside {
        Outside::Table => Error::NoOperatingPoint,
        Outside::NonFinite => Error::NonFinite,
    }
}

fn failure(failure: Failure) -> Error {
    match failure {
        Failure::NonFinite => Error::NonFinite,
        Failure::NoSolution | Failure::Ambiguous => Error::NoOperatingPoint,
    }
}

/// The rails of a receiver in its corner: the references its clamps are
/// measured from, the ground clamp's or 0 V and the power clamp's or the
/// voltage range.
fn rails(model: &Model, corner: Corner) -> Result<(f64, f64), Error> {
    let reference = |kind: TableKind| -> Result<f64, Error> {
        kind.reference(model, corner)
            .ok_or(Error::Buffer(crate::buffer::Error::Missing(
                BufferMissing::Reference(kind),
            )))
    };
    Ok((
        reference(TableKind::GndClamp)?,
        reference(TableKind::PowerClamp)?,
    ))
}

impl<'a> Link<'a> {
    pub(super) fn new(
        net: &Netlist,
        driver: Option<&Driver<'a>>,
        receivers: &[Receiver<'_>],
    ) -> Result<Self, Error> {
        let count = net.nodes.len();
        // Without a buffer two nodes make a link; with one, a lone node is
        // the buffer's load alone.
        let (minimum, expected) = match driver {
            Some(_) => (1, "expected 1–64 nodes and one fewer line than nodes"),
            None => (2, "expected 2–64 nodes and one fewer line than nodes"),
        };
        if !(minimum..=64).contains(&count) || net.lines.len() != count - 1 {
            return Err(Invalid(expected));
        }
        let packages = || {
            driver
                .iter()
                .filter_map(|d| d.package)
                .chain(receivers.iter().filter_map(|r| r.package))
        };
        for package in packages() {
            package.validate()?;
        }
        // Each die behind a series element has a trace of its own.
        let separate = packages().filter(|p| p.series()).count();
        if net.samples > MAX_SAMPLES / (count + separate) {
            return Err(Error::SampleLimit);
        }
        let dt = positive(net.step_s, "step_s must be finite and positive")?;
        if net.samples == 0 || !(dt * net.samples as f64).is_finite() {
            return Err(Invalid("expected a positive, finite run duration"));
        }

        let mut nodes = Vec::with_capacity(count);
        let mut names = std::collections::BTreeMap::new();
        for (index, node) in net.nodes.iter().enumerate() {
            if node.name.trim().is_empty() || node.name.len() > 64 {
                return Err(Invalid("node names must be nonblank and at most 64 bytes"));
            }
            if names.insert(&node.name, index).is_some() {
                return Err(Invalid("duplicate node name"));
            }
            nodes.push(Junction::new(node, dt)?);
        }

        // Joining distinct components with exactly count - 1 lines gives a tree.
        let mut component: Vec<_> = (0..count).collect();
        let mut degree = vec![0; count];
        let mut lines = Vec::with_capacity(net.lines.len());
        for line in &net.lines {
            let &a = names
                .get(&line.from)
                .ok_or(Invalid("unknown 'from' node"))?;
            let &b = names.get(&line.to).ok_or(Invalid("unknown 'to' node"))?;
            let (left, right) = (component[a], component[b]);
            if left == right {
                return Err(Invalid("cycle in transmission lines"));
            }
            for id in &mut component {
                if *id == right {
                    *id = left;
                }
            }
            let delay = Delay::new(line, [a, b], dt, net.samples)?;
            for i in [a, b] {
                degree[i] += 1;
                nodes[i].g += delay.g;
                if !nodes[i].g.is_finite() {
                    return Err(Invalid("node conductance overflow"));
                }
            }
            lines.push(delay);
        }
        if degree.iter().any(|&d| d > 3) || degree.iter().filter(|&&d| d == 3).count() > 1 {
            return Err(Invalid("only one stub is supported"));
        }

        let mut link = Self {
            nodes,
            lines,
            dt,
            receivers: Vec::new(),
        };
        let driven = driver
            .map(|d| {
                if !(d.start_s.is_finite() && d.start_s >= 0.0) {
                    return Err(Invalid("driver start_s must be finite and nonnegative"));
                }
                link.attach(
                    net,
                    Placed {
                        name: d.node,
                        model: d.model,
                        corner: d.coefficients.corner,
                        coefficients: Some(d.coefficients),
                        start_s: d.start_s,
                        package: d.package,
                        role: Role::Driver,
                    },
                )
            })
            .transpose()?;
        for receiver in receivers {
            if ![receiver.vinl, receiver.vinh]
                .into_iter()
                .flatten()
                .all(|v| v.is_finite())
            {
                return Err(Invalid("receiver thresholds must be finite"));
            }
            let (low, high) = rails(receiver.model, receiver.corner)?;
            let index = link.attach(
                net,
                Placed {
                    name: receiver.node,
                    model: receiver.model,
                    corner: receiver.corner,
                    coefficients: None,
                    start_s: 0.0,
                    package: receiver.package,
                    role: Role::Receiver,
                },
            )?;
            link.receivers.push((
                index,
                Reading {
                    low,
                    high,
                    vinl: receiver.vinl,
                    vinh: receiver.vinh,
                },
            ));
        }
        // A driven link starts from its operating point. Without a driver
        // the link rests at zero unless some die draws current there.
        if driven.is_some() || link.draws_at_zero()? {
            link.settle(net, driven)?;
        }
        Ok(link)
    }

    /// Put a buffer's die at the node named `name`. Any package
    /// capacitance shunts the pin, with the node's own. Without a series
    /// element the die is the pin too, and its capacitance joins the same
    /// companion; behind one, the die has its own voltage and the branch
    /// to the pin is solved with it.
    fn attach(&mut self, net: &Netlist, buffer: Placed<'a, '_>) -> Result<usize, Error> {
        let Placed {
            name,
            model,
            corner,
            coefficients,
            start_s,
            package,
            role,
        } = buffer;
        let index = net
            .nodes
            .iter()
            .position(|n| n.name == name)
            .ok_or(Invalid(role.unknown()))?;
        let node = &mut self.nodes[index];
        let pinned = node.short || (node.source.is_some() && node.g_source == 0.0);
        if pinned || node.die.is_some() {
            return Err(Invalid(if pinned {
                role.pinned()
            } else {
                "a node holds at most one buffer"
            }));
        }
        let tables = match coefficients {
            Some(_) => Tables::new(model, corner),
            None => Tables::clamps(model, corner),
        }
        .map_err(Error::Buffer)?;
        let (low, high) = tables.range();
        let grid = tables.grid(low, high);
        let g_die = 2.0 * (tables.c_comp / self.dt);
        // The package capacitance shunts the pin, where the node's own
        // capacitor is; the two share one companion.
        let g_package = 2.0 * (package.map_or(0.0, |p| p.c_f) / self.dt);
        if !(g_die.is_finite() && g_package.is_finite()) {
            return Err(Error::NonFinite);
        }
        node.g += g_package;
        node.g_c += g_package;
        let series = match package.filter(|p| p.series()) {
            None => {
                node.g += g_die;
                node.g_c += g_die;
                None
            }
            Some(package) => Some(Series::new(package, self.dt)?),
        };
        node.die = Some(Die {
            tables,
            grid,
            range: (low, high),
            coefficients,
            start_s,
            series,
            g_d: g_die,
            v: 0.0,
            cap_v: 0.0,
            inductor_i: 0.0,
        });
        Ok(index)
    }

    /// Whether any die draws current with every pin at 0 V.
    fn draws_at_zero(&self) -> Result<bool, Error> {
        for node in &self.nodes {
            if node.die.is_some() && node.die_dc(0.0)?.0 != 0.0 {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Bring the link to its DC operating point with no source active and
    /// a driver in the start state of its edge. A lossless line is a short
    /// at DC, so every pin sits at one voltage, which the resistive loads
    /// and the dies set unless a short, an ideal source or an inductor
    /// pins it to zero; each die behind a resistance then sits at the
    /// voltage its own tables give. Each line carries what the nodes
    /// beyond it draw, held as the two travelling waves `(v ∓ i·Z)/2`;
    /// capacitors are charged and an inductor biased.
    fn settle(&mut self, net: &Netlist, driver: Option<usize>) -> Result<(), Error> {
        // Two elements that are shorts at DC would share one current.
        let sinks: Vec<usize> = self
            .nodes
            .iter()
            .enumerate()
            .filter(|(_, n)| n.is_sink())
            .map(|(j, _)| j)
            .collect();
        if sinks.len() > 1 {
            return Err(Invalid(
                "a driven link allows at most one short, ideal source or inductor",
            ));
        }
        let g: f64 = self.nodes.iter().map(|n| n.g_dc).sum();
        let v = match sinks.first() {
            Some(_) => {
                for node in &self.nodes {
                    node.die_dc(0.0)?;
                }
                0.0
            }
            None => self.solve_dc(g, driver)?,
        };
        // What each node draws at the common voltage: its resistive loads,
        // and at a die what the die draws through its package.
        let dies: Vec<(f64, f64)> = self
            .nodes
            .iter()
            .map(|n| n.die_dc(v))
            .collect::<Result<_, _>>()?;
        let mut draw: Vec<f64> = self.nodes.iter().map(|n| n.g_dc * v).collect();
        for (draw, &(current, _)) in draw.iter_mut().zip(&dies) {
            *draw += current;
        }
        // Root the tree at the sink, or else at the driver, so that each
        // line carries the draw of the node hanging off it and that node's
        // subtree: the children accumulate into their parents, leaves first.
        let root = sinks.first().copied().or(driver).unwrap_or(0);
        let (order, parent) = self.tree(root);
        for &j in order[1..].iter().rev() {
            draw[parent[j]] += draw[j];
        }
        for node in &mut self.nodes {
            node.v = v;
            node.cap_v = v;
        }
        for (node, &(current, v_die)) in self.nodes.iter_mut().zip(&dies) {
            if let Some(die) = &mut node.die {
                die.cap_v = v_die;
                die.v = v_die;
                if die.series.as_ref().is_some_and(|s| s.inductive) {
                    die.inductor_i = current;
                }
            }
        }
        if self.nodes[root].g_l > 0.0 {
            self.nodes[root].inductor_i = -draw[root];
        }
        for (line, state) in net.lines.iter().zip(&mut self.lines) {
            let [a, b] = state.ends;
            // The current from a to b is the draw of the end hanging off the
            // other, negative when that end is a.
            let current = if parent[a] == b { -draw[a] } else { draw[b] };
            let waves = [
                (v - current * line.z_ohm) * 0.5,
                (v + current * line.z_ohm) * 0.5,
            ];
            state.history.fill(waves);
            state.older = waves;
            state.incoming = waves;
        }
        Ok(())
    }

    /// The common pin voltage at DC: where the resistive loads and every
    /// die balance, in the driver's range if there is one. The residual is
    /// piecewise linear in the pin voltage. A die at its pin breaks it at
    /// its own table points; behind a series resistance, at each point
    /// moved by the current it draws through the resistance. Those must
    /// not decrease along the tables, or some pin voltage would give the
    /// die several voltages, and the link no single operating point.
    fn solve_dc(&self, g: f64, driver: Option<usize>) -> Result<f64, Error> {
        let mut grid: Vec<f64> = Vec::new();
        let mut range = (f64::NEG_INFINITY, f64::INFINITY);
        for (j, node) in self.nodes.iter().enumerate() {
            let Some(die) = &node.die else {
                continue;
            };
            let Some(g_s) = die.series.as_ref().and_then(Series::dc) else {
                grid.extend_from_slice(&die.grid);
                if Some(j) == driver {
                    range = die.range;
                }
                continue;
            };
            let (ku, kd) = die.state();
            let points = [die.range.0]
                .into_iter()
                .chain(die.grid.iter().copied())
                .chain([die.range.1])
                .filter(|b| b.is_finite());
            let mut mapped = Vec::new();
            for b in points {
                let out = die.tables.at(b).map_err(outside)?.scaled(ku, kd);
                let v = b + out / g_s;
                if mapped.last().is_some_and(|&previous| v < previous) {
                    return Err(Error::NoOperatingPoint);
                }
                mapped.push(v);
            }
            if Some(j) == driver {
                let last = mapped.len() - 1;
                range = (mapped[0], mapped[last]);
                mapped.drain(..=0);
                mapped.truncate(last - 1);
            }
            grid.extend(mapped);
        }
        grid.sort_by(f64::total_cmp);
        grid.dedup();
        let residual = |v: f64| {
            let shunt = g * v;
            let mut current = 0.0;
            let mut rounding = shunt.abs() * (4.0 * f64::EPSILON);
            for node in &self.nodes {
                if node.die.is_some() {
                    let drawn = node
                        .die_dc(v)
                        .map_err(|e| match e {
                            Error::NonFinite => Failure::NonFinite,
                            _ => Failure::NoSolution,
                        })?
                        .0;
                    current += drawn;
                    rounding += drawn.abs() * (4.0 * f64::EPSILON);
                }
            }
            let value = shunt + current;
            if !value.is_finite() {
                return Err(Failure::NonFinite);
            }
            Ok(if value.abs() <= rounding { 0.0 } else { value })
        };
        scan(&grid, range, g, 0.0, residual).map_err(failure)
    }

    pub(super) fn step(
        &mut self,
        k: usize,
    ) -> Result<impl Iterator<Item = (f64, Option<f64>)> + '_, Error> {
        // Read every port before writing any new waves, even at one-step delays.
        for line in &mut self.lines {
            line.receive(&mut self.nodes);
        }
        for node in &mut self.nodes {
            node.solve(k, self.dt)?;
        }
        for line in &mut self.lines {
            line.send(&self.nodes)?;
        }
        Ok(self.nodes.iter().map(|n| {
            (
                n.v,
                n.die.as_ref().and_then(|d| d.series.as_ref().map(|_| d.v)),
            )
        }))
    }

    /// Run every interval: each pin's trace, and each die's behind a
    /// series element.
    pub(super) fn trace(&mut self, samples: usize) -> Result<Traces, Error> {
        let mut traces = Traces {
            pins: self
                .nodes
                .iter()
                .map(|_| Vec::with_capacity(samples))
                .collect(),
            dies: self
                .nodes
                .iter()
                .map(|n| {
                    n.die
                        .as_ref()
                        .and_then(|d| d.series.as_ref().map(|_| Vec::with_capacity(samples)))
                })
                .collect(),
        };
        for k in 0..samples {
            let step: Vec<_> = self.step(k)?.collect();
            for ((pin, die), (v, v_die)) in traces.pins.iter_mut().zip(&mut traces.dies).zip(step) {
                pin.push(v);
                if let (Some(die), Some(v_die)) = (die, v_die) {
                    die.push(v_die);
                }
            }
        }
        Ok(traces)
    }

    /// What each receiver's die saw, read from its trace.
    pub(super) fn reports(
        &self,
        net: &Netlist,
        traces: &Traces,
    ) -> Result<BTreeMap<String, ReceiverReport>, Error> {
        let mut reports = BTreeMap::new();
        for &(index, ref reading) in &self.receivers {
            let die = self.nodes[index]
                .die
                .as_ref()
                .ok_or(Invalid("a receiver lost its buffer"))?;
            let trace = traces.dies[index].as_deref().unwrap_or(&traces.pins[index]);
            let mut clamp_peak_a = 0.0_f64;
            for &v in trace {
                let current = die
                    .tables
                    .at(v)
                    .map_err(|outside| match outside {
                        Outside::Table => Error::NonFinite,
                        Outside::NonFinite => Error::NonFinite,
                    })?
                    .clamps();
                if !current.is_finite() {
                    return Err(Error::NonFinite);
                }
                clamp_peak_a = clamp_peak_a.max(current.abs());
            }
            let crossing = |threshold| Crossings::of(trace, net.step_s, threshold);
            reports.insert(
                net.nodes[index].name.clone(),
                ReceiverReport {
                    overshoot: Overshoot::of(trace, reading.low, reading.high),
                    clamp_peak_a,
                    vinl: reading.vinl.map(crossing),
                    vinh: reading.vinh.map(crossing),
                },
            );
        }
        Ok(reports)
    }

    /// The nodes in breadth-first order from `root`, and each node's parent,
    /// the root being its own.
    fn tree(&self, root: usize) -> (Vec<usize>, Vec<usize>) {
        let mut neighbours: Vec<Vec<usize>> = vec![Vec::new(); self.nodes.len()];
        for line in &self.lines {
            let [a, b] = line.ends;
            neighbours[a].push(b);
            neighbours[b].push(a);
        }
        let mut parent = vec![usize::MAX; self.nodes.len()];
        parent[root] = root;
        let mut order = vec![root];
        let mut next = 0;
        while let Some(&j) = order.get(next) {
            for &c in &neighbours[j] {
                if parent[c] == usize::MAX {
                    parent[c] = j;
                    order.push(c);
                }
            }
            next += 1;
        }
        (order, parent)
    }
}

fn positive(x: f64, message: &'static str) -> Result<f64, Error> {
    if x.is_finite() && x > 0.0 {
        Ok(x)
    } else {
        Err(Invalid(message))
    }
}

fn conductance(r: f64) -> Result<f64, Error> {
    positive(1.0 / r, "invalid resistance or impedance")
}

struct Junction<'a> {
    source: Option<Source>,
    short: bool,
    /// The buffer at the die, if the node has one.
    die: Option<Die<'a>>,
    g: f64,
    g_source: f64,
    g_c: f64,
    g_l: f64,
    /// The resistive loads at DC: `r_ohm` and a source's series resistance.
    g_dc: f64,
    cap_v: f64,
    inductor_i: f64,
    incoming_i: f64,
    v: f64,
}

impl<'a> Junction<'a> {
    fn new(node: &Node, dt: f64) -> Result<Self, Error> {
        let short = node.r_ohm == Some(0.0);
        let g_r = match node.r_ohm {
            None | Some(0.0) => 0.0,
            Some(r) => conductance(r)?,
        };
        let mut g_source = 0.0;
        if let Some(s) = node.source {
            if !s.volts.is_finite() || s.stop.is_some_and(|stop| stop <= s.start) {
                return Err(Invalid("invalid source voltage or pulse interval"));
            }
            if s.r_ohm != 0.0 {
                g_source = conductance(s.r_ohm)?;
            } else if short {
                return Err(Invalid("ideal voltage source across a short"));
            }
        }
        let g_c = match node.c_f {
            Some(c) => positive(2.0 * (c / dt), "invalid capacitance")?,
            None => 0.0,
        };
        let g_l = match node.l_h {
            Some(l) => positive(0.5 * (dt / l), "invalid inductance")?,
            None => 0.0,
        };
        Ok(Self {
            source: node.source,
            short,
            die: None,
            g: g_source + g_r + g_c + g_l,
            g_source,
            g_c,
            g_l,
            g_dc: g_source + g_r,
            cap_v: 0.0,
            inductor_i: 0.0,
            incoming_i: 0.0,
            v: 0.0,
        })
    }

    /// Whether the node is a short at DC, taking an unknown current.
    fn is_sink(&self) -> bool {
        self.short || self.g_l > 0.0 || (self.source.is_some() && self.g_source == 0.0)
    }

    /// At DC with the pin at `v`: the current into the node's die and the
    /// die's voltage. The die is at the pin unless a series resistance
    /// separates them; an inductor is a short.
    fn die_dc(&self, v: f64) -> Result<(f64, f64), Error> {
        let Some(die) = &self.die else {
            return Ok((0.0, v));
        };
        let state = die.state();
        let Some(g_s) = die.series.as_ref().and_then(Series::dc) else {
            let current = die.tables.at(v).map_err(outside)?.scaled(state.0, state.1);
            if !current.is_finite() {
                return Err(Error::NonFinite);
            }
            return Ok((current, v));
        };
        let v_die = die
            .tables
            .solve(&die.grid, die.range, state, None, (g_s, g_s * v))
            .map_err(failure)?;
        Ok((g_s * (v - v_die), v_die))
    }

    fn solve(&mut self, k: usize, dt: f64) -> Result<(), Error> {
        let drive = self
            .source
            .filter(|s| k >= s.start && s.stop.is_none_or(|end| k < end))
            .map_or(0.0, |s| s.volts);

        // Each port injects (2a - v)/Z. At the interval midpoint the shunt
        // currents are (2C/dt)(v - cap_v) and inductor_i + (dt/2L)v.
        if self.short {
            self.v = 0.0;
        } else if self.source.is_some() && self.g_source == 0.0 {
            self.v = drive;
        } else if let Some(die) = &mut self.die {
            match &die.series {
                None => {
                    // The buffer balances its tables at the midpoint time against
                    // the rest of the node: its linear parts draw g·v − supply.
                    let supply = self.incoming_i + self.g_source * drive - self.inductor_i;
                    let capacitor = (self.g_c != 0.0).then_some((self.g_c, self.cap_v));
                    self.v = die.solve(k, dt, capacitor, self.g - self.g_c, supply)?;
                }
                Some(series) => {
                    // Behind a package the die balances its tables, its own
                    // capacitance and the branch to the pin, which itself draws
                    // what the node holds and the lines bring.
                    let supply = self.incoming_i + self.g_source * drive + self.g_c * self.cap_v
                        - self.inductor_i;
                    let (v_die, v_pin) = die.solve_through(k, dt, series, (self.g, supply))?;
                    self.v = v_pin;
                    die.v = v_die;
                    if series.inductive {
                        let current = series.g * (v_pin - v_die) + series.bias * die.inductor_i;
                        die.inductor_i += 2.0 * (current - die.inductor_i);
                    }
                    die.cap_v += 2.0 * (v_die - die.cap_v);
                }
            }
        } else {
            self.v = (self.incoming_i + self.g_source * drive + self.g_c * self.cap_v
                - self.inductor_i)
                / self.g;
        }
        self.incoming_i = 0.0;
        if self.g_c > 0.0 {
            self.cap_v += 2.0 * (self.v - self.cap_v);
        }
        self.inductor_i += 2.0 * (self.g_l * self.v);
        let finite = self.v.is_finite() && self.cap_v.is_finite() && self.inductor_i.is_finite();
        let die_finite = self
            .die
            .as_ref()
            .is_none_or(|d| d.v.is_finite() && d.cap_v.is_finite() && d.inductor_i.is_finite());
        if !(finite && die_finite) {
            return Err(Invalid("node solution overflow"));
        }
        Ok(())
    }
}

/// The buffer at a node: its tables on their grid, the edge's coefficients
/// when it drives, and the simulation time the trace begins.
struct Die<'a> {
    tables: Tables,
    grid: Vec<f64>,
    range: (f64, f64),
    coefficients: Option<&'a Coefficients>,
    start_s: f64,
    /// The package between the die and the pin, when it has a series element.
    series: Option<Series>,
    /// The die capacitance as `2C/dt`, when the die is behind a series element.
    g_d: f64,
    /// The die voltage at the interval's midpoint.
    v: f64,
    /// The die capacitance's voltage at the start of the interval.
    cap_v: f64,
    /// The series inductor's current at the start of the interval, from the
    /// pin into the die.
    inductor_i: f64,
}

/// The series resistance and inductance between a pin and its die, by the
/// midpoint rule over one interval of `dt`: the branch draws
/// `g · (v_pin − v_die) + bias · i` from the pin at the interval's
/// midpoint, where `i` is the inductor's current at the start of the
/// interval. The inductor's current then ends at twice its midpoint less
/// its start, as the capacitor voltages do.
struct Series {
    g: f64,
    bias: f64,
    inductive: bool,
    r_ohm: f64,
}

impl Series {
    fn new(package: Package, dt: f64) -> Result<Self, Error> {
        let denominator = 2.0 * package.l_h + package.r_ohm * dt;
        let g = if package.l_h > 0.0 {
            dt / denominator
        } else {
            conductance(package.r_ohm)?
        };
        let bias = 2.0 * package.l_h / denominator;
        if g.is_finite() && bias.is_finite() {
            Ok(Self {
                g,
                bias,
                inductive: package.l_h > 0.0,
                r_ohm: package.r_ohm,
            })
        } else {
            Err(Error::NonFinite)
        }
    }

    /// The branch conductance at DC: the inductor is a short, so `1/R` when
    /// the resistance is nonzero; without one the die is at the pin.
    fn dc(&self) -> Option<f64> {
        (self.r_ohm > 0.0).then(|| 1.0 / self.r_ohm)
    }
}

impl Die<'_> {
    /// `(Ku, Kd)` at simulation time `time`: the start state until
    /// `start_s`, then the trace with `start_s` at its reference time. A
    /// receiver has no coefficients.
    fn at(&self, time: f64) -> (f64, f64) {
        match self.coefficients {
            None => (0.0, 0.0),
            Some(c) => {
                if time < self.start_s {
                    c.start_state()
                } else {
                    c.at(time - self.start_s + c.start_s)
                }
            }
        }
    }

    fn state(&self) -> (f64, f64) {
        self.coefficients.map_or((0.0, 0.0), |c| c.start_state())
    }

    /// The node's pad voltage at sample `k`, an interval of `dt`, with the
    /// die at the pin: the tables at the interval's midpoint time balance
    /// the shunt `g·v − i` and the capacitor `(g_c, v_c)`.
    fn solve(
        &self,
        k: usize,
        dt: f64,
        capacitor: Option<(f64, f64)>,
        g: f64,
        i: f64,
    ) -> Result<f64, Error> {
        let time = (k as f64 + 0.5) * dt;
        let failure = |failure| match failure {
            Failure::NoSolution => Error::NoSolution {
                sample: k,
                time_s: time,
            },
            Failure::Ambiguous => Error::AmbiguousSolution {
                sample: k,
                time_s: time,
            },
            Failure::NonFinite => Error::NonFinite,
        };
        self.tables
            .solve(&self.grid, self.range, self.at(time), capacitor, (g, i))
            .map_err(failure)
    }

    /// The die and pin voltages at sample `k` with the die behind the
    /// series branch `series`: the tables at the midpoint time balance the
    /// die capacitance and the branch at the die, and the pin's shunt
    /// `g·v − i` at the pin.
    fn solve_through(
        &self,
        k: usize,
        dt: f64,
        series: &Series,
        (g, i): (f64, f64),
    ) -> Result<(f64, f64), Error> {
        let time = (k as f64 + 0.5) * dt;
        let failure = |failure| match failure {
            Failure::NoSolution => Error::NoSolution {
                sample: k,
                time_s: time,
            },
            Failure::Ambiguous => Error::AmbiguousSolution {
                sample: k,
                time_s: time,
            },
            Failure::NonFinite => Error::NonFinite,
        };
        self.tables
            .solve_through(
                &self.grid,
                self.range,
                self.at(time),
                (self.g_d, self.cap_v),
                (series.g, series.bias * self.inductor_i),
                (g, i),
            )
            .map_err(failure)
    }
}

struct Delay {
    ends: [usize; 2],
    g: f64,
    fraction: f64,
    // Each slot holds both travelling voltages, indexed by destination.
    history: Vec<[f64; 2]>,
    head: usize,
    older: [f64; 2],
    incoming: [f64; 2],
}

impl Delay {
    fn new(line: &Line, ends: [usize; 2], dt: f64, samples: usize) -> Result<Self, Error> {
        if !line.delay_s.is_finite() || line.delay_s < dt {
            return Err(Invalid("delay_s must be finite and at least one step"));
        }
        // No wave launched during the run can return from beyond its horizon.
        let mut steps = (line.delay_s / dt).min(samples as f64);
        if (steps - steps.round()).abs() <= 4.0 * f64::EPSILON * steps {
            steps = steps.round();
        }
        Ok(Self {
            ends,
            g: conductance(line.z_ohm)?,
            fraction: steps.fract(),
            history: vec![[0.0; 2]; steps as usize],
            head: 0,
            older: [0.0; 2],
            incoming: [0.0; 2],
        })
    }

    fn receive(&mut self, nodes: &mut [Junction]) {
        let next = self.history[self.head];
        for (p, &i) in self.ends.iter().enumerate() {
            self.incoming[p] = (1.0 - self.fraction) * next[p] + self.fraction * self.older[p];
            nodes[i].incoming_i += 2.0 * (self.g * self.incoming[p]);
        }
        self.older = next;
    }

    fn send(&mut self, nodes: &[Junction]) -> Result<(), Error> {
        // v = incident + reflected. Deliver each reflection to the opposite port.
        let [a, b] = self.ends;
        let waves = [nodes[b].v - self.incoming[1], nodes[a].v - self.incoming[0]];
        if !waves.iter().all(|v| v.is_finite()) {
            return Err(Invalid("travelling wave overflow"));
        }
        self.history[self.head] = waves;
        self.head = (self.head + 1) % self.history.len();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Energy at the end of an interval, computed directly from stored state.
    // Each wave in flight occupies dt at power V²/Z. The oldest slice of a
    // fractional delay occupies only fraction * dt.
    fn stored_joules(net: &Netlist, link: &Link) -> f64 {
        let mut energy = 0.0;
        for (line, state) in net.lines.iter().zip(&link.lines) {
            let square = |[a, b]: &[f64; 2]| a * a + b * b;
            let sum = state.history.iter().map(square).sum::<f64>()
                + state.fraction * square(&state.older);
            energy += net.step_s * sum / line.z_ohm;
        }
        for (node, state) in net.nodes.iter().zip(&link.nodes) {
            energy += 0.5 * node.c_f.unwrap_or_default() * state.cap_v.powi(2)
                + 0.5 * node.l_h.unwrap_or_default() * state.inductor_i.powi(2);
        }
        energy
    }

    #[test]
    fn source_free_lc_link_does_not_gain_energy() {
        let mut net: Netlist = serde_json::from_str(
            r#"{
            "step_s": 1e-10, "samples": 2000,
            "nodes": [
                {"name":"tx", "source":{"volts":1, "r_ohm":0, "stop":4}},
                {"name":"rx", "c_f":2e-11, "l_h":5e-8}
            ],
            "lines": [{"from":"tx", "to":"rx", "z_ohm":50, "delay_s":1e-9}]
        }"#,
        )
        .unwrap();
        // Four 1 V intervals of incident wave before anything reaches the load.
        let initial = 4.0 * net.step_s / 50.0;
        let tol = initial * 1e-12;
        for delay_steps in [10.0, 10.25] {
            net.lines[0].delay_s = delay_steps * net.step_s;
            let mut link = Link::new(&net, None, &[]).unwrap();
            let mut previous = initial;
            for k in 0..net.samples {
                let (tx, _) = link.step(k).unwrap().next().unwrap();
                if k < 4 {
                    continue;
                }
                // The zero-volt ideal source acts as a lossless short.
                assert_eq!(tx, 0.0);
                let energy = stored_joules(&net, &link);
                assert!(
                    energy <= previous + tol,
                    "energy rose at {k}: {previous} -> {energy}"
                );
                if delay_steps == 10.0 {
                    assert!((energy - initial).abs() < tol, "energy at {k}: {energy}");
                }
                previous = energy;
            }
        }
    }
}
