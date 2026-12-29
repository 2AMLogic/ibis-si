use std::collections::BTreeMap;

use super::channel::{positive_definite, Channel, Stepper, MAX_CHANNELS};
use super::fit::Term;
use super::lossy;
use super::{
    Crossings, Driver, Error, Line, LineFit, Netlist, Node, Overshoot, Package, Pair,
    PatternDriver, Receiver, ReceiverReport, Rlgc, Source, DEFAULT_FIT_TOLERANCE, MAX_BITS,
    MAX_SAMPLES,
};
use crate::buffer::Missing as BufferMissing;
use crate::buffer::{scan, time_fraction, Coefficients, Failure, Outside, Tables};
use crate::check::{Edge, TableKind};
use crate::model::{Corner, Model};
use Error::Invalid;

pub(super) struct Link<'a> {
    nodes: Vec<Junction<'a>>,
    lines: Vec<Segment>,
    channels: Vec<Stepper>,
    /// The groups of nodes that channels couple within a step.
    clusters: Vec<Cluster>,
    /// The coupled pair, which then is the whole link: there are no lines.
    pair: Option<Coupled>,
    dt: f64,
    /// Each receiver's node and what its report reads.
    receivers: Vec<(usize, Reading)>,
}

/// Every node's pin trace, the die trace of each node whose buffer sits
/// behind a series element, and each receiver's largest clamp current.
pub(super) struct Traces {
    pub(super) pins: Vec<Vec<f64>>,
    pub(super) dies: Vec<Option<Vec<f64>>>,
    /// For each receiver's node, the largest absolute clamp current its
    /// die drew at a sample, with the dynamic clamps at the offset each
    /// sample was solved with.
    pub(super) clamp_peaks: Vec<Option<f64>>,
}

/// The rails and thresholds a receiver's report reads.
struct Reading {
    low: f64,
    high: f64,
    vinl: Option<f64>,
    vinh: Option<f64>,
}

/// A buffer assigned to a pin. Only the switching coefficients are
/// borrowed for the duration of the simulation.
pub(super) struct Placed<'a, 'b> {
    node: &'b str,
    model: &'b Model,
    trace: Trace<'a>,
    package: Option<Package>,
}

impl<'a> Placed<'a, 'a> {
    pub(super) fn edge(driver: &Driver<'a>) -> Result<Self, Error> {
        if !(driver.start_s.is_finite() && driver.start_s >= 0.0) {
            return Err(Invalid("driver start_s must be finite and nonnegative"));
        }
        Ok(Self {
            node: driver.node,
            model: driver.model,
            trace: Trace::Edge {
                coefficients: driver.coefficients,
                start_s: driver.start_s,
            },
            package: driver.package,
        })
    }

    /// Delay a pattern's launch of bit 0 to `delay_s`.
    pub(super) fn delayed(mut self, delay_s: f64) -> Self {
        if let Trace::Pattern(schedule) = &mut self.trace {
            schedule.start_s = delay_s;
        }
        self
    }

    pub(super) fn pattern(
        driver: &PatternDriver<'a>,
        package: Option<Package>,
    ) -> Result<Self, Error> {
        Ok(Self {
            node: driver.node,
            model: driver.model,
            trace: Trace::pattern(driver)?,
            package,
        })
    }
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
        channels: &[Channel],
        drivers: Vec<Placed<'a, '_>>,
        receivers: &[Receiver<'_>],
    ) -> Result<Self, Error> {
        let count = net.nodes.len();
        // Without a buffer two nodes make a link; with one, a lone node is
        // the buffer's load alone.
        let (minimum, expected) = if drivers.is_empty() {
            (2, "expected 2–64 nodes and one fewer line than nodes")
        } else {
            (1, "expected 1–64 nodes and one fewer line than nodes")
        };
        if net.pair.is_some() {
            if !channels.is_empty() {
                return Err(Invalid("channels on a coupled pair are not supported"));
            }
            if count != 4 || !net.lines.is_empty() {
                return Err(Invalid(
                    "a coupled pair takes exactly its four nodes and no lines",
                ));
            }
        } else if channels.is_empty() {
            if !(minimum..=64).contains(&count) || net.lines.len() != count - 1 {
                return Err(Invalid(expected));
            }
        } else {
            if channels.len() > MAX_CHANNELS {
                return Err(Invalid("at most 64 channels are allowed"));
            }
            // A channel of N ports joins as N − 1 lines would.
            let joins: usize = channels
                .iter()
                .map(|c| c.ports.len().saturating_sub(1))
                .sum();
            if !(1..=64).contains(&count) || net.lines.len().saturating_add(joins) != count - 1 {
                return Err(Invalid(
                    "expected 1–64 nodes, with lines and channels forming a tree over them",
                ));
            }
        }
        let packages = || {
            drivers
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

        let pair = net
            .pair
            .as_ref()
            .map(|pair| Coupled::new(pair, &names, &mut nodes, dt, net.samples))
            .transpose()?;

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
            let segment = Segment::new(line, lines.len(), [a, b], dt, net.samples)?;
            for i in [a, b] {
                degree[i] += 1;
                nodes[i].g += segment.g();
                if !nodes[i].g.is_finite() {
                    return Err(Invalid("node conductance overflow"));
                }
            }
            lines.push(segment);
        }
        let mut steppers = Vec::with_capacity(channels.len());
        for (index, channel) in channels.iter().enumerate() {
            let bad = |reason| Error::Channel {
                channel: index,
                reason,
            };
            if channel.ports.len() > super::MAX_CHANNEL_PORTS {
                return Err(bad("a channel has 1 to 8 ports"));
            }
            let mut ports = Vec::with_capacity(channel.ports.len());
            for name in &channel.ports {
                let &node = names.get(name).ok_or(bad("unknown port node"))?;
                if ports.contains(&node) {
                    return Err(bad("repeated port node"));
                }
                ports.push(node);
            }
            for &node in ports.iter().skip(1) {
                let (left, right) = (component[ports[0]], component[node]);
                if left == right {
                    return Err(bad("its ports are already joined: a cycle"));
                }
                for id in &mut component {
                    if *id == right {
                        *id = left;
                    }
                }
            }
            steppers.push(Stepper::new(channel, index, ports, dt)?);
        }
        if degree.iter().any(|&d| d > 3) || degree.iter().filter(|&&d| d == 3).count() > 1 {
            return Err(Invalid("only one stub is supported"));
        }

        let mut link = Self {
            nodes,
            lines,
            channels: steppers,
            clusters: Vec::new(),
            pair,
            dt,
            receivers: Vec::new(),
        };
        let driven = drivers
            .into_iter()
            .map(|d| link.attach(net, d))
            .collect::<Result<Vec<_>, _>>()?;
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
                    node: receiver.node,
                    model: receiver.model,
                    trace: Trace::Receiver(receiver.corner),
                    package: receiver.package,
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
        link.clusters = Cluster::all(&link.nodes, &link.channels)?;
        if let Some(pair) = &mut link.pair {
            pair.cluster(&link.nodes)?;
        }
        // A driven link starts from its operating point. Without a driver
        // the link rests at zero unless some die draws current there.
        if !driven.is_empty() || link.draws_at_zero()? {
            link.settle(&driven)?;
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
            node: name,
            model,
            trace,
            package,
        } = buffer;
        let (unknown, pinned) = match trace {
            Trace::Receiver(_) => (
                "unknown receiver node",
                "a receiver cannot be at a short or an ideal source",
            ),
            _ => (
                "unknown driver node",
                "a driver cannot be at a short or an ideal source",
            ),
        };
        let index = net
            .nodes
            .iter()
            .position(|n| n.name == name)
            .ok_or(Invalid(unknown))?;
        let node = &mut self.nodes[index];
        if node.short || (node.source.is_some() && node.g_source == 0.0) {
            return Err(Invalid(pinned));
        }
        if node.die.is_some() {
            return Err(Invalid("a node holds at most one buffer"));
        }
        // A submodel that applies to the buffer's state here is either
        // simulated, as a dynamic clamp on a receiver is, or refused.
        let driving = !matches!(trace, Trace::Receiver(_));
        if let Some(added) = model.unresolved_submodel(driving) {
            return Err(Error::UnresolvedSubmodel {
                name: added.name.clone(),
                driving,
            });
        }
        if let Some(added) = model.unsimulated_submodel(driving) {
            return Err(Error::Submodel {
                name: added.submodel.name.clone(),
                kind: added.submodel.kind,
                driving,
            });
        }
        let tables = match &trace {
            Trace::Receiver(corner) => Tables::clamps(model, *corner),
            Trace::Edge { coefficients, .. } => Tables::new(model, coefficients.corner),
            Trace::Pattern(schedule) => Tables::new(model, schedule.corner),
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
            trace,
            series,
            g_d: g_die,
            v: 0.0,
            before: 0.0,
            cap_v: 0.0,
            inductor_i: 0.0,
            dt: self.dt,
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
    /// a driver in the start state of its edge. Where every line is a
    /// short at DC, every pin sits at one voltage, which the resistive
    /// loads and the dies set unless a short, an ideal source or an
    /// inductor pins it to zero. A line with series resistance or shunt
    /// conductance is a resistive two-port instead, and the pins each
    /// have a voltage of their own, from [`Self::solve_network`]. Each
    /// die behind a resistance sits at the voltage its own tables give.
    /// Each line holds the waves of the current it carries, capacitors
    /// are charged and an inductor biased.
    fn settle(&mut self, drivers: &[usize]) -> Result<(), Error> {
        // Two elements that are shorts at DC would share one current.
        let sinks: Vec<usize> = self
            .nodes
            .iter()
            .enumerate()
            .filter(|(_, n)| n.is_sink())
            .map(|(j, _)| j)
            .collect();
        // A pair's two conductors are separate circuits at DC, which
        // `solve_network` checks one by one.
        if self.pair.is_none() && self.channels.is_empty() && sinks.len() > 1 {
            return Err(Invalid(
                "a driven link allows at most one short, ideal source or inductor",
            ));
        }
        let shorts = self.pair.is_none()
            && self.channels.is_empty()
            && self.lines.iter().all(|segment| segment.dc().is_none());
        let g: f64 = self.nodes.iter().map(|n| n.g_dc).sum();
        let count = self.nodes.len();
        let voltages = match sinks.first() {
            Some(_) if shorts => {
                for node in &self.nodes {
                    node.die_dc(0.0)?;
                }
                vec![0.0; count]
            }
            // Two drivers are attached only to a pair, never here.
            None if shorts => vec![self.solve_dc(g, drivers.first().copied())?; count],
            _ => self.solve_network(&sinks)?,
        };
        // What each node draws at its voltage: its resistive loads, at a
        // die what the die draws through its package, and at a line that
        // is not a short, its shunt conductance and the current it carries.
        let dies: Vec<(f64, f64)> = self
            .nodes
            .iter()
            .zip(&voltages)
            .map(|(n, &v)| n.die_dc(v))
            .collect::<Result<_, _>>()?;
        let mut draw: Vec<f64> = self
            .nodes
            .iter()
            .zip(&voltages)
            .map(|(n, &v)| n.g_dc * v)
            .collect();
        for (draw, &(current, _)) in draw.iter_mut().zip(&dies) {
            *draw += current;
        }
        for segment in &self.lines {
            let [a, b] = segment.ends();
            if let Some([ia, ib]) = segment.dc_currents([voltages[a], voltages[b]]) {
                draw[a] += ia;
                draw[b] += ib;
            }
        }
        for channel in &self.channels {
            for (&node, row) in channel.ports.iter().zip(&channel.dc) {
                draw[node] += row
                    .iter()
                    .zip(&channel.ports)
                    .map(|(y, &other)| y * voltages[other])
                    .sum::<f64>();
            }
        }
        if let Some(pair) = &self.pair {
            if let Some((a, b, g)) = pair.cross_dc() {
                let current = g * (voltages[a] - voltages[b]);
                draw[a] += current;
                draw[b] -= current;
            }
        }
        // Root each tree of lines at its sink, or else at the driver, so
        // that each line carries the draw of the node hanging off it and that
        // node's subtree: the children accumulate into their parents, leaves
        // first.
        let roots = sinks
            .iter()
            .copied()
            .chain(drivers.iter().copied())
            .chain(0..self.nodes.len());
        let (order, parent) = self.forest(roots);
        for &j in order.iter().rev() {
            if parent[j] != j {
                draw[parent[j]] += draw[j];
            }
        }
        for (node, &v) in self.nodes.iter_mut().zip(&voltages) {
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
        for &sink in &sinks {
            if self.nodes[sink].g_l > 0.0 {
                self.nodes[sink].inductor_i = -draw[sink];
            }
        }
        for channel in &mut self.channels {
            let volts: Vec<f64> = channel.ports.iter().map(|&j| voltages[j]).collect();
            channel.rest(&volts);
        }
        for segment in &mut self.lines {
            let [a, b] = segment.ends();
            let volts = [voltages[a], voltages[b]];
            let currents = segment.dc_currents(volts).unwrap_or_else(|| {
                // A short carries the draw of the subtree hanging off it.
                let i = if parent[a] == b { -draw[a] } else { draw[b] };
                [i, -i]
            });
            segment.rest(volts, currents);
        }
        if let Some(pair) = &mut self.pair {
            let currents = pair.ends[0]
                .iter()
                .zip(&pair.ends[1])
                .map(|(&a, &b)| if parent[a] == b { -draw[a] } else { draw[b] })
                .collect::<Vec<_>>();
            pair.rest(&voltages, [currents[0], currents[1]]);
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
            let (ku, kd) = die.trace.start_state();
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
        let time_s = (k as f64 + 0.5) * self.dt;
        let failure = |failure| match failure {
            StepFailure::NoSolution => Error::NoSolution { sample: k, time_s },
            StepFailure::Ambiguous => Error::AmbiguousSolution { sample: k, time_s },
            StepFailure::Numerical(reason) => Error::NumericalFailure {
                sample: k,
                time_s,
                reason,
            },
        };
        if let Some(pair) = &mut self.pair {
            pair.step(&mut self.nodes, k, time_s).map_err(failure)?;
        } else {
            // Read every port before writing any new waves, even at one-step delays.
            for line in &mut self.lines {
                line.receive(&mut self.nodes).map_err(failure)?;
            }
            for (j, node) in self.nodes.iter_mut().enumerate() {
                if !self.clusters.iter().any(|c| c.nodes.contains(&j)) {
                    node.solve(k, time_s).map_err(failure)?;
                }
            }
            for cluster in &mut self.clusters {
                cluster
                    .solve(&mut self.nodes, &mut self.channels, k, time_s)
                    .map_err(failure)?;
            }
            for line in &mut self.lines {
                line.send(&self.nodes).map_err(failure)?;
            }
        }
        Ok(self.nodes.iter().map(|n| {
            (
                n.v,
                n.die.as_ref().and_then(|d| d.series.as_ref().map(|_| d.v)),
            )
        }))
    }

    /// Run every interval: each pin's trace, each die's behind a series
    /// element, and each receiver's largest clamp current.
    pub(super) fn trace(&mut self, samples: usize) -> Result<Traces, Error> {
        let count = self.nodes.len();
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
            clamp_peaks: vec![None; count],
        };
        for &(index, _) in &self.receivers {
            traces.clamp_peaks[index] = Some(0.0);
        }
        let mut step: Vec<(f64, Option<f64>)> = Vec::with_capacity(count);
        for k in 0..samples {
            step.clear();
            step.extend(self.step(k)?);
            for (index, (v, v_die)) in step.drain(..).enumerate() {
                traces.pins[index].push(v);
                if let (Some(die), Some(v_die)) = (&mut traces.dies[index], v_die) {
                    die.push(v_die);
                }
                // The clamp current is read while the dynamic clamps hold
                // the offset this sample was solved with.
                if let Some(peak) = &mut traces.clamp_peaks[index] {
                    let current = self.nodes[index]
                        .die
                        .as_ref()
                        .ok_or(Invalid("a receiver lost its buffer"))?
                        .tables
                        .at(v_die.unwrap_or(v))
                        .map_err(|outside| match outside {
                            Outside::Table | Outside::NonFinite => Error::NonFinite,
                        })?
                        .clamps();
                    if !current.is_finite() {
                        return Err(Error::NonFinite);
                    }
                    *peak = peak.max(current.abs());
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
            let trace = traces.dies[index].as_deref().unwrap_or(&traces.pins[index]);
            let clamp_peak_a = traces
                .clamp_peaks
                .get(index)
                .copied()
                .flatten()
                .ok_or(Invalid("a receiver lost its buffer"))?;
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

    /// The fit of each lossy line, in netlist order.
    pub(super) fn fits(&self, net: &Netlist) -> Vec<LineFit> {
        net.lines
            .iter()
            .zip(&self.lines)
            .filter_map(|(line, segment)| {
                let ((low, high), error, poles) = segment.fit()?;
                let hertz = 2.0 * std::f64::consts::PI;
                Some(LineFit {
                    from: line.from.clone(),
                    to: line.to.clone(),
                    f_lo_hz: low / hertz,
                    f_hi_hz: high / hertz,
                    error,
                    poles,
                })
            })
            .collect()
    }

    /// The DC operating point of a link with lines that are not shorts:
    /// each pin has a voltage of its own.
    ///
    /// The nodes joined by shorts share one unknown, and a short, an ideal
    /// source or an inductor pins its group to zero. The resistive loads
    /// and the lines' π networks are linear; each die is piecewise linear
    /// in its pin's voltage, from its tables under the start-state
    /// coefficients. The system is solved by Katzenelson's method, L. O.
    /// Chua and P. M. Lin, “Computer-Aided Analysis of Electronic Circuits:
    /// Algorithms and Computational Techniques”, Prentice-Hall, 1975,
    /// chapter 12: the linear system of the intervals the dies are in
    /// gives a step, which is taken whole when it stays inside them, and
    /// otherwise up to the first interval boundary it meets, where that
    /// die changes slope. A step that leaves a driver's output tables
    /// has no operating point. One operating point is found; a link with
    /// several is not told apart, unlike the one-voltage case above.
    fn solve_network(&self, sinks: &[usize]) -> Result<Vec<f64>, Error> {
        let count = self.nodes.len();
        let mut group: Vec<usize> = (0..count).collect();
        for segment in &self.lines {
            if segment.dc().is_none() {
                let [a, b] = segment.ends();
                let (keep, merge) = (group[a], group[b]);
                if keep != merge {
                    for g in &mut group {
                        if *g == merge {
                            *g = keep;
                        }
                    }
                }
            }
        }
        // A pair's conductor is a short from end to end at DC.
        for (a, b) in self.pair.iter().flat_map(Coupled::conductors) {
            let (keep, merge) = (group[a], group[b]);
            for g in &mut group {
                if *g == merge {
                    *g = keep;
                }
            }
        }
        let mut row_of = vec![usize::MAX; count];
        let mut rows = 0;
        for &g in &group {
            if row_of[g] == usize::MAX {
                row_of[g] = rows;
                rows += 1;
            }
        }
        let row = |j: usize| row_of[group[j]];
        let mut pinned = vec![false; rows];
        for &sink in sinks {
            if std::mem::replace(&mut pinned[row(sink)], true) {
                return Err(Invalid(
                    "a driven link allows at most one short, ideal source or inductor among pins joined by ideal lines",
                ));
            }
        }
        // The linear part: the resistive loads, and each line's series and
        // shunt admittance.
        let mut linear = vec![vec![0.0; rows]; rows];
        for (j, node) in self.nodes.iter().enumerate() {
            linear[row(j)][row(j)] += node.g_dc;
        }
        for segment in &self.lines {
            if let Some((y_series, y_shunt)) = segment.dc() {
                let [a, b] = segment.ends();
                let (p, q) = (row(a), row(b));
                for (g, other) in [(p, q), (q, p)] {
                    linear[g][g] += y_series + y_shunt;
                    linear[g][other] -= y_series;
                }
            }
        }
        for channel in &self.channels {
            for (&a, values) in channel.ports.iter().zip(&channel.dc) {
                for (&b, y) in channel.ports.iter().zip(values) {
                    linear[row(a)][row(b)] += y;
                }
            }
        }
        let cross = self
            .pair
            .as_ref()
            .and_then(Coupled::cross_dc)
            .map(|(a, b, g)| ([row(a), row(b)], g));
        if let Some(([p, q], y)) = cross {
            for (g, other) in [(p, q), (q, p)] {
                linear[g][g] += y;
                linear[g][other] -= y;
            }
        }
        // Each die outside the pinned groups, as the current it draws at
        // its pin. A die in the pinned group sits at zero.
        let mut pieces = Vec::new();
        for (j, node) in self.nodes.iter().enumerate() {
            let Some(die) = &node.die else {
                continue;
            };
            if pinned[row(j)] {
                node.die_dc(0.0)?;
                continue;
            }
            let series = die.series.as_ref().and_then(Series::dc);
            pieces.extend(Piece::new(die, row(j), die.trace.start_state(), series)?);
        }
        // A pin with no DC path to anything rests at zero.
        if !self.channels.is_empty() || self.pair.is_some() {
            for g in 0..rows {
                let isolated = linear[g].iter().all(|&y| y == 0.0)
                    && pieces.iter().all(|piece| piece.row != g);
                pinned[g] |= isolated;
            }
        }
        let mut v = vec![0.0; rows];
        for piece in &mut pieces {
            let x = v[piece.row];
            piece.locate(x);
        }
        let limit = 4 * pieces.iter().map(|piece| piece.xs.len()).sum::<usize>() + 64;
        for _ in 0..limit {
            // KCL at each group, and its slope; the pinned group's row
            // holds its voltage at zero.
            let mut jacobian = linear.clone();
            let mut residual = vec![0.0; rows];
            let mut rounding = vec![0.0; rows];
            for (g, row) in jacobian.iter_mut().enumerate() {
                if pinned[g] {
                    row.fill(0.0);
                    row[g] = 1.0;
                }
            }
            for (j, node) in self.nodes.iter().enumerate() {
                let g = row(j);
                if pinned[g] {
                    continue;
                }
                let term = node.g_dc * v[g];
                residual[g] += term;
                rounding[g] += term.abs();
            }
            for segment in &self.lines {
                let port_rows = segment.ends().map(row);
                let Some(currents) = segment.dc_currents(port_rows.map(|j| v[j])) else {
                    continue;
                };
                for (g, term) in port_rows.into_iter().zip(currents) {
                    if !pinned[g] {
                        residual[g] += term;
                        rounding[g] += term.abs();
                    }
                }
            }
            for channel in &self.channels {
                for (&a, values) in channel.ports.iter().zip(&channel.dc) {
                    let g = row(a);
                    if pinned[g] {
                        continue;
                    }
                    for (&b, y) in channel.ports.iter().zip(values) {
                        let term = y * v[row(b)];
                        residual[g] += term;
                        rounding[g] += term.abs();
                    }
                }
            }
            if let Some(([p, q], y)) = cross {
                for (g, other) in [(p, q), (q, p)] {
                    if !pinned[g] {
                        let term = y * (v[g] - v[other]);
                        residual[g] += term;
                        rounding[g] += term.abs();
                    }
                }
            }
            for piece in &pieces {
                let g = piece.row;
                let current = piece.at(v[g]);
                if !current.is_finite() {
                    return Err(Error::NonFinite);
                }
                residual[g] += current;
                rounding[g] += current.abs();
                jacobian[g][g] += piece.slope();
            }
            // A row is settled when its residual is rounding: of its terms,
            // and of the voltages they come from, since a line's current is
            // a small difference of its admittance times each end's voltage.
            let settled =
                residual
                    .iter()
                    .zip(&rounding)
                    .zip(&jacobian)
                    .all(|((r, terms), slopes)| {
                        let voltages: f64 = slopes.iter().zip(&v).map(|(s, v)| (s * v).abs()).sum();
                        r.abs() <= (terms + voltages) * (16.0 * f64::EPSILON)
                    });
            if settled {
                return Ok(self
                    .nodes
                    .iter()
                    .enumerate()
                    .map(|(j, _)| v[row(j)])
                    .collect());
            }
            // Rounding can hide a channel's singular DC matrix from the
            // elimination's absolute threshold.
            if !self.channels.is_empty() && rank_deficient(&jacobian) {
                return Err(Error::NoOperatingPoint);
            }
            let Some(delta) =
                solve_linear(jacobian, &residual.iter().map(|r| -r).collect::<Vec<_>>())
            else {
                return Err(Error::NoOperatingPoint);
            };
            advance_pieces(&mut pieces, &mut v, &delta).ok_or(Error::NoOperatingPoint)?;
        }
        Err(Error::NoOperatingPoint)
    }

    /// The nodes in breadth-first order over the lines, a tree from each of
    /// `roots` not already reached, and each node's parent, a root being its
    /// own.
    fn forest(&self, roots: impl Iterator<Item = usize>) -> (Vec<usize>, Vec<usize>) {
        let mut neighbours: Vec<Vec<usize>> = vec![Vec::new(); self.nodes.len()];
        let lines = self.lines.iter().map(|line| line.ends().into());
        for (a, b) in lines.chain(self.pair.iter().flat_map(Coupled::conductors)) {
            neighbours[a].push(b);
            neighbours[b].push(a);
        }
        let mut parent = vec![usize::MAX; self.nodes.len()];
        let mut order = Vec::with_capacity(self.nodes.len());
        for root in roots {
            if parent[root] != usize::MAX {
                continue;
            }
            parent[root] = root;
            let mut next = order.len();
            order.push(root);
            while let Some(&j) = order.get(next) {
                for &c in &neighbours[j] {
                    if parent[c] == usize::MAX {
                        parent[c] = j;
                        order.push(c);
                    }
                }
                next += 1;
            }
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

enum StepFailure {
    NoSolution,
    Ambiguous,
    Numerical(&'static str),
}

impl From<Failure> for StepFailure {
    fn from(failure: Failure) -> Self {
        match failure {
            Failure::NoSolution => Self::NoSolution,
            Failure::Ambiguous => Self::Ambiguous,
            Failure::NonFinite => Self::Numerical("buffer node equation is not finite"),
        }
    }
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
        let state = die.trace.start_state();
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

    /// The source's open-circuit voltage during interval `k`.
    fn drive(&self, k: usize) -> f64 {
        self.source
            .filter(|s| k >= s.start && s.stop.is_none_or(|end| k < end))
            .map_or(0.0, |s| s.volts)
    }

    /// The voltage a short or an ideal source holds the node at.
    fn pinned(&self, drive: f64) -> Option<f64> {
        if self.short {
            Some(0.0)
        } else {
            (self.source.is_some() && self.g_source == 0.0).then_some(drive)
        }
    }

    /// The current the lines, the source and the reactive loads' histories
    /// push into the node, so that its linear parts draw `g·v − supply`.
    fn supply(&self, drive: f64) -> f64 {
        self.incoming_i + self.g_source * drive + self.g_c * self.cap_v - self.inductor_i
    }

    fn solve(&mut self, k: usize, time_s: f64) -> Result<(), StepFailure> {
        let drive = self.drive(k);

        // Each port injects (2a - v)/Z. At the interval midpoint the shunt
        // currents are (2C/dt)(v - cap_v) and inductor_i + (dt/2L)v.
        if let Some(v) = self.pinned(drive) {
            self.v = v;
        } else if let Some(die) = &mut self.die {
            die.enter(time_s);
            let state = die.trace.at(time_s);
            // A trigger reached in this interval moves its clamp in this
            // interval, which is then solved again. Each fires at most
            // once, so this ends.
            match &die.series {
                None => loop {
                    // The buffer balances its tables at the midpoint time against
                    // the rest of the node: its linear parts draw g·v − supply.
                    let supply = self.incoming_i + self.g_source * drive - self.inductor_i;
                    let capacitor = (self.g_c != 0.0).then_some((self.g_c, self.cap_v));
                    let v = die.tables.solve(
                        &die.grid,
                        die.range,
                        state,
                        capacitor,
                        (self.g - self.g_c, supply),
                    )?;
                    if !die.fire(time_s, v) {
                        self.v = v;
                        die.v = v;
                        break;
                    }
                },
                Some(_) => {
                    while let Some(series) = &die.series {
                        // Behind a package the die balances its tables, its own
                        // capacitance and the branch to the pin, which itself draws
                        // what the node holds and the lines bring.
                        let supply =
                            self.incoming_i + self.g_source * drive + self.g_c * self.cap_v
                                - self.inductor_i;
                        let (v_die, v_pin) = die.tables.solve_through(
                            &die.grid,
                            die.range,
                            state,
                            (die.g_d, die.cap_v),
                            (series.g, series.bias * die.inductor_i),
                            (self.g, supply),
                        )?;
                        if !die.fire(time_s, v_die) {
                            self.v = v_pin;
                            die.advance(v_pin, v_die);
                            break;
                        }
                    }
                }
            }
        } else {
            self.v = self.supply(drive) / self.g;
        }
        self.advance()
    }

    /// Carry the reactive states to the end of the interval solved for `v`.
    fn advance(&mut self) -> Result<(), StepFailure> {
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
            return Err(StepFailure::Numerical("node solution overflow"));
        }
        Ok(())
    }
}

/// The linear coupling of a pair's two nodes at one end, beyond what each
/// node's own `g` holds: `diagonal` adds to each, `between` joins them.
struct Coupling {
    nodes: [usize; 2],
    diagonal: f64,
    between: f64,
}

/// The nodes that channels, or one end of a pair with buffers, join, solved
/// together at each step. The linear
/// part of their KCL, `M·v = b` less the dies' currents, has a constant
/// matrix, so its inverse is found once. The unknowns are the free pins and
/// then each die behind a series element.
struct Cluster {
    /// Every node of the cluster.
    nodes: Vec<usize>,
    channels: Vec<usize>,
    /// The nodes whose pin voltage is unknown, a row each.
    free: Vec<usize>,
    /// Each die's node and row.
    dies: Vec<(usize, usize)>,
    /// `M⁻¹`.
    inverse: Vec<Vec<f64>>,
    /// The inverse of `M⁻¹` on the dies' rows: the conductance matrix the
    /// dies see.
    seen: Vec<Vec<f64>>,
    /// `M`'s entries from each free row to the pins that are held.
    held: Vec<Vec<(usize, f64)>>,
    /// The die voltages of the last interval, where the search starts.
    last: Vec<f64>,
}

impl Cluster {
    fn all(nodes: &[Junction], channels: &[Stepper]) -> Result<Vec<Self>, Error> {
        // Channels that share a node belong to one cluster.
        let mut groups: Vec<(Vec<usize>, Vec<usize>)> = Vec::new();
        for (index, channel) in channels.iter().enumerate() {
            let mut joined = (channel.ports.clone(), vec![index]);
            groups.retain_mut(|(members, list)| {
                if members.iter().any(|j| channel.ports.contains(j)) {
                    joined.0.append(members);
                    joined.1.append(list);
                    false
                } else {
                    true
                }
            });
            joined.0.sort_unstable();
            joined.0.dedup();
            joined.1.sort_unstable();
            groups.push(joined);
        }
        groups
            .into_iter()
            .map(|(members, list)| Self::new(nodes, channels, members, list, None))
            .collect()
    }

    fn new(
        nodes: &[Junction],
        channels: &[Stepper],
        members: Vec<usize>,
        list: Vec<usize>,
        coupling: Option<Coupling>,
    ) -> Result<Self, Error> {
        let free: Vec<usize> = members
            .iter()
            .copied()
            .filter(|&j| nodes[j].pinned(0.0).is_none())
            .collect();
        let row = |j: usize| free.iter().position(|&f| f == j);
        let separate = free
            .iter()
            .filter(|&&j| nodes[j].die.as_ref().is_some_and(|d| d.series.is_some()))
            .count();
        let size = free.len() + separate;
        let mut m = vec![vec![0.0; size]; size];
        let mut held = vec![Vec::new(); free.len()];
        for (i, &j) in free.iter().enumerate() {
            m[i][i] += nodes[j].g;
        }
        for &c in &list {
            let channel = &channels[c];
            for (&a, values) in channel.ports.iter().zip(&channel.g) {
                let Some(i) = row(a) else {
                    continue;
                };
                for (&b, &g) in channel.ports.iter().zip(values) {
                    match row(b) {
                        Some(k) => m[i][k] += g,
                        None => held[i].push((b, g)),
                    }
                }
            }
        }
        if let Some(Coupling {
            nodes: [p, q],
            diagonal,
            between,
        }) = coupling
        {
            for (a, b) in [(p, q), (q, p)] {
                let Some(i) = row(a) else {
                    continue;
                };
                m[i][i] += diagonal;
                match row(b) {
                    Some(k) => m[i][k] += between,
                    None => held[i].push((b, between)),
                }
            }
        }
        let mut dies = Vec::new();
        let mut next = free.len();
        for (i, &j) in free.iter().enumerate() {
            let Some(die) = &nodes[j].die else {
                continue;
            };
            match &die.series {
                None => dies.push((j, i)),
                Some(series) => {
                    m[i][i] += series.g;
                    m[next][next] += series.g + die.g_d;
                    m[i][next] -= series.g;
                    m[next][i] -= series.g;
                    dies.push((j, next));
                    next += 1;
                }
            }
        }
        if !positive_definite(&m, 0.0, 1e-12) {
            return Err(Invalid(
                "coupled nodes have no conductance to ground: their voltages are undetermined",
            ));
        }
        let inverse = invert(&m).ok_or(Error::NonFinite)?;
        let on_dies: Vec<Vec<f64>> = dies
            .iter()
            .map(|&(_, a)| dies.iter().map(|&(_, b)| inverse[a][b]).collect())
            .collect();
        let mut seen = invert(&on_dies).ok_or(Error::NonFinite)?;
        for i in 0..seen.len() {
            for k in 0..i {
                let mean = 0.5 * (seen[i][k] + seen[k][i]);
                seen[i][k] = mean;
                seen[k][i] = mean;
            }
        }
        Ok(Self {
            last: vec![0.0; dies.len()],
            nodes: members,
            channels: list,
            free,
            dies,
            inverse,
            seen,
            held,
        })
    }

    fn solve(
        &mut self,
        nodes: &mut [Junction],
        channels: &mut [Stepper],
        k: usize,
        time_s: f64,
    ) -> Result<(), StepFailure> {
        // The pins a short or an ideal source holds.
        for &j in &self.nodes {
            let node = &mut nodes[j];
            if let Some(v) = node.pinned(node.drive(k)) {
                node.v = v;
            }
        }
        let mut b = vec![0.0; self.inverse.len()];
        for (i, &j) in self.free.iter().enumerate() {
            let node = &nodes[j];
            b[i] += node.supply(node.drive(k));
            for &(other, g) in &self.held[i] {
                b[i] -= g * nodes[other].v;
            }
        }
        for &c in &self.channels {
            let channel = &channels[c];
            for (&node, history) in channel.ports.iter().zip(channel.history()) {
                if let Some(i) = self.free.iter().position(|&f| f == node) {
                    b[i] -= history;
                }
            }
        }
        for &(j, row) in &self.dies {
            let Some(die) = &nodes[j].die else {
                continue;
            };
            if let Some(series) = &die.series {
                let source = series.bias * die.inductor_i;
                if let Some(i) = self.free.iter().position(|&f| f == j) {
                    b[i] -= source;
                }
                b[row] += die.g_d * die.cap_v + source;
            }
        }
        // The dynamic clamps are at the offset of this interval before the
        // dies are read.
        for &(j, _) in &self.dies {
            if let Some(die) = &mut nodes[j].die {
                die.enter(time_s);
            }
        }
        let mut v: Vec<f64> = self
            .inverse
            .iter()
            .map(|row| row.iter().zip(&b).map(|(z, b)| z * b).sum())
            .collect();
        if v.iter().any(|x| !x.is_finite()) {
            return Err(StepFailure::Numerical("channel node solution overflow"));
        }
        if !self.dies.is_empty() {
            let open: Vec<f64> = self.dies.iter().map(|&(_, row)| v[row]).collect();
            let supply: Vec<f64> = self
                .seen
                .iter()
                .map(|row| row.iter().zip(&open).map(|(g, v)| g * v).sum())
                .collect();
            // A trigger reached in this interval moves its clamp in this
            // interval, which is then solved again. Each fires at most
            // once, so this ends.
            let volts = loop {
                let volts = self.solve_dies(nodes, &supply, time_s)?;
                let mut moved = false;
                for (&(j, _), &volt) in self.dies.iter().zip(&volts) {
                    if let Some(die) = &mut nodes[j].die {
                        moved |= die.fire(time_s, volt);
                    }
                }
                if !moved {
                    break volts;
                }
            };
            // What each die draws, from the linear side of its equation.
            let currents: Vec<f64> = self
                .seen
                .iter()
                .zip(&supply)
                .map(|(row, s)| s - row.iter().zip(&volts).map(|(g, v)| g * v).sum::<f64>())
                .collect();
            for (value, row) in v.iter_mut().zip(&self.inverse) {
                for (&(_, at), current) in self.dies.iter().zip(&currents) {
                    *value -= row[at] * current;
                }
            }
            for (&(_, row), &volt) in self.dies.iter().zip(&volts) {
                v[row] = volt;
            }
            self.last = volts;
        }
        for (i, &j) in self.free.iter().enumerate() {
            nodes[j].v = v[i];
        }
        for &(j, row) in &self.dies {
            let pin = nodes[j].v;
            if let Some(die) = &mut nodes[j].die {
                if die.series.is_some() {
                    die.advance(pin, v[row]);
                } else {
                    die.v = pin;
                }
            }
        }
        for &c in &self.channels {
            let channel = &mut channels[c];
            let volts: Vec<f64> = channel.ports.iter().map(|&j| nodes[j].v).collect();
            if !channel.advance(&volts) {
                return Err(StepFailure::Numerical("channel state overflow"));
            }
        }
        for &j in &self.nodes {
            nodes[j].advance()?;
        }
        Ok(())
    }

    /// The die voltages at which each die's tables draw
    /// `supply − seen·v`.
    fn solve_dies(
        &self,
        nodes: &[Junction],
        supply: &[f64],
        time_s: f64,
    ) -> Result<Vec<f64>, StepFailure> {
        let dies: Vec<&Die> = self
            .dies
            .iter()
            .filter_map(|&(j, _)| nodes[j].die.as_ref())
            .collect();
        if let [die] = dies[..] {
            // One die: the scan that also tells several solutions apart.
            let v = die.tables.solve(
                &die.grid,
                die.range,
                die.trace.at(time_s),
                None,
                (self.seen[0][0], supply[0]),
            )?;
            return Ok(vec![v]);
        }
        let mut pieces = Vec::new();
        for (row, die) in dies.iter().enumerate() {
            let state = die.trace.at(time_s);
            let piece = Piece::new(die, row, state, None).map_err(|e| match e {
                Error::NoOperatingPoint => StepFailure::NoSolution,
                _ => StepFailure::Numerical("buffer node equation is not finite"),
            })?;
            pieces.extend(piece);
        }
        // The equations have one solution when they are strictly monotone.
        let mut lowest = self.seen.clone();
        for piece in &pieces {
            lowest[piece.row][piece.row] += piece.lowest_slope();
        }
        if !positive_definite(&lowest, 0.0, 0.0) {
            return Err(StepFailure::Ambiguous);
        }
        let mut v = self.last.clone();
        for piece in &mut pieces {
            // Start inside a driver's tables.
            let row = piece.row;
            v[row] = v[row].clamp(dies[row].range.0, dies[row].range.1);
            piece.locate(v[row]);
        }
        let limit = 4 * pieces.iter().map(|piece| piece.xs.len()).sum::<usize>() + 64;
        for _ in 0..limit {
            let mut jacobian = self.seen.clone();
            let mut residual: Vec<f64> = self
                .seen
                .iter()
                .zip(supply)
                .map(|(row, s)| s - row.iter().zip(&v).map(|(g, v)| g * v).sum::<f64>())
                .collect();
            for piece in &pieces {
                residual[piece.row] -= piece.at(v[piece.row]);
                jacobian[piece.row][piece.row] += piece.slope();
            }
            // A residual within the rounding of its terms is a solution.
            // One on a table point can otherwise step back and forth across
            // it without the whole step ever fitting. A die's current is
            // interpolated from table points that can dwarf it.
            let settled = residual.iter().enumerate().all(|(row, r)| {
                let linear: f64 = self.seen[row]
                    .iter()
                    .zip(&v)
                    .map(|(g, v)| (g * v).abs())
                    .sum();
                let tables: f64 = pieces
                    .iter()
                    .filter(|piece| piece.row == row)
                    .flat_map(|piece| &piece.ys)
                    .fold(0.0, |largest, y| y.abs().max(largest));
                r.abs() <= (supply[row].abs() + linear + tables) * (16.0 * f64::EPSILON)
            });
            let delta = solve_linear(jacobian, &residual).ok_or(StepFailure::NoSolution)?;
            if advance_pieces(&mut pieces, &mut v, &delta).ok_or(StepFailure::NoSolution)?
                || settled
            {
                return Ok(v);
            }
        }
        Err(StepFailure::NoSolution)
    }
}

/// Take the step `delta`, up to the first interval boundary it meets, and
/// move the pieces that meet it into their next interval. True when the
/// whole step stayed inside every interval, `None` when it left a driver's
/// tables.
fn advance_pieces(pieces: &mut [Piece], v: &mut [f64], delta: &[f64]) -> Option<bool> {
    // How far the step goes before a die leaves its interval.
    let mut reach = 1.0;
    let mut crossing: Vec<usize> = Vec::new();
    for (index, piece) in pieces.iter().enumerate() {
        let step = delta[piece.row];
        let Some(boundary) = piece.boundary(step) else {
            continue;
        };
        let t = ((boundary - v[piece.row]) / step).max(0.0);
        if t < reach {
            reach = t;
            crossing.clear();
        }
        if t <= reach {
            crossing.push(index);
        }
    }
    for (x, d) in v.iter_mut().zip(delta) {
        *x += reach * d;
    }
    if reach >= 1.0 {
        for piece in pieces {
            let x = v[piece.row];
            piece.locate(x);
        }
        return Some(true);
    }
    for index in crossing {
        let piece = &mut pieces[index];
        let step = delta[piece.row];
        let boundary = piece.boundary(step)?;
        v[piece.row] = boundary;
        piece.interval = if step > 0.0 {
            piece.interval + 1
        } else {
            piece.interval - 1
        };
        // Beyond its tables a die holds its end current, unless they are a
        // driver's, which end.
        let beyond = if step > 0.0 {
            piece.interval == piece.xs.len() && !piece.flat[1]
        } else {
            piece.interval == 0 && !piece.flat[0]
        };
        if beyond {
            return None;
        }
    }
    Some(false)
}

/// The buffer's tables, switching state and package at a node.
struct Die<'a> {
    tables: Tables,
    grid: Vec<f64>,
    range: (f64, f64),
    trace: Trace<'a>,
    /// The package between the die and the pin, when it has a series element.
    series: Option<Series>,
    /// The die capacitance as `2C/dt`, when the die is behind a series element.
    g_d: f64,
    /// The die voltage at the interval's midpoint.
    v: f64,
    /// The die voltage at the midpoint of the interval before, from which
    /// a trigger is detected.
    before: f64,
    /// The die capacitance's voltage at the start of the interval.
    cap_v: f64,
    /// The series inductor's current at the start of the interval, from the
    /// pin into the die.
    inductor_i: f64,
    dt: f64,
}

impl Die<'_> {
    /// Bring the die's dynamic clamps into the interval whose midpoint is
    /// `time_s`, at the offset this long since each trigger, and note the
    /// voltage the die had for the next trigger. An offset that moved takes
    /// the grid of table points with it.
    fn enter(&mut self, time_s: f64) {
        self.before = self.v;
        if self.tables.retime(time_s) {
            self.regrid();
        }
    }

    /// Fire the triggers the die voltage reaches between the midpoint of
    /// the interval before, at `self.before`, and this one at `v`. True if a
    /// clamp moved, so the interval must be solved again before it is
    /// committed.
    fn fire(&mut self, time_s: f64, v: f64) -> bool {
        let moved = self.tables.trigger(time_s, self.dt, self.before, v);
        if moved {
            self.regrid();
        }
        moved
    }

    fn regrid(&mut self) {
        let (low, high) = self.tables.range();
        self.grid = self.tables.grid(low, high);
    }

    /// Advance the states of a die behind a series element past an interval
    /// with the pin at `v_pin` and the die at `v_die`.
    fn advance(&mut self, v_pin: f64, v_die: f64) {
        self.v = v_die;
        if let Some(series) = &self.series {
            if series.inductive {
                let current = series.g * (v_pin - v_die) + series.bias * self.inductor_i;
                self.inductor_i += 2.0 * (current - self.inductor_i);
            }
        }
        self.cap_v += 2.0 * (v_die - self.cap_v);
    }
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
        (self.r_ohm > 0.0).then_some(1.0 / self.r_ohm)
    }
}

/// The coefficients the buffer is under, by simulation time.
enum Trace<'a> {
    /// A non-driving buffer in this corner. Only its clamps are active.
    Receiver(Corner),
    /// One edge, its reference time at `start_s`.
    Edge {
        coefficients: &'a Coefficients,
        start_s: f64,
    },
    /// A bit pattern: every transition from the time it starts.
    Pattern(Schedule<'a>),
}

impl<'a> Trace<'a> {
    /// The pattern driver's schedule, after its input is checked.
    fn pattern(driver: &PatternDriver<'a>) -> Result<Self, Error> {
        let PatternDriver {
            rising,
            falling,
            bits,
            ui_s,
            ..
        } = *driver;
        if rising.corner != falling.corner {
            return Err(Invalid(
                "the pattern's rising and falling coefficients must be the same corner",
            ));
        }
        if rising.edge != Edge::Rising || falling.edge != Edge::Falling {
            return Err(Invalid(
                "the pattern's coefficients must be the rising and the falling edge",
            ));
        }
        if !(ui_s.is_finite() && ui_s > 0.0) {
            return Err(Invalid("ui_s must be finite and positive"));
        }
        if bits.is_empty() {
            return Err(Invalid("a pattern needs at least one bit"));
        }
        if bits.len() > MAX_BITS {
            return Err(Error::BitLimit);
        }
        if !((bits.len() - 1) as f64 * ui_s).is_finite() {
            return Err(Invalid("expected a finite pattern duration"));
        }
        Ok(Self::Pattern(Schedule::new(rising, falling, bits, ui_s)))
    }

    /// The state before any transition, which the DC operating point uses.
    fn start_state(&self) -> (f64, f64) {
        match self {
            Self::Receiver(_) => (0.0, 0.0),
            Self::Edge { coefficients, .. } => coefficients.start_state(),
            Self::Pattern(schedule) => schedule.start_state,
        }
    }

    /// `(Ku, Kd)` at simulation time `time`.
    fn at(&self, time: f64) -> (f64, f64) {
        match self {
            Self::Receiver(_) => (0.0, 0.0),
            Self::Edge {
                coefficients,
                start_s,
            } => {
                if time < *start_s {
                    coefficients.start_state()
                } else {
                    coefficients.at(time - start_s + coefficients.start_s)
                }
            }
            Self::Pattern(schedule) => schedule.at(time - schedule.start_s),
        }
    }
}

/// One transition of a bit pattern, mapping its simulation start time to
/// the point where playback begins in its coefficient trace.
struct Transition<'a> {
    at_s: f64,
    reference_s: f64,
    coefficients: &'a Coefficients,
    continuation: Option<Continuation>,
}

enum Continuation {
    /// The pair may differ even when its projection matches. Fade the
    /// difference out over the remainder of the trace.
    Matched { offset: (f64, f64) },
    /// The new trace never reaches the required projection with time left.
    Linear { from: (f64, f64) },
}

impl Transition<'_> {
    fn trace_time(&self, time: f64) -> f64 {
        time - self.at_s + self.reference_s
    }

    fn at(&self, time: f64) -> (f64, f64) {
        let trace_time = self.trace_time(time);
        let end_s = self.coefficients.end_s();
        let Some(continuation) = self.continuation.as_ref().filter(|_| trace_time < end_s) else {
            return self.coefficients.at(trace_time);
        };
        let progress = time_fraction(trace_time, self.reference_s, end_s);
        let remaining = 1.0 - progress;
        match *continuation {
            Continuation::Matched { offset } => {
                let (ku, kd) = self.coefficients.at(trace_time);
                (ku + offset.0 * remaining, kd + offset.1 * remaining)
            }
            Continuation::Linear { from } => {
                let (ku, kd) = self.coefficients.at(end_s);
                (
                    from.0 * remaining + ku * progress,
                    from.1 * remaining + kd * progress,
                )
            }
        }
    }
}

/// The lead-in and an index for finding the first upward crossing of a
/// switching level along an edge, even if its coefficients are nonmonotone.
struct SwitchingEdge<'a> {
    coefficients: &'a Coefficients,
    lead_end_s: f64,
    peaks: Vec<usize>,
}

impl<'a> SwitchingEdge<'a> {
    fn new(coefficients: &'a Coefficients) -> Self {
        let (ideal_up, ideal_down) = coefficients.start_state();
        // Ignore rounding in the ideal lead-in. A nonideal first value
        // places the start of switching at the reference time.
        let moved = coefficients
            .pullup()
            .iter()
            .zip(coefficients.pulldown())
            .position(|(&ku, &kd)| (ku - ideal_up).abs() > 1e-9 || (kd - ideal_down).abs() > 1e-9);
        let first = moved.unwrap_or(0).saturating_sub(1);
        let lead_end_s = if first == 0 {
            coefficients.start_s
        } else {
            coefficients.times()[first]
        };
        let mut edge = Self {
            coefficients,
            lead_end_s,
            peaks: vec![first],
        };
        let mut peak = edge.level_at(first);
        for i in first + 1..coefficients.times().len() {
            let level = edge.level_at(i);
            if level > peak {
                edge.peaks.push(i);
                peak = level;
            }
        }
        edge
    }

    /// Projection onto the ideal switching direction. It increases as the
    /// active output table takes over, for either polarity of edge.
    fn level(&self, (ku, kd): (f64, f64)) -> f64 {
        match self.coefficients.edge {
            Edge::Rising => ku * 0.5 - kd * 0.5,
            Edge::Falling => kd * 0.5 - ku * 0.5,
        }
    }

    fn level_at(&self, index: usize) -> f64 {
        self.level((
            self.coefficients.pullup()[index],
            self.coefficients.pulldown()[index],
        ))
    }

    fn match_time(&self, from: (f64, f64)) -> Option<f64> {
        let level = self.level(from);
        let peak = self.peaks.partition_point(|&i| self.level_at(i) < level);
        if peak == 0 {
            return Some(self.lead_end_s);
        }
        let &after = self.peaks.get(peak)?;
        // The crossing is on the segment immediately before the new
        // record, even if there were dips since the previous record.
        let before = after - 1;
        let fraction = time_fraction(level, self.level_at(before), self.level_at(after));
        let times = self.coefficients.times();
        let matched = (times[before] * (1.0 - fraction) + times[after] * fraction)
            .clamp(times[before], times[after]);
        (matched < self.coefficients.end_s()).then_some(matched)
    }

    fn transition(&self, bit_s: f64, previous: Option<&Transition<'a>>) -> Transition<'a> {
        let c = self.coefficients;
        if let Some(previous) = previous.filter(|previous| {
            bit_s < previous.at_s || previous.trace_time(bit_s) < previous.coefficients.end_s()
        }) {
            // Keep the old curve moving through the new edge's delay.
            // Clamp unequal lead-ins to preserve the order of the bits.
            let at_s = (bit_s + (self.lead_end_s - c.start_s)).max(previous.at_s);
            let from = previous.at(at_s);
            let (reference_s, continuation) = if let Some(matched) = self.match_time(from) {
                let (ku, kd) = c.at(matched);
                (
                    matched,
                    Continuation::Matched {
                        offset: (from.0 - ku, from.1 - kd),
                    },
                )
            } else {
                (self.lead_end_s, Continuation::Linear { from })
            };
            return Transition {
                at_s,
                reference_s,
                coefficients: c,
                continuation: Some(continuation),
            };
        }
        Transition {
            at_s: bit_s,
            reference_s: c.start_s,
            coefficients: c,
            continuation: None,
        }
    }
}

/// The transitions of a bit pattern, in order of playback time.
struct Schedule<'a> {
    corner: Corner,
    /// The simulation time at which bit 0 launches.
    start_s: f64,
    /// The first bit's ideal state, before any transition.
    start_state: (f64, f64),
    transitions: Vec<Transition<'a>>,
}

impl<'a> Schedule<'a> {
    fn new(rising: &'a Coefficients, falling: &'a Coefficients, bits: &[bool], ui_s: f64) -> Self {
        let edges = [SwitchingEdge::new(falling), SwitchingEdge::new(rising)];
        let mut transitions = Vec::new();
        for (k, pair) in bits
            .windows(2)
            .enumerate()
            .filter(|(_, pair)| pair[0] != pair[1])
        {
            let edge = &edges[usize::from(pair[1])];
            transitions.push(edge.transition((k + 1) as f64 * ui_s, transitions.last()));
        }
        Self {
            corner: rising.corner,
            start_s: 0.0,
            start_state: if bits[0] {
                falling.start_state()
            } else {
                rising.start_state()
            },
            transitions,
        }
    }

    /// `(Ku, Kd)` at simulation time `time`, from the most recent switch.
    fn at(&self, time: f64) -> (f64, f64) {
        let switches = self.transitions.partition_point(|t| t.at_s <= time);
        self.transitions[..switches]
            .last()
            .map_or(self.start_state, |switch| switch.at(time))
    }
}

struct Delay {
    g: f64,
    fraction: f64,
    // Each slot holds both travelling voltages, indexed by destination.
    history: Vec<[f64; 2]>,
    head: usize,
    older: [f64; 2],
    incoming: [f64; 2],
}

/// A line between two nodes: ideal, by Bergeron's method, or lossy, by
/// the fitted functions of its per-length parameters.
enum Segment {
    Ideal([usize; 2], Delay),
    Lossy(Box<Lossy>),
}

impl Segment {
    fn new(
        line: &Line,
        index: usize,
        ends: [usize; 2],
        dt: f64,
        samples: usize,
    ) -> Result<Self, Error> {
        match (line.z_ohm, line.delay_s, &line.rlgc) {
            (Some(z_ohm), Some(delay_s), None) => {
                if !delay_s.is_finite() || delay_s < dt {
                    return Err(Invalid("delay_s must be finite and at least one step"));
                }
                Delay::new(z_ohm, delay_s, dt, samples).map(|delay| Self::Ideal(ends, delay))
            }
            (None, None, Some(rlgc)) => {
                Lossy::new(rlgc, index, ends, dt, samples).map(|lossy| Self::Lossy(Box::new(lossy)))
            }
            _ => Err(Invalid(
                "a line is ideal, with z_ohm and delay_s, or lossy, with rlgc",
            )),
        }
    }

    fn ends(&self) -> [usize; 2] {
        match self {
            Self::Ideal(ends, _) => *ends,
            Self::Lossy(lossy) => lossy.ends,
        }
    }

    /// The conductance each end's node sees.
    fn g(&self) -> f64 {
        match self {
            Self::Ideal(_, delay) => delay.g,
            Self::Lossy(lossy) => lossy.g,
        }
    }

    /// The line at DC: `None` for a short, or its π network.
    fn dc(&self) -> Option<(f64, f64)> {
        match self {
            Self::Ideal(..) => None,
            Self::Lossy(lossy) => lossy.dc,
        }
    }

    /// Currents into the two ports of the line's DC π network.
    fn dc_currents(&self, volts: [f64; 2]) -> Option<[f64; 2]> {
        let (series, shunt) = self.dc()?;
        let i = series * (volts[0] - volts[1]);
        Some([i + shunt * volts[0], -i + shunt * volts[1]])
    }

    /// The fits of a lossy line: their band of angular frequencies, the
    /// larger error and the poles of each.
    fn fit(&self) -> Option<((f64, f64), f64, usize)> {
        match self {
            Self::Ideal(..) => None,
            Self::Lossy(lossy) => Some(lossy.report),
        }
    }

    fn receive(&mut self, nodes: &mut [Junction]) -> Result<(), StepFailure> {
        match self {
            Self::Ideal(ends, delay) => {
                for (&i, current) in ends.iter().zip(delay.receive()) {
                    nodes[i].incoming_i += current;
                }
                Ok(())
            }
            Self::Lossy(lossy) => {
                let currents = lossy.receive()?;
                for (i, current) in lossy.ends.into_iter().zip(currents) {
                    nodes[i].incoming_i += current;
                }
                Ok(())
            }
        }
    }

    fn send(&mut self, nodes: &[Junction]) -> Result<(), StepFailure> {
        match self {
            Self::Ideal(ends, delay) => delay.send(ends.map(|i| nodes[i].v)),
            Self::Lossy(lossy) => lossy.send(lossy.ends.map(|i| nodes[i].v)),
        }
    }

    /// Hold each port at its operating voltage and inward current.
    fn rest(&mut self, voltages: [f64; 2], currents: [f64; 2]) {
        match self {
            Self::Ideal(_, delay) => delay.rest(voltages, currents[0]),
            Self::Lossy(lossy) => lossy.rest(voltages, currents),
        }
    }
}

impl Delay {
    fn new(z_ohm: f64, delay_s: f64, dt: f64, samples: usize) -> Result<Self, Error> {
        // No wave launched during the run can return from beyond its horizon.
        let mut steps = (delay_s / dt).min(samples as f64);
        if (steps - steps.round()).abs() <= 4.0 * f64::EPSILON * steps {
            steps = steps.round();
        }
        Ok(Self {
            g: conductance(z_ohm)?,
            fraction: steps.fract(),
            history: vec![[0.0; 2]; steps as usize],
            head: 0,
            older: [0.0; 2],
            incoming: [0.0; 2],
        })
    }

    /// The current each port's arriving wave pushes into its node.
    fn receive(&mut self) -> [f64; 2] {
        let next = self.history[self.head];
        for (p, &wave) in next.iter().enumerate() {
            self.incoming[p] = (1.0 - self.fraction) * wave + self.fraction * self.older[p];
        }
        self.older = next;
        self.incoming.map(|wave| 2.0 * (self.g * wave))
    }

    fn send(&mut self, [a, b]: [f64; 2]) -> Result<(), StepFailure> {
        // v = incident + reflected. Deliver each reflection to the opposite port.
        let waves = [b - self.incoming[1], a - self.incoming[0]];
        if !waves.iter().all(|v| v.is_finite()) {
            return Err(StepFailure::Numerical("travelling wave overflow"));
        }
        self.history[self.head] = waves;
        self.head = (self.head + 1) % self.history.len();
        Ok(())
    }

    fn rest(&mut self, voltages: [f64; 2], current: f64) {
        let z = 1.0 / self.g;
        let waves = [
            (voltages[0] - current * z) * 0.5,
            (voltages[1] + current * z) * 0.5,
        ];
        self.history.fill(waves);
        self.older = waves;
        self.incoming = waves;
    }
}

/// A symmetric coupled pair by its two modes, each an ideal line whose two
/// ports are the pair's ends. With `v_even = (vp + vn)/2` and
/// `v_odd = (vp − vn)/2`, the current from an end into the conductors is
/// `ip = i_even + i_odd` and `in = i_even − i_odd`, each mode's current
/// obeying its own line. So an end is a symmetric 2×2 conductance, with
/// `(G_even + G_odd)/2` on each conductor's diagonal and
/// `(G_even − G_odd)/2` between them: that is `G_even` from each conductor
/// to ground and `(G_odd − G_even)/2` from one to the other, with which the
/// cross resistor at the far end is in parallel. The two nodes of an end are
/// solved together.
struct Coupled {
    /// The positive and negative conductors' nodes at each end.
    ends: [[usize; 2]; 2],
    /// The conductance between each end's two nodes: the lines' and, at the
    /// far end, the cross resistor's.
    between: [f64; 2],
    /// What each conductor's line adds from its node to ground beyond the
    /// node's own `g`, which holds the diagonal: `(G_even − G_odd)/2`.
    mutual: f64,
    /// The cross resistor's conductance, zero without one.
    cross: f64,
    /// The joint solve of each end that has a buffer; an end without one
    /// is linear and solved in closed form.
    buffered: [Option<Cluster>; 2],
    even: Delay,
    odd: Delay,
}

impl Coupled {
    fn new(
        pair: &Pair,
        names: &BTreeMap<&String, usize>,
        nodes: &mut [Junction],
        dt: f64,
        samples: usize,
    ) -> Result<Self, Error> {
        let mut ends = [[0; 2]; 2];
        for (end, conductors) in ends.iter_mut().zip([&pair.from, &pair.to]) {
            for (index, name) in end.iter_mut().zip(conductors) {
                *index = *names.get(name).ok_or(Invalid("unknown pair node"))?;
            }
        }
        let mut used = ends.concat();
        used.sort_unstable();
        used.dedup();
        if used.len() != 4 {
            return Err(Invalid(
                "a pair's four conductor endpoints must be distinct",
            ));
        }
        let mode = |z_ohm, delay_s: f64| {
            if !delay_s.is_finite() || delay_s < dt {
                return Err(Invalid("mode delays must be finite and at least one step"));
            }
            Delay::new(z_ohm, delay_s, dt, samples)
        };
        let even = mode(pair.z_even_ohm, pair.delay_even_s)?;
        let odd = mode(pair.z_odd_ohm, pair.delay_odd_s)?;
        let cross = pair.r_cross_ohm.map_or(Ok(0.0), conductance)?;
        let own = 0.5 * even.g + 0.5 * odd.g;
        let mutual = 0.5 * even.g - 0.5 * odd.g;
        for i in ends.concat() {
            nodes[i].g += own;
            if !nodes[i].g.is_finite() {
                return Err(Invalid("node conductance overflow"));
            }
        }
        Ok(Self {
            ends,
            between: [-mutual, cross - mutual],
            mutual,
            cross,
            buffered: [None, None],
            even,
            odd,
        })
    }

    /// Set up the joint solve of the ends that have buffers, once attached.
    fn cluster(&mut self, nodes: &[Junction]) -> Result<(), Error> {
        for (side, (&ends, cluster)) in self.ends.iter().zip(&mut self.buffered).enumerate() {
            if ends.iter().all(|&j| nodes[j].die.is_none()) {
                continue;
            }
            let cross = if side == 1 { self.cross } else { 0.0 };
            let coupling = Coupling {
                nodes: ends,
                diagonal: cross,
                between: self.mutual - cross,
            };
            *cluster = Some(Cluster::new(
                nodes,
                &[],
                ends.to_vec(),
                Vec::new(),
                Some(coupling),
            )?);
        }
        Ok(())
    }

    /// Each conductor's two end nodes.
    fn conductors(&self) -> [(usize, usize); 2] {
        let [[p, n], [far_p, far_n]] = self.ends;
        [(p, far_p), (n, far_n)]
    }

    /// The cross resistor's nodes and conductance, if there is one.
    fn cross_dc(&self) -> Option<(usize, usize, f64)> {
        let [p, n] = self.ends[1];
        (self.cross > 0.0).then_some((p, n, self.cross))
    }

    /// Hold both modes at the operating point: each conductor's voltage and
    /// the current into it at the `from` end.
    fn rest(&mut self, voltages: &[f64], [i_p, i_n]: [f64; 2]) {
        let [v_p, v_n] = self.ends[0].map(|j| 0.5 * voltages[j]);
        let even = v_p + v_n;
        self.even.rest([even; 2], 0.5 * i_p + 0.5 * i_n);
        let odd = v_p - v_n;
        self.odd.rest([odd; 2], 0.5 * i_p - 0.5 * i_n);
    }

    fn step(&mut self, nodes: &mut [Junction], k: usize, time_s: f64) -> Result<(), StepFailure> {
        // Read both modes' ports before writing any new waves.
        let (even, odd) = (self.even.receive(), self.odd.receive());
        for (side, &[p, n]) in self.ends.iter().enumerate() {
            nodes[p].incoming_i += even[side] + odd[side];
            nodes[n].incoming_i += even[side] - odd[side];
        }
        for ((&[p, n], &between), cluster) in
            self.ends.iter().zip(&self.between).zip(&mut self.buffered)
        {
            if let Some(cluster) = cluster {
                cluster.solve(nodes, &mut [], k, time_s)?;
                continue;
            }
            let ends = [&nodes[p], &nodes[n]];
            let [v_p, v_n] = solve_pair(ends, ends.map(|node| node.g + self.mutual), between, k)?;
            for (i, v) in [(p, v_p), (n, v_n)] {
                nodes[i].v = v;
                nodes[i].advance()?;
            }
        }
        // Halve before combining, so that finite voltages give finite modes.
        let volts = self.ends.map(|end| end.map(|i| 0.5 * nodes[i].v));
        self.even.send(volts.map(|[p, n]| p + n))?;
        self.odd.send(volts.map(|[p, n]| p - n))
    }
}

/// The voltages of two buffer-less nodes with conductances `g_p` and `g_n`
/// to ground and `g_x` between them:
/// `g_p·vp + g_x·(vp − vn) = supply_p`, and likewise for `vn`, where a short
/// or an ideal source replaces its own node's equation. `g_x` can be
/// negative, by less than half the smaller of the other two. Ground and
/// between conductances stay apart, so that a near short between the nodes
/// cancels nothing.
fn solve_pair(
    [p, n]: [&Junction; 2],
    [g_p, g_n]: [f64; 2],
    g_x: f64,
    k: usize,
) -> Result<[f64; 2], StepFailure> {
    let (drive_p, drive_n) = (p.drive(k), n.drive(k));
    let (s_p, s_n) = (p.supply(drive_p), n.supply(drive_n));
    let quotient = |current: f64, g: f64| {
        if g > 0.0 && g.is_finite() {
            Ok(current / g)
        } else {
            Err(StepFailure::Numerical("coupled node equations overflow"))
        }
    };
    Ok(match (p.pinned(drive_p), n.pinned(drive_n)) {
        (Some(v_p), Some(v_n)) => [v_p, v_n],
        (Some(v_p), None) => [v_p, quotient(s_n + g_x * v_p, g_n + g_x)?],
        (None, Some(v_n)) => [quotient(s_p + g_x * v_n, g_p + g_x)?, v_n],
        // Cramer's rule, divided through by the other node's conductance so
        // that no two conductances are multiplied.
        (None, None) => {
            let sum = s_p + s_n;
            [
                quotient(s_p + g_x / g_n * sum, g_p + g_x * (1.0 + g_p / g_n))?,
                quotient(s_n + g_x / g_p * sum, g_n + g_x * (1.0 + g_n / g_p))?,
            ]
        }
    })
}

/// The section counts tried, in order, for a line whose single fit is
/// unreliable. Each section repeats the recursion, so the last bounds the
/// work a line can ask for.
const SECTIONS: [usize; 9] = [2, 3, 4, 6, 8, 12, 16, 24, 32];
/// The intervals per step of a split line's sections. Each section hands
/// the next its samples, linear between them, so a coarse interval would
/// smooth the wave once for every section.
const SUBSTEPS: usize = 16;

/// The samples over which a split line is certified. A bound over a longer
/// run holds for every shorter one, and a split line's long delay needs
/// the longer one: an impulse response cut off soon after it arrives
/// ripples in frequency, which lifts the bound of a nearly lossless mode
/// past one.
fn split_horizon(samples: usize) -> usize {
    samples.saturating_mul(16).min(1 << 16).max(samples)
}

/// A lossy line by the recursive convolutions of its fitted
/// characteristic admittance `Y₀` and propagation function `A`, in the
/// travelling-wave form of the module documentation of [`super::lossy`]:
///
/// ```text
/// iₖ = Y₀·vₖ − A·fₘ,   fₘ = iₘ + Y₀·vₘ
/// ```
///
/// Each end convolves its own voltage with `Y₀`, which the node sees as
/// the conductance `g` and a current from earlier samples; and the
/// launched `f` of the far end, delayed by the transit time and
/// interpolated like an ideal line's wave, with `A`. The run starts at
/// the DC operating point, where both convolutions hold their settled
/// value.
///
/// `A` is one fit, or, where that fit is unreliable, the fit of an equal
/// section of the line applied that many times in series on substeps of
/// the step. This is exact in the line equations, where the sections'
/// propagation functions multiply and their one admittance reflects
/// nothing between them. The transit delay stays whole.
struct Lossy {
    ends: [usize; 2],
    /// The conductance each end's node sees: `Y₀`'s constant and the
    /// weights of the new sample.
    g: f64,
    /// The recursive convolution of `Y₀`.
    admittance: Vec<Term>,
    /// That of one section of `A`, over `dt / substeps`.
    propagation: Vec<Term>,
    /// The intervals per step on which `A`'s sections run.
    substeps: usize,
    /// The value of each fit at DC.
    y_dc: f64,
    a_dc: f64,
    /// A section of `A` at infinite frequency, the share of the delayed wave that
    /// needs no convolution.
    a_direct: f64,
    state: [End; 2],
    /// Each `A` term's state per end, section by section.
    waves: Vec<[f64; 2]>,
    /// Each section's input at the last substep, per end. The first one's
    /// is the delayed `f`.
    inputs: Vec<[f64; 2]>,
    /// `A·f` at the previous step's delayed sample, for interpolating a
    /// fractional delay.
    arrived: [f64; 2],
    // Each slot holds both launched currents, indexed by destination.
    history: Vec<[f64; 2]>,
    head: usize,
    fraction: f64,
    /// The DC two-port as a π network, or `None` for a short.
    dc: Option<(f64, f64)>,
    /// The fits' band, the larger error and the poles of each.
    report: ((f64, f64), f64, usize),
}

/// One end's state: each `Y₀` term's value at the end of the last
/// interval and its history part for the current one, the voltage at
/// the start of the interval, and the currents the node saw.
struct End {
    x: Vec<f64>,
    history: Vec<f64>,
    v: f64,
    /// The current the admittance's past contributes at the interval's end.
    h: f64,
    /// The current the far end's wave brings, `A·fₘ`.
    j: f64,
}

impl Lossy {
    fn new(
        rlgc: &Rlgc,
        index: usize,
        ends: [usize; 2],
        dt: f64,
        samples: usize,
    ) -> Result<Self, Error> {
        let exact = lossy::Exact::new(rlgc)?;
        if !exact.delay.is_finite() || exact.delay < dt {
            return Err(Invalid(
                "a lossy line's transit delay must be finite and at least one step",
            ));
        }
        let tolerance = rlgc.fit_tolerance.unwrap_or(DEFAULT_FIT_TOLERANCE);
        if !(tolerance.is_finite() && tolerance > 0.0) {
            return Err(Invalid("fit_tolerance must be finite and positive"));
        }
        let high = std::f64::consts::PI / dt;
        let band = (high / (5.0 * samples as f64), high);
        if !(band.0 > 0.0 && high.is_finite()) {
            return Err(Error::NonFinite);
        }
        let candidate = |support: (f64, f64), sections: usize| {
            let (substeps, horizon) = if sections == 1 {
                (1, samples)
            } else {
                (SUBSTEPS, split_horizon(samples))
            };
            let fitted = exact.fit(band, support, tolerance, sections);
            fitted.validate(index, tolerance)?;
            let mut line = Self::from_fit(&exact, &fitted, ends, dt, samples, substeps)?;
            line.check_passivity(index, horizon)?;
            Ok(line)
        };
        let certified = |sections| match candidate(band, sections) {
            Err(first @ Error::Passivity { .. }) => {
                // Piecewise-linear reconstruction also sees the fit's tails.
                // Constrain two extra decades at each end and certify again.
                // Keep the original diagnostic if neither candidate qualifies.
                let support = (band.0 / 100.0, high * 100.0);
                if support.0 > 0.0 && support.1.is_finite() {
                    candidate(support, sections).or(Err(first))
                } else {
                    Err(first)
                }
            }
            result => result,
        };
        match certified(1) {
            // Sections in series follow a delay that one fit cannot.
            Err(first @ Error::UnreliableFit { .. }) => SECTIONS
                .into_iter()
                .find_map(|sections| certified(sections).ok())
                .ok_or(first),
            result => result,
        }
    }

    fn from_fit(
        exact: &lossy::Exact,
        fitted: &lossy::Fitted,
        ends: [usize; 2],
        dt: f64,
        samples: usize,
        substeps: usize,
    ) -> Result<Self, Error> {
        let (g, admittance) = fitted.admittance.function.terms(dt);
        let (_, propagation) = fitted.propagation.function.terms(dt / substeps as f64);
        let y_dc = fitted.admittance.function.at_dc();
        let a_dc = fitted.propagation.function.at_dc();
        if ![g, y_dc, a_dc].iter().all(|x| x.is_finite()) {
            return Err(Error::NonFinite);
        }
        // The Norton solve and its real wave reference need positive conductance.
        let g = positive(g, "invalid characteristic admittance")?;
        // No wave launched during the run can return from beyond its horizon.
        let mut steps = (exact.delay / dt).min(samples as f64);
        if (steps - steps.round()).abs() <= 4.0 * f64::EPSILON * steps {
            steps = steps.round();
        }
        let end = || End {
            x: vec![0.0; admittance.len()],
            history: vec![0.0; admittance.len()],
            v: 0.0,
            h: 0.0,
            j: 0.0,
        };
        let state = [end(), end()];
        let sections = fitted.sections;
        let waves = vec![[0.0; 2]; sections * propagation.len()];
        let poles = admittance.len();
        Ok(Self {
            ends,
            g,
            admittance,
            propagation,
            y_dc,
            a_dc,
            a_direct: fitted.propagation.function.direct,
            state,
            substeps,
            waves,
            inputs: vec![[0.0; 2]; sections],
            arrived: [0.0; 2],
            history: vec![[0.0; 2]; steps as usize],
            head: 0,
            fraction: steps.fract(),
            dc: exact.dc,
            report: (fitted.band, fitted.error(), poles),
        })
    }

    /// With real reference conductance g, the voltage waves into and out
    /// of a port are a = (v + i/g)/2 and b = (v − i/g)/2. Their difference
    /// of squared norms times g is the power into the line. Since i = gv −
    /// (j − h), `receive()` determines b before the new voltages are known.
    ///
    /// Launch a unit impulse at port 0, matching both ends thereafter.
    /// Reciprocity and symmetry give the scattering matrix `[[r,t],[t,r]]`
    /// from this one run. Its orthogonal sum and difference modes have
    /// scalar impulse responses r+t and r−t. Both must be contractions.
    fn check_passivity(&mut self, index: usize, samples: usize) -> Result<(), Error> {
        // Constant admittance and propagation reduce to exchanging delayed
        // waves with gain |A|. Fractional delay is a convex sum of two shifts.
        if self.admittance.is_empty() && self.propagation.is_empty() && self.a_direct.abs() <= 1.0 {
            return Ok(());
        }
        let mut even = Vec::with_capacity(samples);
        let mut odd = Vec::with_capacity(samples);
        for k in 0..samples {
            let currents = self.receive().map_err(|_| Error::NonFinite)?;
            let [r, t] = currents.map(|i| 0.5 * (i / self.g));
            even.push(r + t);
            odd.push(r - t);
            let incident = if k == 0 { 1.0 } else { 0.0 };
            self.send([incident + r, t]).map_err(|_| Error::NonFinite)?;
        }
        for response in [even, odd] {
            let gain = super::passivity::gain_bound(&response);
            if !gain.is_finite() || gain > 1.0 {
                return Err(Error::Passivity { line: index, gain });
            }
        }
        self.rest([0.0; 2], [0.0; 2]);
        Ok(())
    }

    fn receive(&mut self) -> Result<[f64; 2], StepFailure> {
        let next = self.history[self.head];
        // Convolve the delayed f with A, one sample on from the last one,
        // section by section. The delayed f is linear across the step, so
        // its substeps are exact; each section's constant part passes its
        // input through unchanged.
        let older = self.inputs[0];
        let mut arriving = [0.0; 2];
        for substep in 1..=self.substeps {
            let share = substep as f64 / self.substeps as f64;
            arriving = if substep == self.substeps {
                next
            } else {
                [0, 1].map(|p| older[p] + share * (next[p] - older[p]))
            };
            let mut waves = self.waves.as_mut_slice();
            for previous in &mut self.inputs {
                let (section, rest) = waves.split_at_mut(self.propagation.len());
                waves = rest;
                let input = arriving;
                arriving = [0.0; 2];
                for (term, x) in self.propagation.iter().zip(section) {
                    for p in 0..2 {
                        x[p] = term.e * x[p] + term.before * previous[p] + term.after * input[p];
                        arriving[p] += x[p];
                    }
                }
                for (value, &launched) in arriving.iter_mut().zip(&input) {
                    *value += self.a_direct * launched;
                }
                *previous = input;
            }
        }
        let mut currents = [0.0; 2];
        for (p, current) in currents.iter_mut().enumerate() {
            let end = &mut self.state[p];
            let mut h = 0.0;
            for ((term, x), history) in self.admittance.iter().zip(&end.x).zip(&mut end.history) {
                *history = term.e * *x + term.before * end.v;
                h += *history;
            }
            let j = (1.0 - self.fraction) * arriving[p] + self.fraction * self.arrived[p];
            if !(h.is_finite() && j.is_finite()) {
                return Err(StepFailure::Numerical("line history overflow"));
            }
            *current = j - h;
            end.h = h;
            end.j = j;
        }
        self.arrived = arriving;
        Ok(currents)
    }

    fn send(&mut self, volts: [f64; 2]) -> Result<(), StepFailure> {
        let mut launched = [0.0; 2];
        for (p, v) in volts.into_iter().enumerate() {
            let end = &mut self.state[p];
            // Y₀·v at the interval's end: the new sample's weight and the history.
            for ((term, x), history) in self.admittance.iter().zip(&mut end.x).zip(&end.history) {
                *x = *history + term.after * v;
            }
            let through = self.g * v + end.h;
            // The current into the line, and what travels to the other end.
            let current = through - end.j;
            let f = through + current;
            if !(through.is_finite() && current.is_finite() && f.is_finite()) {
                return Err(StepFailure::Numerical("travelling wave overflow"));
            }
            end.v = v;
            // The wave travels to the other end, which reads its slot.
            launched[1 - p] = f;
        }
        self.history[self.head] = launched;
        self.head = (self.head + 1) % self.history.len();
        Ok(())
    }

    fn rest(&mut self, voltages: [f64; 2], currents: [f64; 2]) {
        let mut launched = [0.0; 2];
        for (p, end) in self.state.iter_mut().enumerate() {
            for ((term, x), history) in self.admittance.iter().zip(&mut end.x).zip(&mut end.history)
            {
                *x = term.settled * voltages[p];
                *history = term.e * *x + term.before * voltages[p];
            }
            end.v = voltages[p];
            end.h = end.history.iter().sum();
            // At DC, Y₀·v = y_dc·v and the far end's wave brings the rest.
            let through = self.y_dc * voltages[p];
            let into = currents[p];
            end.j = through - into;
            launched[1 - p] = through + into;
        }
        let mut input = launched;
        let mut waves = self.waves.as_mut_slice();
        for previous in &mut self.inputs {
            let (section, rest) = waves.split_at_mut(self.propagation.len());
            waves = rest;
            for (term, x) in self.propagation.iter().zip(section) {
                *x = [term.settled * input[0], term.settled * input[1]];
            }
            *previous = input;
            input = [self.a_dc * input[0], self.a_dc * input[1]];
        }
        self.arrived = input;
        self.history.fill(launched);
        self.head = 0;
    }
}

/// One die's tables under its start-state coefficients, as a
/// piecewise-linear current in the voltage of its pin.
struct Piece {
    /// The pin voltages of the table points, ascending: the range's ends
    /// and the points between them, each moved by the current it draws
    /// through a package's series resistance.
    xs: Vec<f64>,
    /// The currents at those voltages.
    ys: Vec<f64>,
    /// Whether the current holds its end value beyond the low and the
    /// high end; a driver's output tables end instead.
    flat: [bool; 2],
    /// The row of the pin's group in the DC system.
    row: usize,
    /// The interval the search is in: `k` lies between `xs[k − 1]` and
    /// `xs[k]`, and `0` and `xs.len()` are the stretches beyond the range.
    interval: usize,
}

impl Piece {
    /// `None` for a die with no table points: it draws no current at any
    /// voltage, so it has no term in the DC system.
    fn new(
        die: &Die,
        row: usize,
        (ku, kd): (f64, f64),
        series: Option<f64>,
    ) -> Result<Option<Self>, Error> {
        let points = [die.range.0]
            .into_iter()
            .chain(die.grid.iter().copied())
            .chain([die.range.1])
            .filter(|b| b.is_finite());
        let mut xs = Vec::new();
        let mut ys = Vec::new();
        for b in points {
            let out = die.tables.at(b).map_err(outside)?.scaled(ku, kd);
            let v = series.map_or(b, |g| b + out / g);
            // Tables that fall faster than the series resistance allows
            // give the die several voltages at some pin voltage.
            if xs.last().is_some_and(|&previous| v <= previous) {
                return Err(Error::NoOperatingPoint);
            }
            xs.push(v);
            ys.push(out);
        }
        Ok((!xs.is_empty()).then(|| Self {
            flat: [die.range.0.is_infinite(), die.range.1.is_infinite()],
            xs,
            ys,
            row,
            interval: 0,
        }))
    }

    /// The interval the voltage `v` lies in.
    ///
    /// The search starts at 0 V. Beyond an end that is not flat, `at` and
    /// `slope` would hold the end current of a driver's tables; no step
    /// crosses there, and none starts there because `derive` refuses a model
    /// whose V-T pad voltages lie outside its output tables.
    fn locate(&mut self, v: f64) {
        let last = self.xs.len() - 1;
        self.interval = if v < self.xs[0] {
            0
        } else if v > self.xs[last] {
            last + 1
        } else {
            self.xs.partition_point(|&x| x < v)
        };
    }

    fn slope(&self) -> f64 {
        match self.interval {
            0 => 0.0,
            k if k == self.xs.len() => 0.0,
            k => (self.ys[k] - self.ys[k - 1]) / (self.xs[k] - self.xs[k - 1]),
        }
    }

    /// The least slope anywhere, never above zero.
    fn lowest_slope(&self) -> f64 {
        self.xs
            .windows(2)
            .zip(self.ys.windows(2))
            .map(|(x, y)| (y[1] - y[0]) / (x[1] - x[0]))
            .fold(0.0, f64::min)
    }

    /// The current at `v` on the interval's line.
    fn at(&self, v: f64) -> f64 {
        match self.interval {
            0 => self.ys[0],
            k if k == self.xs.len() => self.ys[self.ys.len() - 1],
            k => self.ys[k - 1] + self.slope() * (v - self.xs[k - 1]),
        }
    }

    /// The voltage of the interval's end in the direction of `step`,
    /// `None` when nothing bounds it there.
    fn boundary(&self, step: f64) -> Option<f64> {
        let last = self.xs.len();
        if step < 0.0 {
            (self.interval >= 1).then(|| self.xs[self.interval - 1])
        } else if step > 0.0 {
            (self.interval < last).then(|| self.xs[self.interval])
        } else {
            None
        }
    }
}

/// Solve `a·x = b` by Gaussian elimination with partial pivoting. `None`
/// when the system is singular.
fn solve_linear(mut a: Vec<Vec<f64>>, b: &[f64]) -> Option<Vec<f64>> {
    let n = a.len();
    let mut x = b.to_vec();
    for k in 0..n {
        // The row with the largest pivot.
        let pivot = (k..n).max_by(|&i, &j| a[i][k].abs().total_cmp(&a[j][k].abs()))?;
        if a[pivot][k].abs() <= f64::EPSILON {
            return None;
        }
        a.swap(k, pivot);
        x.swap(k, pivot);
        let (upper, below) = a.split_at_mut(k + 1);
        let pivot_row = &upper[k];
        for (i, row) in (k + 1..n).zip(below) {
            let factor = row[k] / pivot_row[k];
            for (entry, &coefficient) in row[k..].iter_mut().zip(&pivot_row[k..]) {
                *entry -= factor * coefficient;
            }
            x[i] -= factor * x[k];
        }
    }
    for i in (0..n).rev() {
        for j in i + 1..n {
            x[i] -= a[i][j] * x[j];
        }
        x[i] /= a[i][i];
    }
    Some(x)
}

/// The inverse of a matrix, or `None` when it is singular.
fn invert(a: &[Vec<f64>]) -> Option<Vec<Vec<f64>>> {
    let n = a.len();
    // Scale to a unit diagonal, so that the elimination's threshold is
    // relative to the conductances at hand.
    let scale: Vec<f64> = (0..n).map(|i| 1.0 / a[i][i].abs().sqrt()).collect();
    let unit: Vec<Vec<f64>> = (0..n)
        .map(|i| (0..n).map(|j| a[i][j] * scale[i] * scale[j]).collect())
        .collect();
    let mut inverse = vec![vec![0.0; n]; n];
    for column in 0..n {
        let mut e = vec![0.0; n];
        e[column] = 1.0;
        let x = solve_linear(unit.clone(), &e)?;
        for (row, value) in x.into_iter().enumerate() {
            inverse[row][column] = value * scale[row] * scale[column];
        }
    }
    Some(inverse)
}

/// Whether some column of `a` is, to rounding, a combination of the others.
fn rank_deficient(a: &[Vec<f64>]) -> bool {
    let n = a.len();
    let sizes: Vec<f64> = (0..n)
        .map(|j| a.iter().fold(0.0_f64, |m, row| m.max(row[j].abs())))
        .collect();
    let mut a = a.to_vec();
    for k in 0..n {
        let Some(pivot) = (k..n).max_by(|&i, &j| a[i][k].abs().total_cmp(&a[j][k].abs())) else {
            return true;
        };
        if a[pivot][k].abs() <= 1e-12 * sizes[k] {
            return true;
        }
        a.swap(k, pivot);
        for i in k + 1..n {
            let factor = a[i][k] / a[k][k];
            for j in k..n {
                a[i][j] -= factor * a[k][j];
            }
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;

    // Energy at the end of an interval, computed directly from stored state.
    // Each wave in flight occupies dt at power V²/Z. The oldest slice of a
    // fractional delay occupies only fraction * dt.
    fn stored_joules(net: &Netlist, link: &Link) -> f64 {
        let mut energy = 0.0;
        for (line, segment) in net.lines.iter().zip(&link.lines) {
            let Segment::Ideal(_, state) = segment else {
                continue;
            };
            let square = |[a, b]: &[f64; 2]| a * a + b * b;
            let sum = state.history.iter().map(square).sum::<f64>()
                + state.fraction * square(&state.older);
            energy += net.step_s * sum / line.z_ohm.unwrap();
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
            net.lines[0].delay_s = Some(delay_steps * net.step_s);
            let mut link = Link::new(&net, &[], Vec::new(), &[]).unwrap();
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
