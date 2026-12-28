use super::{Driver, Error, Line, Netlist, Node, Source, MAX_SAMPLES};
use crate::buffer::{Coefficients, Failure, Outside, Tables};
use Error::Invalid;

pub(super) struct Link<'a> {
    nodes: Vec<Junction<'a>>,
    lines: Vec<Delay>,
    dt: f64,
}

impl<'a> Link<'a> {
    pub(super) fn new(net: &Netlist, driver: Option<&Driver<'a>>) -> Result<Self, Error> {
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
        if net.samples > MAX_SAMPLES / count {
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
        let mut link = Self { nodes, lines, dt };
        if let Some(driver) = driver {
            let (index, buffer) = link.attach(net, driver)?;
            link.settle(net, index, buffer)?;
        }
        Ok(link)
    }

    pub(super) fn step(&mut self, k: usize) -> Result<impl Iterator<Item = f64> + '_, Error> {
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
        Ok(self.nodes.iter().map(|n| n.v))
    }

    /// The driver's tables on their grid with the edge's coefficients, and
    /// the node they go to, with the die capacitance in parallel with what
    /// the node holds.
    fn attach(
        &mut self,
        net: &Netlist,
        driver: &Driver<'a>,
    ) -> Result<(usize, Buffered<'a>), Error> {
        if !(driver.start_s.is_finite() && driver.start_s >= 0.0) {
            return Err(Invalid("driver start_s must be finite and nonnegative"));
        }
        let index = net
            .nodes
            .iter()
            .position(|n| n.name == driver.node)
            .ok_or(Invalid("unknown driver node"))?;
        let node = &mut self.nodes[index];
        if node.short || (node.source.is_some() && node.g_source == 0.0) {
            return Err(Invalid("a driver cannot be at a short or an ideal source"));
        }
        let tables =
            Tables::new(driver.model, driver.coefficients.corner).map_err(Error::Buffer)?;
        let (low, high) = tables.range();
        let buffer = Buffered {
            grid: tables.grid(low, high),
            range: (low, high),
            tables,
            coefficients: driver.coefficients,
            start_s: driver.start_s,
        };
        let g_die = 2.0 * (buffer.tables.c_comp / self.dt);
        if !g_die.is_finite() {
            return Err(Error::NonFinite);
        }
        node.g += g_die;
        node.g_c += g_die;
        Ok((index, buffer))
    }

    /// Put `buffer` at node `index` and bring the link to its DC operating
    /// point with no source active and the buffer in its start state. A
    /// lossless line is a short at DC, so every node sits at one voltage,
    /// which the buffer and the resistive loads set unless a short, an ideal
    /// source or an inductor pins it to zero. Each line then carries what
    /// the nodes beyond it draw, held as the two travelling waves
    /// `(v ∓ i·Z)/2`; capacitors are charged and an inductor biased.
    fn settle(&mut self, net: &Netlist, index: usize, buffer: Buffered<'a>) -> Result<(), Error> {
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
        // What each node draws at the common voltage: its resistive loads,
        // and at the buffer the tables in the start state.
        let v = match sinks.first() {
            Some(_) => {
                buffer.dc_current(0.0)?;
                0.0
            }
            None => buffer.solve_dc(g)?,
        };
        let mut draw: Vec<f64> = self.nodes.iter().map(|n| n.g_dc * v).collect();
        draw[index] += buffer.dc_current(v)?;
        // Root the tree at the sink, or else at the buffer, so that each
        // line carries the draw of the node hanging off it and that node's
        // subtree: the children accumulate into their parents, leaves first.
        let root = sinks.first().copied().unwrap_or(index);
        let (order, parent) = self.tree(root);
        for &j in order[1..].iter().rev() {
            draw[parent[j]] += draw[j];
        }
        for node in &mut self.nodes {
            node.v = v;
            node.cap_v = v;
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
        self.nodes[index].buffer = Some(buffer);
        Ok(())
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
    buffer: Option<Buffered<'a>>,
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
            buffer: None,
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

    fn solve(&mut self, k: usize, dt: f64) -> Result<(), Error> {
        let drive = self
            .source
            .filter(|s| k >= s.start && s.stop.is_none_or(|end| k < end))
            .map_or(0.0, |s| s.volts);

        // Each port injects (2a - v)/Z. At the interval midpoint the shunt
        // currents are (2C/dt)(v - cap_v) and inductor_i + (dt/2L)v.
        self.v = if self.short {
            0.0
        } else if self.source.is_some() && self.g_source == 0.0 {
            drive
        } else if let Some(buffer) = &self.buffer {
            // The buffer balances its tables at the midpoint time against
            // the rest of the node: its linear parts draw g·v − supply.
            let supply = self.incoming_i + self.g_source * drive - self.inductor_i;
            let capacitor = (self.g_c != 0.0).then_some((self.g_c, self.cap_v));
            buffer.solve(k, dt, capacitor, self.g - self.g_c, supply)?
        } else {
            (self.incoming_i + self.g_source * drive + self.g_c * self.cap_v - self.inductor_i)
                / self.g
        };
        self.incoming_i = 0.0;
        if self.g_c > 0.0 {
            self.cap_v += 2.0 * (self.v - self.cap_v);
        }
        self.inductor_i += 2.0 * (self.g_l * self.v);
        if !(self.v.is_finite() && self.cap_v.is_finite() && self.inductor_i.is_finite()) {
            return Err(Invalid("node solution overflow"));
        }
        Ok(())
    }
}

/// The buffer at a node: its tables on their grid, the edge's coefficients
/// and the simulation time the trace begins.
struct Buffered<'a> {
    tables: Tables,
    grid: Vec<f64>,
    range: (f64, f64),
    coefficients: &'a Coefficients,
    start_s: f64,
}

impl Buffered<'_> {
    /// `(Ku, Kd)` at simulation time `time`: the start state until
    /// `start_s`, then the trace with `start_s` at its reference time.
    fn at(&self, time: f64) -> (f64, f64) {
        let c = self.coefficients;
        if time < self.start_s {
            c.start_state()
        } else {
            c.at(time - self.start_s + c.start_s)
        }
    }

    /// The tables' current into the buffer at DC pad voltage `v` in the
    /// start state, which must lie inside the output tables.
    fn dc_current(&self, v: f64) -> Result<f64, Error> {
        let (ku, kd) = self.coefficients.start_state();
        self.tables
            .at(v)
            .map(|currents| currents.scaled(ku, kd))
            .map_err(|outside| match outside {
                Outside::Table => Error::NoOperatingPoint,
                Outside::NonFinite => Error::NonFinite,
            })
    }

    /// The pad voltage of the whole link at DC in the start state, where
    /// the tables draw what the resistive loads `g` return.
    fn solve_dc(&self, g: f64) -> Result<f64, Error> {
        self.tables
            .solve(
                &self.grid,
                self.range,
                self.coefficients.start_state(),
                None,
                (g, 0.0),
            )
            .map_err(|failure| match failure {
                Failure::NonFinite => Error::NonFinite,
                Failure::NoSolution | Failure::Ambiguous => Error::NoOperatingPoint,
            })
    }

    /// The node's pad voltage at sample `k`, an interval of `dt`: the tables
    /// at the interval's midpoint time balance the shunt `g·v − i` and the
    /// capacitor `(g_c, v_c)`.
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
            let mut link = Link::new(&net, None).unwrap();
            let mut previous = initial;
            for k in 0..net.samples {
                let tx = link.step(k).unwrap().next().unwrap();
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
