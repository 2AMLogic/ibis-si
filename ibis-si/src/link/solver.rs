use super::{Error, Line, Netlist, Node, PatternDriver, Source, MAX_BITS, MAX_SAMPLES};
use crate::buffer::{time_fraction, Coefficients, Failure, Outside, Tables};
use crate::check::Edge;
use crate::model::{Corner, Model};
use Error::Invalid;

pub(super) struct Link<'a> {
    nodes: Vec<Junction<'a>>,
    lines: Vec<Delay>,
    dt: f64,
}

impl<'a> Link<'a> {
    pub(super) fn new(
        net: &Netlist,
        driver: Option<(&str, &Model, Trace<'a>)>,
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
        // Read every port before writing any new waves, even at one-step delays.
        for line in &mut self.lines {
            line.receive(&mut self.nodes);
        }
        for node in &mut self.nodes {
            node.solve(k, time_s).map_err(failure)?;
        }
        for line in &mut self.lines {
            line.send(&self.nodes).map_err(failure)?;
        }
        Ok(self.nodes.iter().map(|n| n.v))
    }

    /// The driver's tables on their grid under the coefficients of `trace`,
    /// at the node they go to, with the die capacitance in parallel with what
    /// the node holds.
    fn attach(
        &mut self,
        net: &Netlist,
        (node, model, trace): (&str, &Model, Trace<'a>),
    ) -> Result<(usize, Buffered<'a>), Error> {
        if let Trace::Edge { start_s, .. } = trace {
            if !(start_s.is_finite() && start_s >= 0.0) {
                return Err(Invalid("driver start_s must be finite and nonnegative"));
            }
        }
        let index = net
            .nodes
            .iter()
            .position(|n| n.name == node)
            .ok_or(Invalid("unknown driver node"))?;
        let node = &mut self.nodes[index];
        if node.short || (node.source.is_some() && node.g_source == 0.0) {
            return Err(Invalid("a driver cannot be at a short or an ideal source"));
        }
        let tables = Tables::new(model, trace.corner()).map_err(Error::Buffer)?;
        let (low, high) = tables.range();
        let buffer = Buffered {
            grid: tables.grid(low, high),
            range: (low, high),
            tables,
            trace,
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

enum StepFailure {
    NoSolution,
    Ambiguous,
    Numerical(&'static str),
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

    fn solve(&mut self, k: usize, time_s: f64) -> Result<(), StepFailure> {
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
            buffer.solve(time_s, capacitor, self.g - self.g_c, supply)?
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
            return Err(StepFailure::Numerical("node solution overflow"));
        }
        Ok(())
    }
}

/// The buffer at a node: its tables on their grid and the coefficients
/// they are under, by time.
struct Buffered<'a> {
    tables: Tables,
    grid: Vec<f64>,
    range: (f64, f64),
    trace: Trace<'a>,
}

impl Buffered<'_> {
    /// The tables' current into the buffer at DC pad voltage `v` in the
    /// start state, which must lie inside the output tables.
    fn dc_current(&self, v: f64) -> Result<f64, Error> {
        let (ku, kd) = self.trace.start_state();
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
                self.trace.start_state(),
                None,
                (g, 0.0),
            )
            .map_err(|failure| match failure {
                Failure::NonFinite => Error::NonFinite,
                Failure::NoSolution | Failure::Ambiguous => Error::NoOperatingPoint,
            })
    }

    /// The node's pad voltage at the interval's midpoint: the tables at
    /// that time balance the shunt `g·v − i` and capacitor `(g_c, v_c)`.
    fn solve(
        &self,
        time_s: f64,
        capacitor: Option<(f64, f64)>,
        g: f64,
        i: f64,
    ) -> Result<f64, StepFailure> {
        self.tables
            .solve(
                &self.grid,
                self.range,
                self.trace.at(time_s),
                capacitor,
                (g, i),
            )
            .map_err(|failure| match failure {
                Failure::NoSolution => StepFailure::NoSolution,
                Failure::Ambiguous => StepFailure::Ambiguous,
                Failure::NonFinite => StepFailure::Numerical("buffer node equation is not finite"),
            })
    }
}

/// The coefficients the buffer is under, by simulation time.
pub(super) enum Trace<'a> {
    /// One edge, its reference time at `start_s`.
    Edge {
        coefficients: &'a Coefficients,
        start_s: f64,
    },
    /// A bit pattern: every transition from the time it starts.
    Pattern(Schedule<'a>),
}

impl<'a> Trace<'a> {
    pub(super) fn edge(coefficients: &'a Coefficients, start_s: f64) -> Self {
        Self::Edge {
            coefficients,
            start_s,
        }
    }

    /// The pattern driver's schedule, after its input is checked.
    pub(super) fn pattern(driver: &PatternDriver<'a>) -> Result<Self, Error> {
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

    /// The corner the tables are read in.
    fn corner(&self) -> Corner {
        match self {
            Self::Edge { coefficients, .. } => coefficients.corner,
            Self::Pattern(schedule) => schedule.corner,
        }
    }

    /// The state before any transition, which the DC operating point uses.
    fn start_state(&self) -> (f64, f64) {
        match self {
            Self::Edge { coefficients, .. } => coefficients.start_state(),
            Self::Pattern(schedule) => schedule.start_state,
        }
    }

    /// `(Ku, Kd)` at simulation time `time`.
    fn at(&self, time: f64) -> (f64, f64) {
        match self {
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
            Self::Pattern(schedule) => schedule.at(time),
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
pub(super) struct Schedule<'a> {
    corner: Corner,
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

    fn send(&mut self, nodes: &[Junction]) -> Result<(), StepFailure> {
        // v = incident + reflected. Deliver each reflection to the opposite port.
        let [a, b] = self.ends;
        let waves = [nodes[b].v - self.incoming[1], nodes[a].v - self.incoming[0]];
        if !waves.iter().all(|v| v.is_finite()) {
            return Err(StepFailure::Numerical("travelling wave overflow"));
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
