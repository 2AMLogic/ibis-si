use super::{Error, Line, Netlist, Node, Source, MAX_SAMPLES};
use Error::Invalid;

pub(super) struct Link {
    nodes: Vec<Junction>,
    lines: Vec<Delay>,
}

impl Link {
    pub(super) fn new(net: &Netlist) -> Result<Self, Error> {
        let count = net.nodes.len();
        if !(2..=64).contains(&count) || net.lines.len() != count - 1 {
            return Err(Invalid("expected 2–64 nodes and one fewer line than nodes"));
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
        Ok(Self { nodes, lines })
    }

    pub(super) fn step(&mut self, k: usize) -> Result<impl Iterator<Item = f64> + '_, Error> {
        // Read every port before writing any new waves, even at one-step delays.
        for line in &mut self.lines {
            line.receive(&mut self.nodes);
        }
        for node in &mut self.nodes {
            node.solve(k)?;
        }
        for line in &mut self.lines {
            line.send(&self.nodes)?;
        }
        Ok(self.nodes.iter().map(|n| n.v))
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

struct Junction {
    source: Option<Source>,
    short: bool,
    g: f64,
    g_source: f64,
    g_c: f64,
    g_l: f64,
    cap_v: f64,
    inductor_i: f64,
    incoming_i: f64,
    v: f64,
}

impl Junction {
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
            g: g_source + g_r + g_c + g_l,
            g_source,
            g_c,
            g_l,
            cap_v: 0.0,
            inductor_i: 0.0,
            incoming_i: 0.0,
            v: 0.0,
        })
    }

    fn solve(&mut self, k: usize) -> Result<(), Error> {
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
            let mut link = Link::new(&net).unwrap();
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
