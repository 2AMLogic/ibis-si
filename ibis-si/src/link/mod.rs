//! Fixed-step transients for a chain of transmission lines, ideal or
//! lossy, with at most one stub, and N-port rational-admittance channels, or
//! for one coupled differential pair.
//!
//! The JSON fields use SI units. All elements at a node connect in parallel
//! to ground. Omit loads for an open end, or set `r_ohm` to zero for a short.
//! Waves, capacitor voltages and inductor currents start at zero.
//!
//! ```
//! use ibis_si::link::simulate_json;
//!
//! let link = r#"{
//!   "step_s": 1e-10, "samples": 21,
//!   "nodes": [
//!     {"name":"tx", "source":{"volts":1.0, "r_ohm":50}},
//!     {"name":"rx", "r_ohm":50}
//!   ],
//!   "lines": [{"from":"tx", "to":"rx", "z_ohm":50, "delay_s":1e-9}]
//! }"#;
//! let bytes = simulate_json(link)?;
//! let wave: serde_json::Value = serde_json::from_slice(&bytes)?;
//! assert_eq!(wave["volts"]["rx"][10], 0.5);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! Sample k represents the interval starting at k × step_s. Sources change
//! at its left edge and hold their value throughout. Node voltages use the
//! implicit midpoint rule. To measure step arrival, use the start of the
//! first interval reaching half the voltage swing. A delay of (n + f) steps
//! mixes the outgoing waves n and n+1 steps ago with weights 1−f and f.
//! This spreads a fractional edge and can dissipate energy. Choose a step
//! no longer than the shortest line delay.
//!
//! The solver uses Bergeron's method of characteristics for the lines and
//! Kirchhoff's current law at each junction. See F. H. Branin, “Transient
//! analysis of lossless transmission lines”, Proc. IEEE (1967), and H. W.
//! Dommel, “Digital computer solution of electromagnetic transients in single-
//! and multiphase networks”, IEEE Trans. Power Apparatus and Systems (1969).
//!
//! # Coupled pairs
//!
//! A [`Pair`] is a lossless, symmetric pair of coupled conductors, positive
//! and negative, over ground. Voltages are node voltages to ground in volts,
//! with `Vdiff = Vp − Vn` and `Vcm = (Vp + Vn)/2`. Two modes travel without
//! mixing, each with its own impedance and delay. The odd mode, `+v` and
//! `−v` on the conductors, sees `z_odd_ohm` from each conductor to ground
//! and takes `delay_odd_s`; the differential impedance is `2·z_odd_ohm`.
//! The even mode, `v` on both, sees `z_even_ohm` from each conductor and
//! takes `delay_even_s`; the common-mode impedance is `z_even_ohm/2`.
//! Coupled lines on a board have `z_odd_ohm < z_even_ohm`, but any two
//! positive values are accepted, and equal ones are two uncoupled lines.
//!
//! `r_cross_ohm` is one resistor between the two `to` conductors. It draws
//! no current in the even mode. With `Rg` from each of those conductors to
//! ground, the odd-mode load is `Rg ∥ (r_cross_ohm/2)` and the even-mode
//! load `Rg`, each reflecting `(R − Z)/(R + Z)` against its own mode.
//!
//! The one supported topology is a single pair and its four distinct nodes,
//! with `lines` empty. Each node takes the same sources and shunt loads as
//! on any link. Cascades, stubs, several pairs and [`Channel`]s are refused
//! with [`Error::Invalid`]. Without buffers, or where no die draws current
//! at 0 V, a run without a driver starts at rest. Fractional delays are
//! handled per mode as for a single line.
//!
//! ```
//! use ibis_si::link::simulate_json;
//!
//! // Opposite 1 V steps through 40 ohms into an 80 ohm differential pair,
//! // terminated by 80 ohms across the far conductors.
//! let link = r#"{
//!   "step_s": 1e-10, "samples": 30,
//!   "nodes": [
//!     {"name":"txp", "source":{"volts":1.0, "r_ohm":40}},
//!     {"name":"txn", "source":{"volts":-1.0, "r_ohm":40}},
//!     {"name":"rxp"},
//!     {"name":"rxn"}
//!   ],
//!   "lines": [],
//!   "pair": {"from":["txp","txn"], "to":["rxp","rxn"],
//!     "z_even_ohm":60, "z_odd_ohm":40,
//!     "delay_even_s":1.2e-9, "delay_odd_s":1e-9, "r_cross_ohm":80}
//! }"#;
//! let wave: serde_json::Value = serde_json::from_slice(&simulate_json(link)?).unwrap();
//! let at = |node: &str, k: usize| wave["volts"][node][k].as_f64().unwrap();
//! // The difference arrives after the odd-mode delay, matched.
//! assert_eq!(at("rxp", 9), 0.0);
//! assert!((at("rxp", 10) - 0.5).abs() < 1e-12);
//! assert!((at("rxn", 10) + 0.5).abs() < 1e-12);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! # IBIS buffers on a pair
//!
//! [`Netlist::drive_pair`] puts complementary buffers on the two `from`
//! nodes and a [`DiffReceiver`] on the two `to` nodes. Index 0 of each
//! pair-wise array is the non-inverting pin, `[Diff Pin]`'s first, on the
//! positive conductor; index 1 is `inv_pin`, on the negative one (IBIS 7.2
//! §5). Each pin has its own [`Package`], from
//! [`crate::parse::IbisFile::diff_pin_packages`], and each node its own
//! loads.
//!
//! The inverting buffer launches the opposite edge, or the complemented
//! bits. `tdelay` in the corner of the driver's coefficients
//! ([`crate::parse::DiffPin::tdelay`]) is the non-inverting launch relative
//! to the inverting one. Time is never negative: the earlier leg launches
//! at the stimulus's own time, [`DiffStimulus::Edge`]'s `start_s` or 0 for
//! a pattern's bit 0, and the other `|tdelay|` later. So a positive delay
//! moves the non-inverting leg and a negative one the inverting leg.
//! Coefficients are read at interval midpoints, so a delay shows to within
//! one step.
//!
//! An end with a buffer solves both its dies together against the pair. With
//! a die on each conductor, tables whose joint solution cannot be shown
//! unique give [`Error::AmbiguousSolution`], as for dies joined by a
//! [`Channel`]. The run starts at the DC operating point, where each
//! conductor is a short from end to end.
//!
//! The [`DiffReport`] reads the two receiver dies: `Vp − Vn` and
//! `(Vp + Vn)/2` at their extremes, and the crossings of `+|vdiff|` and
//! `−|vdiff|`, interpolated as a receiver's. [`Waveform::differential`] and
//! [`Waveform::common_mode`] give the traces themselves. A die with no
//! series package element is its pin.
//!
//! # Lossy lines
//!
//! A [`Line`] is ideal, by `z_ohm` and `delay_s`, or lossy, by [`Rlgc`]:
//! its series resistance and inductance and its shunt conductance and
//! capacitance per metre, and its length, with an optional skin effect
//! and dielectric loss tangent. The skin effect adds
//! `r_ohm_per_m·(1 + j)·√(f/f_hz)` to the series impedance per metre, so
//! that its resistance grows as `√f` and the internal inductance that
//! keeps it causal falls as `1/√f`; a resistance alone would not be
//! causal. The loss tangent is nearly constant from 1 kHz to 1 THz, and is
//! the stated one at the centre of that band, about 31.6 MHz, with
//! the logarithmically falling permittivity that the Kramers–Kronig
//! relations give it, by the model of Djordjevic et al., IEEE Trans.
//! Electromagnetic Compatibility 43(4), 2001. The module documentation of
//! the line's frequency-domain model has the equations. The capacitance
//! `c_f_per_m` is the high-frequency one, and the wavefront takes
//! `length_m·√(l_h_per_m·c_f_per_m)` to arrive, at least one step;
//! `l_h_per_m` is positive, so a line without inductance, an RC line,
//! is approximated by a small one. Shunt conductance needs series
//! resistance.
//!
//! ```
//! use ibis_si::link::simulate_json;
//!
//! let link = r#"{
//!   "step_s": 1e-11, "samples": 2000,
//!   "nodes": [
//!     {"name":"tx", "source":{"volts":1.0, "r_ohm":50}},
//!     {"name":"rx", "r_ohm":50}
//!   ],
//!   "lines": [{"from":"tx", "to":"rx", "rlgc":{
//!     "length_m":0.1, "r_ohm_per_m":100, "l_h_per_m":2.5e-7, "c_f_per_m":1e-10}}]
//! }"#;
//! let wave: serde_json::Value = serde_json::from_slice(&simulate_json(link)?).unwrap();
//! // Both ends settle by Ohm's law, 1 V through 50 ohms, the line's 10 ohms and 50 ohms.
//! assert!((wave["volts"]["rx"][1999].as_f64().unwrap() - 5.0 / 11.0).abs() < 1e-7);
//! // With skin effect and a loss tangent the approach to that state is slower, as 1/√t.
//! // The report names the band of the fit and its error, relative to each function's peak.
//! let fit = &wave["lines"][0];
//! assert!((fit["f_lo_hz"].as_f64().unwrap() / 5e6 - 1.0).abs() < 1e-9);
//! assert!(fit["error"].as_f64().unwrap() < 1e-3);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! A lossy line is simulated in the travelling-wave form of Marti, IEEE
//! Trans. Power Apparatus and Systems 101(1), 1982: each end's current
//! is its voltage through the characteristic admittance less the other
//! end's launched wave through the propagation function, both functions
//! of frequency. The transit delay is taken out of the propagation
//! function and handled as an ideal line's, and each function is fitted
//! by a rational function of real poles, whose convolutions run by the
//! recursion of Semlyen and Dabuleanu, IEEE Trans. Power Apparatus and
//! Systems 94(2), 1975, exact for a signal held linear between samples.
//! The fit is made over the frequencies the run resolves, from a tenth
//! of its reciprocal to its Nyquist frequency, and holds each function's
//! value at DC and its limit at infinite frequency exactly, so that the
//! line settles where its DC two-port says and its wavefront has the
//! right amplitude. The report gives the band and the larger of the two
//! functions' largest errors over it, each relative to that function's
//! peak. A line whose fit exceeds `fit_tolerance`, 1e-3 unless stated,
//! is refused with the error, and produces no waveform; so is one whose
//! fit needs residues more than [`RESIDUE_LIMIT`] times its function,
//! which no tolerance covers: such residues cancel on the frequency axis
//! but not under a step, and the convolution rings.
//! A dielectric's delay beyond the wavefront's brings a long or finely
//! stepped line to that limit. Such a line's propagation function is
//! fitted for an equal section of it and applied once per section, up to
//! 32; [`Error::UnreliableFit`] remains for a line this cannot follow.
//!
//! Before the run, the solver bounds the energy gain of the discrete
//! two-port, including the convolution weights and fractional delay.
//! The sum and difference of its port waves must each return at most
//! the energy supplied, for every excitation from rest over the run.
//! At a biased operating point this applies to deviations from DC.
//! A line run in sections is bounded over a longer run, which covers
//! every shorter one.
//! If the bound exceeds one, the solver retries with fitting samples
//! two decades beyond each edge of the band, keeping the same in-band
//! tolerance. If it cannot certify a fit, [`Error::Passivity`] names the
//! line and no waveform is returned. The bound is conservative.
//!
//! At DC an ideal line is a short and a lossy one is a resistive
//! two-port, so a driven link with a lossy line does not share one pin
//! voltage. Its operating point is solved over all pins at once from the
//! lines' DC two-ports and the buffers' tables, by a piecewise-linear
//! search; one operating point is found, and a link with several is not
//! told apart, unlike a link of ideal lines.
//!
//! # Rational-admittance channels
//!
//! A [`Channel`] is a passive macromodel
//! `Y(s) = D + s·E + Σ R/(s − p)` of up to [`MAX_CHANNEL_PORTS`] ports and
//! [`MAX_CHANNEL_POLES`] poles, each port between a named node and ground:
//! the form an S-parameter channel takes once another tool has fitted it,
//! with the terms and units of `sparam`'s `RationalAdmittance`. This module
//! reads no Touchstone data and fits nothing. In JSON they are the
//! `channels` array; from Rust, [`Netlist::with_channels`]:
//!
//! ```
//! use ibis_si::link::{simulate_json, Channel, Netlist, Node, Pole, Source};
//!
//! // A series 10 ohm, 10 nH element between the two ports:
//! // Y(s) = (1/L)/(s + R/L) · [[1, −1], [−1, 1]].
//! let json = r#"{
//!   "step_s": 1e-11, "samples": 2000,
//!   "nodes": [{"name":"tx", "source":{"volts":1.0, "r_ohm":50}}, {"name":"rx", "r_ohm":50}],
//!   "channels": [{"ports":["tx","rx"], "d":[[0,0],[0,0]], "e":[[0,0],[0,0]],
//!     "poles":[{"re_rad_s":-1e9, "residue_re":[[1e8,-1e8],[-1e8,1e8]]}]}]
//! }"#;
//! let wave: serde_json::Value = serde_json::from_slice(&simulate_json(json)?).unwrap();
//! assert!((wave["volts"]["rx"][1999].as_f64().unwrap() - 50.0 / 110.0).abs() < 1e-7);
//!
//! let matrix = |v: f64| vec![vec![v, -v], vec![-v, v]];
//! let channel = Channel {
//!     ports: vec!["tx".into(), "rx".into()],
//!     d: matrix(0.0),
//!     e: matrix(0.0),
//!     poles: vec![Pole { re_rad_s: -1e9, residue_re: matrix(1e8), ..Pole::default() }],
//! };
//! let net = Netlist {
//!     step_s: 1e-11,
//!     samples: 2000,
//!     nodes: vec![
//!         Node { name: "tx".into(), source: Some(Source { volts: 1.0, r_ohm: 50.0, start: 0, stop: None }), ..Node::default() },
//!         Node { name: "rx".into(), r_ohm: Some(50.0), ..Node::default() },
//!     ],
//!     lines: vec![],
//!     pair: None,
//! };
//! let same = net.with_channels(std::slice::from_ref(&channel)).simulate()?;
//! assert_eq!(same.volts["rx"][1999], wave["volts"]["rx"][1999].as_f64().unwrap());
//! # Ok::<(), ibis_si::link::Error>(())
//! ```
//!
//! **Topology.** Lines and channels together form a tree over the nodes: a
//! line joins its two, an N-port channel joins its N, and nothing is joined
//! twice, so the lines and `Σ(N − 1)` number one less than the nodes. A
//! line across two ports of a channel, two channels sharing two nodes, and
//! a repeated port are refused. A one-port channel is a load. The stub
//! limit counts lines only. At most [`MAX_CHANNELS`] channels are allowed.
//!
//! **Checks.** Before the run each channel's shapes, symmetry, finiteness,
//! stable poles, conjugate pairs, semidefinite `E` and the passivity of
//! `Re Y(jω)` over `[0, ∞]` are verified; a model that fails, or that the
//! certificate cannot prove, gives a typed error and no waveform. The
//! certificate allows `Re Y ⪰ −τ` with `τ` 1e-9 of the model's size,
//! `‖D‖ + Σ‖R/p‖`. A passive model can be refused when `Re Y` is singular
//! at every frequency in a direction that turns with frequency.
//!
//! **Stepping and solve.** Channel states and `E` advance by the same
//! implicit midpoint rule as capacitors, which keeps a passive model
//! passive at any step. Channels couple their nodes within a step, so the
//! nodes joined by channels are solved together: the linear network is
//! reduced to the dies on it, and the piecewise-linear equations of those
//! dies are solved as for one node, or, for several, by Katzenelson's
//! method. With several dies whose tables are not monotonic, a sample whose
//! uniqueness cannot be shown is [`Error::AmbiguousSolution`]. A group of
//! nodes with no conductance to ground at all, such as two open ends joined
//! by a series element, has no solution and is refused.
//!
//! **DC.** A channel is `Y(0) = D − Σ R/p`, which may be singular. The
//! operating point is then found as with lossy lines, over all pins, and
//! one is found; a link with several is not told apart. A link nothing
//! excites rests at 0 V; so does a pin with no DC path to anything, as
//! behind a series capacitor to an open end. A DC system otherwise singular
//! is [`Error::NoOperatingPoint`]. With channels, each group of pins joined
//! by ideal lines allows one short, ideal source or inductor.
//!
//! # IBIS driver
//!
//! [`Netlist::drive`] adds an IBIS buffer in parallel with whatever its node
//! already holds, as a [`Driver`]: the model's tables under the switching
//! coefficients of one edge that [`crate::buffer::derive`] solved, with the
//! die capacitance. The buffer is a Rust object, not JSON, and a driven
//! netlist may be one node with no line: the buffer and its load alone.
//!
//! ```
//! use ibis_si::buffer::derive;
//! use ibis_si::check::Edge;
//! use ibis_si::link::{Driver, Line, Netlist, Node};
//! use ibis_si::model::{Corner, Corners, Fixture, IvPoint, Model, Waveform, WaveformPoint};
//!
//! let iv = |f: fn(f64) -> f64| {
//!     [-3.3, 0.0, 6.6]
//!         .iter()
//!         .map(|&v| IvPoint { voltage: v, current: Corners::uniform(f(v)) })
//!         .collect()
//! };
//! let model = Model {
//!     voltage_range: Some(Corners::uniform(3.3)),
//!     c_comp: Some(Corners::uniform(2e-12)),
//!     pullup: Some(iv(|v| -v / 40.0)),
//!     pulldown: Some(iv(|v| v / 25.0)),
//!     rising: vec![Waveform {
//!         fixture: Fixture { r_fixture: 50.0, ..Fixture::default() },
//!         points: [(0.0, 0.0), (2e-9, 1.2), (4e-9, 3.3 * 50.0 / 90.0)]
//!             .map(|(time, voltage)| WaveformPoint { time, voltage: Corners::uniform(voltage) })
//!             .to_vec(),
//!     }],
//!     ..Model::default()
//! };
//! let coefficients = derive(&model, Corner::Typ, Edge::Rising)?;
//! // The buffer drives a 50 ohm line into an open receiver, one edge from 1 ns.
//! let netlist = Netlist {
//!     step_s: 5e-10,
//!     samples: 16,
//!     nodes: vec![
//!         Node { name: "tx".into(), ..Node::default() },
//!         Node { name: "rx".into(), ..Node::default() },
//!     ],
//!     lines: vec![Line { from: "tx".into(), to: "rx".into(), z_ohm: Some(50.0), delay_s: Some(5e-9), rlgc: None }],
//!     pair: None,
//! };
//! let wave = netlist.drive(Driver { node: "tx", model: &model, coefficients: &coefficients, start_s: 1e-9, package: None })?;
//! // Both ends start at the low state's DC level, 0 V into an open line, and the receiver doubles the first wave 5 ns later.
//! assert!(wave.volts["tx"][..2].iter().all(|&v| v == 0.0));
//! assert!(wave.volts["rx"][..12].iter().all(|&v| v == 0.0));
//! assert!((wave.volts["rx"][12] - 2.0 * wave.volts["tx"][2]).abs() < 1e-12);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! The run starts in the DC operating point with no source active and the
//! buffer in its edge's start state, the low state for a rising edge. A
//! lossless line is a short at DC, so every node sits at one voltage, which
//! the buffer and the resistive loads set. Each line holds the waves
//! `(v ∓ i·Z)/2` of the current it carries, capacitors are charged and an
//! inductor biased. A short, an ideal source or an inductor pins that
//! voltage to zero; a driven link allows at most one of them, since the
//! current between two of them would be undetermined.
//!
//! The buffer holds its start state until `start_s`, then follows the
//! coefficient trace. Each interval solves its node like
//! [`crate::buffer::drive`]: the output tables scaled by the coefficients
//! at the interval's midpoint time, the clamps unscaled, the die
//! capacitance as `(2C/Δt)(v − v_previous)`, against the incoming waves and
//! the node's other elements. The pad voltage must lie inside the output
//! tables; a sample without one, or with several, fails with its time.
//!
//! # IBIS receiver and package
//!
//! [`Netlist::simulate_with`] and [`Netlist::drive_pattern_with`] add buffers in their non-driving state, as
//! [`Receiver`]s, at any nodes but the driver's: an input model, or an I/O
//! or three-state buffer that is off. A receiver holds the model's clamp
//! tables and die capacitance in one corner; its output tables are not
//! read. Outside them the clamps hold their end current, so a receiver's
//! node has a solution at any voltage, and an overdriven line can drive
//! it there.
//!
//! A `Dynamic_clamp` submodel (IBIS 7.2 §6.2) that the model's
//! `[Add Submodel]` rows use in the non-driving state adds its clamp tables
//! to the receiver's. Each stands where §6.2's static mode puts it until
//! the die voltage crosses its trigger, `V_trigger_r` on a rising edge for
//! a `[POWER Pulse Table]` and `V_trigger_f` on a falling one for a `[GND
//! Pulse Table]`; from that crossing the pulse table's offset moves the
//! clamp along the voltage axis, linearly between its points, and the clamp
//! is `I_clamp(v − offset)`, as the ground offset is added to and the power
//! offset subtracted from voltages that measure down from the reference.
//! Reaching a threshold counts as a crossing. The solver interpolates from
//! the previous die voltage, starting at the DC operating point at time
//! zero with the clamps unshifted. It starts pulses in time order, solving
//! the midpoint voltages again after each crossing so an earlier clamp can
//! change which thresholds coupled dies reach. Each pulse fires at most
//! once per sample and restarts on a new crossing in a later sample.
//!
//! The receiver returns [`Error::Submodel`] for an applicable `Bus_hold`,
//! `Fall_back`, or `Dynamic_clamp` missing all its clamp and pulse tables.
//! A driver returns the same error for any applicable submodel. Its
//! coefficients come from its V-T data, which §6.1 takes with every
//! submodel removed. An applicable addition whose definition or type is
//! missing gives [`Error::UnresolvedSubmodel`]. Both errors name the submodel.
//!
//! A [`Package`] goes between a node, which is the pin, and the die where
//! the buffer sits. The lines and the node's own elements connect at the
//! pin. The specification gives the lumped package as the die-to-pin
//! connection of IBIS 7.2 §5 `[Package]` and `[Pin]` and §7.1, drawn in
//! its figures (§6.1 and §7.3); this module reads it as `r_ohm` and `l_h`
//! in series from the pin to the die and `c_f` from the pin to ground, the
//! pin being the "lumped L/C element" at the end of the path in the §7
//! `[Pin Numbers]` example. The die capacitance stays at the die. The
//! report gives the pin voltage under the node's name and the die voltage
//! under the same name in [`Waveform::die_volts`]. A driver takes a
//! package as well. The V-T waveforms behind the coefficients are taken at
//! the die pad against the fixture (§6.1), and the fixture's own
//! `R_dut`, `L_dut` and `C_dut` are refused by [`crate::buffer::derive`],
//! so the package is no part of the derivation. Which values go into a
//! [`Package`] is [`crate::parse::IbisFile::package`]'s to say: the pin's
//! `[Pin]` values and the component's `[Package]`, or the diagonals of a
//! `[Package Model]`'s matrices when the component names one and the model
//! lists the pin (§7.2), the coupling between pins being left out.
//!
//! With a package each interval solves the die against the pin: the
//! tables and die capacitance at the die, the series resistance and
//! inductance by the same midpoint rule as an inductor at a node, and the
//! pin's own elements and incoming waves at the pin. The equation is
//! piecewise linear in the die voltage, and the solve scans it exactly as
//! it does a driven node's.
//!
//! Each receiver's report in [`Waveform::receivers`] reads its die
//! voltage: the crossings of `vinl` and `vinh`, `None` for a threshold the
//! model does not state, the largest excursion beyond each rail and the
//! largest clamp current. The rails are the clamp references of the
//! corner, `[GND Clamp Reference]` or 0 V and `[POWER Clamp Reference]` or
//! `[Voltage Range]`. A crossing is interpolated between the two samples
//! that straddle it; a trace that merely touches a threshold has none. A
//! ringing run can cross a threshold any number of times, so at most
//! [`MAX_CROSSINGS`] are listed per threshold, the first in time, with the
//! total.
//!
//! ```
//! use ibis_si::link::{Line, Netlist, Node, Receiver, Source};
//! use ibis_si::model::{Corner, Corners, IvPoint, Model};
//!
//! // A receiver whose power clamp conducts above the 3.3 V rail through
//! // 20 ohms, with 2 pF at the die and no package: the die is the pin.
//! let model = Model {
//!     voltage_range: Some(Corners::uniform(3.3)),
//!     power_clamp_reference: Some(Corners::uniform(3.3)),
//!     c_comp: Some(Corners::uniform(2e-12)),
//!     power_clamp: Some(
//!         [-3.3, 0.0, 3.3]
//!             .iter()
//!             .map(|&v| IvPoint { voltage: v, current: Corners::uniform((-v).max(0.0) / 20.0) })
//!             .collect(),
//!     ),
//!     ..Model::default()
//! };
//! // 3.3 V through 25 ohms launches a 2.2 V wave along the line.
//! let net = Netlist {
//!     step_s: 1e-10,
//!     samples: 40,
//!     nodes: vec![
//!         Node { name: "tx".into(), source: Some(Source { volts: 3.3, r_ohm: 25.0, start: 0, stop: None }), ..Node::default() },
//!         Node { name: "rx".into(), ..Node::default() },
//!     ],
//!     lines: vec![Line { from: "tx".into(), to: "rx".into(), z_ohm: Some(50.0), delay_s: Some(1e-9), rlgc: None }],
//!     pair: None,
//! };
//! let receiver = Receiver { node: "rx", model: &model, corner: Corner::Typ, package: None, vinl: Some(0.8), vinh: Some(2.0) };
//! // The clamp draws no current at 0 V, so the run starts from rest.
//! let wave = net.simulate_with(None, &[receiver])?;
//! assert!(wave.volts["rx"][..10].iter().all(|&v| v == 0.0));
//! assert!(wave.volts["rx"][10] > 1.0);
//! // The die is the pin here, so it has no trace of its own.
//! assert!(wave.die_volts.is_empty());
//! let report = &wave.receivers["rx"];
//! let crossings = report.vinh.as_ref().unwrap();
//! assert_eq!(crossings.total, crossings.times_s.len());
//! assert!(crossings.times_s[0].time_s > 1e-9);
//! assert!(report.overshoot.above_high_rail > 0.0);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! The run starts in the DC operating point as with a driver, with every
//! pin at one voltage and each die behind its package at the voltage its
//! own tables give. Where the clamps draw no current and nothing else
//! gives a resistive path, that voltage is not unique; as an open end
//! rests at zero, a link without a driver starts from all zeros whenever
//! no die draws current at 0 V. Otherwise, and always with a driver, the
//! operating point is solved, and a link with none, or with several,
//! fails. A die behind a package resistance whose tables fall faster than
//! that resistance allows has several die voltages at some pin voltage;
//! such a link has no single operating point either.
//!
//! # Bit patterns
//!
//! [`Netlist::drive_pattern`] drives a node with a [`PatternDriver`]: the
//! same tables under the coefficients of both edges of one corner, switched
//! by a bit pattern at a unit interval. The run starts from the DC
//! operating point of the first bit's state, solved as above. Bit `k`
//! occupies `[k · ui_s, (k + 1) · ui_s)`. At each change of bit, the
//! boundary is the stimulus time and corresponds to that edge's own
//! [`Coefficients::start_s`]. [IBIS 7.2 §6.1] uses the first row of each
//! waveform table as the stimulus reference, allows a lead-in delay, and
//! calls for the first and last voltages to represent the DC values before
//! and after switching.
//!
//! The first edge plays exactly as it does with [`Netlist::drive`]. When
//! the previous trace has ended by the next bit boundary, its last value
//! is held up to that boundary and the new trace plays from its reference
//! time. The coefficients jump by the new first value minus the old last
//! value if those values differ. Before the first edge, the comparison is
//! with the ideal coefficients of the starting bit.
//!
//! If the previous trace is still playing at the boundary, it continues
//! through the new edge's lead-in. The lead-in ends at the last initial
//! midpoint before either coefficient departs from its ideal starting
//! value by more than `1e-9`. With fewer than two such initial midpoints,
//! or a wholly flat trace, the reference time is used. Switches occur in
//! bit order. If unequal lead-ins would reverse their order, the later
//! switch occurs at the earlier switch's time.
//!
//! At that switch, playback continues from the reached coefficient pair.
//! The solver finds the first matching level on the new trace after its
//! lead-in, using `(Ku − Kd)/2` as the level for rising and `(Kd − Ku)/2`
//! for falling. A level below the start of the new trace uses the end of
//! its lead-in. Any difference between the reached pair and the matched
//! pair is faded linearly to zero by [`Coefficients::end_s`]. If the new
//! trace never reaches the level with playback time remaining, the solver
//! interpolates from the reached pair to the new trace's last pair over
//! its post-delay duration. This keeps the coefficients continuous at an
//! overlapping switch and lets the new edge settle at its measured end.
//!
//! The overlap rule adapts A. Muranyi's [over-clocking algorithm], which
//! separates the buffer delay and resumes the opposite V-T curve at the
//! reached voltage (slides 6, 9 and 14). Here the matching and interpolation
//! are performed in coefficient space so each sample can solve its pad
//! voltage against the actual link and the nonlinear output tables.
//!
//! ```
//! # use ibis_si::buffer::derive;
//! # use ibis_si::check::Edge;
//! use ibis_si::link::{Driver, Line, Netlist, Node, PatternDriver};
//! # use ibis_si::model::{Corner, Corners, Fixture, IvPoint, Model, Waveform, WaveformPoint};
//! # let iv = |f: fn(f64) -> f64| {
//! #     [-3.3, 0.0, 6.6]
//! #         .iter()
//! #         .map(|&v| IvPoint { voltage: v, current: Corners::uniform(f(v)) })
//! #         .collect()
//! # };
//! # let edge = |points: [(f64, f64); 3]| Waveform {
//! #     fixture: Fixture { r_fixture: 50.0, ..Fixture::default() },
//! #     points: points
//! #         .map(|(time, voltage)| WaveformPoint { time, voltage: Corners::uniform(voltage) })
//! #         .to_vec(),
//! # };
//! # let model = Model {
//! #     voltage_range: Some(Corners::uniform(3.3)),
//! #     c_comp: Some(Corners::uniform(2e-12)),
//! #     pullup: Some(iv(|v| -v / 40.0)),
//! #     pulldown: Some(iv(|v| v / 25.0)),
//! #     rising: vec![edge([(0.0, 0.0), (2e-9, 1.2), (4e-9, 3.3 * 50.0 / 90.0)])],
//! #     falling: vec![edge([(0.0, 3.3 * 50.0 / 90.0), (2e-9, 1.2), (4e-9, 0.0)])],
//! #     ..Model::default()
//! # };
//! # let netlist = Netlist {
//! #     step_s: 5e-10, samples: 16,
//! #     nodes: vec![Node { name: "tx".into(), ..Node::default() }, Node { name: "rx".into(), ..Node::default() }],
//! #     lines: vec![Line { from: "tx".into(), to: "rx".into(), z_ohm: Some(50.0), delay_s: Some(5e-9), rlgc: None }],
//! #     pair: None,
//! # };
//! let rising = derive(&model, Corner::Typ, Edge::Rising)?;
//! let falling = derive(&model, Corner::Typ, Edge::Falling)?;
//! // One transition is the single edge, sample for sample.
//! let bits = [false, true];
//! let wave = netlist.drive_pattern(PatternDriver {
//!     node: "tx", model: &model, rising: &rising, falling: &falling, bits: &bits, ui_s: 2e-9,
//! })?;
//! let single = netlist.drive(Driver { node: "tx", model: &model, coefficients: &rising, start_s: 2e-9, package: None })?;
//! assert_eq!(wave.volts["tx"], single.volts["tx"]);
//! // Closely spaced edges can switch direction before a trace ends.
//! let bits = [false, true, false, true];
//! let wave = netlist.drive_pattern(PatternDriver {
//!     node: "tx", model: &model, rising: &rising, falling: &falling, bits: &bits, ui_s: 1e-9,
//! })?;
//! assert!(wave.volts["tx"][..2].iter().all(|&v| v == 0.0));
//! assert!(wave.volts["tx"].iter().all(|v| v.is_finite()));
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! The pattern has 1 to [`MAX_BITS`] bits and a finite, positive unit
//! interval; the coefficients share a corner and are the rising and the
//! falling edge. Output-table and numerical failures during a sample report
//! its index and midpoint time.
//!
//! [IBIS 7.2 §6.1]: https://ibis.org/ver7.2/ver7_2.pdf#page=105
//! [over-clocking algorithm]: https://ibis.org/summits/jun03b/muranyi2.pdf
//! [`Coefficients::start_s`]: crate::buffer::Coefficients::start_s
//! [`Coefficients::end_s`]: crate::buffer::Coefficients::end_s

mod channel;
mod fit;
mod lossy;
mod passivity;
mod solver;

pub use channel::{Channel, Pole, MAX_CHANNELS, MAX_CHANNEL_POLES, MAX_CHANNEL_PORTS};
use solver::Placed;
use std::{collections::BTreeMap, fmt};

use serde::{Deserialize, Serialize};

use crate::buffer::Coefficients;
use crate::check::Edge;
use crate::model::{Corner, Model, SubmodelType};
use crate::parse::DiffPin;

/// Maximum number of voltage values in one report, across all pins and
/// the dies behind packages.
pub const MAX_SAMPLES: usize = 1_000_000;

/// Maximum number of crossings listed per threshold in a receiver's
/// report. The report counts all of them.
pub const MAX_CROSSINGS: usize = 4096;

/// Maximum number of bits in a pattern driving a link.
pub const MAX_BITS: usize = 1_000_000;

/// A connected chain or tee with 2 to 64 distinct nodes, or with a
/// [`Driver`], 1 to 64; or one coupled [`Pair`] between four nodes.
#[derive(Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Netlist {
    pub step_s: f64,
    /// Intervals per node, starting at zero. See [`MAX_SAMPLES`].
    pub samples: usize,
    pub nodes: Vec<Node>,
    pub lines: Vec<Line>,
    /// A coupled differential pair. It is then the whole link: `nodes` are
    /// its four conductor ends and `lines` is empty.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pair: Option<Pair>,
}

/// A lossless symmetric coupled segment between two conductors' ends. See
/// the module documentation for the convention and the supported topology.
#[derive(Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Pair {
    /// The nodes of the positive and negative conductors at one end.
    pub from: [String; 2],
    /// The nodes of the same conductors, in the same order, at the other end.
    pub to: [String; 2],
    /// Positive even-mode impedance in ohms, of each conductor to ground
    /// when both carry the same signal.
    pub z_even_ohm: f64,
    /// Positive odd-mode impedance in ohms, of each conductor to ground
    /// when they carry opposite signals.
    pub z_odd_ohm: f64,
    /// One-way transit time of the even mode in seconds, at least one step.
    pub delay_even_s: f64,
    /// One-way transit time of the odd mode in seconds, at least one step.
    pub delay_odd_s: f64,
    /// Positive resistance in ohms between the two `to` conductors.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub r_cross_ohm: Option<f64>,
}

/// A connection point with optional parallel loads and a Thévenin driver.
#[derive(Debug, Default, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Node {
    /// Nonblank, at most 64 UTF-8 bytes.
    pub name: String,
    pub source: Option<Source>,
    /// Resistance in ohms, including zero for a short.
    pub r_ohm: Option<f64>,
    /// Positive shunt capacitance in farads.
    pub c_f: Option<f64>,
    /// Positive shunt inductance in henries.
    pub l_h: Option<f64>,
}

/// A step or rectangular pulse through a series resistance. The source
/// voltage is zero outside `[start, stop)`. Zero resistance clamps the node.
#[derive(Debug, Clone, Copy, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Source {
    pub volts: f64,
    pub r_ohm: f64,
    /// First active sample, default zero.
    #[serde(default)]
    pub start: usize,
    /// First inactive sample after the pulse. Omit for a step.
    pub stop: Option<usize>,
}

/// An IBIS buffer driving one node: the model's tables under the switching
/// coefficients of one edge, in the corner the coefficients name. Its die
/// capacitance sits at the die, behind the package if one is supplied.
#[derive(Clone, Copy, Debug)]
pub struct Driver<'a> {
    /// The driven node, by name.
    pub node: &'a str,
    pub model: &'a Model,
    /// What [`crate::buffer::derive`] solved from `model`, for one edge.
    pub coefficients: &'a Coefficients,
    /// The simulation time at which the coefficient trace begins, standing
    /// for the trace's own reference time. Before it the buffer holds the
    /// edge's start state. Finite and not negative.
    pub start_s: f64,
    /// The package between the pin and the die. `None`, or one with
    /// neither series resistance nor inductance, puts the die at the pin.
    pub package: Option<Package>,
}

/// The package between a pin and its die, in SI units: series `r_ohm` and
/// `l_h`, and `c_f` from the pin to ground. All are finite and not
/// negative; an element that is zero is absent.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Package {
    pub r_ohm: f64,
    pub l_h: f64,
    pub c_f: f64,
}

impl Package {
    /// Whether the die sits behind a series element and has a voltage of
    /// its own.
    fn series(&self) -> bool {
        self.r_ohm > 0.0 || self.l_h > 0.0
    }

    fn validate(self) -> Result<(), Error> {
        let valid = [self.r_ohm, self.l_h, self.c_f]
            .into_iter()
            .all(|x| x.is_finite() && x >= 0.0);
        if valid {
            Ok(())
        } else {
            Err(Error::Invalid(
                "package values must be finite and nonnegative",
            ))
        }
    }
}

/// An IBIS buffer in its non-driving state at one node: the model's clamp
/// tables and die capacitance in one corner, behind a package when it has
/// one, and the dynamic clamps of the submodels the model uses in this
/// state. A `Bus_hold` or `Fall_back` used in this state is refused. See
/// the module documentation for the report.
#[derive(Clone, Copy, Debug)]
pub struct Receiver<'a> {
    /// The loaded node, by name.
    pub node: &'a str,
    pub model: &'a Model,
    pub corner: Corner,
    /// The package between the pin and the die. `None`, or one with
    /// neither series resistance nor inductance, puts the die at the pin.
    pub package: Option<Package>,
    /// `Vinl` of the model. `None` reports no crossings.
    pub vinl: Option<f64>,
    /// `Vinh` of the model. `None` reports no crossings.
    pub vinh: Option<f64>,
}

/// An IBIS buffer driving one node with a bit pattern: the model's tables
/// under the switching coefficients of both edges of one corner that
/// [`crate::buffer::derive`] solved. The module documentation describes
/// playback for separated and overlapping edges.
#[derive(Clone, Copy, Debug)]
pub struct PatternDriver<'a> {
    /// The driven node, by name.
    pub node: &'a str,
    pub model: &'a Model,
    /// The rising edge, in the corner the tables are read in.
    pub rising: &'a Coefficients,
    /// The falling edge, in the same corner.
    pub falling: &'a Coefficients,
    /// The bits in order, 1 for the high state: 1 to [`MAX_BITS`] of them.
    pub bits: &'a [bool],
    /// The unit interval in seconds: finite and positive.
    pub ui_s: f64,
}

/// Complementary IBIS buffers on the `from` nodes of a netlist's [`Pair`].
/// See the module documentation for the pin order and the launch delay.
#[derive(Clone, Copy, Debug)]
pub struct DiffDriver<'a> {
    /// The transmitting component's pin pair, whose `tdelay` is read.
    pub diff_pin: DiffPin<'a>,
    /// The model of both pins.
    pub model: &'a Model,
    /// The rising edge, in the corner the tables are read in.
    pub rising: &'a Coefficients,
    /// The falling edge, in the same corner.
    pub falling: &'a Coefficients,
    /// The packages of the non-inverting and inverting pins.
    pub packages: [Option<Package>; 2],
    pub stimulus: DiffStimulus<'a>,
}

/// What the non-inverting pin of a [`DiffDriver`] sends; the inverting pin
/// sends its complement.
#[derive(Clone, Copy, Debug)]
pub enum DiffStimulus<'a> {
    /// One edge, the earlier leg's trace beginning at `start_s`, which is
    /// finite and not negative.
    Edge { edge: Edge, start_s: f64 },
    /// A bit pattern, as [`PatternDriver`]'s.
    Pattern { bits: &'a [bool], ui_s: f64 },
}

/// The two receiving buffers of a differential input.
#[derive(Clone, Copy, Debug)]
pub struct DiffReceiver<'a> {
    /// The receiving component's pin pair, whose `vdiff` is read.
    pub diff_pin: DiffPin<'a>,
    /// The non-inverting and inverting buffers, at the pair's `to` nodes in
    /// that order.
    pub pins: [Receiver<'a>; 2],
}

/// The result of [`Netlist::drive_pair`].
#[derive(Debug, Serialize)]
pub struct DiffWaveform {
    /// Both conductors at pin and die, and each receiver's own report.
    pub waveform: Waveform,
    pub report: DiffReport,
}

/// What the receiver saw between and in common on its two dies.
#[derive(Debug, Serialize)]
pub struct DiffReport {
    /// The extremes of `Vp − Vn`.
    pub differential: Excursion,
    /// The extremes of `(Vp + Vn)/2`.
    pub common_mode: Excursion,
    /// The crossings of `+|vdiff|` by `Vp − Vn`.
    pub positive: Crossings,
    /// The crossings of `−|vdiff|` by `Vp − Vn`.
    pub negative: Crossings,
}

/// The least and greatest voltage of a trace.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Excursion {
    pub min_v: f64,
    pub max_v: f64,
}

impl Excursion {
    fn of(trace: &[f64]) -> Self {
        let (min_v, max_v) = trace
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &v| {
                (lo.min(v), hi.max(v))
            });
        Self { min_v, max_v }
    }
}

impl Waveform {
    /// The voltage at the die of `node`: its own trace behind a series
    /// package element, else the pin's.
    pub fn die_trace(&self, node: &str) -> Option<&[f64]> {
        self.die_volts
            .get(node)
            .or_else(|| self.volts.get(node))
            .map(Vec::as_slice)
    }

    /// `Vp − Vn` between the dies of `positive` and `negative`.
    pub fn differential(&self, positive: &str, negative: &str) -> Option<Vec<f64>> {
        let traces = self.die_trace(positive)?.iter();
        Some(
            traces
                .zip(self.die_trace(negative)?)
                .map(|(p, n)| p - n)
                .collect(),
        )
    }

    /// `(Vp + Vn)/2` of the dies of `positive` and `negative`.
    pub fn common_mode(&self, positive: &str, negative: &str) -> Option<Vec<f64>> {
        let traces = self.die_trace(positive)?.iter();
        Some(
            traces
                .zip(self.die_trace(negative)?)
                .map(|(p, n)| 0.5 * p + 0.5 * n)
                .collect(),
        )
    }
}

/// Bidirectional line between two named nodes: an ideal line by its
/// characteristic impedance and delay, or a lossy one by its per-length
/// parameters. A line gives one or the other, not both.
#[derive(Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Line {
    pub from: String,
    pub to: String,
    /// Positive characteristic impedance in ohms of an ideal line.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z_ohm: Option<f64>,
    /// One-way transit time of an ideal line, at least one step.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub delay_s: Option<f64>,
    /// The per-length parameters and length of a lossy line.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rlgc: Option<Rlgc>,
}

/// A lossy line by its per-length parameters, in SI units, and its
/// length. Its transit delay is `length_m·√(l_h_per_m·c_f_per_m)`, at
/// least one step, and its characteristic impedance at high frequency is
/// `√(l_h_per_m/c_f_per_m)`.
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Rlgc {
    /// Length in metres: finite and positive.
    pub length_m: f64,
    /// Series resistance per metre in ohms at DC: finite and nonnegative.
    /// Zero when absent.
    #[serde(default)]
    pub r_ohm_per_m: f64,
    /// Series inductance per metre in henries: finite and positive.
    pub l_h_per_m: f64,
    /// Shunt conductance per metre in siemens: finite and nonnegative,
    /// and nonzero only with `r_ohm_per_m`. Zero when absent.
    #[serde(default)]
    pub g_s_per_m: f64,
    /// Shunt capacitance per metre in farads: finite and positive.
    pub c_f_per_m: f64,
    /// The skin effect. Absent for a resistance that stays at its DC value.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub skin: Option<Skin>,
    /// The dielectric's loss tangent at 31.6 MHz, the centre of the
    /// model's band from 1 kHz to 1 THz: positive and below 0.15. It
    /// drifts upwards with frequency; a requested 0.02 is 0.0209 at
    /// 1 GHz and 0.0214 at 10 GHz, and the drift grows with the tangent.
    /// Absent for a lossless dielectric.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub loss_tangent: Option<f64>,
    /// The largest fit error accepted, relative to each fitted function's
    /// peak magnitude over the band: finite and positive. The default is
    /// [`DEFAULT_FIT_TOLERANCE`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fit_tolerance: Option<f64>,
}

/// The skin effect. The series impedance per metre gains
/// `r_ohm_per_m·(1 + j)·√(f/f_hz)`, so the resistance grows with the
/// square root of frequency and the internal inductance as its inverse.
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Skin {
    /// The added resistance per metre in ohms at `f_hz`: finite and positive.
    pub r_ohm_per_m: f64,
    /// The reference frequency in hertz: finite and positive.
    pub f_hz: f64,
}

/// The largest fit error a lossy line accepts when it states none.
pub const DEFAULT_FIT_TOLERANCE: f64 = 1e-3;

/// The largest sum of residues a fit may have, relative to its
/// function's peak, before its line is refused as unreliable whatever
/// the tolerance. Residues that large cancel on the frequency axis but not
/// under a step, whose piecewise-linear shape each pole weighs by its own
/// time constant: the convolution then rings.
pub const RESIDUE_LIMIT: f64 = 1e2;

/// One uniformly sampled voltage trace per node in lexical name order,
/// at the pin, with the die voltage behind each package and the report of
/// each receiver.
#[derive(Debug, Serialize)]
pub struct Waveform {
    pub step_s: f64,
    pub volts: BTreeMap<String, Vec<f64>>,
    /// The die voltage of each node whose buffer sits behind a series
    /// element, by node name, at the same samples.
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub die_volts: BTreeMap<String, Vec<f64>>,
    /// What each receiver's die saw, by node name.
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub receivers: BTreeMap<String, ReceiverReport>,
    /// The fit of each lossy line, in netlist order.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub lines: Vec<LineFit>,
}

/// The fits of one lossy line, reported with the waveform.
#[derive(Clone, Debug, Serialize)]
pub struct LineFit {
    /// The line's ends, by node name.
    pub from: String,
    pub to: String,
    /// The lowest and highest frequencies in hertz used to measure fit
    /// error. The solver can also use fitting samples outside this band.
    pub f_lo_hz: f64,
    pub f_hi_hz: f64,
    /// The larger of the two functions' largest errors over that band,
    /// each relative to that function's largest magnitude there.
    pub error: f64,
    /// The number of poles in each fitted function, zero for a lossless RLGC line.
    pub poles: usize,
}

/// What a receiver's die voltage did over the run.
#[derive(Clone, Debug, Serialize)]
pub struct ReceiverReport {
    pub overshoot: Overshoot,
    /// The maximum absolute value of the sum of the ground and power clamp currents.
    pub clamp_peak_a: f64,
    /// The crossings of `Vinl`; `None` when the model states none.
    pub vinl: Option<Crossings>,
    /// The crossings of `Vinh`; `None` when the model states none.
    pub vinh: Option<Crossings>,
}

/// How far the die voltage went beyond each rail, in volts, zero when it
/// did not.
#[derive(Clone, Debug, Serialize)]
pub struct Overshoot {
    pub above_high_rail: f64,
    pub below_low_rail: f64,
}

/// The times at which the die voltage crossed one threshold.
#[derive(Clone, Debug, Serialize)]
pub struct Crossings {
    pub threshold_v: f64,
    /// How many crossings the run had.
    pub total: usize,
    /// How many are listed, [`MAX_CROSSINGS`].
    pub limit: usize,
    /// The first [`MAX_CROSSINGS`] in time.
    pub times_s: Vec<Crossing>,
}

#[derive(Clone, Debug, Serialize)]
pub struct Crossing {
    /// Between the samples `k − 1` and `k`, at `(k − ½ + f) · step_s`.
    pub time_s: f64,
    /// Whether the die voltage rose through the threshold.
    pub rising: bool,
}

impl Overshoot {
    fn of(trace: &[f64], low: f64, high: f64) -> Self {
        let peak = trace
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &v| {
                (lo.min(v), hi.max(v))
            });
        Self {
            above_high_rail: (peak.1 - high).max(0.0),
            below_low_rail: (low - peak.0).max(0.0),
        }
    }
}

impl Crossing {
    /// A strict crossing's fraction of a sample interval and whether it rises.
    pub(crate) fn fraction_between(
        before: f64,
        after: f64,
        threshold_v: f64,
    ) -> Option<(f64, bool)> {
        let rising = before < threshold_v && threshold_v < after;
        let falling = after < threshold_v && threshold_v < before;
        if !(rising || falling) {
            return None;
        }
        let fraction = crate::buffer::interval_fraction(threshold_v, before, after);
        Some((fraction, rising))
    }
}

impl Crossings {
    fn of(trace: &[f64], step_s: f64, threshold_v: f64) -> Self {
        let mut times_s = Vec::new();
        let mut total = 0;
        for (k, pair) in trace.windows(2).enumerate() {
            let Some((fraction, rising)) =
                Crossing::fraction_between(pair[0], pair[1], threshold_v)
            else {
                continue;
            };
            if total < MAX_CROSSINGS {
                times_s.push(Crossing {
                    time_s: (k as f64 + 0.5) * step_s + fraction * step_s,
                    rising,
                });
            }
            total += 1;
        }
        Self {
            threshold_v,
            total,
            limit: MAX_CROSSINGS,
            times_s,
        }
    }
}

#[derive(Debug)]
pub enum Error {
    Json(serde_json::Error),
    Invalid(&'static str),
    SampleLimit,
    /// More than [`MAX_BITS`] bits in a pattern.
    BitLimit,
    /// A buffer's tables in its corner: [`crate::buffer::Error`].
    Buffer(crate::buffer::Error),
    /// The initial state gives the link no single DC operating point: a
    /// driver's die has no voltage inside its output tables, or more than
    /// one, or the dies balance at none or several pin voltages.
    NoOperatingPoint,
    /// A buffer's die has no voltage that balances its node at the sample.
    /// The sample is the interval starting at `sample · step_s`, and
    /// `time_s` is the midpoint at which the tables were read.
    NoSolution {
        sample: usize,
        time_s: f64,
    },
    /// A buffer's die has several voltages at the sample, with the same
    /// meaning for `sample` and `time_s`.
    AmbiguousSolution {
        sample: usize,
        time_s: f64,
    },
    /// A numerical failure during a sample, with the same meaning for
    /// `sample` and `time_s` as [`Self::NoSolution`].
    NumericalFailure {
        sample: usize,
        time_s: f64,
        reason: &'static str,
    },
    /// The fit of a lossy line misses its tolerance: the line's index in
    /// the netlist, which of its two functions, the error and the tolerance.
    Fit {
        line: usize,
        function: &'static str,
        error: f64,
        tolerance: f64,
    },
    /// A lossy line's fit needs residues too large to convolve
    /// reliably: the line's index in the netlist, which of its two
    /// functions, and the residues' size relative to the function.
    UnreliableFit {
        line: usize,
        function: &'static str,
        residues: f64,
    },
    /// The discrete two-port could not be certified passive for the run.
    /// `gain` bounds the outgoing/incident wave norm of a scattering mode.
    Passivity {
        line: usize,
        gain: f64,
    },
    /// A channel's model or ports are invalid: its index among the
    /// channels and what is wrong.
    Channel {
        channel: usize,
        reason: &'static str,
    },
    /// The Hermitian part of a channel's `Y(jω)` is indefinite, here at
    /// `f_hz`, which may be infinite.
    ChannelNotPassive {
        channel: usize,
        f_hz: f64,
    },
    /// A channel could not be proven passive near `f_hz`.
    ChannelUncertified {
        channel: usize,
        f_hz: f64,
    },
    /// A buffer's model has a submodel (IBIS 7.2 §6.2) that applies to the
    /// state the buffer is in here and is not simulated: the submodel's
    /// name and `Submodel_type`, and whether the buffer drives.
    Submodel {
        name: String,
        kind: SubmodelType,
        driving: bool,
    },
    /// A buffer's model has an `[Add Submodel]` row that applies to the
    /// state the buffer is in here and names no usable `[Submodel]`.
    UnresolvedSubmodel {
        name: String,
        driving: bool,
    },
    /// An intermediate value is not finite while setting up the link.
    NonFinite,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Json(err) => err.fmt(f),
            Self::Invalid(reason) => f.write_str(reason),
            Self::SampleLimit => write!(f, "waveform exceeds {MAX_SAMPLES} voltage samples"),
            Self::BitLimit => write!(f, "a pattern has more than {MAX_BITS} bits"),
            Self::Buffer(err) => write!(f, "a buffer: {err}"),
            Self::NoOperatingPoint => {
                f.write_str("the link has no single DC operating point in the initial state")
            }
            Self::NoSolution { sample, time_s } => write!(
                f,
                "a buffer's die has no voltage that balances its node at sample {sample}, time {time_s} s"
            ),
            Self::AmbiguousSolution { sample, time_s } => write!(
                f,
                "a buffer's die has several voltages at sample {sample}, time {time_s} s"
            ),
            Self::NumericalFailure { sample, time_s, reason } => {
                write!(f, "{reason} at sample {sample}, time {time_s} s")
            }
            Self::Fit {
                line,
                function,
                error,
                tolerance,
            } => write!(
                f,
                "the fit of line {line}'s {function} misses its tolerance: error {error:.3e} against {tolerance:.3e} over the run's frequency band"
            ),
            Self::UnreliableFit {
                line,
                function,
                residues,
            } => write!(
                f,
                "the fit of line {line}'s {function} needs residues {residues:.1e} times its own size, too large to convolve reliably: shorten the line, or raise step_s"
            ),
            Self::Passivity { line, gain } => write!(
                f,
                "cannot certify passivity of line {line} over the run: discrete wave gain bound {gain} exceeds one"
            ),
            Self::Channel { channel, reason } => write!(f, "channel {channel}: {reason}"),
            Self::ChannelNotPassive { channel, f_hz } => write!(
                f,
                "channel {channel} is not passive: the Hermitian part of Y is indefinite at {f_hz:.6e} Hz"
            ),
            Self::ChannelUncertified { channel, f_hz } => write!(
                f,
                "cannot certify passivity of channel {channel} near {f_hz:.6e} Hz"
            ),
            Self::Submodel { name, kind, driving } => write!(
                f,
                "the submodel {name} ({kind:?}) applies to this {} buffer and is not simulated",
                if *driving { "driving" } else { "non-driving" }
            ),
            Self::UnresolvedSubmodel { name, driving } => write!(
                f,
                "the submodel {name} applies to this {} buffer and has no usable [Submodel]",
                if *driving { "driving" } else { "non-driving" }
            ),
            Self::NonFinite => f.write_str("an intermediate value is not finite"),
        }
    }
}

impl std::error::Error for Error {}

/// Run a JSON netlist (up to 64 KiB) and encode the complete [`Waveform`].
pub fn simulate_json(input: &str) -> Result<Vec<u8>, Error> {
    if input.len() > 64 * 1024 {
        return Err(Error::Invalid("netlist exceeds 64 KiB"));
    }
    let input: Input = serde_json::from_str(input).map_err(Error::Json)?;
    let net = Netlist {
        step_s: input.step_s,
        samples: input.samples,
        nodes: input.nodes,
        lines: input.lines,
        pair: input.pair,
    };
    let wave = net.with_channels(&input.channels).simulate()?;
    serde_json::to_vec(&wave).map_err(Error::Json)
}

/// The JSON form of a [`Netlist`] with its channels.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Input {
    step_s: f64,
    samples: usize,
    nodes: Vec<Node>,
    #[serde(default)]
    lines: Vec<Line>,
    #[serde(default)]
    channels: Vec<Channel>,
    #[serde(default)]
    pair: Option<Pair>,
}

/// A [`Netlist`] with [`Channel`]s between its nodes, from
/// [`Netlist::with_channels`]. Each method is the one of [`Netlist`] with
/// the same name.
#[derive(Clone, Copy, Debug)]
pub struct WithChannels<'a> {
    net: &'a Netlist,
    channels: &'a [Channel],
}

impl WithChannels<'_> {
    /// See [`Netlist::simulate`].
    pub fn simulate(&self) -> Result<Waveform, Error> {
        self.simulate_with(None, &[])
    }

    /// See [`Netlist::drive`].
    pub fn drive(&self, driver: Driver<'_>) -> Result<Waveform, Error> {
        self.simulate_with(Some(&driver), &[])
    }

    /// See [`Netlist::simulate_with`].
    pub fn simulate_with(
        &self,
        driver: Option<&Driver<'_>>,
        receivers: &[Receiver<'_>],
    ) -> Result<Waveform, Error> {
        self.net.run(
            self.channels,
            driver.map(Placed::edge).transpose()?.into_iter().collect(),
            receivers,
        )
    }

    /// See [`Netlist::drive_pattern`].
    pub fn drive_pattern(&self, driver: PatternDriver<'_>) -> Result<Waveform, Error> {
        self.drive_pattern_with(driver, None, &[])
    }

    /// See [`Netlist::drive_pattern_with`].
    pub fn drive_pattern_with(
        &self,
        driver: PatternDriver<'_>,
        package: Option<Package>,
        receivers: &[Receiver<'_>],
    ) -> Result<Waveform, Error> {
        self.net.run(
            self.channels,
            vec![Placed::pattern(&driver, package)?],
            receivers,
        )
    }
}

impl Netlist {
    /// The link with `channels` between its nodes. Lines and channels
    /// together must form a tree: see the module documentation.
    pub fn with_channels<'a>(&'a self, channels: &'a [Channel]) -> WithChannels<'a> {
        WithChannels {
            net: self,
            channels,
        }
    }

    /// Validate the link and simulate all requested intervals. Returns
    /// [`Error::SampleLimit`] before allocating histories for an oversized run.
    pub fn simulate(&self) -> Result<Waveform, Error> {
        self.simulate_with(None, &[])
    }

    /// Simulate all requested intervals with the buffer of `driver` at its
    /// node, from the DC operating point of the edge's start state. See the
    /// module documentation for the start time and the failing samples.
    pub fn drive(&self, driver: Driver<'_>) -> Result<Waveform, Error> {
        self.simulate_with(Some(&driver), &[])
    }

    /// Simulate all requested intervals with `driver` at its node and each
    /// of `receivers` at its own, from the DC operating point. Each
    /// buffer's package, if any, goes between its pin and its die, and the
    /// report reads each receiver's die voltage. See the module
    /// documentation for the receiver, the package and the start state.
    pub fn simulate_with(
        &self,
        driver: Option<&Driver<'_>>,
        receivers: &[Receiver<'_>],
    ) -> Result<Waveform, Error> {
        self.with_channels(&[]).simulate_with(driver, receivers)
    }

    /// Drive the link from its first bit's DC state, switching at each
    /// transition according to the rule in the module documentation.
    pub fn drive_pattern(&self, driver: PatternDriver<'_>) -> Result<Waveform, Error> {
        self.drive_pattern_with(driver, None, &[])
    }

    /// Drive a bit pattern through the driver's package and load the link
    /// with the given receivers. Each receiver reports its die voltage in
    /// the same way as [`Self::simulate_with`].
    pub fn drive_pattern_with(
        &self,
        driver: PatternDriver<'_>,
        package: Option<Package>,
        receivers: &[Receiver<'_>],
    ) -> Result<Waveform, Error> {
        self.with_channels(&[])
            .drive_pattern_with(driver, package, receivers)
    }

    /// Drive the netlist's [`Pair`] with complementary buffers at its
    /// `from` nodes and receive it at its `to` nodes. See the module
    /// documentation for the pin order, the delay and the report.
    pub fn drive_pair(
        &self,
        driver: DiffDriver<'_>,
        receiver: DiffReceiver<'_>,
    ) -> Result<DiffWaveform, Error> {
        let pair = self
            .pair
            .as_ref()
            .ok_or(Error::Invalid("a differential driver needs a coupled pair"))?;
        let [p, n] = &pair.to;
        if receiver.pins[0].node != p || receiver.pins[1].node != n {
            return Err(Error::Invalid(
                "a differential receiver sits at the pair's `to` nodes, non-inverting first",
            ));
        }
        let threshold = receiver.diff_pin.vdiff.abs();
        if !threshold.is_finite() {
            return Err(Error::Invalid("vdiff must be finite"));
        }
        let DiffDriver {
            diff_pin,
            model,
            rising,
            falling,
            packages,
            stimulus,
        } = driver;
        if rising.corner != falling.corner
            || rising.edge != Edge::Rising
            || falling.edge != Edge::Falling
        {
            return Err(Error::Invalid(
                "a differential driver takes the rising and falling coefficients of one corner",
            ));
        }
        let delay = diff_pin.tdelay(rising.corner);
        if !delay.is_finite() {
            return Err(Error::Invalid("tdelay must be finite"));
        }
        // The earlier leg launches at the stimulus's own time.
        let late = [delay.max(0.0), (-delay).max(0.0)];
        let [non_inverting, inverting] = &pair.from;
        let mut complement: Vec<bool> = Vec::new();
        let drivers = match stimulus {
            DiffStimulus::Edge { edge, start_s } => {
                if !(start_s.is_finite() && start_s >= 0.0) {
                    return Err(Error::Invalid(
                        "driver start_s must be finite and nonnegative",
                    ));
                }
                let edges = match edge {
                    Edge::Rising => [rising, falling],
                    Edge::Falling => [falling, rising],
                };
                [non_inverting, inverting]
                    .into_iter()
                    .enumerate()
                    .map(|(i, node)| {
                        Placed::edge(&Driver {
                            node,
                            model,
                            coefficients: edges[i],
                            start_s: start_s + late[i],
                            package: packages[i],
                        })
                    })
                    .collect::<Result<Vec<_>, _>>()?
            }
            DiffStimulus::Pattern { bits, ui_s } => {
                if bits.len() > MAX_BITS {
                    return Err(Error::BitLimit);
                }
                complement.extend(bits.iter().map(|&bit| !bit));
                [(non_inverting, bits), (inverting, &complement[..])]
                    .into_iter()
                    .enumerate()
                    .map(|(i, (node, bits))| {
                        let leg = PatternDriver {
                            node,
                            model,
                            rising,
                            falling,
                            bits,
                            ui_s,
                        };
                        Ok(Placed::pattern(&leg, packages[i])?.delayed(late[i]))
                    })
                    .collect::<Result<Vec<_>, Error>>()?
            }
        };
        let waveform = self.run(&[], drivers, &receiver.pins)?;
        let (Some(differential), Some(common_mode)) =
            (waveform.differential(p, n), waveform.common_mode(p, n))
        else {
            return Err(Error::Invalid("a receiver lost its trace"));
        };
        // Finite voltages can have an unrepresentable difference.
        if differential.iter().any(|v| !v.is_finite()) {
            return Err(Error::NonFinite);
        }
        let report = DiffReport {
            differential: Excursion::of(&differential),
            common_mode: Excursion::of(&common_mode),
            positive: Crossings::of(&differential, self.step_s, threshold),
            negative: Crossings::of(&differential, self.step_s, -threshold),
        };
        Ok(DiffWaveform { waveform, report })
    }

    fn run(
        &self,
        channels: &[Channel],
        drivers: Vec<Placed<'_, '_>>,
        receivers: &[Receiver<'_>],
    ) -> Result<Waveform, Error> {
        let mut link = solver::Link::new(self, channels, drivers, receivers)?;
        let traces = link.trace(self.samples)?;
        let receivers = link.reports(self, &traces)?;
        let lines = link.fits(self);
        let names: Vec<&str> = self.nodes.iter().map(|n| n.name.as_str()).collect();
        Ok(Waveform {
            step_s: self.step_s,
            volts: names
                .iter()
                .copied()
                .zip(traces.pins)
                .map(|(n, t)| (n.to_owned(), t))
                .collect(),
            die_volts: traces
                .dies
                .into_iter()
                .enumerate()
                .filter_map(|(index, trace)| Some((names[index].to_owned(), trace?)))
                .collect(),
            receivers,
            lines,
        })
    }
}
