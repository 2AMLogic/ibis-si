# ibis-si

A from-scratch, MIT-licensed Rust library and CLI for IBIS buffer models and high-speed channel signal integrity: parse and check `.ibs` files, simulate a driver and receiver through a channel, and report eye openings as bounded JSON.

The [checker](ibis-si/src/check/mod.rs) validates in-memory IBIS buffer
tables. It checks I-V coverage, voltage ordering and monotonicity, and
compares V-T waveform endpoints with the DC levels for each fixture.
`ibis-si inspect` runs it on every `[Model]` of a file.

The Rust library now simulates ideal and lossy transmission lines with
Thévenin drivers and lumped R, L and C loads, and
`ibis-si simulate` runs a link from a JSON request. A lossy line is given by
its per-length R, L, G and C and its length, with an optional skin effect
and dielectric loss tangent, both causal. The [link module](ibis-si/src/link/mod.rs)
includes runnable JSON examples. One lossless symmetric coupled pair, with
its even- and odd-mode impedances and delays and an optional resistor across
the far conductors, simulates with sources and lumped loads. From Rust, a
parsed `[Diff Pin]` pair can drive it with complementary IBIS buffers, the
non-inverting launch skewed by `tdelay`, into a pair of receivers reported as
`Vp − Vn` and common mode with the crossings of `±vdiff`. A report holds up
to 1,000,000 voltage
values across all pins and the dies behind packages. Larger requests
return an error. From Rust, a buffer's derived coefficients can drive one
node with a single edge or a pattern of up to 1,000,000 bits at a unit
interval. The run starts from its DC operating point and solves the
driven node against the incoming waves at each step.
Separated transitions play their measured traces from the bit boundary.
On overlap, the previous trace keeps running through the new edge's delay,
then the new trace continues from the reached coefficients.

For either stimulus, an input model or an I/O buffer in its non-driving
state can load another node with its clamp tables and die capacitance.
Drivers and receivers can both use a package with series resistance and
inductance between pin and die, and capacitance at the pin.
[`IbisFile::package`](ibis-si/src/parse/mod.rs) reads those values for the
selected corner, in the order IBIS 7.2 §7.2 ranks the package
descriptions: from the diagonals of the matrices of the component's
`[Package Model]` (§7) for a pin the model lists, else from `[Package]` and
`[Pin]`. The result says which gave the values, and that the coupling
between pins, which a package model states off the diagonal, is left out.
A `[Package Model]` the file does not define, or that describes its stubs in
sections, is an error with its line; so is a component with `[Pin Mapping]`
or `[Interconnect Model Group]`.

A `[Submodel]` (IBIS 7.2 §6.2) that a model's `[Add Submodel]` row uses in
the non-driving state, with mode `Non-Driving` or `All`, is simulated on a
receiver when it is a `Dynamic_clamp`: its clamp tables add to the model's
own, and a `[GND Pulse Table]` or `[POWER Pulse Table]` shifts its clamp
along the voltage axis from the moment the die voltage crosses its
`V_trigger_f` or `V_trigger_r`, as §6.2 has the offsets added to and
subtracted from the clamp voltages. One used in the driving state only
leaves a receiver unchanged. No link silently ignores the rest: a `Bus_hold`
or `Fall_back` that applies to a receiver, and any submodel that applies to
a driver, is refused with an error naming the submodel. An applicable
addition with a missing definition, a missing type, or a `Dynamic_clamp`
missing all its clamp and pulse tables also gives a named error. The switching
coefficients of a driver are derived from its V-T data alone, which §6.1
takes with every submodel removed.

A link can also join its nodes with fitted channels: passive N-port
admittances `Y(s) = D + s·E + Σ R/(s − p)` of up to 8 ports and 64 poles,
in the terms of `sparam`'s `RationalAdmittance`, from Rust or the
`channels` array of the JSON netlist. Passivity is certified over the whole
frequency axis before the run, and a model that cannot be certified is
refused. `ibis-si` reads no Touchstone data and fits nothing.
Each receiver reports the die's overshoot beyond each rail, the largest
clamp current and the times it crosses `Vinl` and `Vinh`. The report
counts every crossing and lists the first 4,096 per threshold.

The [pattern module](ibis-si/src/pattern.rs) generates pseudo-random bit
patterns from maximal-length feedback registers of stated polynomials,
PRBS7, PRBS15, PRBS23 and PRBS31, with a period of `2^n − 1` bits for the
same seed every time.

The [buffer module](ibis-si/src/buffer/mod.rs) is the behavioural buffer: it
solves the pull-up and pull-down switching coefficients of an edge from its
V-T waveforms in one corner, with the current into `C_comp`, and replays the
edge into a resistor and capacitor. Two waveforms give both coefficients; one
waveform assumes they sum to one, and the result says which was used. With
capacitance, replay into a source fixture can match its waveform to rounding
on the derivation grid. Other replay grids and undetermined intervals affect
that agreement. Derivation accepts up to 1,000,000 input rows across the
waveforms it uses, and replay produces up to 1,000,000 samples.

An edge with no waveform can instead take its rate from the model's
`[Ramp]`, when the caller allows it. The pad is taken to swing linearly
between the DC levels the I-V tables give into `R_load`, 50 Ω when absent,
at the stated 20%-to-80% rate, under the same complementary or
single-table assumption, and the result says the ramp was used. Waveforms
are preferred whenever present, and a present but unusable one is an error,
not a fallback. The method has limits the module documentation states. The
load's voltage follows `Model_type`, because `[Ramp]` cannot state a
vendor's suggested termination voltage. The given rate already includes
the die capacitance, which is counted once. A rate the die capacitance
cannot plausibly produce is refused rather than driven.

## Measure an eye opening

Use `eye::WaveformRequest` to measure the opening exercised by a particular
bit pattern, including driver and receiver clamp behaviour. Supply the bits,
UI, absolute slicer threshold and a uniformly sampled receiver voltage. For a
link waveform, read the receiver's die trace when present, otherwise its pin
trace, and set `first_sample_s` to half the simulation step. Bit `k` launches
at `k * ui_s`. Offset zero samples it half a UI after its launch plus the
chosen receiver alignment delay.

The [waveform eye](ibis-si/src/eye/measured.rs) discards the requested startup
bits and any bit whose full phase window extends beyond the record. At every
phase it reports the lowest one, highest zero and their signed difference.
It also reports the spread of threshold crossing times relative to the
aligned boundaries. It accepts up to 1,000,000 bits and 1,000,000 samples.

Use [`eye::Request`](ibis-si/src/eye/mod.rs) to estimate the worst case over
all bit patterns when shifted copies of one pulse response superpose
linearly. It also reports the main cursor and the two worst-case bit
patterns, with up to 10,000 cursors per phase. Both analyses measure width
over the widest consecutive run of open phases at the slicer threshold,
and reject grids over 4,096 phases. Statistical BER and jitter models are
tracked in [issue 46](https://github.com/2AMLogic/ibis-si/issues/46).

The [equalize module](ibis-si/src/equalize/mod.rs) applies transmit and
receive equalization to a pulse response and searches settings for the
best eye. A transmit filter has one tap per unit interval, up to 64 taps and
a peak-swing limit. A receive filter is a DC gain with real zeros and poles
in hertz, at most 16 poles, and its response to the piecewise-linear pulse is
exact at the samples. Decision feedback removes post-cursors at the sampling
phase with a limit on each tap; the loop's timing is left out. The equalized
record holds at most 1,000,000 samples, a search tries at most 4,096 cases,
and every limit is an error. With identity settings the eye is the present
result bit for bit.

In the regression below, a push-pull IBIS output drives 64 PRBS7 bits
(seed 1, 1.6 ns/UI) through a 90 Ω line into a packaged receiver. Its
peak clamp current is 9.899 mA. Both analyses use the receiver die voltage,
the midpoint of the DC levels as the slicer threshold, and the isolated
pulse's peak as the phase reference. The pattern eye skips eight startup
bits. Run `cargo test --test buffer clamped_receiver_pattern_eye` to
reproduce the comparison.

| Receiver eye | Best height (V) | Width (ns) |
| --- | ---: | ---: |
| Measured pattern | 1.643187 | 1.000 |
| Isolated-pulse estimate | 2.744553 | 1.480 |
| Measured minus estimate | −1.101366 | −0.480 |

## Check an eye against a mask

[`eye::mask`](ibis-si/src/eye/mask.rs) checks a waveform, pulse or equalized
eye against a convex keep-out polygon and optional voltage rails, and reports
pass or fail, the least signed clearance with its phase and voltage, and at
most 16 violating phases with the full count. `usb_high_speed` gives the four
required USB 2.0 high-speed templates, in differential volts at the test
plane, with the transmit rails of the DC Resistance ECN. `usb_full_speed`
gives the USB 2.0 full-speed transmit template of USB-IF Compliance Update
93, for one conductor in volts against ground at the probe point of the
USB-IF setup. A pass describes the supplied signal against the template's
geometry; it is not certification, a receiver test, or any of the other
criteria the USB-IF procedure judges.

## Inspect an IBIS file

Run `ibis-si inspect <file>` or try the synthetic example from the workspace root.

```sh
cargo run --quiet -- inspect ibis-si/tests/fixtures/board.ibs
```

The [reader](ibis-si/src/parse/mod.rs) parses components, package defaults,
pin overrides, package models, model selectors, model attributes and the
`[Pullup]`, `[Pulldown]`, `[GND Clamp]`, `[POWER Clamp]`, `[Ramp]`,
`[Rising Waveform]` and `[Falling Waveform]` tables using
[IBIS 7.2](https://ibis.org/ver7.2/ver7_2.pdf) §§3–7. It expects ASCII
lines ending in LF or CRLF, starting with `[IBIS Ver]` after any comments
and ending with `[End]`. The declared version shall be one the
specification names, 1.0 to 8.0. Names shall fit the length limits of
§§4–6.1, sub-parameter names are case-sensitive, and `Vinh`, `Vinl`,
`Vmeas`, `Cref`, `Rref` and `Vref` are written with `=`. Numbers use base
units. In a typ/min/max row of a reference or range, typ must be numeric;
in a table, `NA` in any current or voltage column becomes JSON `null`. An
I-V table has 2 to 100 rows and a waveform table 2 to 1000, with at most
100 waveforms of an edge in a model. A waveform gives `R_fixture` and
`V_fixture` before its first row, and `[Ramp]` gives `dV/dt_r` and
`dV/dt_f` as `voltage/time`. Each table keyword line and row keeps its line
number, and an I-V voltage keeps its keyword's own reference. A `[Submodel]`
(§6.2) is read with its `Submodel_type`, `[Submodel Spec]`, clamp tables and
the `[GND Pulse Table]` and `[POWER Pulse Table]` that shift them, and the
`[Add Submodel]` rows of a `[Model]` name one with a mode, `Driving`,
`Non-Driving` or `All`, that shall not conflict with the `Model_type`. The
tables a bus hold or a fall back submodel holds are retained as text with a
warning, as other unsupported sections are.

`inspect` reports under `violations` each item that §§4–6.1 require and the
file lacks: `[File Name]`, `[File Rev]`, a component's `[Manufacturer]`,
`[Package]` (`R_pkg`, `L_pkg`, `C_pkg`) and `[Pin]`, a model's `Model_type`,
`C_comp` (or any one `C_comp_*`) and, unless it is an input, terminator or
series model, `[Ramp]`; and of §6.2, a submodel's `Submodel_type` and, for a
`Dynamic_clamp`, one of its clamp or pulse tables; for a `Bus_hold` or
`Fall_back`, `[Ramp]`, both triggers and an output table, with no second
table in a `Fall_back` and no `Off_delay` beside two in a `Bus_hold`. It also lists each `[Pin]`
or `[Model Selector]` entry whose model does not exist, and each
`[Add Submodel]` row whose submodel does not. `POWER`, `GND`, `NC` and
`CIRCUITCALL` pins need none. A missing item reports the line of its
`[Component]`, `[Model]` or `[Submodel]`, or line 1 for the file. A
`[Component]` or `[Model]` itself is not required.

`inspect` then runs the [checker](ibis-si/src/check/mod.rs) on every
`[Model]` and reports each finding and skipped check under `check` with the
line it is about: the row or point a finding names, or else the keyword
line of its table. A finding on the high, low or off state reports the
keyword line of the `[Pullup]`, the `[Pulldown]` or the first clamp table.
A violation or a finding fails the file. A skipped check, such as a column that is
entirely `NA`, does not.

A component that names a `[Package Model]` lists it under `package_model`
with the line of the keyword and the model's name. A warning on that line
says when no `[Define Package Model]` of the file has the name: the model
may then sit in an external `.pkg` file, which is not read, and no package
can be resolved for the component. Under `package_models`, `inspect` lists
each `[Define Package Model]` (§7) with its manufacturer, OEM and
description, its pins in `[Pin Numbers]` order, and the matrices of its
`[Model Data]`: the format each keyword named and its rows in ohms, henries
and farads, each completed by symmetry, and `coupled`, which says whether
an entry off the diagonal is nonzero: the link takes the diagonals alone and
leaves that coupling between pins out. A `Full_matrix` row gives the
diagonal and the half above it; a `Banded_matrix` row the diagonal and up to
`[Bandwidth]` entries to its right, which either end at the last pin or
circle back to the first pins; a `Sparse_matrix` row names the pin of each
entry. Each `[Row]` names the next pin of `[Pin Numbers]`. A definition that
lacks a required keyword, or a matrix whose rows do not fit its format or
its pins, is an error on its line. A model that describes its stubs in
sections under `[Number Of Sections]` is listed under `sections`, with a
warning, and has no matrices; no package can be resolved from it. Other
keywords the reader does not read, `[Merged Pins]` included, are kept as
text with a warning, as anywhere else in the file.

Each component lists its `[Diff Pin]` pairs (§5) under `diff_pins`: the
non-inverting `pin`, the `inv_pin`, the threshold magnitude `vdiff` in volts
and the signed `tdelay_typ`, `tdelay_min` and `tdelay_max` in seconds, the
launch time of `pin` relative to `inv_pin`. `NA`, or a column the row leaves
out, gives 0.2 V for `vdiff`, 0 s for the typ and min delays and the typ delay
for max. A row names two different pins that the component's preceding
`[Pin]` declares. As rules of this project rather than of the specification,
neither pin has a reserved model and no pin appears in two rows. A row or
header that breaks a rule is an error on its line.

The command prints one JSON object. Each list, including nested rows,
points, diagnostics, violations, findings and skips, has a `total`, a `limit` of 16 and
the first 16 or fewer `items` in file order. The Rust API keeps every
entry. Diagnostics include the severity, one-based line, keyword and
message.

| Exit | Meaning |
| --- | --- |
| 0 | `ok` is true: there is no reader error, violation or checker finding. The file may have warnings and skipped checks. |
| 1 | `ok` is false. The report includes partial results, even if an error falls beyond the preview. |
| 2 | Command or I/O error, reported on stderr. |

## Simulate a link

`ibis-si simulate <request.json>` runs a link from a JSON request: an IBIS buffer drives one node with one edge or a bit pattern, other buffers load nodes in their non-driving state, and the command prints what the [link](ibis-si/src/link/mod.rs) and [buffer](ibis-si/src/buffer/mod.rs) modules saw. No Rust is needed to get a waveform. The committed example drives a 50 ohm line from one port of [a synthetic device](ibis-si/examples/link.ibs) into the same port as a receiver. Run it from the workspace root:

```sh
cargo run --quiet -- simulate ibis-si/examples/simulate.json
```

```json
{
  "files": ["link.ibs"],
  "driver": {
    "component": "Port", "pin": "A", "corner": "typ", "node": "tx",
    "pattern": {"ui_s": 2e-9, "prbs": {"polynomial": "prbs7", "seed": 1, "length": 16}}
  },
  "receivers": [
    {"component": "Port", "pin": "A", "corner": "typ", "node": "rx"}
  ],
  "netlist": {
    "step_s": 10e-12, "samples": 3400,
    "nodes": [{"name": "tx"}, {"name": "rx"}],
    "lines": [{"from": "tx", "to": "rx", "z_ohm": 50, "delay_s": 1e-9}]
  },
  "waveform_file": "waveform.json"
}
```

The [request module](ibis-si/src/request.rs) documents every field. In short:

- `files` names the `.ibs` files, relative to the directory of the request unless absolute.
- The `driver` and each of the `receivers` name their model by a `component` and the `pin` whose model it uses, which also gives the package of that pin in the `corner` named, or by a `model` alone, with no package. A pin or model that is a `[Model Selector]` needs `select` to name the entry: a missing or unknown choice is an error that lists the entries. A driver needs an output, I/O, three-state or open model, a receiver an input, I/O, three-state or open I/O model.
- The driver plays one `edge` from `start_s`, or a `pattern` at a unit interval `ui_s`: its `bits` in order, written as `0` and `1`, or a `prbs` of `length` bits from a `polynomial` of the [pattern module](ibis-si/src/pattern.rs) and a `seed`.
- `netlist` is the JSON of the link module: `step_s`, `samples`, `nodes` and `lines`.
- `waveform_file` writes the complete waveform there, relative to the request as well and as the library serializes it, before anything is printed. Stdout holds no trace, only how many samples and traces the waveform has. The command refuses a destination that shares stdout or refers to the request or an input file, including through a symbolic or hard link. On platforms other than Unix and Windows, the destination must be a new file.

Stdout is one JSON object on one line, here spread out:

```text
{
  "ok": true,
  "driver": {
    "file": "link.ibs",
    "node": "tx",
    "model": "PushPull",
    "corner": "typ",
    "package": {
      "r_ohm": 0.05,
      "l_h": 3e-10,
      "c_f": 3e-13
    },
    "stimulus": {
      "pattern": {
        "ui_s": 2e-09,
        "bits": 16,
        "prbs": {
          "polynomial": "prbs7",
          "seed": 1,
          "length": 16
        }
      }
    },
    "derivation": [
      {
        "edge": "rising",
        "method": "two_waveforms",
        "interpolated": 0
      },
      {
        "edge": "falling",
        "method": "two_waveforms",
        "interpolated": 0
      }
    ]
  },
  "receivers": {
    "rx": {
      "file": "link.ibs",
      "model": "PushPull",
      "corner": "typ",
      "package": {
        "r_ohm": 0.05,
        "l_h": 3e-10,
        "c_f": 3e-13
      },
      "overshoot": {
        "above_high_rail": 0.2614482788124408,
        "below_low_rail": 0.63788454244513
      },
      "clamp_peak_a": 0.010682681366769512,
      "vinl": {
        "threshold_v": 0.8,
        "total": 4,
        "limit": 4096,
        "times_s": [
          {
            "time_s": 1.3570239354952196e-08,
            "rising": true
          },
          {
            "time_s": 2.7899128313197548e-08,
            "rising": false
          },
          {
            "time_s": 2.972073342634172e-08,
            "rising": true
          },
          {
            "time_s": 3.1990047947921184e-08,
            "rising": false
          }
        ]
      },
      "vinh": {
        "threshold_v": 2.0,
        "total": 4,
        "limit": 4096,
        "times_s": [
          {
            "time_s": 1.3828373260606241e-08,
            "rising": true
          },
          {
            "time_s": 2.7690276116154734e-08,
            "rising": false
          },
          {
            "time_s": 2.990108262465206e-08,
            "rising": true
          },
          {
            "time_s": 3.1805368655512535e-08,
            "rising": false
          }
        ]
      }
    }
  },
  "waveform": {
    "samples": 3400,
    "traces": 4,
    "file": "waveform.json"
  }
}
```

It gives the derivation method of each edge the driver played, the model, corner and package of each buffer, and each receiver's report. Every file is read and its models checked before anything runs: a reader error stops the run with its line number, and so does a checker finding unless the request sets `ignore_findings`. Warnings and the unmet requirements `inspect` lists as violations are left to `inspect`. A model, selector, component or pin name that the file holds twice is refused as ambiguous. A buffer whose electrical behaviour the simulation would leave out is refused: a true differential (`*_diff`) `Model_type`, a model with `[External Model]`, `[Add Submodel]`, `[Driver Schedule]`, `[Rgnd]`, `[Rpower]`, `[Rac]` or `[Cac]`, or a pin of a component with `[Circuit Call]` or `[Package Model]`. So is a receiver whose model states thresholds under `[Receiver Thresholds]`, or under `[Model Spec]` as a `Vinl` or `Vinh` sub-parameter: these are not read, and the crossings would be of the wrong voltages. `ignore_findings` does not lift these. Every field the request does not name, or writes twice, is refused with its path, so that lossy lines, the statistical eye and equalization can add theirs later without a guess. A request is at most 4 MiB and names at most 64 files and 64 receivers; a pattern has at most 1,000,000 bits and the waveform 1,000,000 voltage values, as the library limits them. A request over a limit fails.

| Exit | Meaning |
| --- | --- |
| 0 | The link ran. The report is on stdout. |
| 1 | A file the request names is not OK: the reader reports an error or the checker a finding. The report on stdout says which file, with the lines. |
| 2 | Command or I/O error, or a request the files or the link refuse, reported on stderr with the path of the field or the buffer it is about. |

## Why build this

Board and package designers need to know whether a link will work before the board exists. IBIS files describe a chip's buffers without its transistors, and Touchstone files describe the channel. `ibis-si` joins the two in one MIT Rust engine: it reads the buffer model, takes the channel from [sparam](https://github.com/2AMLogic/sparam), and answers with waveforms, eye height, eye width and bit-error-rate contours an agent can read.

### What this repo does not do

It does not parse Touchstone, convert network parameters or fit macromodels. Those belong to `sparam`. It is not a general circuit simulator. That is [capsaicin](https://github.com/2AMLogic/capsaicin).

## The plan

1. **IBIS reader and semantic checker.** Parse `[Component]`, `[Pin]`, `[Model]`, the I-V tables, `[Ramp]` and the V-T waveform tables into a typed model with typ/min/max corners, and report each violation with its line number.
2. **Behavioural buffer model.** Solve the pull-up, pull-down and clamp tables with switching coefficients derived from the V-T waveforms, and reproduce those waveforms into their own test fixtures.
3. **Transient link simulation.** Drive ideal and lossy transmission lines and lumped loads with the buffer model, checked against closed-form reflection cases and `ngspice`.
4. **Eye and bit-error-rate analysis.** Pulse-response peak-distortion and statistical eye computation with random and deterministic jitter, reported as bounded JSON.
5. **S-parameter channels and equalization.** Take fitted channels from `sparam`, add transmit FFE, receive CTLE and DFE, and check simple compliance masks, starting with USB 2.0 full-speed and high-speed.

## Correctness

Link tests check reflection amplitudes, reactive loads, arrival times and
stored energy. They also compare both ends of a mismatched line against an
external `ngspice` run. Coupled-pair tests check each mode's bounce diagram
and compare all four conductor ends of a mismatched pair with `ngspice`'s
coupled-line (`CPL`) model. Lossy-line tests check that a line without loss is
the ideal line, that series resistance and shunt conductance settle by Ohm's
law and the line equations, including as the start of a driven link, that
an RC-dominated line follows the diffusion solution and a low-loss line its
wavefront attenuation, and that a pulse's spectrum matches the line
equations with skin and dielectric loss. Long or finely stepped dielectric
lines, which run as sections in series, are compared in time with a numerical
inversion of the line equations, from before the wavefront on. Both ends of a constant-RLC line
are compared with `ngspice`'s `LTRA` element for matched and mismatched
loads. Each fit's error and frequency band are reported. A line must meet
its fit tolerance, residue limit and a passivity bound on the discrete
two-port for the requested run. Tests measure the energy returned to the
source from the pin voltage after a pulse into an open-ended line.
Channel tests compare real-pole and complex-pair models with closed-form
step responses, check the energy returned by open, short and mismatched
terminations, and compare a linear link and a bit pattern through packaged
buffers with `ngspice`.
Buffer tests recover closed-form coefficients from
synthetic waveforms, replay each source fixture on both edges and all three
corners, and compare a load that was not used in the derivation, and a buffer
driving a mismatched line from its charged DC state, with `ngspice` decks of
the same buffer, behind its package too. Ramp tests replay each model type's
edge into its `[Ramp]` load for the stated rate and DC levels, check that
the die capacitance is taken once and that two waveforms of a linear edge
give the same coefficients, and compare a ramp-only buffer driving a
mismatched line with an `ngspice` deck of its coefficients. Receiver tests check linear clamps
against resistors, the DC state with dies at both ends, hand-computed
crossings, and an overdriven line into diode-like clamps and a package at
the receiver against `ngspice`. Driven-link tests also check the DC state
at each end, a matched line's delay, and convergence to the lumped load
as a short line vanishes.
Pattern tests pin the coefficients at overlapping edges from the samples, and
compare twenty pseudo-random bits spaced inside the buffer's delay with an
`ngspice` deck under the same rule. Eye tests compare every sampling phase with
exhaustive superposition over all bit patterns and with hand-computed
values. Equalization tests check the transmit filter against a superposition
of shifted copies and against exact tail cancellation, the receive filter's
step response against its closed form and against an `ngspice` deck of its
equivalent network, and decision feedback against hand-computed cursors;
the search is compared with an exhaustive loop over the same grid. Reader
tests use synthetic files, among them a package model in each matrix format
of §7, and a differential test runs the IBIS Open Forum's `ibischk` on all
of them and on small edits of `linear.ibs` and `package.ibs`. It compares the verdict and the line of the first error. Every
disagreement is listed with its specification basis in
[`docs/ibischk.md`](docs/ibischk.md), and an unlisted one fails the test. No
oracle source code is shared.

Run `cargo test --workspace` with `ngspice` on your path to include the
external link and buffer comparisons. A missing executable produces a named
skip locally and a failure in CI. The `ibischk` comparison runs when `IBISCHK`
names the program, as in `IBISCHK=ibischk cargo test --workspace`, and fails
when the program cannot run. [`docs/ibischk.md`](docs/ibischk.md) records the
download CI pins and its terms.

## Licence

MIT. See [`LICENSE`](LICENSE) and [`CONTRIBUTING.md`](CONTRIBUTING.md).
