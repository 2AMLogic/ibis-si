# ibis-si

A from-scratch, MIT-licensed Rust library and CLI for IBIS buffer models and high-speed channel signal integrity: parse and check `.ibs` files, simulate a driver and receiver through a channel, and report eye openings as bounded JSON.

The [checker](ibis-si/src/check/mod.rs) validates in-memory IBIS buffer
tables. It checks I-V coverage, voltage ordering and monotonicity, and
compares V-T waveform endpoints with the DC levels for each fixture.
`ibis-si inspect` runs it on every `[Model]` of a file.

The library simulates lossless transmission lines with Thévenin
drivers and lumped R, L and C loads, and `ibis-si simulate` runs one from a
JSON request. The [link module](ibis-si/src/link/mod.rs)
includes a runnable JSON example. A report holds up to 1,000,000 voltage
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
[`Component::package`](ibis-si/src/parse/mod.rs) reads those values from
`[Package]` and `[Pin]` for the selected corner. It returns an error if
the component names a package model that overrides those values.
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

## Inspect an IBIS file

Run `ibis-si inspect <file>` or try the synthetic example from the workspace root.

```sh
cargo run --quiet -- inspect ibis-si/tests/fixtures/board.ibs
```

The [reader](ibis-si/src/parse/mod.rs) parses components, package defaults,
pin overrides, model selectors, model attributes and the `[Pullup]`,
`[Pulldown]`, `[GND Clamp]`, `[POWER Clamp]`, `[Ramp]`, `[Rising Waveform]`
and `[Falling Waveform]` tables using
[IBIS 7.2](https://ibis.org/ver7.2/ver7_2.pdf) §§3–6.1. It expects ASCII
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
number, and an I-V voltage keeps its keyword's own reference. Other
unsupported sections, `[Submodel]` and the tables after it included, are
retained as text with a warning. The reader leaves cross-reference and
electrical checks to later stages.

`inspect` then runs the [checker](ibis-si/src/check/mod.rs) on every
`[Model]` and reports each finding and skipped check under `check` with the
line it is about: the row or point a finding names, or else the keyword
line of its table. A finding on the high, low or off state reports the
keyword line of the `[Pullup]`, the `[Pulldown]` or the first clamp table.
A finding fails the file. A skipped check, such as a column that is
entirely `NA`, does not.

The command prints one JSON object. Each list, including nested rows,
points, diagnostics, findings and skips, has a `total`, a `limit` of 16 and
the first 16 or fewer `items` in file order. The Rust API keeps every
entry. Diagnostics include the severity, one-based line, keyword and
message.

| Exit | Meaning |
| --- | --- |
| 0 | `ok` is true: the reader reports no error and the checker no finding. The file may have warnings and skipped checks. |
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

It gives the derivation method of each edge the driver played, the model, corner and package of each buffer, and each receiver's report. Every file is read and checked as `inspect` does before anything runs: a reader error or a checker finding stops the run with its line number, unless the request sets `ignore_findings`. Warnings are left to `inspect`. A model, selector, component or pin name that the file holds twice is refused as ambiguous. A buffer whose electrical behaviour the simulation would leave out is refused: a true differential (`*_diff`) `Model_type`, a model with `[External Model]`, `[Add Submodel]`, `[Driver Schedule]`, `[Rgnd]`, `[Rpower]`, `[Rac]` or `[Cac]`, or a pin of a component with `[Circuit Call]`. `ignore_findings` does not lift these. Every field the request does not name, or writes twice, is refused with its path, so that lossy lines, the statistical eye and equalization can add theirs later without a guess. A request is at most 4 MiB and names at most 64 files and 64 receivers; a pattern has at most 1,000,000 bits and the waveform 1,000,000 voltage values, as the library limits them. A request over a limit fails.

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
external `ngspice` run. Buffer tests recover closed-form coefficients from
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
tests use synthetic files, and a differential test runs the
IBIS Open Forum's `ibischk` on all of them and on small edits of
`linear.ibs`. It compares the verdict and the line of the first error. Every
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
