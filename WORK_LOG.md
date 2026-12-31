# Work Log

Chronological record of completed work in this repository, maintained by the Guide role.

Entries are grouped by date, newest first. Each entry references the merged PR or closed issue.

<!-- Maintained automatically by the Guide triage agent. Manual edits are fine but may be overwritten. -->

## Archives

## Entries

### 2026-12-31

- **Issue #107** (closed): Parse rising and falling [Ramp] rates in one match arm
- **PR #109**: Share parsing for rising and falling ramp rates
- **Issue #103** (closed): Resolve each [Add Submodel] row once when building a Model
- **PR #110**: Resolve each [Add Submodel] row once when building a model

### 2026-12-30

- **Issue #91** (closed): Eliminate per-step heap allocation for channel port vectors
- **PR #106**: perf(link): eliminate per-step heap allocation for channel port vectors
- **Issue #79** (closed): Reuse the transmit buffer in the receive equalizer
- **PR #102**: perf(equalize): reuse the transmit buffer in the receive equalizer
- **Issue #92** (closed): Share the link test fixtures across four test targets
- **PR #105**: Share link test fixtures across four integration targets
- **Issue #71** (closed): Reuse validated topology during link initialization
- **PR #104**: refactor(link): attach buffers through the node name index
- **Issue #70** (closed): Build the checker’s combined I–V curve in one buffer
- **PR #101**: perf(check): build combined I–V curves in one buffer
- **Issue #65** (closed): Record link die voltages using the traces already allocated
- **PR #100**: Record link die voltages from solved nodes
- **Issue #64** (closed): Stream the voltage root scan without a temporary vector
- **PR #99**: refactor(buffer): stream the voltage root scan without a temporary vector

### 2026-12-29

- **Issue #94** (closed): Read IBIS package models and use them for the pin parasitics
- **PR #98**: feat(parse): read IBIS package models and use their diagonals for pin parasitics
- **Issue #95** (closed): Read [Submodel] and simulate dynamic clamps and bus hold
- **PR #97**: feat(link): read [Submodel] and simulate dynamic clamps on receivers
- **PR #93**: feat(link): drive and measure differential IBIS buffer pairs
- **PR #89**: feat(eye): add the USB-IF full-speed transmit eye mask
- **PR #88**: feat(parse): read and validate IBIS differential pin pairs in inspect
- **PR #90**: feat(link): simulate passive rational-admittance S-parameter channels
- **PR #87**: feat(link): simulate lossless coupled differential pairs
- **PR #80**: feat(eye): check eyes against masks, with USB 2.0 high-speed templates
- **Issue #82** (closed): Add IBIS [Diff Pin] differential buffer-pair checking, coupled differential link simulation, and USB 2.0 full-speed masks
- **Issue #86** (closed): Drive and measure differential IBIS buffer pairs
- **Issue #85** (closed): Add the USB-IF full-speed transmit eye mask
- **Issue #83** (closed): Parse and validate IBIS differential pin pairs in inspect
- **Issue #81** (closed): Simulate passive rational-admittance S-parameter channels in ibis-si::link
- **Issue #84** (closed): Simulate lossless coupled differential lines and cross-conductor termination
- **Issue #77** (closed): Add eye-diagram mask checking with USB 2.0 high-speed templates

### 2026-12-28

- **PR #78**: feat(parse): enforce IBIS 7.2 required keywords and model references
- **PR #75**: fix(link): simulate long dielectric lines as sections in series
- **PR #72**: feat(link): simulate lossy transmission lines
- **PR #68**: feat(equalize): apply transmit and receive equalization to a pulse response and search settings
- **PR #69**: feat: drive an edge from [Ramp] when a model has no waveform
- **PR #63**: feat: measure the receiver eye of a simulated bit pattern
- **PR #59**: test: share one ngspice harness between buffer and ngspice tests
- **PR #57**: refactor: centralize IBIS section name validation
- **PR #55**: refactor(parse): recognize waveform fixture parameters with one lookup
- **PR #53**: feat(link): load a link with IBIS receivers behind their packages
- **PR #54**: refactor(parse): share the case-insensitive NA check between triples and optional numbers
- **Issue #76** (closed): Enforce IBIS 7.2 required keywords and pin/selector cross-references in the checker and ibischk suite
- **Issue #74** (closed): Lossy lines: long or finely stepped dielectric lines are refused as UnreliableFit
- **Issue #44** (closed): Simulate lossy transmission lines
- **Issue #48** (closed): Apply transmit and receive equalization to a pulse response and search for the best settings
- **Issue #62** (closed): Drive a link from [Ramp] when an IBIS model has no waveform tables
- **Issue #61** (closed): Measure the eye of a simulated bit pattern and compare it with peak distortion
- **Issue #58** (closed): Share one ngspice test harness between tests/buffer.rs and tests/ngspice.rs
- **Issue #56** (closed): Share required-name validation across four IBIS section headers
- **Issue #49** (closed): Recognize and store waveform fixture parameters with one lookup
- **Issue #45** (closed): Let an IBIS receiver load a link
- **Issue #51** (closed): Share the case-insensitive NA check across IBIS numeric and ramp columns
- **PR #50**: feat(link): drive a link with a bit pattern of both edges
- **PR #42**: feat(link): drive a link node with a buffer's switching coefficients
- **Issue #43** (closed): Drive a link with a bit pattern, not only one edge
- **Issue #41** (closed): Drive a transmission-line link with an IBIS buffer's switching coefficients

### 2026-12-27

- **PR #39**: refactor(parse): select each I-V table's field once to reject and store it
- **PR #38**: refactor(parse): share four-column row parsing across I-V and waveform tables
- **PR #35**: feat(buffer): derive switching coefficients from V-T waveforms and replay the edge
- **Issue #37** (closed): Use one field lookup to reject and store each IBIS I-V table
- **Issue #36** (closed): Share four-column row parsing across I-V and waveform tables
- **Issue #32** (closed): Derive switching coefficients from V-T waveforms and reproduce the waveforms
- **PR #33**: feat(parse): read I-V, ramp and waveform tables and check them from inspect
- **Issue #31** (closed): Read I-V, ramp and waveform tables into the model the checker already accepts

### 2026-12-26

- **PR #30**: perf(check): build each combined I-V curve once per corner
- **PR #29**: refactor(parse): normalize each section keyword once in the reader
- **PR #28**: feat(parse): reject the header, name and sub-parameter input ibischk rejects
- **PR #24**: chore: replace the licence gate's prose scanner with one regex rule
- **PR #25**: perf(check): evaluate each DC load-line grid point once
- **PR #23**: refactor(parse): read pin rows without a temporary vector
- **PR #22**: test: compare the IBIS reader with ibischk in CI
- **PR #18**: refactor(check): borrow clamp curves across drive states
- **PR #17**: refactor(check): fold coverage bounds in one pass over pad voltages
- **PR #15**: feat(eye): compute the worst-case eye by peak-distortion analysis
- **PR #14**: feat: parse IBIS sections and inspect files as bounded JSON
- **Issue #27** (closed): Reuse combined I–V curves across checker waveform fixtures
- **Issue #26** (closed): Normalize each IBIS section keyword once in the reader
- **Issue #21** (closed): Decide the reader's behaviour where ibischk rejects input it accepts
- **Issue #7** (closed): Drop the prose-grammar declaration scanner from the licence gate
- **Issue #20** (closed): Evaluate each DC load-line grid point once
- **Issue #19** (closed): Read IBIS pin rows without a temporary vector per pin
- **Issue #6** (closed): Install the external oracles in CI and compare the IBIS reader with ibischk
- **Issue #13** (closed): Share clamp curves across checker drive states
- **Issue #16** (closed): Compute checker coverage bounds in one pass over pad voltages
- **Issue #5** (closed): Compute the worst-case eye from a pulse response by peak-distortion analysis
- **Issue #2** (closed): Parse the IBIS file structure into a typed model with line-numbered diagnostics
- **PR #9**: Check I-V and V-T tables for monotonicity, range and mutual consistency
- **Issue #3** (closed): Check I-V and V-T tables for monotonicity, range and mutual consistency

### 2026-12-25

- **PR #11**: feat: simulate lossless transmission lines with Bergeron's method
- **Issue #4** (closed): Solve lossless transmission-line links with Bergeron's method and check them against closed forms
- **PR #1**: chore(loom): Install Loom 0.20.165
