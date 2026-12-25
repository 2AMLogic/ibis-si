# ibis-si

A from-scratch, MIT-licensed Rust library and CLI for IBIS buffer models and high-speed channel signal integrity: parse and check `.ibs` files, simulate a driver and receiver through a channel, and report eye openings as bounded JSON.

**Status: early.** The one working part is a library checker for a buffer's I-V
and V-T tables, built in memory (`ibis_si::check`): voltage coverage, voltage
ordering, monotonicity of each driven state, and agreement of waveform end
levels with the I-V tables. There is no `.ibs` parser, simulator or CLI yet.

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

Every module is tested against cases with known exact answers and checked
differentially against the IBIS Open Forum's `ibischk` parser and `ngspice` transient runs, both run strictly as external black-box programs, plus closed-form transmission-line reflection results. No oracle source code is shared.

## Licence

MIT. See [`LICENSE`](LICENSE) and [`CONTRIBUTING.md`](CONTRIBUTING.md).
