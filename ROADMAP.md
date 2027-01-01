# Roadmap

A from-scratch, MIT-licensed Rust library and CLI for IBIS buffer models and high-speed channel signal integrity: parse and check `.ibs` files, simulate a driver and receiver through a channel, and report eye openings as bounded JSON.

This file orders the work. The plan is [`README.md`](README.md) §The plan, the
rules are [`CLAUDE.md`](CLAUDE.md) and [`CONTRIBUTING.md`](CONTRIBUTING.md), and
the live queue is the issue tracker.

## Where it stands

The CLI inspects IBIS file structure and reports line-numbered diagnostics,
and runs an IBIS driver through a link into IBIS receivers from a JSON
request with `simulate`. The library checks in-memory buffer tables,
derives the switching
coefficients of an edge from its V-T waveforms, replays the edge into a
load or through a link of ideal or lossy lines from its DC operating
point, drives a link with a bit pattern of both edges, simulates links
of ideal and lossy lines with linear sources and loads, computes the
peak-distortion
eye of a pulse response, and equalizes one with transmit taps, a receive
filter and decision feedback. CI runs the licence gate,
formatting, Clippy and tests including the ngspice and ibischk comparisons.

## Now

1. IBIS reader and semantic checker.

## Next

3. Transient link simulation.

## Later

4. Eye and bit-error-rate analysis.
5. S-parameter channels and equalization.

## Not planned

The work README §What this repo does not do leaves to sibling projects, and
anything [`CONTRIBUTING.md`](CONTRIBUTING.md) rules out.
