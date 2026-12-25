# Working in ibis-si

A from-scratch, MIT-licensed Rust library and CLI for IBIS buffer models and high-speed channel signal integrity: parse and check `.ibs` files, simulate a driver and receiver through a channel, and report eye openings as bounded JSON. Read [`README.md`](README.md) for the plan and
[`CONTRIBUTING.md`](CONTRIBUTING.md) before writing code.

## Rules for this repo

- **Licence boundary.** Never copy or translate code, comments, grammars, or
  test files from another EDA tool. Copyleft tool sources (any GPL/LGPL/AGPL IBIS or signal-integrity tool)
  may be opened **only** on a `Spec:` issue by a reading session that writes
  prose/math behavioural notes under `docs/specs/` and zero engine code
  (`CONTRIBUTING.md` §The spec route for copyleft sources).
- **Published specs and external oracles.** Implement from published
  specifications, peer-reviewed literature, and first-principles math, and test
  against the IBIS Open Forum's `ibischk` parser and `ngspice` transient runs, both run strictly as external black-box programs, plus closed-form transmission-line reflection results.
- **Bounded, deterministic agent output.** CLI and library reports emit
  deterministic JSON schemas and put explicit bounds on lists that can grow. The
  same input and seed give the same bytes.
- **No unmeasured performance claims.** Every speed or accuracy claim in docs
  must cite the benchmark, hardware, reference version, and reproducing command.
- **Public repo.** Nothing from any private 2AM Logic repository (unpublished
  designs, internal fleet topology, unreleased plans) enters code, docs, issues,
  or commit messages here.
- **Siblings first.** Coordinate shared interchange formats with `sparam`, `capsaicin`, `kicad-tools` and `wavequery`
  rather than inventing duplicate ad-hoc schemas. README §What this repo does
  not do is the boundary with them.

## Direction

Where this project is going, and what is next, is in [`ROADMAP.md`](ROADMAP.md).
Read it before proposing or planning work. `WORK_PLAN.md`, once generated, is a
snapshot of the tracker, not direction.
