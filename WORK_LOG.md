# Work Log

Chronological record of completed work in this repository, maintained by the Guide role.

Entries are grouped by date, newest first. Each entry references the merged PR or closed issue.

<!-- Maintained automatically by the Guide triage agent. Manual edits are fine but may be overwritten. -->

## Archives

## Entries

### 2026-12-27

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
