# Work Plan

Backlog snapshot from current GitHub label state, maintained by the Guide role.
Direction lives in the hand-written roadmap: [`ROADMAP.md`](ROADMAP.md).

The body below is a snapshot of GitHub label state as of the last merged docs-maintenance PR — it may lag live labels until the next one merges. The `_Generated:` stamp at the top of the generated region dates the snapshot; `git log -1 -- WORK_PLAN.md` finds the merge that wrote it.

<!-- Maintained automatically by the Guide triage agent. Manual edits are fine but may be overwritten. -->

<!-- guide:plan-body:start -->
_Generated: 2026-12-25T02:30:56Z (snapshot; compare against live labels)_
## Operator Attention: Merge-Risk-Hold Pileup

Judge-approved PRs under a hold (`loom:blocked` or `loom:operator`) — a human merge decision, or the prerequisite shown, is missing.

_None._

## Very Important

`loom:very-important` (one counts per workspace); every stage takes these first.

- **#2**: Parse the IBIS file structure into a typed model with line-numbered diagnostics

## Important

`loom:important`; taken before unlabelled work.

- **#3**: Check I-V and V-T tables for monotonicity, range and mutual consistency

## Ready

Human-approved issues (`loom:issue`) ready for implementation — excluding held (`loom:blocked`/`loom:operator`/`loom:frozen`), `loom:building`, and issues with an open linked PR (native admission `OPEN_PR`; listed under Issues with Open PRs).

- **#2**: Parse the IBIS file structure into a typed model with line-numbered diagnostics
- **#3**: Check I-V and V-T tables for monotonicity, range and mutual consistency
- **#4**: Solve lossless transmission-line links with Bergeron's method and check them against closed forms
- **#5**: Compute the worst-case eye from a pulse response by peak-distortion analysis

## Issues with Open PRs (Not Dispatchable)

`loom:issue` issues an open linked PR already holds — native admission would refuse them (`OPEN_PR`); listed with the PR and its stage, not counted above.

_None._

## In Progress

Issues currently being built (`loom:building`).

_None._

## PRs Awaiting Review

PRs waiting on Judge (`loom:review-requested`).

_None._

## Approved (Awaiting Merge)

PRs that passed review (`loom:pr`); unmarked PRs are queued for Champion auto-merge, PRs marked `*(held …)*` are not (the hold decides).

_None._

## Proposed

Issues carrying `loom:curated`.

- **#2**: Parse the IBIS file structure into a typed model with line-numbered diagnostics *(curated)*
- **#3**: Check I-V and V-T tables for monotonicity, range and mutual consistency *(curated)*
- **#4**: Solve lossless transmission-line links with Bergeron's method and check them against closed forms *(curated)*
- **#5**: Compute the worst-case eye from a pulse response by peak-distortion analysis *(curated)*
- **#6**: Install the external oracles in CI and compare the IBIS reader with ibischk *(curated)* *(held)*

## Proposed (Architect / Hermit)

- **#7**: Drop the prose-grammar declaration scanner from the licence gate *(hermit)* *(held)*

## Epics

_None._

## Backlog Balance

| Bucket | Count |
|------|-------|
| Operator merge-risk holds | 0 |
| Very important | 1 |
| Important | 1 |
| Ready (`loom:issue`, net of holds/building/open-linked-PRs) | 4 |
| In Progress (`loom:building`) | 0 |
| Held, no other bucket | 0 |
| PRs awaiting review | 0 |
| Approved PRs awaiting merge | 0 |
| Curated | 5 |
| Architect / Hermit proposals | 1 |
| Active epics | 0 |
<!-- guide:plan-body:end -->
