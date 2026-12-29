# Work Plan

Backlog snapshot from current GitHub label state, maintained by the Guide role.
Direction lives in the hand-written roadmap: [`ROADMAP.md`](ROADMAP.md).

The body below is a snapshot of GitHub label state as of the last merged docs-maintenance PR — it may lag live labels until the next one merges. The `_Generated:` stamp at the top of the generated region dates the snapshot; `git log -1 -- WORK_PLAN.md` finds the merge that wrote it.

<!-- Maintained automatically by the Guide triage agent. Manual edits are fine but may be overwritten. -->

<!-- guide:plan-body:start -->
_Generated: 2026-12-29T10:37:27Z (snapshot; compare against live labels)_
## Operator Attention: Merge-Risk-Hold Pileup

Judge-approved PRs under a hold (`loom:blocked` or `loom:operator`) — a human merge decision, or the prerequisite shown, is missing.

_None._

## Very Important

`loom:very-important` (one counts per workspace); every stage takes these first.

_None._

## Important

`loom:important`; taken before unlabelled work.

- **#60**: Add a simulate command: an IBIS driver, a link and IBIS receivers from the command line

## Ready

Human-approved issues (`loom:issue`) ready for implementation — excluding held (`loom:blocked`/`loom:operator`/`loom:frozen`), `loom:building`, and issues with an open linked PR (native admission `OPEN_PR`; listed under Issues with Open PRs).

_None._

## Issues with Open PRs (Not Dispatchable)

`loom:issue` issues an open linked PR already holds — native admission would refuse them (`OPEN_PR`); listed with the PR and its stage, not counted above.

_None._

## In Progress

Issues currently being built (`loom:building`).

- **#46**: Compute a statistical eye and bit-error-rate contours from a pulse response
- **#60**: Add a simulate command: an IBIS driver, a link and IBIS receivers from the command line
- **#94**: Read IBIS package models and use them for the pin parasitics
- **#95**: Read [Submodel] and simulate dynamic clamps and bus hold

## PRs Awaiting Review

PRs waiting on Judge (`loom:review-requested`).

_None._

## Approved (Awaiting Merge)

PRs that passed review (`loom:pr`); unmarked PRs are queued for Champion auto-merge, PRs marked `*(held …)*` are not (the hold decides), and PRs marked `*(draft: not queued)*` are drafts the Champion queue skips.

_None._

## Proposed

Issues carrying `loom:curated`.

- **#46**: Compute a statistical eye and bit-error-rate contours from a pulse response *(curated)*
- **#60**: Add a simulate command: an IBIS driver, a link and IBIS receivers from the command line *(curated)*
- **#94**: Read IBIS package models and use them for the pin parasitics *(curated)*
- **#95**: Read [Submodel] and simulate dynamic clamps and bus hold *(curated)*

## Proposed (Architect / Hermit)

- **#64**: Stream the voltage root scan without a temporary vector *(hermit)*
- **#65**: Record link die voltages using the traces already allocated *(hermit)*
- **#70**: Build the checker’s combined I–V curve in one buffer *(hermit)*
- **#71**: Reuse validated topology during link initialization *(hermit)*
- **#73**: Run the Linux x86 test suite once with both oracles *(hermit)*
- **#79**: Reuse the transmit buffer in the receive equalizer *(hermit)*
- **#91**: Eliminate per-step heap allocation for channel port vectors *(hermit)*
- **#92**: Share the link test fixtures across four test targets *(hermit)*

## Epics

_None._

## Backlog Balance

| Bucket | Count |
|------|-------|
| Operator merge-risk holds | 0 |
| Very important | 0 |
| Important | 1 |
| Ready (`loom:issue`, net of holds/building/open-linked-PRs) | 0 |
| In Progress (`loom:building`) | 4 |
| Held, no other bucket | 1 |
| PRs awaiting review | 0 |
| Approved PRs awaiting merge | 0 |
| Curated | 4 |
| Architect / Hermit proposals | 8 |
| Active epics | 0 |
<!-- guide:plan-body:end -->
