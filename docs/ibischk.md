# Comparison with ibischk

The IBIS Open Forum publishes `ibischk`, the reference checker for IBIS
files. `ibis-si/tests/ibischk.rs` runs it as an external black-box program
against the reader (`ibis-si/src/parse/mod.rs`) and checker
(`ibis-si/src/check/mod.rs`) together, as `ibis-si inspect` combines them, and
fails when the two tools disagree in a way this document does not list. No `ibischk` source is
read or committed (`CONTRIBUTING.md`).

## Where the program comes from

CI downloads `ibischk` 8.0.0 from the IBIS Open Forum when the job runs.
Nothing from the download enters the repository.

- Download page: <https://ibis.org/ibischk8/>. It offers the executables free
  of charge and publishes a SHA-1 digest for each.
- Archive CI pins: <https://ibis.org/ibischk8/ibischk800_linux_ubuntu_64.zip>
  (Linux x86-64), SHA-256
  `565842c6f1713fc7e2da83ca51a12f91672d75cb5ac47ec52d24d355662afa15`, checked
  in `.github/workflows/ci.yml` before anything is extracted. The digest was
  computed on 2026-12-26 from an archive whose executable matched the
  published SHA-1 `2d149a797346622a5a36b8f9beac8471f39b19be`.
- Terms: <https://ibis.org/ibischk8/IBIS_Binary_Code_License.txt>, the IBIS
  Binary Code License, read on 2026-12-26.

The terms permit use of the unmodified binary under three conditions:
redistributions carry the copyright notice, the conditions and the disclaimer;
no reverse engineering; and no use of the copyright holder's name to endorse
derived products. No clause restricts automated use, so CI may download and
run the program. The download page says that downloading indicates acceptance
of the terms; the pinned archive above is the download the project accepts
them for. Read the terms again before changing the URL.

The page lists no arm64 Linux build, so the comparison runs on the x86-64
runner only.

## Running it

```sh
IBISCHK=ibischk cargo test --workspace
```

`IBISCHK` names the program, found on the path like any command. Without it
the test prints a named skip, as the `ngspice` comparison does outside CI.
With it, a program that cannot run fails the test. The `oracles` job in CI
installs the executable under the name `ibischk`, prints the versions of both
tools, and runs the workspace tests with `IBISCHK=ibischk`. A missing `ibischk`
or `ngspice` therefore fails that job.

## What is compared

The cases are every `.ibs` file in `ibis-si/tests/fixtures` and the variants
of `linear.ibs`, `package.ibs` and `submodel.ibs` defined in the test, each
named `linear:`, `package:` or `submodel:` and its variant name. `linear.ibs`
is a complete buffer that ibischk passes; a variant changes a few lines of its
base. `package.ibs` adds a component whose `[Package Model]` is defined in the
file with a `Banded_matrix`, a `Full_matrix` and a `Sparse_matrix` (§7).
`submodel.ibs` is the linear buffer with a `Dynamic_clamp`, a `Bus_hold` and a
`Fall_back` submodel (IBIS 7.2 §6.2) written from the specification's own
examples, which ibischk passes; each of its variants breaks one rule of §6.1 or
§6.2 on `[Add Submodel]`, `[Submodel]`, `[Submodel Spec]` or a pulse table, and
both tools reject it on the same line or with ibischk's first error carrying no
line.

For each case the test records whether each tool accepts the file and the line
of its first error.

- ibischk: `File Passed` or `File Failed`, and the line of the first `ERROR`
  message when it carries one. ibischk exits 0 whether or not the file
  passes. A `[IBIS Ver]` it cannot read stops it before the verdict, with
  one `ERROR` line and a non-zero exit; the test counts that as a rejection
  on that line. Any other run without a verdict, or a verdict with a
  non-zero exit, fails the test.
- ibis-si: the verdict of `inspect`. It rejects a file on a reader error, a
  violation (a missing required item or an unknown model name) or a checker
  finding. The line is that of the first reader error; without one, the first
  line among the violations and findings. A missing item reports the line of
  its `[Component]` or `[Model]`, or line 1 for `[File Name]` and `[File Rev]`.

The two agree when both accept the case, or both reject it and ibischk's first
error has no line or is on the ibis-si line. Every other case is a
disagreement and must be one row of the table below, with the same two
outcomes and a specification section in its last column. A disagreement
without a row fails the test. So does a row whose case no longer disagrees,
so that the table stays exact. The test also fails unless at least one case is
accepted by both tools and one is rejected by both.

Agreement on these cases is not a claim that ibis-si enforces every rule
ibischk does. It covers what the fixtures and the variants exercise.

## Intended disagreements

Section numbers refer to [IBIS 7.2](https://ibis.org/ver7.2/ver7_2.pdf).
"Left to later stages" means the reader documents the check as deferred in
`ibis-si/src/parse/mod.rs`.

| Case | ibischk | ibis-si | Specification section and reason |
| --- | --- | --- | --- |
| `non-monotonic.ibs` | passes | rejects at line 22 | §6.1, "Monotonicity Requirements", asks that the combined I-V curves of a driven state be monotonic. ibischk reports the reversal as a `NOTE`; the checker reports a `non_monotonic` finding. |
| `vendor-extension.ibs` | fails at line 9 | rejects at line 22 | Lines 9 and 16 are `[Comment Char]` lines whose trailing comments use the previous comment character (§3.2 rule 5); see `linear:comment-char-then-old-comment`. Line 14 is the unknown keyword `[Vendor_Field]`, which the reader keeps with a warning (§3.3); see `linear:keyword-unknown`. Lines 22 to 26 hold a one-row `[Pullup]`, a `[Ramp]` without `dV/dt_f` and a `[Rising Waveform]` without `V_fixture`, none of which §6.1 allows; the reader rejects them at lines 22, 24 and 26, and ibischk reports its first error earlier, on line 9. |
| `linear:version-1-1` | fails at line 17 | accepts | The file declares version 1.1, and ibischk reads it with the rules of that version: it reports `Vmeas`, `Rref` and `Vref` on lines 17 to 19, `[POWER Clamp]`, `[GND Clamp]` and `R_load` as unknown. The reader accepts 1.1, which §4 lists, but reads every version with the same keywords. `[IBIS Ver]` tells a parser "the kinds of data types that are present in the file" (§4); version-specific keyword sets are left to later stages. |
| `linear:package-case-and-units` | passes | rejects at line 8 | `R_pkg` is spelled `r_PKG`. Content is case-sensitive except for reserved words and keywords (§3.2 rule 1), and a sub-parameter name is neither (§3.2 rules 2, 6 and 7). ibischk folds the case of `[Package]` and `[Pin]` header names but not of `[Model]` and `[Component]` sub-parameters; see `linear:vinh-name-case`. |
| `linear:pin-header-case` | passes | rejects at line 11 | The `[Pin]` column headers are spelled `Signal_Name Model_Name`. Content is case-sensitive except for reserved words and keywords (§3.2 rule 1), and a column-header name is neither (§3.2 rules 2, 6 and 7). ibischk accepts the folded spelling; see `linear:package-case-and-units`. |
| `linear:pullup-voltage-unordered` | passes | rejects at line 28 | Two `[Pullup]` voltages are out of order. §6.1, "Monotonicity Requirements", concerns the curve the rows describe. ibischk reports a `NOTE`; the checker reports an `out_of_order` finding. |
| `linear:pullup-voltage-repeated` | passes | rejects at line 28 | Two `[Pullup]` rows have the same voltage and different currents, so the table of §6.1 gives no single current there. ibischk reports a `WARNING`; the checker reports a `duplicate_voltage` finding. |
| `linear:keyword-unknown` | fails at line 5 | accepts | `[Vendor_Info]` is not in the keyword hierarchy (§3.3) and ibischk rejects the file. The reader keeps unknown keywords and reports them as warnings, so that sections it does not read yet survive inspection (README, §Inspect an IBIS file). |
| `linear:comment-char-then-old-comment` | fails at line 5 | accepts | The file has `[Comment Char] !_char \| comment`. §4 puts the new character in effect "following the [Comment Char] keyword". ibischk applies it to the rest of that line, so the comment written with the previous character ` \| ` counts as extra items. The reader strips the rest of the line with the previous character, because the new one exists only once its argument has been read (§3.2 rule 5). The specification's own example, `[Comment Char]  \|_char`, reads the same either way. |
| `linear:comment-char-then-new-comment` | passes | rejects at line 5 | The converse of `linear:comment-char-then-old-comment`: the file has `[Comment Char] !_char ! comment`, which ibischk accepts and the reader rejects because `!` is not yet the comment character on that line (§3.2 rule 5, §4). |
| `linear:comment-line-over-1024` | passes | rejects at line 5 | A line shall have at most 1024 characters (§3.2 rule 4). ibischk does not check the length. |
| `linear:final-newline-missing` | passes | rejects at line 56 | Every line ends with a line termination sequence (§3.2 rule 4). ibischk does not check the last line. |
| `linear:pin-number-bad` | passes | rejects at line 12 | `R_pin` is `1e-`, a mantissa without the exponent digits that scientific notation needs (§3.2 rule 8). ibischk accepts the row. |
| `linear:vinl-overflow` | passes | rejects at line 16 | `Vinl` is `1e309`, which overflows the `f64` the reader stores values in, so the reader rejects it as not a finite number (§3.2 rule 8 gives scientific notation for quantities). ibischk accepts the value. |
| `linear:diff-before-pin` | passes | rejects at line 12 | `[Diff Pin]` precedes `[Pin]`. §5 asks that each pin name match one "declared previously in the [Pin] section". ibischk accepts either order. |
| `linear:diff-empty` | passes | rejects at line 15 | `[Diff Pin]` has no pair. It is a table of §5 with no rows, which the reader rejects as it does an empty `[Pin]` or `[Model Selector]`. |
| `linear:diff-header-case` | passes | rejects at line 15 | The headers are spelled `Inv_Pin Vdiff Tdelay_typ`. Content is case-sensitive (§3.2 rule 1), and a column-header name is not a reserved word or keyword; see `linear:pin-header-case`. |
| `linear:diff-number-ten` | passes | rejects at line 16 | `vdiff` has 10 characters. §5, "[Diff Pin]", limits `vdiff` and each delay to 9. ibischk accepts the value. |
| `linear:diff-repeated` | passes | rejects at line 17 | The same pair is listed twice. §5 associates a pin with its mate; the reader requires one row per pin (a project rule), since two rows could give different values. ibischk warns. |
| `linear:diff-reuse-pin` | passes | rejects at line 17 | Pin `A` has two different mates. A differential pair of §5 is two pins, so the reader rejects the reuse (a project rule). ibischk warns. It fails a reversed pair, `linear:diff-reversed`, as the reader does. |
| `linear:diff-reuse-inv-pin` | passes | rejects at line 17 | Inverting pin `Z` has two different mates; see `linear:diff-reuse-pin` (§5). |
| `linear:diff-reserved-power` | passes | rejects at line 15 | A pin of the pair has a reserved model name. §5 gives such a pin no buffer model to drive or receive with, so the reader rejects the pair (a project rule). ibischk accepts it. |
| `linear:diff-reserved-gnd` | passes | rejects at line 15 | A pin of the pair has a reserved model name. §5 gives such a pin no buffer model to drive or receive with, so the reader rejects the pair (a project rule). ibischk accepts it. |
| `linear:diff-reserved-nc` | passes | rejects at line 15 | A pin of the pair has a reserved model name. §5 gives such a pin no buffer model to drive or receive with, so the reader rejects the pair (a project rule). ibischk accepts it. |
| `linear:diff-reserved-circuitcall` | passes | rejects at line 15 | A pin of the pair has a reserved model name. §5 gives such a pin no buffer model to drive or receive with, so the reader rejects the pair (a project rule). ibischk accepts it. |
| `package:pkg-banded-row-count` | fails at line 76 | rejects at line 75 | A `Banded_matrix` row of bandwidth 0 holds its diagonal alone (§7, "Banded_matrix"). ibis-si reports the count of a row on its `[Row]` keyword, where the row starts; ibischk reports it on the data line. |
| `package:pkg-diagonal-negative` | fails | accepts | A resistance diagonal is negative. §7, "RLC Matrix Notes": `R_ii` shall be non-negative, as shall `L_ii` and `K_ii`. ibischk checks the signs; the reader keeps the entries as stated and leaves them to the caller, and `IbisFile::package` refuses a negative diagonal as `invalid`. |
| `package:pkg-format-case` | passes | rejects at line 73 | `Banded_matrix` is spelled `banded_matrix`. Content is case-sensitive except for reserved words and keywords (§3.2 rules 1 and 2), and a matrix format is neither; see `linear:model-type-case`. ibischk folds the case. |
| `package:pkg-full-row-count` | fails at line 94 | rejects at line 85 | Row M of a N-pin `Full_matrix` holds N − M + 1 entries (§7, "Full_matrix"). ibis-si reports the count on the `[Row]` keyword; ibischk where the row ends, at the next keyword. See `package:pkg-banded-row-count`. |
| `package:pkg-keyword-unknown` | fails at line 71 | accepts | `[Vendor Thing]` inside a `[Define Package Model]` is not in the keyword hierarchy (§3.3) and ibischk rejects the file. The reader keeps an unknown keyword with a warning wherever it stands, so that sections it does not read yet survive inspection (README, §Inspect an IBIS file); see `linear:keyword-unknown`. |
| `package:pkg-model-undefined` | fails | accepts | The component names a package model that no `[Define Package Model]` of the file defines. §5, "[Package Model]": the EDA tool then looks for the model in an external `.pkg` file beside the `.ibs` file. ibischk fails when it finds neither. The reader does not read `.pkg` files: it warns on the `[Package Model]` line, and `IbisFile::package` refuses the component with `undefined_model`. |
| `package:pkg-pin-count` | fails at line 70 | rejects at line 66 | `[Pin Numbers]` lists as many names as `[Number Of Pins]` gives (§7). ibis-si reports the count on the `[Pin Numbers]` keyword; ibischk reports its first consequence, in the matrices that follow. |
| `package:pkg-sparse-diagonal-missing` | fails at line 105 | rejects at line 95 | The last row of a `Sparse_matrix` "has just a single entry (the diagonal entry)" (§7, "Sparse_matrix"). The reader requires the diagonal of every sparse row, so that no pin reads as 0 H or 0 F unnoticed (a project rule), and reports its lack on the `[Row]` keyword; ibischk reports at the end of the matrix. |
| `package:pkg-sparse-two-per-line` | fails at line 96 | rejects at line 95 | A sparse row lists two entries on one line. §7, "Sparse_matrix": "Each (Index, Value) pair is listed upon a separate line." ibis-si reports the line, and the diagonal the malformed line did not give on the `[Row]` keyword before it, which comes first; ibischk reports the line alone. |
| `submodel:fall-back-two-sided` | fails at line 139 | rejects at line 133 | A `Fall_back` submodel has a `[Pullup]` and a `[Pulldown]`, which §6.2 does not allow. Both reject it. The reader's violation is at the `[Submodel]` keyword; ibischk names a line inside the submodel. |

## Submodel rules the cases do not reach

On `[Submodel]` (§6.2) the reader follows the specification where ibischk
8.0.0 is silent, so a file that exercised one of these would disagree and
need a row above. No fixture or variant does.

- §6.1 has an `[Add Submodel]` mode conflict with the top-level model type
  for every input and every open or output type. ibischk rejects `Driving`
  under `Input`, `Input_ECL` and `Terminator` and `Non-Driving` under
  `Output`, `Output_ECL`, `Open_drain`, `Open_sink` and `Open_source`, but
  accepts `Input_diff` with `Driving` and `Output_diff` with `Non-Driving`;
  the reader rejects those too. `I/O_open_drain`, `I/O_open_sink` and
  `I/O_open_source` are I/O types with a non-driving state, and both tools
  accept either mode under them.
- §6.2 limits a submodel name to 20 characters; ibischk does not check it.
- §6.2 lists `[Initial Delay]` among the keywords a `[Submodel]` may hold;
  read with the rules of 7.2, ibischk reports it as unknown under a
  `[Submodel]`, while the reader keeps it as text with a warning.
