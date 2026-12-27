# Comparison with ibischk

The IBIS Open Forum publishes `ibischk`, the reference checker for IBIS
files. `ibis-si/tests/ibischk.rs` runs it as an external black-box program
against the structural reader (`ibis-si/src/parse/mod.rs`) and fails when the
two disagree in a way this document does not list. No `ibischk` source is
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
of `linear.ibs` defined in the test, each named `linear:` and its variant
name. `linear.ibs` is a complete buffer that ibischk passes; a variant
changes a few lines of it.

For each case the test records whether each tool accepts the file and the line
of its first error.

- ibischk: `File Passed` or `File Failed`, and the line of the first `ERROR`
  message when it carries one. ibischk exits 0 whether or not the file
  passes. A `[IBIS Ver]` it cannot read stops it before the verdict, with
  one `ERROR` line and a non-zero exit; the test counts that as a rejection
  on that line. Any other run without a verdict, or a verdict with a
  non-zero exit, fails the test.
- ibis-si: whether `parse` returns a file, and the line of its first error
  diagnostic.

The two agree when both accept the case, or both reject it and ibischk's first
error has no line or is on the ibis-si line. Every other case is a
disagreement and must be one row of the table below, with the same two
outcomes and a specification section in its last column. A disagreement
without a row fails the test. So does a row whose case no longer disagrees,
so that the table stays exact. The test also fails unless at least one case is
accepted by both tools and one is rejected by both.

Agreement on these cases is not a claim that the reader enforces every rule
ibischk does. It covers what the fixtures and the variants exercise.

## Intended disagreements

Section numbers refer to [IBIS 7.2](https://ibis.org/ver7.2/ver7_2.pdf).
"Left to later stages" means the reader documents the check as deferred in
`ibis-si/src/parse/mod.rs`.

| Case | ibischk | ibis-si | Specification section and reason |
| --- | --- | --- | --- |
| `board.ibs` | fails | accepts | Neither `[Model]` has a `[Ramp]`, which §6.1 requires for an `I/O` or `Output` model. Required coverage is left to later stages. |
| `vendor-extension.ibs` | fails at line 9 | rejects at line 22 | Lines 9 and 16 are `[Comment Char]` lines whose trailing comments use the previous comment character (§3.2 rule 5); see `linear:comment-char-then-old-comment`. Line 14 is the unknown keyword `[Vendor_Field]`, which the reader keeps with a warning (§3.3); see `linear:keyword-unknown`. Lines 22 to 26 hold a one-row `[Pullup]`, a `[Ramp]` without `dV/dt_f` and a `[Rising Waveform]` without `V_fixture`, none of which §6.1 allows; the reader rejects them at lines 22, 24 and 26, and ibischk reports its first error earlier, on line 9. |
| `linear:file-name-missing` | fails | accepts | `[File Name]` is required (§4). Required coverage is left to later stages. |
| `linear:version-1-1` | fails at line 17 | accepts | The file declares version 1.1, and ibischk reads it with the rules of that version: it reports `Vmeas`, `Rref` and `Vref` on lines 17 to 19, `[POWER Clamp]`, `[GND Clamp]` and `R_load` as unknown. The reader accepts 1.1, which §4 lists, but reads every version with the same keywords. `[IBIS Ver]` tells a parser "the kinds of data types that are present in the file" (§4); version-specific keyword sets are left to later stages. |
| `linear:manufacturer-missing` | fails | accepts | `[Manufacturer]` is required (§5). Required coverage is left to later stages. |
| `linear:package-parameter-missing` | fails | accepts | `R_pkg` is a sub-parameter of `[Package]` (§5). Required coverage is left to later stages. |
| `linear:package-case-and-units` | passes | rejects at line 8 | `R_pkg` is spelled `r_PKG`. Content is case-sensitive except for reserved words and keywords (§3.2 rule 1), and a sub-parameter name is neither (§3.2 rules 2, 6 and 7). ibischk folds the case of `[Package]` and `[Pin]` header names but not of `[Model]` and `[Component]` sub-parameters; see `linear:vinh-name-case`. |
| `linear:pin-table-missing` | fails | accepts | `[Pin]` is required (§5). Required coverage is left to later stages. |
| `linear:pin-header-case` | passes | rejects at line 11 | The `[Pin]` column headers are spelled `Signal_Name Model_Name`. Content is case-sensitive except for reserved words and keywords (§3.2 rule 1), and a column-header name is neither (§3.2 rules 2, 6 and 7). ibischk accepts the folded spelling; see `linear:package-case-and-units`. |
| `linear:model-type-missing` | fails | accepts | `Model_type` is required (§6.1). Required coverage is left to later stages. |
| `linear:c-comp-missing` | fails | accepts | `C_comp` is required unless the four `C_comp_*` values are given (§6.1). Required coverage is left to later stages. |
| `linear:voltage-range-missing` | fails | accepts | `[Voltage Range]` is required unless the four reference keywords are given (§6.1). Required coverage is left to later stages. |
| `linear:ramp-missing` | fails | accepts | `[Ramp]` is required for an `I/O` model (§6.1). Required coverage is left to later stages. |
| `linear:pin-model-unknown` | fails | accepts | §5 `[Pin]`: each `model_name` shall have a `[Model]` or `[Model Selector]`, unless it is a reserved name. Cross-references are left to later stages. |
| `linear:selector-model-unknown` | fails | accepts | §5 `[Model Selector]`: each listed model shall have a `[Model]`. Cross-references are left to later stages. |
| `linear:pullup-endpoint-na` | fails | accepts | The last `[Pullup]` row has `NA` in the typ column. §6.1, the I-V table usage rules, requires numbers in the first and last rows. The reader accepts the table and `inspect` reports the checker's `missing_endpoint` finding at that row; whether an endpoint is numeric is an electrical check, left to the checker. |
| `linear:keyword-unknown` | fails at line 5 | accepts | `[Vendor_Info]` is not in the keyword hierarchy (§3.3) and ibischk rejects the file. The reader keeps unknown keywords and reports them as warnings, so that sections it does not read yet survive inspection (README, §Inspect an IBIS file). |
| `linear:comment-char-then-old-comment` | fails at line 5 | accepts | The file has `[Comment Char] !_char \| comment`. §4 puts the new character in effect "following the [Comment Char] keyword". ibischk applies it to the rest of that line, so the comment written with the previous character ` \| ` counts as extra items. The reader strips the rest of the line with the previous character, because the new one exists only once its argument has been read (§3.2 rule 5). The specification's own example, `[Comment Char]  \|_char`, reads the same either way. |
| `linear:comment-char-then-new-comment` | passes | rejects at line 5 | The converse of `linear:comment-char-then-old-comment`: the file has `[Comment Char] !_char ! comment`, which ibischk accepts and the reader rejects because `!` is not yet the comment character on that line (§3.2 rule 5, §4). |
| `linear:comment-line-over-1024` | passes | rejects at line 5 | A line shall have at most 1024 characters (§3.2 rule 4). ibischk does not check the length. |
| `linear:final-newline-missing` | passes | rejects at line 56 | Every line ends with a line termination sequence (§3.2 rule 4). ibischk does not check the last line. |
| `linear:pin-number-bad` | passes | rejects at line 12 | `R_pin` is `1e-`, a mantissa without the exponent digits that scientific notation needs (§3.2 rule 8). ibischk accepts the row. |
| `linear:vinl-overflow` | passes | rejects at line 16 | `Vinl` is `1e309`, which overflows the `f64` the reader stores values in, so the reader rejects it as not a finite number (§3.2 rule 8 gives scientific notation for quantities). ibischk accepts the value. |
