# `/repo:update-tools` Reference — Landing (step 5)

Companion to `commands/repo/update-tools.md` (steps 4–5). Read item 1 in step 4, before applying the update, then finish the remaining landing procedure in step 5. The default landing behavior and explicit confirmation for pushing the `tooling/…` branch stay inline in the command.

1. **Isolate the installer's footprint.** Snapshot `$LAND`'s working tree
   *before* running the installer so a pre-existing dirty tree is never folded
   into the update commit (a direct update's rule; Loom's staged form needs no
   snapshot — see below). **Use a literal, spelled-out scratch path — never a
   `$(mktemp)`-assigned shell variable — as the `>` redirect target.** In a
   Loom-managed repo the destructive-write guard denies a write whose target
   is an unexpanded shell variable outright, because it cannot statically
   resolve where the write lands (fail-closed, #4921/#4178); a literal path
   sidesteps that ambiguity entirely, so do not "clean this back up" into
   `$pre`/`$post`/`$changed` variables for readability. Prefer the session's
   own scratchpad directory when the agent has one; otherwise spell out a
   `/tmp/...` path directly:

   In step 4, after confirmation and before each direct update, check the
   index and snapshot the existing paths. Keep all three scratch files in the
   same session-private location when running multiple direct updates.

   ```bash
   if [ "$APPLY" = "$LAND" ]; then
     git -C "$LAND" diff --cached --quiet HEAD -- || { echo "Review the existing index in $LAND first." >&2; exit 1; }
     set -o pipefail
     git -C "$LAND" status --porcelain=v1 --no-renames --untracked-files=all |
       sed 's/^...//' | LC_ALL=C sort > /tmp/update-tools-pre.txt || exit 1
   fi
   ```

   **Direct update** (`$APPLY = $LAND`). Stage new entries in the post-update
   listing. Git reads its own quoted filenames, including deletions. Showing
   individual untracked files also works with `status.showUntrackedFiles=no`.

   ```bash
   if [ "$APPLY" = "$LAND" ]; then
     set -o pipefail
     git -C "$LAND" status --porcelain=v1 --no-renames --untracked-files=all |
       sed 's/^...//' | LC_ALL=C sort > /tmp/update-tools-post.txt || exit 1
     LC_ALL=C comm -13 /tmp/update-tools-pre.txt /tmp/update-tools-post.txt > /tmp/update-tools-changed.txt || exit 1
     git -C "$LAND" --literal-pathspecs add --pathspec-from-file=/tmp/update-tools-changed.txt || exit 1
   fi
   ```

   **Loom staged through `--output`** (`$APPLY != $LAND`). Use the final
   staging recipe from this invocation's **successful apply**. If it reports
   “Commit recipe withheld”, stop and inspect the index. If it explicitly
   reports “no resync output to commit”, skip the add. Missing or ambiguous
   output also stops the run. A checkout hook can leave foreign files here.

   For a printed `git --literal-pathspecs add -- …` recipe, use its exact
   shell-quoted path arguments in the block below. Replace the placeholder
   with those arguments, preserving the quoting. Before staging, check that
   the detached staging HEAD is still the base recorded in step 4 and that
   its index is clean. On a retry with an existing update commit, skip the
   add and resume at **Shape tooling** with the same `LAND_BASE` and `APPLY`.

   ```bash
   (
     cd "$APPLY" || exit 1
     [ "$(git rev-parse HEAD)" = "${LAND_BASE:?use the base from step 4}" ] || exit 1
     git diff --cached --quiet --no-ext-diff --ignore-submodules=none HEAD -- ||
       { echo "Staging index already contains changes or is unreadable. Inspect it before continuing." >&2; exit 1; }
     git --literal-pathspecs add -- <exact quoted path arguments from the apply>
   ) || exit 1
   ```

   **For a direct update this recipe is unchanged whether step 4 ran a resync
   or a full installer re-run for a `layout_version` bump** — `post − pre`
   captures whatever the installer actually touched either way, moved/new/
   rewired files included; a real Repo Skills `layout_version` re-run staged
   39 files this way with no change to the recipe itself.

2. **Cross-check the flagged set before committing.** Staging is the last point
   at which a dropped repo-local patch is still cheap to recover, so show the
   per-file diffstat and the net line delta of everything the installer
   touched:

   ```bash
   git -C "$APPLY" diff --cached --stat
   git -C "$APPLY" diff --cached --no-renames --numstat |
     awk -F '\t' '$1 == "-" {print "binary\t" $3; next} {printf "%+d\t%s\n", $1 - $2, $3}' | sort -n
   ```

   **Any file from step 4's `LOCAL MODIFICATIONS` set whose net delta is
   negative must be called out by name in the landing summary** — e.g.
   `roles/guide.md: -81 lines — flagged local modification was overwritten;
   re-apply before committing`. Never let it land silently. If the operator
   chose *apply and re-patch*, re-apply the patch **now**, before the commit,
   and re-run the two commands above until that file is no longer
   net-negative; if the patch will not re-apply cleanly, stop and report
   rather than committing the loss.

   A net-negative file that was **not** in the flagged set is normally a
   genuine upstream trim — mention it in the summary, but it needs no action.
   If step 4 flagged nothing, say so explicitly ("no repo-local modifications
   flagged") so the absence is a reported result rather than an unasked
   question.

   Review the entire index. If re-patching, stage only the reviewed paths
   again and repeat the index review. For a direct update with an empty index,
   report “already current” and finish this tool here. For staged Loom, always
   complete the containment and cleanup checks below, including on retries.

3. **Commit + land on the checkout step 4 selected — without ever committing
   straight to the default branch.**

   A confirmed bump is safe to fast-forward-merge into *local* `$DEFAULT` on an
   unprotected repo (the `default` shape, unchanged below). But when
   `<this-repo>`'s default branch carries a PR-required ruleset or legacy
   branch protection, that local merge is a dead end: the resulting commit
   cannot be pushed straight to `$DEFAULT`, and the only way out by hand is to
   cherry-pick it onto a fresh branch off `origin/$DEFAULT`, open a PR, and
   reset local `$DEFAULT` afterwards (repo#530). That is why step 4 selected
   the checkout *before* the update ran: on the `tooling` shape the updater,
   the footprint snapshot and the commit all happen in the worktree — for
   Loom, in the `--output` staging worktree its resync wrote into, whose
   commit the block below fast-forwards onto the tooling branch — so neither
   local `$DEFAULT` nor the feature branch the run started on is ever written
   to, and for Loom nor is the primary checkout. Exactly one of the three
   blocks below fires, keyed on `$LAND_SHAPE`:

   ```bash
   MSG="chore(tooling): update <tool> <old>→<new>"
   # Commit-drift update (version identical on both sides): <old>→<new> would
   # read "0.9.0→0.9.0" and say nothing. Use the installed commits instead:
   #   chore(tooling): update <tool> 0.9.0 (abc1234→def5678)
   #
   # Loom is the exception — use its own recognized subject (see below):
   #   MSG="chore(loom): resync installed Loom to v<new>"
   ```

   **Loom's commit subject is not negotiable.** Loom's
   `resync-installed.sh` local-divergence guard trusts an installed file only
   when its last commit subject matches `RESYNC_COMMIT_SUBJECT_RE`, and the
   generic `chore(tooling): update …` subject does not match. Commit a Loom
   update with a subject that does, and every other tool keeps the generic one:

   | Tool | `$MSG` |
   |------|--------|
   | Loom | `chore(loom): resync installed Loom to v<new>` |
   | Repo Skills, Anvil, kicad-tools | `chore(tooling): update <tool> <old>→<new>` |

   `<new>` must be a plain `X.Y.Z` — the regex is end-anchored, so nothing but
   an optional ` (#N)` may follow it. This also covers the commit-drift case:
   if Loom's version is identical on both sides, still emit the `v<new>` form,
   because the regex has no sha form. (Companion issue proposing a
   content-based guard: rjwalters/loom#12618.)

   **Shape `default` — unprotected, and on the default branch — the original
   flow, unchanged:**

   ```bash
   if [ "$LAND_SHAPE" = "default" ]; then
     # On the default branch, and it takes a plain push: commit on a
     # short-lived branch, then fast-forward merge it in — lands on the
     # default branch without a straight-to-main commit.
     tmp="tooling/update-<tool>-<new>"
     git -C "$LAND" checkout -b "$tmp"
     git -C "$LAND" commit -m "$MSG"
     git -C "$LAND" checkout "$DEFAULT"
     git -C "$LAND" merge --ff-only "$tmp"
     git -C "$LAND" branch -d "$tmp"
   fi
   ```

   **Shape `feature` — on a feature branch, and no `--branch` was passed:**

   ```bash
   if [ "$LAND_SHAPE" = "feature" ]; then
     # Commit here and report where it landed — do NOT switch branches
     # mid-session and disturb the user's working state.
     git -C "$LAND" commit -m "$MSG"
     echo "Landed the update on '$CUR' (not '$DEFAULT') — you are on a feature branch."
   fi
   ```

   An explicit `--branch` never reaches this block: step 4 routed it to the
   `tooling` shape whatever the current branch is (repo#1404).

   **Shape `tooling` — the default branch is protected, or `--branch` forced
   it from either branch:**

   Keep the landing checkout private during publication. In a shared checkout
   all worktree writers must use the common `repo-worktree-write.lock`
   directory described in the branch deletion guide. If another process can
   write that checkout outside the lock, keep the detached commit and report
   its SHA until the checkout is available. Git's ref transaction protects
   the selected branch against other ref writers. The writer lock covers
   the separate update of the checkout's index and files.

   ```bash
   if [ "$LAND_SHAPE" = "tooling" ]; then
     if [ "$APPLY" != "$LAND" ]; then
       # On retry, reuse the original values, including the full base SHA.
       (cd "$LAND" && python3 scripts/repo-skills-refs.py land "$BRANCH" "${LAND_BASE:?}" "$APPLY" "$MSG") ||
         { echo "Inspect $LAND and the staging worktree $APPLY at $(git -C "$APPLY" rev-parse HEAD). Retry with base $LAND_BASE." >&2; exit 1; }
     else
       [ "$(git -C "$LAND" symbolic-ref -q HEAD)" = "refs/heads/$BRANCH" ] ||
         { echo "Landing checkout changed branch. Inspect $LAND before committing." >&2; exit 1; }
       staged=0
       git -C "$LAND" diff --cached --quiet HEAD -- || staged=$?
       case "$staged" in
         0) echo "already current" ;;
         1) git -C "$LAND" commit -m "$MSG" || exit 1
            echo "Landed on '$BRANCH' in $LAND ($PROTECTION_SOURCE)." ;;
         *) exit "$staged" ;;
       esac
     fi
   fi
   ```

   On a staged landing the helper prepares a Git transaction for the full
   branch ref at the original base. It checks the selected checkout, applies
   the update with a protected detached checkout, publishes the ref and
   reattaches the checkout to that branch. Overlapping
   edits and untracked or ignored files prevent the checkout. The detached
   commit remains in `$APPLY` on refusal. Use the original step 4 values when
   retrying. If the branch diverged, inspect the saved commit for manual
   integration before removing the staging worktree.

   Fast-forward-merging into local `$DEFAULT` here would be worse than useless
   — the commit would exist only where the operator cannot push it, and
   recovering means exactly the manual cherry-pick-and-reset repo#530
   describes. Skipping straight to a branch avoids ever creating that
   unpushable commit.

   **Pushing the `tooling/…` branch and opening the PR happens only on
   explicit operator confirmation — never automatically:**

   ```bash
   # $BRANCH here is the name re-derived from $WT in step 4 — the actual local
   # branch — so this pushes the right refspec on both worktree paths. Using
   # the requested `tooling/update-…` name on the worktree.sh path would fail
   # with `src refspec … does not match any`, since the branch there is
   # `feature/tooling/update-…`.
   git -C "$WT" push -u origin "$BRANCH"
   gh pr create --head "$BRANCH" --base "$DEFAULT" --title "$MSG" \
     --body "Automated tool bump via /repo:update-tools (Safety Rule 5 carve-out)."
   ```

   This is a **narrow carve-out of Safety Rule 5** ("never push"), scoped to
   the `tooling/…` branch alone, confirmed by the operator each time — not a
   repeal of the rule. Rule 5's prohibition on pushing `$DEFAULT` itself is
   unchanged: nothing in this path ever pushes `$DEFAULT`, protected or not.

4. **Report** the resulting commit (`git -C "$LAND" log --oneline -1`), the
   flagged-set outcome from item 2, which `$LAND_SHAPE` was taken and why
   (`default` / `feature` / `tooling` — on `tooling`, quote
   `$PROTECTION_SOURCE` as the detector set it, e.g. "ruleset rule(s):
   pull_request", and name `$BRANCH`, the branch actually landed on, which
   the `worktree.sh` path `feature/`-prefixes; for Loom, that it was staged
   through `--output` and the primary checkout was not written), and — for
   the two shapes that
   stop at a local commit (`default`, `feature`) — a reminder that it has
   **not** been pushed (run `git push` explicitly to share it). The `tooling`
   shape's PR, once opened, is already shared; report its URL instead of a
   push reminder.
