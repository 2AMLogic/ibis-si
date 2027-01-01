#!/usr/bin/env python3
"""Git transactions used by this repository's Repo Skills landing and prune guides."""

import argparse
from contextlib import contextmanager
import errno
import os
from pathlib import Path
import subprocess
import sys


def git(*args):
    return subprocess.check_output(["git", *args])


@contextmanager
def prepared_ref(command, reason, cwd=None):
    """Keep Git's ref locks until the caller finishes its dependent operation."""
    with subprocess.Popen(
        ["git", "update-ref", "-m", reason, "--stdin"],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, cwd=cwd,
    ) as proc:
        def exchange(request, response):
            proc.stdin.write(request + b"\n")
            proc.stdin.flush()
            if proc.stdout.readline() != response + b": ok\n":
                raise RuntimeError("git update-ref refused " + os.fsdecode(response))

        try:
            exchange(b"start", b"start")
            exchange(b"option no-deref\n" + command + b"\nprepare", b"prepare")
            yield
            exchange(b"commit", b"commit")
        finally:
            # EOF aborts a prepared but uncommitted transaction.
            proc.stdin.close()
            proc.wait()
        if proc.returncode:
            raise subprocess.CalledProcessError(proc.returncode, proc.args)


def symbolic_head(cwd):
    result = subprocess.run(["git", "-C", cwd, "symbolic-ref", "-q", "HEAD"], stdout=subprocess.PIPE)
    if result.returncode == 1:
        return None
    result.check_returncode()
    return result.stdout.rstrip(b"\n")


def checked_out(ref):
    if symbolic_head(".") != ref:
        raise ValueError("the landing checkout changed branch")


def publish(staging, ref, base, update):
    if git("rev-list", "--parents", "-n1", update).split() != [update, base]:
        raise ValueError("the staged commit must be a single commit on the selected base")

    # Preparing from the detached staging checkout locks the selected branch
    # at base, without locking the landing checkout's HEAD. Git itself checks
    # out the new tree so the index, tracked edits and ignored files are
    # handled together. No checkout command moves a branch tip.
    tx = b"update " + ref + b" " + update + b" " + base
    switching = False
    try:
        with prepared_ref(tx, "land reviewed resync", cwd=staging):
            checked_out(ref)
            switching = True
            git("switch", "--no-overwrite-ignore", "--detach", update)
            if symbolic_head(".") is not None or git("rev-parse", "HEAD").strip() != update:
                raise ValueError("landing checkout moved during checkout")
    finally:
        # A hook can fail after switch has already detached. Reattach only
        # our detached checkout, whether the transaction committed or aborted.
        if switching and symbolic_head(".") is None and git("rev-parse", "HEAD").strip() == update:
            git("switch", "--no-overwrite-ignore", "--", ref[len(b"refs/heads/"):])
    checked_out(ref)


def common_dir(cwd):
    path = git("-C", cwd, "rev-parse", "--path-format=absolute", "--git-common-dir")
    return Path(os.fsdecode(path.rstrip(b"\n"))).resolve()


def check_staging_head(staging, update):
    if symbolic_head(staging) is not None or git("-C", staging, "rev-parse", "HEAD").strip() != update:
        raise ValueError("staging checkout moved")


def land(args, ref):
    staging = Path(args.staging).resolve(strict=True)
    top = git("-C", staging, "rev-parse", "--show-toplevel").rstrip(b"\n")
    common = common_dir(".")
    if os.fsencode(staging) != top or common_dir(staging) != common or symbolic_head(staging) is not None:
        raise ValueError("expected a detached staging worktree of the landing repository")
    base = git("rev-parse", "--verify", "--end-of-options", args.base + "^{commit}").strip()
    if base != os.fsencode(args.base):
        raise ValueError("use the full original staging base SHA")
    checked_out(ref)
    update = git("-C", staging, "rev-parse", "HEAD").strip()
    diff = subprocess.run(["git", "-C", staging, "diff", "--cached", "--quiet",
                           "--no-ext-diff", "--ignore-submodules=none", "HEAD", "--"])
    if diff.returncode == 1:
        if update != base:
            raise ValueError("inspect the extra staged changes on the saved update")
        git("-C", staging, "commit", "-m", args.message)
        update = git("-C", staging, "rev-parse", "HEAD").strip()
    else:
        diff.check_returncode()  # A clean index can also mean a retry.

    writer_lock = common / "repo-worktree-write.lock"
    writer_lock.mkdir()
    try:
        checked_out(ref)
        check_staging_head(staging, update)
        tip = git("rev-parse", "--verify", ref).strip()
        contains = subprocess.run(["git", "merge-base", "--is-ancestor", update, tip])
        if contains.returncode == 1:
            publish(staging, ref, base, update)
            tip = update
        else:
            contains.check_returncode()

        # The target must still contain the commit when the only staging
        # checkout is removed, including the empty-index and already-landed paths.
        with prepared_ref(b"verify " + ref + b" " + tip, "verify resync before cleanup"):
            check_staging_head(staging, update)
            if git("-C", staging, "status", "--porcelain", "--untracked-files=all", "--ignored"):
                raise ValueError("selected branch contains the commit; staging checkout still holds local files")
            git("-c", "status.showUntrackedFiles=all", "worktree", "remove", staging)
    finally:
        writer_lock.rmdir()

    # --output was given the worktree path inside a private mktemp parent.
    if staging.name == "worktree" and staging.parent.name.startswith("update-tools-loom-"):
        try:
            staging.parent.rmdir()
        except OSError as error:
            if error.errno != errno.ENOTEMPTY:
                print(f"Could not remove staging parent {staging.parent}: {error}", file=sys.stderr)
    result = "already current" if update == base else "landed"
    print(f"{result} on {args.branch} at {os.fsdecode(update)}")


def clean_config(args, ref):
    section = os.fsencode("branch." + args.branch)
    with prepared_ref(b"verify " + ref, "verify pruned branch is still absent"):
        keys = git("config", "--local", "--no-includes", "-z", "--name-only", "--list")
        if any(key.rpartition(b".")[0] == section for key in keys.split(b"\0")):
            git("config", "--local", "--remove-section", "branch." + args.branch)

        for gitdir in args.gitdirs:
            # With -z, --show-scope emits alternating scope and key fields.
            fields = git("--git-dir=" + gitdir, "config", "--includes", "--show-scope",
                         "-z", "--name-only", "--list").split(b"\0")
            for scope, key in zip(fields[::2], fields[1::2]):
                if scope in (b"local", b"worktree") and key.rpartition(b".")[0] == section:
                    raise RuntimeError("branch settings remain in " + gitdir)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="operation", required=True)
    landing = commands.add_parser("land")
    landing.add_argument("branch")
    landing.add_argument("base")
    landing.add_argument("staging")
    landing.add_argument("message")
    cleanup = commands.add_parser("clean-config")
    cleanup.add_argument("branch")
    cleanup.add_argument("gitdirs", nargs="+")
    args = parser.parse_args()
    ref = os.fsencode("refs/heads/" + args.branch)
    git("check-ref-format", ref)
    if args.operation == "land":
        land(args, ref)
    else:
        clean_config(args, ref)


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
