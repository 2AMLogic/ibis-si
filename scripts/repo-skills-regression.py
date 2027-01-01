#!/usr/bin/env python3
"""Run the installed Repo Skills landing and prune recipes in disposable repositories."""
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import tempfile
import textwrap
import unittest


ROOT = Path(__file__).resolve().parents[1]
GUIDES = ROOT / ".claude/skills/repo/references"
REF_HELPER = Path("scripts/repo-skills-refs.py")


def block(guide, needle):
    matches = re.findall(r"^ *```bash\n(.*?)^ *```", (GUIDES / guide).read_text(), re.S | re.M)
    return next(textwrap.dedent(code) for code in matches if needle in code)


STAGE = block("update-tools-landing.md", "<exact quoted path arguments from the apply>")
LAND = block("update-tools-landing.md", "python3 scripts/repo-skills-refs.py land")
PRUNE = block("branches-deletion.md", "keep_branch()")


class Recipes(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        # The guides compare physical paths; TMPDIR may be a symlink.
        self.root = Path(tmp.name).resolve()
        self.repo = self.root / "primary"
        self.land = self.root / "tooling"
        self.apply = self.root / "update-tools-loom-fixture" / "worktree"
        self.repo.mkdir()
        self.apply.parent.mkdir()
        self.env = {
            **os.environ, "GIT_CONFIG_GLOBAL": os.devnull, "GIT_CONFIG_NOSYSTEM": "1",
            "GIT_AUTHOR_NAME": "fixture", "GIT_AUTHOR_EMAIL": "fixture@example.org",
            "GIT_COMMITTER_NAME": "fixture", "GIT_COMMITTER_EMAIL": "fixture@example.org",
            "LAND": str(self.land), "APPLY": str(self.apply), "LAND_SHAPE": "tooling",
            "BRANCH": "tooling/update", "MSG": "chore(loom): resync installed Loom to v1.0.0",
            "PROTECTION_SOURCE": "fixture",
        }
        self.git(self.repo, "init", "-qb", "main")
        (self.repo / REF_HELPER).parent.mkdir()
        shutil.copy(ROOT / REF_HELPER, self.repo / REF_HELPER)
        (self.repo / "tracked").write_text("original\n")
        (self.repo / ".gitignore").write_text("ignored\n")
        self.git(self.repo, "add", ".")
        self.git(self.repo, "commit", "-qm", "base")
        self.base = self.git(self.repo, "rev-parse", "HEAD")
        self.env["LAND_BASE"] = self.base
        self.git(self.repo, "worktree", "add", "-qb", "tooling/update", self.land)
        self.git(self.repo, "branch", "topic")

    def command(self, cwd, *args, expected=0, **kwargs):
        result = subprocess.run(args, cwd=cwd, env=self.env, text=True,
                                capture_output=True, timeout=40, **kwargs)
        self.assertEqual(result.returncode, expected, result.stdout + result.stderr)
        return result.stdout.rstrip("\n")

    def git(self, cwd, *args):
        return self.command(cwd, "git", *args)

    def bash(self, code, **kwargs):
        return self.command(self.repo, "bash", "-c", code, **kwargs)

    def staging(self):
        self.git(self.repo, "worktree", "add", "-q", "--detach", self.apply, self.base)

    def stage_fixture_update(self, path="tracked"):
        self.staging()
        (self.apply / path).write_text("updated\n")
        self.git(self.apply, "add", "-f", "--", path)

    def test_conflict_and_retry(self):
        self.stage_fixture_update()
        (self.land / "tracked").write_text("my edit\n")
        self.bash(LAND, expected=1)
        update = self.git(self.apply, "rev-parse", "HEAD")
        self.assertNotEqual(update, self.base)
        self.bash(LAND, expected=1)
        self.assertEqual(self.git(self.apply, "rev-parse", "HEAD"), update)
        self.assertEqual(self.git(self.land, "rev-parse", "HEAD"), self.base)
        self.assertEqual((self.land / "tracked").read_text(), "my edit\n")
        self.git(self.land, "restore", "--", "tracked")
        self.bash(LAND)
        self.assertEqual(self.git(self.land, "rev-parse", "HEAD"), update)
        self.assertEqual(self.git(self.land, "status", "--porcelain"), "")
        self.assertFalse(self.apply.exists())

    def test_ignored_overlap(self):
        self.stage_fixture_update("ignored")
        (self.land / "ignored").write_text("private\n")
        self.bash(LAND, expected=1)
        self.assertEqual((self.land / "ignored").read_text(), "private\n")
        self.assertEqual(self.git(self.land, "rev-parse", "HEAD"), self.base)

    def test_switch_before_commit(self):
        self.stage_fixture_update()
        self.git(self.land, "switch", "topic")
        self.bash(LAND, expected=1)
        self.assertEqual(self.git(self.apply, "rev-parse", "HEAD"), self.base)
        self.assertEqual(self.git(self.apply, "diff", "--cached", "--name-only"), "tracked")
        self.assertEqual(self.git(self.land, "status", "--porcelain"), "")

    def test_switch_during_commit(self):
        self.stage_fixture_update()
        hook = self.repo / ".git/hooks/pre-commit"
        hook.write_text('#!/bin/sh\nunset $(git rev-parse --local-env-vars)\ngit -C "$LAND" switch topic\n')
        hook.chmod(0o755)
        self.bash(LAND, expected=1)
        self.assertNotEqual(self.git(self.apply, "rev-parse", "HEAD"), self.base)
        self.assertEqual(self.git(self.land, "branch", "--show-current"), "topic")
        for branch in ("topic", "tooling/update"):
            self.assertEqual(self.git(self.repo, "rev-parse", branch), self.base)
        self.assertEqual(self.git(self.land, "status", "--porcelain"), "")

    def test_moved_base_and_empty_index(self):
        self.staging()
        self.assertIn("already current", self.bash(LAND))
        self.assertFalse(self.apply.exists())
        self.apply.parent.mkdir()
        self.stage_fixture_update()
        self.git(self.land, "commit", "-qm", "intervening work", "--allow-empty")
        advanced = self.git(self.land, "rev-parse", "HEAD")
        self.bash(LAND, expected=1)
        self.assertEqual(self.git(self.land, "rev-parse", "HEAD"), advanced)
        self.assertEqual(self.git(self.land, "status", "--porcelain"), "")
        self.assertTrue(self.apply.exists())

    def test_hook_switches_destination_during_publication(self):
        self.stage_fixture_update()
        hook = self.repo / ".git/hooks/post-checkout"
        hook.write_text(
            '#!/bin/sh\n'
            'if [ "$PWD" = "$LAND" ] && ! git symbolic-ref -q HEAD >/dev/null; then\n'
            '  git switch topic || exit 1\n'
            'fi\n')
        hook.chmod(0o755)
        self.bash(LAND, expected=1)
        self.assertEqual(self.git(self.land, "branch", "--show-current"), "topic")
        self.assertEqual(self.git(self.land, "rev-parse", "HEAD"), self.base)
        self.assertEqual(self.git(self.land, "rev-parse", "tooling/update"), self.base)
        self.assertEqual(self.git(self.land, "status", "--porcelain"), "")
        self.assertNotEqual(self.git(self.apply, "rev-parse", "HEAD"), self.base)

    def test_direct_footprint(self):
        self.env["APPLY"] = str(self.land)
        pre = block("update-tools-landing.md", "sort > /tmp/update-tools-pre.txt")
        stage = block("update-tools-landing.md", "--pathspec-from-file=")
        prefix = str(self.root / "snapshot-")
        (self.land / "existing").write_text("operator's file")
        self.bash(pre.replace("/tmp/update-tools-", prefix))
        (self.land / 'new [file] "1".txt').write_text("installer output")
        self.bash(stage.replace("/tmp/update-tools-", prefix))
        self.bash(LAND)
        paths = self.git(self.land, "ls-tree", "-rz", "--name-only", "HEAD").split("\0")
        self.assertIn('new [file] "1".txt', paths)
        self.assertNotIn("existing", paths)
        self.assertIn("already current", self.bash(LAND))

    def test_resync_footprint(self):
        (self.repo / ".loom").mkdir()  # The resync locates the primary installation.
        retired = ".loom/docs/old guide.md"
        (self.land / retired).parent.mkdir(parents=True)
        (self.land / retired).write_text("retired\n")
        (self.land / ".loom/install-metadata.json").write_text(json.dumps({
            "loom_version": "0.0.0", "loom_commit": "old", "installed_files": []}))
        self.git(self.land, "add", ".loom")
        self.git(self.land, "commit", "-qm", "chore: install Loom v0.0.0")
        self.env["LAND_BASE"] = self.git(self.land, "rev-parse", "HEAD")
        source = self.root / "source"
        (source / "defaults/scripts").mkdir(parents=True)
        (source / "defaults/.loom-retired.list").write_text("docs/old guide.md\n")
        (source / "defaults/scripts/shipped.sh").write_text("new\n")
        (source / "package.json").write_text('{"version":"1.0.0"}\n')
        self.git(source, "init", "-qb", "main")
        self.git(source, "add", ".")
        self.git(source, "commit", "-qm", "source")
        hook = self.repo / ".git/hooks/post-checkout"
        hook.write_text("#!/bin/sh\necho note > consumer-note.txt\n")
        hook.chmod(0o755)
        output = self.command(self.land, "bash", ROOT / ".loom/scripts/resync-installed.sh",
                              "--source", source, "--output", self.apply, "--base", self.env["LAND_BASE"])
        output = re.sub(r"\x1b\[[0-9;]*m", "", output)
        recipe, = re.findall(r"^\s*git --literal-pathspecs add -- (.+)$", output, re.M)
        stage = STAGE.replace("<exact quoted path arguments from the apply>", recipe)
        self.git(self.apply, "add", "--", "consumer-note.txt")
        self.bash(stage, expected=1)
        self.assertEqual(self.git(self.apply, "diff", "--cached", "--name-only"), "consumer-note.txt")
        self.git(self.apply, "restore", "--staged", "--", "consumer-note.txt")
        self.bash(stage)
        paths = self.git(self.apply, "diff", "--cached", "--name-status").splitlines()
        self.assertIn("D\t" + retired, paths)
        self.assertIn("M\t.loom/install-metadata.json", paths)
        self.assertNotIn("consumer-note.txt", "\n".join(paths))
        self.bash(LAND, expected=1)  # Landed, but keep the hook's file.
        self.assertEqual(self.git(self.land, "rev-parse", "HEAD"), self.git(self.apply, "rev-parse", "HEAD"))
        self.assertEqual((self.apply / "consumer-note.txt").read_text(), "note\n")
        self.assertNotIn("consumer-note.txt", self.git(self.land, "ls-tree", "-r", "--name-only", "HEAD").splitlines())

    def prune(self, name, sha=None):
        return ("branch=" + shlex.quote(name) + "\n" +
                PRUNE.replace("<branch-sha>", sha or self.base).replace("<delete-flag>", "-d"))

    def test_prune_guards_and_deletion(self):
        self.env["REPO_PRUNE_WORKTREE_SCOPE"] = str(self.repo / ".git")
        self.git(self.repo, "config", "branch.topic.description", "old topic")
        command = self.prune("topic")
        hooks = json.loads((ROOT / ".claude/settings.json").read_text())["hooks"]["PreToolUse"]
        claude = next(group for group in hooks if group["matcher"] == "Bash")
        self.env["CLAUDE_PROJECT_DIR"] = str(ROOT)
        self.env["LOOM_PROJECT_ROOT"] = str(ROOT)
        payload = {"hook_event_name": "PreToolUse", "cwd": str(self.repo), "tool_name": "Bash",
                   "tool_input": {"command": command}}
        for hook in claude["hooks"]:
            output = self.command(self.repo, "bash", "-c", hook["command"], input=json.dumps(payload))
            reply = json.loads(output or "{}")
            decision = reply.get("hookSpecificOutput", {}).get("permissionDecision", reply.get("decision"))
            self.assertIn(decision, (None, "allow"), output)
        groups = json.loads((ROOT / ".agents/hooks.json").read_text())
        agy = {"hookEventName": "PreToolUse", "cwd": str(self.repo),
               "toolCall": {"name": "run_command", "args": {"CommandLine": command}}}
        for group in groups.values():
            for match in group.get("PreToolUse", []):
                for hook in match["hooks"]:
                    output = self.command(self.repo, "bash", ROOT / ".agents" / hook["command"],
                                          input=json.dumps(agy))
                    self.assertEqual(json.loads(output)["decision"], "allow", output)
        self.assertIn("DELETED topic", self.bash(command))
        self.assertEqual(self.git(self.repo, "branch", "--list", "topic"), "")
        self.command(self.repo, "git", "config", "--get", "branch.topic.description", expected=1)
        self.assertFalse(list((self.repo / ".git").rglob("*.lock")))

    def test_prune_reports_remaining_config(self):
        self.env["REPO_PRUNE_WORKTREE_SCOPE"] = str(self.repo / ".git")
        extra = self.root / "extra-config"
        extra.write_text('[branch "topic"]\n  description = preserved\n')
        self.git(self.repo, "config", "--add", "include.path", str(extra))
        self.bash(self.prune("topic"), expected=2)
        self.assertEqual(self.git(self.repo, "branch", "--list", "topic"), "")
        self.assertEqual(self.git(self.repo, "config", "branch.topic.description"), "preserved")
        self.assertFalse(list((self.repo / ".git").rglob("*.lock")))

    def test_prune_guards_keep_branch(self):
        self.bash(self.prune("topic"), expected=1)
        self.env["REPO_PRUNE_WORKTREE_SCOPE"] = str(self.repo / ".git")
        self.bash(self.prune("tooling/update"), expected=1)
        self.bash(self.prune("topic", "0" * len(self.base)), expected=1)
        lock = self.repo / ".git/config.lock"
        lock.write_text("owned by another writer")
        self.bash(self.prune("topic"), expected=1)
        self.assertEqual(lock.read_text(), "owned by another writer")
        self.assertEqual(self.git(self.repo, "rev-parse", "topic"), self.base)
        self.assertEqual(self.git(self.land, "branch", "--show-current"), "tooling/update")


if __name__ == "__main__":
    unittest.main()
