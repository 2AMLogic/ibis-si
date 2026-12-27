#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
# Claude's registration resolves the main checkout. Use a standalone fixture
# so this also exercises the patch when the script is run from a PR worktree.
fixture="$(mktemp -d "${TMPDIR:-/tmp}/ibis-si-cloud-guard.XXXXXX")"
trap 'rm -rf -- "$fixture"' EXIT
mkdir -p "$fixture"/{.agents,.claude,.loom/scripts}
cp "$repo_root/.agents/hooks.json" "$fixture/.agents/"
cp "$repo_root/.claude/settings.json" "$fixture/.claude/"
cp -R "$repo_root/.loom/hooks" "$repo_root/.loom/config.json" "$fixture/.loom/"
cp -R "$repo_root/.loom/scripts/lib" "$fixture/.loom/scripts/"
cd "$fixture"
git init -q

claude_hook=$(jq -er '.hooks.PreToolUse[] | select(.matcher == "Bash") | .hooks[]
    | .command | select(contains(".loom/hooks/guard-destructive.sh"))' .claude/settings.json)
agy_hook=$(jq -er '.["loom-guards"].PreToolUse[] | select(.matcher == "*")
    | .hooks[].command' .agents/hooks.json)

check_decision() {
    local runtime="$1" engine="$2" expected="$3" command="$4" response="$5"
    if jq -es --arg expected "$expected" '
        (.[0].hookSpecificOutput // .[0] // {}) as $out
        | (($out.permissionDecision // $out.decision // "allow") == $expected)
          and ($expected != "deny" or (($out.permissionDecisionReason // $out.reason // "")
              | test("cloud resource deletion|cloud-delete-ask")))
    ' <<< "$response" >/dev/null; then
        return 0
    fi
    printf '%s (%s): expected %s for %s, got %s\n' \
        "$runtime" "${engine:-default}" "$expected" "$command" "${response:-<empty>}" >&2
    return 1
}

failures=0
for engine in '' bash; do
    hook_env=(env -i "PATH=$PATH" "HOME=$HOME" LOOM_CONFIG_DEFAULTS_FILE= "LOOM_GUARD_ENGINE=$engine"
        "LOOM_DAEMON_SELF_BIN=${LOOM_DAEMON_SELF_BIN:-loom-daemon}")
    while IFS=$'\t' read -r expected command; do
        # The cloud commands are JSON fixture data. Only the registered hooks run.
        claude_event=$(jq -nc --arg cwd "$fixture" --arg cmd "$command" \
            '{hook_event_name: "PreToolUse", tool_name: "Bash", cwd: $cwd, tool_input: {command: $cmd}}')
        response=$("${hook_env[@]}" "CLAUDE_PROJECT_DIR=$fixture" bash -c "$claude_hook" <<< "$claude_event")
        check_decision Claude "$engine" "$expected" "$command" "$response" || failures=$((failures + 1))

        agy_event=$(jq -nc --arg cwd "$fixture" --arg cmd "$command" \
            '{hookEventName: "PreToolUse", cwd: $cwd, toolCall: {name: "run_command", args: {CommandLine: $cmd}}}')
        response=$(cd .agents && "${hook_env[@]}" bash -c "$agy_hook" <<< "$agy_event")
        check_decision Antigravity "$engine" "$expected" "$command" "$response" || failures=$((failures + 1))
    done <<'CASES'
deny	az group delete --name fixture --yes
deny	gcloud compute instances delete fixture --quiet
deny	git status && env CLOUDSDK_CORE_DISABLE_PROMPTS=1 gcloud compute instances delete fixture --quiet
allow	git status
allow	az group show --name fixture
allow	gcloud compute instances list
allow	printf '%s\n' 'gcloud compute instances delete fixture'
CASES
done

if ((failures > 0)); then
    exit 1
fi
printf 'Cloud deletion policy passed through the registered Claude and Antigravity hooks.\n'
