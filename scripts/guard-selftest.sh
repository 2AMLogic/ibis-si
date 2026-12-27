#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
# Claude's registration resolves the main checkout. Use a standalone fixture
# so this also exercises the patch when the script is run from a PR worktree.
fixture="$(mktemp -d "${TMPDIR:-/tmp}/ibis-si-guard.XXXXXX")"
trap 'rm -rf -- "$fixture"' EXIT
mkdir -p "$fixture/main"/{.agents,.claude,.loom/scripts}
cd "$fixture/main"
git init -qb main
git config user.name Fixture
git config user.email fixture@example.invalid
git config commit.gpgSign false
cp "$repo_root/.agents/hooks.json" .agents/
cp "$repo_root/.claude/settings.json" .claude/
cp -R "$repo_root/.loom/hooks" .loom/
cp -R "$repo_root/.loom/scripts/lib" .loom/scripts/
# An existing feature checkout still has the configuration from before the bump.
jq 'del(.guards)' "$repo_root/.loom/config.json" > .loom/config.json
git add .agents .claude .loom
git commit -qm baseline
git worktree add -q -b feature "$fixture/linked"
cp "$repo_root/.loom/config.json" .loom/config.json
git commit -qm 'Set repository guard policy' -- .loom/config.json

claude_hook=$(jq -er '.hooks.PreToolUse[] | select(.matcher == "Bash") | .hooks[]
    | .command | select(contains(".loom/hooks/guard-destructive.sh"))' .claude/settings.json)
agy_hook=$(jq -er '.["loom-guards"].PreToolUse[] | select(.matcher == "*")
    | .hooks[].command' .agents/hooks.json)

check_decision() {
    local context="$1" expected="$2" command="$3" response="$4"
    if jq -es --arg expected "$expected" --arg command "$command" '
        (.[0].hookSpecificOutput // .[0] // {}) as $out
        | ($out.permissionDecisionReason // $out.reason // "") as $reason
        | (($out.permissionDecision // $out.decision // "allow") == $expected)
          and ($expected != "deny" or ($reason | test("cloud resource deletion|cloud-delete-ask|docker")))
          and ($expected != "ask" or ($reason | contains($command)))
    ' <<< "$response" >/dev/null; then
        return 0
    fi
    printf '%s: expected %s for %s, got %s\n' "$context" "$expected" "$command" "${response:-<empty>}" >&2
    return 1
}

check_checkout() {
    local checkout=$1 expected command claude_event agy_event response
    local context="${checkout##*/}"
    while IFS=$'\t' read -r expected command; do
        # The commands are JSON fixture data. Only the registered hooks run.
        claude_event=$(jq -nc --arg cwd "$checkout" --arg cmd "$command" \
            '{hook_event_name: "PreToolUse", tool_name: "Bash", cwd: $cwd, tool_input: {command: $cmd}}')
        response=$(cd "$checkout" && "${hook_env[@]}" "CLAUDE_PROJECT_DIR=$checkout" bash -c "$claude_hook" <<< "$claude_event")
        check_decision "Claude ($context)" "$expected" "$command" "$response" || failures=$((failures + 1))

        agy_event=$(jq -nc --arg cwd "$checkout" --arg cmd "$command" \
            '{hookEventName: "PreToolUse", cwd: $cwd, toolCall: {name: "run_command", args: {CommandLine: $cmd}}}')
        response=$(cd "$checkout/.agents" && "${hook_env[@]}" bash -c "$agy_hook" <<< "$agy_event")
        check_decision "Antigravity ($context)" "$expected" "$command" "$response" || failures=$((failures + 1))
    done <<'CASES'
ask	git restore .
ask	git checkout .
ask	git clean -fd
ask	git reset --hard
ask	gh release delete v1 --yes
ask	kubectl delete pod fixture
ask	sky down fixture
ask	cat ~/.aws/credentials
ask	printenv AWS_SECRET_ACCESS_KEY
ask	systemctl stop nginx
ask	aws iam delete-user --user-name fixture
ask	aws ec2 terminate-instances --instance-ids i-fixture
ask	aws s3 rm s3://fixture/key
ask	docker rmi fixture
deny	docker system prune -af
deny	az group delete --name fixture --yes
deny	gcloud compute instances delete fixture --quiet
deny	git status && env CLOUDSDK_CORE_DISABLE_PROMPTS=1 gcloud compute instances delete fixture --quiet
allow	git status
allow	git clean -n
allow	gh release view v1
allow	kubectl get pods
allow	aws ec2 describe-instances
allow	docker images
allow	az group show --name fixture
allow	gcloud compute instances list
allow	printf '%s\n' 'gcloud compute instances delete fixture'
CASES
}

# A stand-in for loom-daemon whose Rust guard allows everything. The repository
# policy selects the Bash guard, so no decision below may come from this stub.
printf '#!/bin/sh\nexit 10\n' > "$fixture/allow-all-daemon"
chmod +x "$fixture/allow-all-daemon"
hook_env=(env -i "PATH=$PATH" "HOME=$HOME" LOOM_CONFIG_DEFAULTS_FILE=
    "LOOM_DAEMON_SELF_BIN=$fixture/allow-all-daemon")

failures=0
check_checkout "$fixture/main"
check_checkout "$fixture/linked"

if ((failures > 0)); then
    exit 1
fi
printf 'Guard decisions passed in both checkouts through the Claude and Antigravity hooks.\n'
