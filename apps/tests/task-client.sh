#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

set -euo pipefail
export PYTHONDONTWRITEBYTECODE=1
archives=()
console_only=false
if [[ $# == 2 && ( $1 == --build-only || $1 == --console-only ) ]]; then
    if [[ $1 == --console-only ]]; then console_only=true; fi
    output=$(realpath -m -- "$2")
elif [[ $# == 4 ]]; then
    archives=("$(realpath -- "$1")")
    export ONBOARD_TASK_RUNTIME ONBOARD_TASK_FIXTURE_WASM
    ONBOARD_TASK_RUNTIME=$(realpath -- "$2")
    ONBOARD_TASK_FIXTURE_WASM=$(realpath -- "$3")
    output=$(realpath -m -- "$4")
else
    echo 'Usage: tests/task-client.sh --build-only|--console-only <output-directory> | <skill-sdk.crate> <read-only-fixture-host> <observation_skill_fixture.wasm> <output-directory>' >&2
    exit 1
fi
mkdir -- "$output"
# shellcheck source=../build/application.sh
source "$(dirname -- "$0")/../build/application.sh"
work=$(realpath "$(mktemp -d "${TMPDIR:-/tmp}/onboard-task-client.XXXXXX")")
trap 'rm -rf -- "$work"' EXIT

build_binary() (
    select_application "$1"
    evidence=$2
    stage="$work/$app_package"
    mkdir -- "$stage"
    prepare_application "$stage" "${archives[@]}"
    run_stage_cargo "$stage" clippy --locked --offline --all-targets -- -D warnings
    build_stage_release "$stage"
    run_stage_cargo "$stage" tree --locked --offline --prefix none -p "$app_package" > "$output/$evidence"
    install -m755 "$stage/target/release/$app_package" "$output/"
    sha256sum "$output/$app_package" >> "$output/SHA256SUMS"
    if [[ $app_package == onboard-console ]]; then
        run_stage_cargo "$stage" test --locked --offline --all-targets -p onboard-console
    fi
    if [[ $app_package == onboard-task ]]; then
        run_stage_cargo "$stage" test --locked --offline --all-targets -p onboard-task-query
    fi
    if [[ $app_package == onboard-task && ${#archives[@]} != 0 ]]; then
        export ONBOARD_CONSOLE_PROBE="$app_root/tests/console-browser.mjs"
        export ONBOARD_CONSOLE_EVIDENCE="$output"
        export ONBOARD_TASK_CONSOLE="$output/onboard-console"
        run_stage_cargo "$stage" test --locked --offline --release -p "$app_package" \
            --test read_only -- --ignored --nocapture
        sha256sum "$ONBOARD_TASK_RUNTIME" "$ONBOARD_TASK_FIXTURE_WASM" >> "$output/SHA256SUMS"
    fi
)

build_binary console console-dependencies.txt
printf '<robot name="fixture"/>\n' > "$work/robot.urdf"
touch "$work/robot.stl"
cat > "$work/preview.json" <<'JSON'
{"urdf":"robot.urdf","meshes":["robot.stl"],"binding":"fixture","joints":{}}
JSON
cat > "$work/console-unconfigured.json" <<'JSON'
{"version":1,"listen":"127.0.0.1:0","io_timeout_ms":1000,"http_workers":3}
JSON
cat > "$work/console-preview.json" <<JSON
{"version":1,"listen":"127.0.0.1:0","io_timeout_ms":1000,"http_workers":3,"media":{"robot_preview":"$work/preview.json"}}
JSON
cat > "$work/console-bad-preview.json" <<JSON
{"version":1,"listen":"127.0.0.1:0","io_timeout_ms":1000,"http_workers":3,"media":{"robot_preview":"$work/robot.urdf"}}
JSON
"$output/onboard-console" check-config --config "$work/console-unconfigured.json" > "$output/preview-unconfigured.json"
"$output/onboard-console" check-config --config "$work/console-preview.json" > "$output/preview-configured.json"
if "$output/onboard-console" check-config --config "$work/console-bad-preview.json" > "$output/preview-rejected.json" 2> "$output/preview-rejected.stderr"; then
    echo 'Console qualification accepted a URDF as its preview manifest' >&2
    exit 1
fi
grep -Fq 'Read installed robot preview manifest' "$output/preview-rejected.stderr"

cat > "$work/task-only-motion.json" <<'JSON'
[
  {
    "id": "bipedal_to_quadrupedal",
    "method_id": "bipedal_to_quadrupedal",
    "entry_id": "bipedal_to_quadrupedal",
    "control_mode": "bipedal_to_quadrupedal",
    "binding_id": "fixture-binding",
    "library_sha256": "0000000000000000000000000000000000000000000000000000000000000000",
    "contract_id": "bipedal_to_quadrupedal",
    "method_version": "1",
    "goal": "Bipedal to Quadrupedal",
    "object": "fixture",
    "command": { "kind": "manual_transition" }
  }
]
JSON
cat > "$work/console-motion.json" <<JSON
{
  "version": 1,
  "listen": "127.0.0.1:0",
  "io_timeout_ms": 1000,
  "http_workers": 3,
  "control": { "idle_timeout_ms": 3000 },
  "task": {
    "socket": "$work/task.sock",
    "motion_actions": "$work/task-only-motion.json"
  }
}
JSON
"$output/onboard-console" check-config --motion --config "$work/console-motion.json" \
    > "$output/task-only-motion.json"
expected_console_deps=$(printf '%s\n' \
    onboard-console \
    onboard-hardware-sdk \
    onboard-operator-client \
    onboard-realtime-wire \
    onboard-robot-control-sdk \
    onboard-skill-execution-sdk \
    onboard-task-api \
    onboard-task-query)
actual_console_deps=$(awk '$1 ~ /^onboard-/ {print $1}' "$output/console-dependencies.txt" | sort -u)
if [[ $actual_console_deps != "$expected_console_deps" ]]; then
    echo "Unexpected first-party Console dependencies:" >&2
    printf '%s\n' "$actual_console_deps" >&2
    exit 1
fi
if [[ $console_only == false ]]; then
    build_binary task dependencies.txt
fi
sort -u "$work"/*/provider.sha256 >> "$output/SHA256SUMS"
