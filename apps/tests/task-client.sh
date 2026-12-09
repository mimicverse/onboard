#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

set -euo pipefail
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
source "$(dirname -- "$0")/../build/application.sh"
work=$(realpath "$(mktemp -d "${TMPDIR:-/tmp}/onboard-task-client.XXXXXX")")
trap 'rm -rf -- "$work"' EXIT

build_binary() (
    select_application "$1"
    evidence=$2
    stage="$work/$app_package"
    mkdir -- "$stage"
    prepare_application "$stage" "${archives[@]}"
    export CARGO_TARGET_DIR="$stage/target"
    export CARGO_ENCODED_RUSTFLAGS
    CARGO_ENCODED_RUSTFLAGS=$(IFS=$'\x1f'; printf '%s' "${app_remap[*]}")
    cargo_cmd=(application_cargo --config "$stage/cargo.toml")
    application_cargo clippy --config "$stage/cargo.toml" --locked --offline --all-targets -- -D warnings
    "${cargo_cmd[@]}" build --locked --offline --release -p "$app_package"
    "${cargo_cmd[@]}" tree --locked --offline -p "$app_package" > "$output/$evidence"
    install -m755 "$CARGO_TARGET_DIR/release/$app_package" "$output/"
    sha256sum "$output/$app_package" >> "$output/SHA256SUMS"
    if [[ $app_package == onboard-console ]]; then
        "${cargo_cmd[@]}" test --locked --offline -p onboard-console
    fi
    if [[ $app_package == onboard-task ]]; then
        "${cargo_cmd[@]}" test --locked --offline -p onboard-task-query
    fi
    if [[ $app_package == onboard-task && ${#archives[@]} != 0 ]]; then
        export ONBOARD_CONSOLE_PROBE="$app_root/tests/console-browser.mjs"
        export ONBOARD_CONSOLE_EVIDENCE="$output"
        export ONBOARD_TASK_CONSOLE="$output/onboard-console"
        "${cargo_cmd[@]}" test --locked --offline --release -p "$app_package" \
            --test read_only -- --ignored --nocapture
        sha256sum "$ONBOARD_TASK_RUNTIME" "$ONBOARD_TASK_FIXTURE_WASM" >> "$output/SHA256SUMS"
    fi
)

build_binary console console-dependencies.txt
console_check=("$output/onboard-console" check-config 127.0.0.1:0 1000 --http-workers 3)
printf '<robot name="fixture"/>\n' > "$work/robot.urdf"
touch "$work/robot.stl"
cat > "$work/preview.json" <<'JSON'
{"urdf":"robot.urdf","meshes":["robot.stl"],"binding":"fixture","joints":{}}
JSON
"${console_check[@]}" > "$output/preview-unconfigured.json"
"${console_check[@]}" --robot-preview "$work/preview.json" > "$output/preview-configured.json"
if "${console_check[@]}" --robot-preview "$work/robot.urdf" > "$output/preview-rejected.json" 2> "$output/preview-rejected.stderr"; then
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
"$output/onboard-console" check-config --motion 127.0.0.1:0 "$work/task.sock" 1000 \
    --http-workers 3 --control-idle-ms 3000 --motion-actions "$work/task-only-motion.json" \
    > "$output/task-only-motion.json"
if ! grep -Eq 'onboard-robot-control-sdk v' "$output/console-dependencies.txt" ||
    ! grep -Eq 'onboard-task-api v' "$output/console-dependencies.txt" ||
    ! grep -Eq 'onboard-skill-execution-sdk v' "$output/console-dependencies.txt" ||
    grep -Eq 'onboard-(robot-control-(core|runtime|operator|walk|teaching)|task v)' "$output/console-dependencies.txt"; then
    echo 'The Console build must use the public Control and Skill SDKs and the Task API' >&2
    exit 1
fi
if [[ $console_only == false ]]; then
    build_binary task dependencies.txt
fi
sort -u "$work"/*/provider.sha256 >> "$output/SHA256SUMS"
