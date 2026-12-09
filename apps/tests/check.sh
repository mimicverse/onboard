#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

set -euo pipefail
source "$(dirname -- "$0")/../build/application.sh"
cd "$app_root"

while IFS= read -r -d '' path; do
    if [[ ${path##*/} == LICENSE ]]; then
        continue
    fi
    notice=$path
    if [[ -f $path.license ]]; then notice=$path.license; fi
    if ! grep -q 'SPDX-FileCopyrightText: [0-9]\{4\} mimicverse\.ai' "$notice" ||
        ! grep -qF 'SPDX-License-Identifier: GPL-3.0-only' "$notice"; then
        echo "Missing first-party SPDX notice: $path" >&2
        exit 1
    fi
done < <(git ls-files -z -- .)

for product in task console recorder realtime-relay; do
    select_application "$product"
    cargo "+$app_toolchain" fmt --manifest-path "$app_directory/Cargo.toml" --all --check
done

if [[ -n ${APPLICATION_CHECK_OUTPUT:-} ]]; then
    output=$(realpath -m -- "$APPLICATION_CHECK_OUTPUT")
    mkdir -p -- "$output"
else
    output=$(mktemp -d)
    remove_output=$output
    trap 'rm -rf -- "$output"' EXIT
fi
if [[ -n ${ONBOARD_TASK_RUNTIME:-} || -n ${ONBOARD_TASK_FIXTURE_WASM:-} ]]; then
    shopt -s nullglob
    task_api=("$ONBOARD_SDK_DIR"/onboard-task-api-*.crate)
    execution_sdk=("$ONBOARD_SDK_DIR"/onboard-skill-execution-sdk-*.crate)
    if [[ ${#task_api[@]} != 1 || ${#execution_sdk[@]} != 1 ]]; then
        echo "Expected one Task API and one Skill Execution SDK archive in ONBOARD_SDK_DIR" >&2
        exit 1
    fi
    tests/sdk-consumer.sh "${task_api[0]}" "$ONBOARD_TASK_RUNTIME" "$ONBOARD_TASK_FIXTURE_WASM" "$output/task-api"
    tests/task-client.sh "${execution_sdk[0]}" "$ONBOARD_TASK_RUNTIME" "$ONBOARD_TASK_FIXTURE_WASM" "$output/task"
else
    tests/sdk-consumer.sh --build-only "$output/task-api"
    tests/task-client.sh --build-only "$output/task"
fi

select_application realtime-relay
relay_stage=$(mktemp -d)
trap 'rm -rf -- "$relay_stage"; if [[ -n ${remove_output:-} ]]; then rm -rf -- "$remove_output"; fi' EXIT
(
    prepare_application "$relay_stage"
    export CARGO_TARGET_DIR="$relay_stage/target" CARGO_ENCODED_RUSTFLAGS
    CARGO_ENCODED_RUSTFLAGS=$(IFS=$'\x1f'; printf '%s' "${app_remap[*]}")
    application_cargo clippy --config "$relay_stage/cargo.toml" --locked --offline --all-targets -- -D warnings
    application_cargo --config "$relay_stage/cargo.toml" test --locked --offline -p onboard-realtime-relay
    application_cargo --config "$relay_stage/cargo.toml" build --locked --offline --release -p onboard-realtime-relay
    install -m755 "$CARGO_TARGET_DIR/release/onboard-realtime-relay" "$output/"
    sha256sum "$output/onboard-realtime-relay" > "$output/realtime-relay.sha256"
)
rm -rf -- "$relay_stage"

select_application recorder
stage=$(mktemp -d)
trap 'rm -rf -- "$stage"; if [[ -n ${remove_output:-} ]]; then rm -rf -- "$remove_output"; fi' EXIT
prepare_application "$stage"
(
    export CARGO_TARGET_DIR="$stage/target" CARGO_ENCODED_RUSTFLAGS
    CARGO_ENCODED_RUSTFLAGS=$(IFS=$'\x1f'; printf '%s' "${app_remap[*]}")
    cargo_cmd=(application_cargo --config "$stage/cargo.toml")
    application_cargo clippy --config "$stage/cargo.toml" --locked --offline --all-targets \
        -p onboard-recorder -p onboard-operator-client -- -D warnings
    "${cargo_cmd[@]}" test --locked --offline --all-targets -p onboard-recorder -p onboard-operator-client
    "${cargo_cmd[@]}" build --locked --offline --release -p onboard-recorder
)
"${RECORDER_CHECK_PYTHON:-python3}" -B tests/recorder.py "$stage/target/release/onboard-recorder" "$@"
