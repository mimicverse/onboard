#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

set -euo pipefail
export PYTHONDONTWRITEBYTECODE=1
# shellcheck source=../build/application.sh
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

stage_dirs=()
cleanup() {
    local dir
    for dir in "${stage_dirs[@]}"; do
        rm -rf -- "$dir"
    done
}
trap cleanup EXIT

if [[ -n ${APPLICATION_CHECK_OUTPUT:-} ]]; then
    output=$(realpath -m -- "$APPLICATION_CHECK_OUTPUT")
    mkdir -p -- "$output"
else
    output=$(mktemp -d)
    stage_dirs+=("$output")
fi
if [[ -n ${ONBOARD_TASK_RUNTIME:-} || -n ${ONBOARD_TASK_FIXTURE_WASM:-} ]]; then
    if [[ -z ${ONBOARD_SDK_DIR:-} || -z ${ONBOARD_TASK_RUNTIME:-} || -z ${ONBOARD_TASK_FIXTURE_WASM:-} ]]; then
        echo "Paired Task API checks require ONBOARD_SDK_DIR, ONBOARD_TASK_RUNTIME, and ONBOARD_TASK_FIXTURE_WASM" >&2
        exit 1
    fi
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
stage_dirs+=("$relay_stage")
(
    prepare_application "$relay_stage"
    run_stage_cargo "$relay_stage" clippy --locked --offline --all-targets \
        -p onboard-realtime-relay -p onboard-realtime-wire -- -D warnings
    ONBOARD_JOINT_CONSOLE_BIN="$output/task/onboard-console" \
        run_stage_cargo "$relay_stage" test --locked --offline --all-targets \
        -p onboard-realtime-relay -p onboard-realtime-wire
    build_stage_release "$relay_stage"
    install -m755 "$relay_stage/target/release/onboard-realtime-relay" "$output/"
    sha256sum "$output/onboard-realtime-relay" > "$output/realtime-relay.sha256"
)
rm -rf -- "$relay_stage"

select_application recorder
stage=$(mktemp -d)
stage_dirs+=("$stage")
prepare_application "$stage"
run_stage_cargo "$stage" clippy --locked --offline --all-targets \
    -p onboard-recorder -p onboard-operator-client -- -D warnings
run_stage_cargo "$stage" test --locked --offline --all-targets \
    -p onboard-recorder -p onboard-operator-client
build_stage_release "$stage"
"${RECORDER_CHECK_PYTHON:-$app_python}" -B tests/recorder.py "$stage/target/release/onboard-recorder" "$@"
