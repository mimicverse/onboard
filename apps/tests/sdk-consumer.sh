#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

set -euo pipefail
export PYTHONDONTWRITEBYTECODE=1
archives=()
if [[ $# == 2 && $1 == --build-only ]]; then
    output=$(realpath -m -- "$2")
elif [[ $# == 4 ]]; then
    archives=("$(realpath -- "$1")")
    runtime=$(realpath -- "$2")
    wasm=$(realpath -- "$3")
    output=$(realpath -m -- "$4")
else
    echo 'Usage: tests/sdk-consumer.sh --build-only <output-directory> | <task-api.crate> <read-only-fixture-host> <observation_skill_fixture.wasm> <output-directory>' >&2
    exit 1
fi
mkdir -- "$output"
cd -- "$(dirname -- "$0")/.." || exit 1
stage=$(realpath "$(mktemp -d "${TMPDIR:-/tmp}/onboard-sdk.XXXXXX")")
host=
cleanup() {
    if [[ -n $host ]]; then
        kill "$host" 2>/dev/null || true
        wait "$host" 2>/dev/null || true
    fi
    rm -rf -- "$stage"
}
trap cleanup EXIT
if [[ -n ${PYTHON:-} ]]; then
    py="$PYTHON"
elif command -v python3.12 >/dev/null 2>&1; then
    py=$(command -v python3.12)
else
    echo "Python 3.12 is required (set PYTHON or install python3.12)." >&2
    exit 1
fi
fixture=tests/sdk-consumer
"$py" -B ../build/archives.py prepare "$fixture/Cargo.lock" "$stage" "${archives[@]}"
cargo_cmd=(cargo --config "$stage/cargo.toml")
mkdir -- "$stage/consumer"
cp -R -- "$fixture"/{Cargo.toml,Cargo.lock,src} "$stage/consumer/"
cp -- ../rust-toolchain.toml "$stage/consumer/"
cd -- "$stage/consumer" || exit 1
"${cargo_cmd[@]}" tree --locked --offline --prefix none > "$output/dependencies.txt"
[[ $(awk '$1 ~ /^onboard-/ {print $1}' "$output/dependencies.txt" | sort -u) == onboard-task-api ]]
cargo clippy --config "$stage/cargo.toml" --offline --locked --all-targets --target-dir "$stage/consumer-target" -- -D warnings
"${cargo_cmd[@]}" build --release --offline --locked --target-dir "$stage/consumer-target"
cp -- Cargo.lock "$output/consumer-Cargo.lock"
cp -- "$stage/provider.sha256" "$output/SHA256SUMS"
if [[ ${#archives[@]} != 0 ]]; then
    mkdir -- "$stage/runtime"
    socket="$stage/runtime/runtime.sock"
    "$runtime" "$wasm" "$stage/runtime" 42 > "$output/runtime.log" 2>&1 &
    host=$!
    for ((attempt=0; attempt < 100; attempt++)); do
        if [[ -S $socket ]]; then break; fi
        if ! kill -0 "$host" 2>/dev/null; then
            cat "$output/runtime.log" >&2
            exit 1
        fi
        sleep 0.02
    done
    test -S "$socket"
    "$stage/consumer-target/release/task-sdk-consumer" "$socket" | tee "$output/consumer.log"
    sha256sum "$runtime" "$wasm" >> "$output/SHA256SUMS"
fi
