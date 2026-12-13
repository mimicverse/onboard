#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

set -euo pipefail
export PYTHONDONTWRITEBYTECODE=1
if [[ $# != 1 ]]; then
    echo 'Usage: tests/control-sdk-peer.sh OUTPUT_DIRECTORY' >&2
    exit 2
fi
output=$(realpath -m -- "$1")
# shellcheck source=../build/application.sh
source "$(dirname -- "$0")/../build/application.sh"
fixture="$app_root/tests/control-sdk-peer"
stage=$(mktemp -d)
trap 'rm -rf -- "$stage"' EXIT
"$app_python" -B "$app_root/../build/archives.py" prepare "$fixture/Cargo.lock" "$stage"
cargo "+$app_toolchain" clippy --config "$stage/cargo.toml" --locked --offline --all-targets \
    --manifest-path "$fixture/Cargo.toml" --target-dir "$stage/target" -- -D warnings
cargo "+$app_toolchain" build --config "$stage/cargo.toml" --locked --offline --release \
    --manifest-path "$fixture/Cargo.toml" --target-dir "$stage/target"
mkdir -p -- "$output"
install -m755 -- "$stage/target/release/control-sdk-peer" "$output/control-sdk-peer"
cp -- "$stage/provider.sha256" "$output/control-sdk-peer-sdk.sha256"
