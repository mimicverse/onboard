#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

set -euo pipefail
export PYTHONDONTWRITEBYTECODE=1
export PATH="$HOME/.cargo/bin:$HOME/.local/bin:$PATH"
cd "$(dirname "$0")/.."

if [[ -n ${PYTHON:-} ]]; then
    py=$PYTHON
elif command -v python3.12 >/dev/null 2>&1; then
    py=$(command -v python3.12)
else
    py=$(command -v python3)
fi

grep -Ev '^(#|$)' ci/disclosure-tools.sha256 | sha256sum -c --quiet -
"$py" -B ci/check_disclosure.py --self-test-onnx --repo .
"$py" -B ci/check_code_hygiene.py --repo .
bash -n ci/check.sh
if command -v shellcheck >/dev/null 2>&1; then
    shellcheck -x -P SCRIPTDIR ci/check.sh
elif [[ ${CI:-} == true ]]; then
    echo "shellcheck is required in CI" >&2
    exit 1
fi

# Verify SPDX headers across all tracked files (including vendored MIT Three.js).
while IFS= read -r -d '' path; do
    case "${path##*/}" in
        LICENSE|*.license) continue ;;
    esac
    notice=$path
    if [[ -f $path.license ]]; then notice=$path.license; fi
    case "$path" in
        apps/robot-app/web/vendor/three/*)
            expected_license='SPDX-License-Identifier: MIT'
            expected_copy='SPDX-FileCopyrightText: .*three\.js authors'
            ;;
        simulation/sim-mujoco-sys/vendor/mujoco-4.0.1/*)
            expected_license='Licensed under the Apache License, Version 2.0'
            expected_copy='Copyright 202[0-9] DeepMind Technologies Limited'
            ;;
        *)
            expected_license='SPDX-License-Identifier: GPL-3.0-only'
            expected_copy='SPDX-FileCopyrightText: [0-9]\{4\} mimicverse\.ai'
            ;;
    esac
    if ! grep -q "$expected_copy" "$notice" || ! grep -qF "$expected_license" "$notice"; then
        echo "Missing SPDX notice ($expected_license): $path" >&2
        exit 1
    fi
done < <(git ls-files -z)

# Static least-privilege assertions across tracked deploy/systemd/* units.
"$py" -B ci/check_systemd.py

# JavaScript / ES module syntax and unit tests.
while IFS= read -r -d '' script; do
    node --check "$script"
done < <(find apps/robot-app/web apps/tests apps/agent-host/src apps/agent-host/test -type f \( -name '*.js' -o -name '*.mjs' \) -not -path '*/vendor/*' -not -path '*/node_modules/*' -print0 | sort -z)
node --test apps/tests/*.test.mjs
if [[ -d apps/agent-host/node_modules ]]; then
    (cd apps/agent-host && node --test ./test/*.test.mjs)
fi

# Python AST syntax and build/zero-sim unit tests (zero Python files allowed under simulation/).
if find simulation -type f -name '*.py' | grep -q .; then
    echo "ERROR: Pure-Rust simulation stack forbids Python files under simulation/" >&2
    exit 1
fi
find build ci tests -type f -name '*.py' -print0 \
    | xargs -0 "$py" -B -c 'import ast, pathlib, sys; [ast.parse(pathlib.Path(p).read_bytes(), p) for p in sys.argv[1:]]'
"$py" -B -m unittest tests/test_v060_onboard.py tests/test_deploy_board.py

# Discover libmujoco.so.4.0.1 for live pure-Rust simulation tests (explicit env vars only; zero Python fallback).
if [[ -z ${MUJOCO_LIB_PATH:-} ]]; then
    if [[ -n ${ONBOARD_MUJOCO_LIB:-} && -f ${ONBOARD_MUJOCO_LIB} ]]; then
        export MUJOCO_LIB_PATH="$ONBOARD_MUJOCO_LIB"
    elif [[ -n ${MUJOCO_LIB:-} && -f ${MUJOCO_LIB} ]]; then
        export MUJOCO_LIB_PATH="$MUJOCO_LIB"
    fi
fi
if [[ "${REQUIRE_SIM_TESTS:-0}" == "1" ]] && [[ -z ${MUJOCO_LIB_PATH:-} || ! -f ${MUJOCO_LIB_PATH} ]]; then
    echo "ERROR: REQUIRE_SIM_TESTS=1 requires libmujoco.so.4.0.1 via MUJOCO_LIB_PATH (refusing silent skip)" >&2
    exit 1
fi

# Rust formatting, strict clippy (default + --no-default-features), and full workspace tests
# (covers onboard-sim-mujoco, onboard-sim-scenario, onboard-sim-engine, onboard-sim-hald,
# onboard-sim-mediad, onboard-sim-launch, onboard-robot-app, onboard-deploy, onboard-realtime-relay).
# Toolchain version is pinned via rust-toolchain.toml.
cargo fmt --all --check
cargo clippy --workspace --all-targets --offline -- -D warnings -D dead_code -D unused_imports -D unreachable_code
cargo clippy -p onboard-robot-app --no-default-features --all-targets --offline -- -D warnings -D dead_code -D unused_imports -D unreachable_code
cargo test --workspace --all-targets --offline
cargo test -p onboard-robot-app --no-default-features --all-targets --offline

# Mandatory 5-layer zero-simulation-bytes release gate:
# Builds zero-sim `robot-app` + `onboard-realtime-relay` + `onboard-deploy` and verifies
# all 5 layers against a packaged 4-binary `onboard-runtime` tarball when sibling RC
# `robot-core` is present (or configured via `ONBOARD_RUNTIME_EXTRA_BIN_DIRS`).
cargo build -p onboard-robot-app --no-default-features --release --offline
cargo build -p onboard-realtime-relay -p onboard-deploy --release --offline
target_dir="${CARGO_TARGET_DIR:-target}"
nosim_bin="$target_dir/release/robot-app"
release_version=$("$py" -B -c 'from build.package_runtime import resolve_workspace_version; print(resolve_workspace_version())')
if [[ -n ${ONBOARD_RUNTIME_ARCHIVE:-} ]]; then
    "$py" -B build/verify_zero_sim.py --repo-root . --binary "$nosim_bin" --archive "$ONBOARD_RUNTIME_ARCHIVE"
else
    extra_args=()
    for d in ${ONBOARD_RUNTIME_EXTRA_BIN_DIRS:-}; do
        [[ -d $d ]] && extra_args+=(--extra-bin-dir "$d")
    done
    if [[ -f "$target_dir/release/robot-core" ]] || [[ ${#extra_args[@]} -gt 0 ]]; then
        pkg_tmp=$(mktemp -d)
        trap 'rm -rf "$pkg_tmp"' EXIT
        agent_host_args=()
        if [[ -n ${ONBOARD_RUNTIME_AGENT_HOST_DIR:-} ]]; then
            agent_host_args=(--agent-host-dir "$ONBOARD_RUNTIME_AGENT_HOST_DIR")
        elif [[ -d apps/agent-host/src ]]; then
            agent_host_args=(--agent-host-dir apps/agent-host)
        fi
        "$py" -B build/package_runtime.py \
            --output "$pkg_tmp/onboard-runtime-${release_version}.tar.gz" \
            --bin-dir "$target_dir/release" \
            "${extra_args[@]}" \
            "${agent_host_args[@]}"
        "$py" -B build/verify_zero_sim.py \
            --repo-root . \
            --binary "$nosim_bin" \
            --archive "$pkg_tmp/onboard-runtime-${release_version}.tar.gz"
    else
        echo "ERROR: 5-layer zero-sim gate requires ONBOARD_RUNTIME_ARCHIVE or ONBOARD_RUNTIME_EXTRA_BIN_DIRS providing robot-core" >&2
        exit 1
    fi
fi
