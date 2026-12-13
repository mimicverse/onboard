#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

set -euo pipefail
export PYTHONDONTWRITEBYTECODE=1
cd "$(dirname "$0")/.."

if [[ -n ${PYTHON:-} ]]; then
    py=$PYTHON
elif command -v python3.12 >/dev/null 2>&1; then
    py=$(command -v python3.12)
else
    echo "Python 3.12 is required (set PYTHON or install python3.12)." >&2
    exit 1
fi

"$py" -B ci/check_disclosure.py --self-test-onnx --repo .

# Verify SPDX headers across all tracked first-party files.
while IFS= read -r -d '' path; do
    case "${path##*/}" in
        LICENSE|*.license) continue ;;
    esac
    notice=$path
    if [[ -f $path.license ]]; then notice=$path.license; fi
    if ! grep -q 'SPDX-FileCopyrightText: [0-9]\{4\} mimicverse\.ai' "$notice" ||
        ! grep -qF 'SPDX-License-Identifier: GPL-3.0-only' "$notice"; then
        echo "Missing first-party SPDX notice: $path" >&2
        exit 1
    fi
done < <(git ls-files -z)

# Shell syntax and ShellCheck across all scripts.
shell_scripts=(ci/check.sh apps/build/application.sh apps/tests/*.sh)
for script in "${shell_scripts[@]}"; do
    bash -n "$script"
done
if command -v shellcheck >/dev/null 2>&1; then
    shellcheck -x -P SCRIPTDIR "${shell_scripts[@]}"
elif [[ ${CI:-} == true ]]; then
    echo "shellcheck is required in CI" >&2
    exit 1
fi

# JavaScript / ES module syntax and unit tests across web console and browser tests.
while IFS= read -r -d '' script; do
    node --check "$script"
done < <(find apps/operator-console/web apps/tests -type f \( -name '*.js' -o -name '*.mjs' \) -print0 | sort -z)
node --test apps/tests/*.test.mjs

# Python AST syntax across all modules and tests.
find build ci simulation tests apps/tests -type f -name '*.py' -print0 \
    | xargs -0 "$py" -B -c 'import ast, pathlib, sys; [ast.parse(pathlib.Path(p).read_bytes(), p) for p in sys.argv[1:]]'

# Rust formatting across every Cargo manifest in the repository.
while IFS= read -r manifest; do
    cargo fmt --manifest-path "$manifest" --all --check
done < <(find apps simulation -name 'Cargo.toml' -not -path '*/target/*' | sort)

# Paired applications, SDK consumer, and Control SDK peer.
peer_out=$(mktemp -d "${TMPDIR:-/tmp}/onboard-control-peer.XXXXXX")
camera_stage=$(mktemp -d "${TMPDIR:-/tmp}/onboard-camera-check.XXXXXX")
trap 'rm -rf -- "$peer_out" "$camera_stage"' EXIT

apps/tests/check.sh
apps/tests/control-sdk-peer.sh "$peer_out"

# Simulation camera crate clippy and tests.
"$py" -B build/archives.py prepare simulation/camera/Cargo.lock "$camera_stage"
PYO3_PYTHON="${PYO3_PYTHON:-$py}" \
    cargo clippy --config "$camera_stage/cargo.toml" \
    --manifest-path simulation/camera/Cargo.toml \
    --target-dir "$camera_stage/target" --locked --offline --all-targets -- -D warnings
PYO3_PYTHON="${PYO3_PYTHON:-$py}" \
    cargo test --config "$camera_stage/cargo.toml" \
    --manifest-path simulation/camera/Cargo.toml \
    --target-dir "$camera_stage/target" --locked --offline --all-targets

# All Python unit test suites.
"$py" -B -m unittest \
    tests/test_simulation_launch.py \
    tests/test_simulation_export.py \
    tests/test_release_assets.py \
    tests/test_simulation_camera.py
