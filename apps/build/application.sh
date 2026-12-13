# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only
# shellcheck shell=bash

app_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ -n ${PYTHON:-} ]]; then
    app_python="$PYTHON"
elif command -v python3.12 >/dev/null 2>&1; then
    app_python=$(command -v python3.12)
else
    echo "Python 3.12 is required (set PYTHON or install python3.12)." >&2
    exit 1
fi
app_toolchain=$("$app_python" -B - "$app_root/../rust-toolchain.toml" <<'PYTHON'
import sys
import tomllib
with open(sys.argv[1], "rb") as lock:
    print(tomllib.load(lock)["toolchain"]["channel"])
PYTHON
)

select_application() {
    case $1 in
        console) app_directory="$app_root/operator-console" ;;
        recorder) app_directory="$app_root/recorder" ;;
        realtime-relay) app_directory="$app_root/realtime-relay" ;;
        task) app_directory="$app_root/task-client" ;;
        *) echo "Unknown application: $1" >&2; return 2 ;;
    esac
    app_package="onboard-$1"
}

prepare_application() {
    local stage=$1
    shift
    "$app_python" -B "$app_root/../build/archives.py" prepare "$app_directory/Cargo.lock" "$stage" "$@"
    app_build_root="$stage/source"
    (
        cd "$app_directory" || exit 1
        cargo "+$app_toolchain" --config "$stage/cargo.toml" metadata \
            --locked --offline --format-version 1
    ) > "$stage/application-metadata.json"
    "$app_python" -B - "$app_root" "$app_directory" "$stage" <<'PYTHON'
import json
from pathlib import Path
import shutil
import sys

apps, application, stage = map(Path, sys.argv[1:])
workspace = stage / "source"
workspace.mkdir()
metadata = json.loads((stage / "application-metadata.json").read_bytes())
for package in metadata["packages"]:
    if package["source"] is None:
        source = Path(package["manifest_path"]).parent
        destination = workspace / source.relative_to(apps)
        shutil.copytree(source, destination, ignore=shutil.ignore_patterns("target", "__pycache__"))
(workspace / "Cargo.toml").write_text(
    '[workspace]\nresolver = "3"\nmembers = ' + json.dumps([application.name]) + '\n'
)
shutil.copyfile(application / "Cargo.lock", workspace / "Cargo.lock")
PYTHON
    mkdir -p "$app_build_root/.cargo"
    cat > "$app_build_root/.cargo/config.toml" <<'EOF'
[source.crates-io]
replace-with = "archives"
[source.archives]
directory = "../registry"
EOF
    cat > "$stage/cargo.toml" <<'EOF'
# Registry source configured via source/.cargo/config.toml using a relative path.
EOF
    app_remap=(
        "--remap-path-prefix=$app_build_root=/build/application"
        "--remap-path-prefix=$stage/registry=/build/cargo"
    )
}

application_cargo() (
    cd "$app_build_root" || exit 1
    if [[ -n ${CARGO_TARGET_DIR:-} && -n ${CARGO_ENCODED_RUSTFLAGS:-} ]]; then
        export CARGO_ENCODED_RUSTFLAGS="${CARGO_ENCODED_RUSTFLAGS}"$'\x1f'"--remap-path-prefix=$CARGO_TARGET_DIR=/build/target"
    fi
    CARGO_INCREMENTAL=0 cargo "+$app_toolchain" "$@"
)

run_stage_cargo() {
    local stage=$1
    local subcmd=$2
    shift 2
    CARGO_TARGET_DIR="$stage/target" \
    CARGO_ENCODED_RUSTFLAGS=$(IFS=$'\x1f'; printf '%s' "${app_remap[*]}") \
        application_cargo "$subcmd" --config "$stage/cargo.toml" "$@"
}

build_stage_release() {
    local stage=$1
    shift
    run_stage_cargo "$stage" build --locked --offline --release -p "$app_package" "$@"
}
