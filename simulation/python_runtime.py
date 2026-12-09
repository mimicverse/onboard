# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Assemble the application-private Linux CPython runtime."""

import os
import shutil
import subprocess
import sys

from simulation.control_supply import BYTECODE_HEADER, PYTHON_DIRECTORY, REQUIREMENTS


DEVELOPMENT_DIRECTORIES = {"__pycache__", "_examples", "_pyinstaller", "doc", "f2py", "include", "testdata", "tests"}
OPTIONAL_TOOLS = {("mujoco", "sysid"), ("mujoco", "usd")}
DEVELOPMENT_SUFFIXES = {
    ".a", ".c", ".cc", ".cpp", ".f", ".f90", ".h", ".hpp", ".pc", ".pxd", ".pyf", ".pyi", ".pyx", ".rs", ".s",
}
SOURCE_SUFFIXES = DEVELOPMENT_SUFFIXES | {".py", ".pyw"}
ARCHIVE_SUFFIXES = (".bz2", ".crate", ".gz", ".tar", ".tgz", ".whl", ".xz", ".zip")
DIST_INFO_FILES = {"METADATA", "WHEEL"}


def compile_modules(root, inputs):
    """Compile with fixed filenames compatible with import from a sourceless directory."""
    inputs = list(inputs)
    if not inputs:
        return
    subprocess.run([
        sys.executable, "-I", "-B", "-m", "compileall", "-b", "-f", "-q", "-o", "0",
        "--invalidation-mode", "unchecked-hash", "-s", root, "-p", "/onboard", *inputs,
    ], check=True)
    for source in inputs:
        source.unlink()


def prune_dependencies(site):
    directories = sorted(
        (path for path in site.rglob("*") if path.is_dir()),
        key=lambda path: len(path.parts), reverse=True,
    )
    for directory in directories:
        parts = directory.relative_to(site).parts
        if parts[0] == "bin" or parts in OPTIONAL_TOOLS or (
            not parts[0].endswith(".dist-info") and directory.name in DEVELOPMENT_DIRECTORIES
        ):
            shutil.rmtree(directory)
    for path in sorted(site.rglob("*")):
        if not path.is_file():
            continue
        top, *relative = path.relative_to(site).parts
        if top.endswith(".dist-info"):
            if relative[0] != "licenses" and relative[0] not in DIST_INFO_FILES:
                path.unlink()
            continue
        if (path.suffix.lower() in DEVELOPMENT_SUFFIXES
                or path.name in {"py.typed", "API_CHANGES.txt", "README.rst"}
                or path.name.startswith("test_") or path.stem.endswith("_test")
                or path.name.split(".", 1)[0].endswith("_tests")):
            path.unlink()


def stage_python_dependencies(root, wheelhouse):
    site = root / PYTHON_DIRECTORY
    subprocess.run([
        sys.executable, "-I", "-B", "-m", "pip", "--isolated", "--disable-pip-version-check", "install",
        "--no-index", "--no-cache-dir", "--no-compile", "--find-links", wheelhouse,
        "--only-binary=:all:", "--require-hashes", "-r", root / REQUIREMENTS, "--target", site,
    ], check=True, stdout=sys.stderr, env=os.environ | {"PIP_CONFIG_FILE": os.devnull})
    prune_dependencies(site)
    compile_modules(root, sorted(site.rglob("*.py")))


def verify_sourceless_tree(root):
    for path in sorted(root.rglob("*")):
        if path.is_symlink():
            raise ValueError(f"Simulation runtime payload contains a symbolic link: {path.relative_to(root)}")
        if path.is_dir() and path.name in {"__pycache__", "wheelhouse"}:
            raise ValueError(f"Simulation runtime payload contains a build directory: {path.relative_to(root)}")
        if not path.is_file():
            continue
        if path.suffix.lower() in SOURCE_SUFFIXES or path.name.lower().endswith(ARCHIVE_SUFFIXES):
            raise ValueError(f"Simulation runtime payload contains source or an archive: {path.relative_to(root)}")
        if path.suffix == ".pyc":
            with path.open("rb") as stream:
                if stream.read(len(BYTECODE_HEADER)) != BYTECODE_HEADER:
                    raise ValueError(f"Invalid simulation bytecode header: {path.relative_to(root)}")
