# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Shared source identity for locked builds and packaging."""

from pathlib import Path
import subprocess


CHECKOUT = Path(__file__).resolve().parents[1]
REGISTRY = "registry+https://github.com/rust-lang/crates.io-index"


def checkout_identity():
    def git(*args):
        return subprocess.check_output(["git", *args], cwd=CHECKOUT, text=True).strip()

    if git("status", "--porcelain"):
        raise ValueError("Packaging requires a clean Onboard checkout")
    return git("rev-parse", "HEAD"), git("rev-parse", "HEAD^{tree}")
