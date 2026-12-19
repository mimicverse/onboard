<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Contributing

<a id="contributing-to-onboard"></a>

Applies to the GPL-3.0-only components listed in [Suite Topology](README.md#suite-topology). File issues in the owning repository with the release or commit SHA, platform/config, reproduction steps, and expected vs. observed behavior.

## Pull Request Rules

1. **Pick the owning repo** from [Suite Topology](README.md#suite-topology) and branch from `main`.
2. **Keep diffs public-safe**: include only code, tests, data, and docs intended for public GPL-3.0-only release—no secrets or private deployment details.
3. **One focused commit per PR**: squash related edits, explain the change and verification steps, and link companion PRs with exact tested SHAs for cross-repo work.
4. **Verify before review**: wait for CI and maintainer sign-off; rerun affected checks whenever the patch updates.

Official `v0.6.0` SDK crate archives, `SHA256SUMS`, and release notes are published in [Onboard Releases](https://github.com/mimicverse/onboard/releases).
