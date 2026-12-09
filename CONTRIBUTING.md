<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Contributing to Onboard, Robot Control and Skill Execution

<a id="contributing-to-onboard"></a>

Use this guide for changes to Onboard, Robot Control or Skill Execution. Report a bug in the repository that owns the behavior. Include the Onboard release or the tested commits, your platform and configuration, the steps to reproduce, the expected result and what you observed.

## Submit a change

1. **Choose the repository.** For the Web Console, launcher or runtime package, use [Onboard](https://github.com/mimicverse/onboard). For motion policies and device commands, use [Robot Control](https://github.com/mimicverse/onboard-robot-control). For tasks, skills and their APIs, use [Skill Execution](https://github.com/mimicverse/onboard-skill-execution).
2. **Branch from public `main`.** Keep material under disclosure review in a private checkout. Include only code, data and documentation cleared for public use.
3. **Send one focused commit.** Squash related edits before review. Describe the problem, show the change and tell the reviewer how to check it. For changes across repositories, link the companion PRs and name the exact revisions you tested together.
4. **Request review on the tested revision.** Request approval from the repository’s designated release reviewer. If the patch changes, rerun the affected checks and submit the updated revision for approval.

Maintainers build from fixed commits on public `main`, record each full revision and test the assembled runtime. Use the matching [Onboard Release](https://github.com/mimicverse/onboard/releases) for downloads, the source input manifest and build instructions across all three repositories.
