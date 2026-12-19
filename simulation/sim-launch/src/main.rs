// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! `sim-launch` — Pure-Rust desktop simulation launcher and process supervisor (`v0.6.0`).

#![forbid(unsafe_code)]

use std::process::ExitCode;

use anyhow::Result;
use onboard_sim_launch::{
    CliAction, LaunchArgs, SimDesktopStack, default_repo_root, run_stack, usage_text, version_text,
};

fn run_cli() -> Result<i32> {
    match LaunchArgs::parse_from_env()? {
        CliAction::Help => {
            println!("{}", usage_text());
            Ok(0)
        }
        CliAction::Version => {
            println!("{}", version_text());
            Ok(0)
        }
        CliAction::Run(args) => {
            let repo_root = default_repo_root();
            let stack = SimDesktopStack::from_launch_args(&args, &repo_root)?;
            if args.print_plan {
                let plan = stack.build_plan_json()?;
                println!("{}", serde_json::to_string_pretty(&plan)?);
                return Ok(0);
            }
            run_stack(&stack)
        }
    }
}

fn main() -> ExitCode {
    match run_cli() {
        Ok(code) => ExitCode::from(u8::try_from(code.clamp(0, 255)).unwrap_or(1)),
        Err(err) => {
            eprintln!("[sim-launch] error: {err:#}");
            ExitCode::from(1)
        }
    }
}
