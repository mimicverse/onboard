// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use onboard_robot_control_sdk::{Client, Request};
use std::{
    env,
    io::{self, BufRead, Write},
    path::Path,
};

fn main() -> io::Result<()> {
    let args: Vec<_> = env::args_os().skip(1).collect();
    let [operation, socket] = args.as_slice() else {
        return Err(io::Error::other(
            "Usage: control-sdk-peer <call|watch> SOCKET",
        ));
    };
    let mut client = Client::connect(Path::new(socket))?;
    let mut output = io::stdout().lock();
    match operation.to_str() {
        Some("call") => {
            for line in io::stdin().lock().lines() {
                let request: Request = serde_json::from_str(&line?)?;
                serde_json::to_writer(&mut output, &client.call(&request)?)?;
                writeln!(output)?;
                output.flush()?;
            }
        }
        Some("watch") => loop {
            serde_json::to_writer(&mut output, &client.next_observation()?)?;
            writeln!(output)?;
            output.flush()?;
        },
        _ => return Err(io::Error::other("Expected call or watch")),
    }
    Ok(())
}
