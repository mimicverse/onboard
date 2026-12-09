// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{collections::BTreeMap, time::Duration};

use anyhow::{Result, ensure};
use onboard_operator_client::tactile::{Config, Subscription};

use crate::http_lane::{self, json_reply, problem};

pub fn start(
    binding: http_lane::Binding,
    console_origin: String,
    instance: std::sync::Arc<str>,
    config: Config,
    electrodes: Vec<u8>,
    timeout: Duration,
) -> Result<String> {
    let mut subscription: Option<Subscription> = None;
    http_lane::start(
        "console-tactile",
        binding,
        console_origin,
        instance,
        timeout,
        move |request, deadline| {
            if request.path != http_lane::TACTILE_PATH {
                return problem(404, "This tactile route is unavailable.").boxed();
            }
            let result = (|| -> Result<_> {
                if subscription.is_none() {
                    let connected = config.connect(deadline)?;
                    ensure!(
                        electrodes
                            .iter()
                            .all(|&electrode| connected.has_electrode(electrode)),
                        "Displayed electrode is outside the provider scan map"
                    );
                    subscription = Some(connected);
                }
                subscription
                    .as_mut()
                    .expect("Connected tactile provider")
                    .sample(deadline)
            })();
            match result {
                Ok(value) => json_reply(200, value).boxed(),
                Err(_) => {
                    subscription = None;
                    problem(503, "Tactile sample unavailable.").boxed()
                }
            }
        },
    )
}

pub fn panel(
    id: &str,
    title: &str,
    origin: &str,
    electrodes: &BTreeMap<u8, &str>,
) -> Result<String> {
    Ok(include_str!("../web/tactile.html")
        .replace("<!-- tactile-id -->", id)
        .replace("<!-- tactile-origin -->", origin)
        .replace(
            "<!-- tactile-points -->",
            &crate::escape_html(&serde_json::to_string(electrodes)?),
        )
        .replace("<!-- tactile-title -->", &crate::escape_html(title)))
}
