// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Embedded web frontend assets for `robot-app`.
//!
//! Enforces the 3-layer offline MIT Three.js 3D boundary:
//! - Layer 1 (`render-core.js`) + Layer 2 (`robot-view.js`) + vendored MIT Three.js are embedded
//!   in BOTH real-robot (`--no-default-features`) and desktop simulation builds.
//! - Layer 3 (`web/sim/world-*.js`) and all simulation route strings are compiled ONLY under
//!   `#[cfg(feature = "simulation")]`, guaranteeing `0` simulation bytes in real ARM64 binaries.

pub struct StaticAsset {
    pub content_type: &'static str,
    pub body: &'static [u8],
}

const INDEX_HTML: &str = include_str!("../../web/index.html");
const SETUP_HTML: &str = include_str!("../../web/setup.html");

pub fn render_index_html(
    instance_id: &str,
    backend_label: &str,
    app_version: &str,
    interactive_scene: bool,
) -> String {
    let mut html = INDEX_HTML
        .replace("<!-- console-instance -->", instance_id)
        .replace("<!-- backend -->", backend_label)
        .replace("<!-- app-version -->", app_version);

    #[cfg(feature = "simulation")]
    {
        if interactive_scene {
            html = html
                .replace("<!-- scene-mode -->", "scene")
                .replace("<!-- scene-interactive -->", "true")
                .replace("<!-- scene-module -->", "/sim/world-view.js");
        } else {
            html = html
                .replace("<!-- scene-mode -->", "robot")
                .replace("<!-- scene-interactive -->", "false")
                .replace("<!-- scene-module -->", "");
        }
    }

    #[cfg(not(feature = "simulation"))]
    {
        let _ = interactive_scene;
        html = html
            .replace("<!-- scene-mode -->", "robot")
            .replace("<!-- scene-interactive -->", "false")
            .replace("<!-- scene-module -->", "");
    }

    html
}

pub fn render_setup_html(instance_id: &str, backend_label: &str, app_version: &str) -> String {
    SETUP_HTML
        .replace("<!-- console-instance -->", instance_id)
        .replace("<!-- backend -->", backend_label)
        .replace("<!-- app-version -->", app_version)
}

pub fn lookup_static_asset(path: &str) -> Option<StaticAsset> {
    match path {
        "/console.css" => Some(StaticAsset {
            content_type: "text/css; charset=utf-8",
            body: include_bytes!("../../web/console.css"),
        }),
        "/console-panels.css" => Some(StaticAsset {
            content_type: "text/css; charset=utf-8",
            body: include_bytes!("../../web/console-panels.css"),
        }),
        "/console-telemetry.css" => Some(StaticAsset {
            content_type: "text/css; charset=utf-8",
            body: include_bytes!("../../web/console-telemetry.css"),
        }),
        "/camera-worker.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/camera-worker.js"),
        }),
        "/voice-capture.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/voice-capture.js"),
        }),
        "/vendor/three/three.core.min.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/vendor/three/three.core.min.js"),
        }),
        "/vendor/three/three.module.min.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/vendor/three/three.module.min.js"),
        }),
        "/js/api.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/js/api.js"),
        }),
        "/js/control-model.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/js/control-model.js"),
        }),
        "/js/control.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/js/control.js"),
        }),
        "/js/dom.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/js/dom.js"),
        }),
        "/js/main.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/js/main.js"),
        }),
        "/js/media.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/js/media.js"),
        }),
        "/js/recorder.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/js/recorder.js"),
        }),
        "/js/render-core.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/js/render-core.js"),
        }),
        "/js/robot-view.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/js/robot-view.js"),
        }),
        "/js/setup.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/js/setup.js"),
        }),
        "/js/skill-model.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/js/skill-model.js"),
        }),
        "/js/skill.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/js/skill.js"),
        }),
        "/js/stream.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/js/stream.js"),
        }),
        "/js/tactile-view.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/js/tactile-view.js"),
        }),
        "/js/joint-highlight.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/js/joint-highlight.js"),
        }),
        "/js/telemetry-buffer.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/js/telemetry-buffer.js"),
        }),
        "/js/telemetry-render.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/js/telemetry-render.js"),
        }),
        "/js/telemetry-scope.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/js/telemetry-scope.js"),
        }),
        "/js/voice-timeline.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/js/voice-timeline.js"),
        }),
        "/js/voice.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/js/voice.js"),
        }),
        #[cfg(feature = "simulation")]
        "/sim/multi-robot.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/sim/multi-robot.js"),
        }),
        #[cfg(feature = "simulation")]
        "/sim/world-contacts.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/sim/world-contacts.js"),
        }),
        #[cfg(feature = "simulation")]
        "/sim/world-push.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/sim/world-push.js"),
        }),
        #[cfg(feature = "simulation")]
        "/sim/world-scene-parse.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/sim/world-scene-parse.js"),
        }),
        #[cfg(feature = "simulation")]
        "/sim/world-view.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/sim/world-view.js"),
        }),
        #[cfg(feature = "simulation")]
        "/sim/world-interact.js" => Some(StaticAsset {
            content_type: "application/javascript; charset=utf-8",
            body: include_bytes!("../../web/sim/world-interact.js"),
        }),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const INDEX_PLACEHOLDERS: [&str; 6] = [
        "<!-- console-instance -->",
        "<!-- backend -->",
        "<!-- app-version -->",
        "<!-- scene-mode -->",
        "<!-- scene-interactive -->",
        "<!-- scene-module -->",
    ];

    const SETUP_PLACEHOLDERS: [&str; 2] = ["<!-- console-instance -->", "<!-- app-version -->"];

    #[test]
    fn raw_html_templates_contain_each_placeholder_exactly_once() {
        for placeholder in INDEX_PLACEHOLDERS {
            assert_eq!(
                INDEX_HTML.matches(placeholder).count(),
                1,
                "index.html must contain placeholder {placeholder} exactly once",
            );
        }
        for placeholder in SETUP_PLACEHOLDERS {
            assert_eq!(
                SETUP_HTML.matches(placeholder).count(),
                1,
                "setup.html must contain placeholder {placeholder} exactly once",
            );
        }
    }

    #[test]
    fn rendered_index_and_setup_html_have_zero_unreplaced_placeholders() {
        for interactive in [false, true] {
            let rendered = render_index_html("inst-42", "Robot", "v0.6.0", interactive);
            for placeholder in INDEX_PLACEHOLDERS {
                assert!(
                    !rendered.contains(placeholder),
                    "rendered index.html still contains {placeholder} (interactive={interactive})",
                );
            }
            assert!(rendered.contains("content=\"inst-42\""));
            assert!(rendered.contains(">Robot<"));
            assert!(rendered.contains("(v0.6.0)"));

            #[cfg(feature = "simulation")]
            {
                if interactive {
                    assert!(rendered.contains("data-scene-mode=\"scene\""));
                    assert!(rendered.contains("data-scene-interactive=\"true\""));
                    assert!(rendered.contains("data-scene-module=\"/sim/world-view.js\""));
                    assert!(rendered.contains("id=\"pose-prepare\""));
                    assert!(!rendered.contains("id=\"pose-reset\""));
                } else {
                    assert!(rendered.contains("data-scene-mode=\"robot\""));
                    assert!(rendered.contains("data-scene-interactive=\"false\""));
                    assert!(rendered.contains("data-scene-module=\"\""));
                    assert!(rendered.contains("id=\"pose-prepare\""));
                    assert!(!rendered.contains("id=\"pose-reset\""));
                }
            }

            #[cfg(not(feature = "simulation"))]
            {
                assert!(rendered.contains("data-scene-mode=\"robot\""));
                assert!(rendered.contains("data-scene-interactive=\"false\""));
                assert!(rendered.contains("data-scene-module=\"\""));
                assert!(!rendered.contains("id=\"pose-reset\""));
                assert!(rendered.contains("id=\"pose-prepare\""));
                assert!(rendered.contains("data-prepare-url=\"/api/skills/prepare-pose\""));
                assert!(!rendered.contains("world-view.js"));
            }
        }

        let setup = render_setup_html("inst-42", "Robot", "v0.6.0");
        for placeholder in SETUP_PLACEHOLDERS {
            assert!(
                !setup.contains(placeholder),
                "rendered setup.html still contains {placeholder}",
            );
        }
    }

    #[test]
    fn embedded_css_and_js_modules_are_served() {
        for path in [
            "/console.css",
            "/console-panels.css",
            "/console-telemetry.css",
            "/js/control-model.js",
            "/js/skill-model.js",
            "/js/tactile-view.js",
            "/js/telemetry-render.js",
            "/js/telemetry-scope.js",
            "/js/voice-timeline.js",
        ] {
            let asset = lookup_static_asset(path).unwrap_or_else(|| panic!("missing {path}"));
            assert!(!asset.body.is_empty(), "empty asset {path}");
        }
    }
}
