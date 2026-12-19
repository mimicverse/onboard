// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Startup-cached URDF kinematic & camera fixed-joint summary (`RobotPreview` SSOT).
//!
//! Parsed strictly ONCE when opening `--robot-preview` (zero per-action re-parsing)
//! without external XML crates or hardcoded joint names.

use std::collections::BTreeMap;

use serde::Serialize;
use sha2::{Digest, Sha256};

#[derive(Clone, Debug, Serialize)]
pub struct UrdfJointKinematics {
    pub name: String,
    pub joint_type: String,
    pub parent_link: String,
    pub child_link: String,
    pub origin_xyz: [f64; 3],
    pub origin_rpy: [f64; 3],
    #[serde(skip_serializing_if = "Option::is_none")]
    pub axis: Option<[f64; 3]>,
}

#[derive(Clone, Debug, Serialize)]
pub struct CameraMountExtrinsics {
    pub joint_name: String,
    pub parent_link: String,
    pub child_link: String,
    pub xyz: [f64; 3],
    pub rpy: [f64; 3],
    #[serde(skip_serializing_if = "Option::is_none")]
    pub optical_frame: Option<String>,
}

#[derive(Clone, Debug)]
pub struct ParsedUrdfSummary {
    pub urdf_sha256: [u8; 32],
    pub joints: BTreeMap<String, UrdfJointKinematics>,
    pub camera_mount: Option<CameraMountExtrinsics>,
}

/// Parses `<joint>` kinematic descriptors and any fixed camera joint directly from raw URDF XML.
pub fn parse_urdf_kinematics(urdf_bytes: &[u8]) -> ParsedUrdfSummary {
    let urdf_sha256: [u8; 32] = Sha256::digest(urdf_bytes).into();
    let text = String::from_utf8_lossy(urdf_bytes);
    let mut joints = BTreeMap::new();
    let mut camera_mount = None;
    let mut cursor = 0usize;

    while let Some(rel_start) = text[cursor..].find("<joint") {
        let start = cursor + rel_start;
        let after_tag = start + "<joint".len();
        let next_ch = text.as_bytes().get(after_tag).copied();
        if !matches!(next_ch, Some(b' ' | b'\t' | b'\n' | b'\r' | b'>')) {
            cursor = after_tag;
            continue;
        }
        let Some(open_end_rel) = text[start..].find('>') else {
            break;
        };
        let open_end = start + open_end_rel;
        let open_tag = &text[start..=open_end];
        let self_closing = open_tag.ends_with("/>");
        let (body, next_cursor) = if self_closing {
            ("", open_end + 1)
        } else if let Some(close_rel) = text[open_end + 1..].find("</joint>") {
            let close_start = open_end + 1 + close_rel;
            (
                &text[open_end + 1..close_start],
                close_start + "</joint>".len(),
            )
        } else {
            break;
        };
        cursor = next_cursor;

        let Some(name) = extract_xml_attr(open_tag, "name") else {
            continue;
        };
        let joint_type = extract_xml_attr(open_tag, "type").unwrap_or_else(|| "unknown".into());
        let parent_link = extract_child_tag_attr(body, "parent", "link").unwrap_or_default();
        let child_link = extract_child_tag_attr(body, "child", "link").unwrap_or_default();
        let origin_xyz = extract_child_tag_attr(body, "origin", "xyz")
            .and_then(|s| parse_vec3(&s))
            .unwrap_or([0.0; 3]);
        let origin_rpy = extract_child_tag_attr(body, "origin", "rpy")
            .and_then(|s| parse_vec3(&s))
            .unwrap_or([0.0; 3]);
        let axis = extract_child_tag_attr(body, "axis", "xyz").and_then(|s| parse_vec3(&s));

        let lower_name = name.to_ascii_lowercase();
        let lower_child = child_link.to_ascii_lowercase();
        if camera_mount.is_none()
            && joint_type == "fixed"
            && (lower_name.contains("camera") || lower_child.contains("camera"))
        {
            camera_mount = Some(CameraMountExtrinsics {
                joint_name: name.clone(),
                parent_link: parent_link.clone(),
                child_link: child_link.clone(),
                xyz: origin_xyz,
                rpy: origin_rpy,
                optical_frame: None,
            });
        }

        joints.insert(
            name.clone(),
            UrdfJointKinematics {
                name,
                joint_type,
                parent_link,
                child_link,
                origin_xyz,
                origin_rpy,
                axis,
            },
        );
    }

    ParsedUrdfSummary {
        urdf_sha256,
        joints,
        camera_mount,
    }
}

fn extract_child_tag_attr(body: &str, tag: &str, attr: &str) -> Option<String> {
    let needle = format!("<{tag}");
    let mut pos = 0usize;
    while let Some(rel) = body[pos..].find(&needle) {
        let start = pos + rel;
        let after = start + needle.len();
        if !matches!(
            body.as_bytes().get(after).copied(),
            Some(b' ' | b'\t' | b'\n' | b'\r' | b'>' | b'/')
        ) {
            pos = after;
            continue;
        }
        let end = body[start..].find('>')? + start;
        return extract_xml_attr(&body[start..=end], attr);
    }
    None
}

fn extract_xml_attr(tag: &str, attr: &str) -> Option<String> {
    for quote in ['"', '\''] {
        let pat = format!("{attr}={quote}");
        if let Some(idx) = tag.find(&pat) {
            let val_start = idx + pat.len();
            if let Some(rel_end) = tag[val_start..].find(quote) {
                return Some(tag[val_start..val_start + rel_end].trim().to_owned());
            }
        }
    }
    None
}

fn parse_vec3(raw: &str) -> Option<[f64; 3]> {
    let mut vals = [0.0f64; 3];
    let mut count = 0usize;
    for part in raw.split_whitespace() {
        if count >= 3 {
            return None;
        }
        let v: f64 = part.parse().ok()?;
        if !v.is_finite() {
            return None;
        }
        vals[count] = v;
        count += 1;
    }
    (count == 3).then_some(vals)
}
