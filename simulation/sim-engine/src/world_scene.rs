// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Canonical world digests, hermetic `model.mjb` export, and `world-scene.json` extraction.
//!
//! Aligned 1:1 with Web UI `world-scene-parse.js`.

use std::{
    collections::{BTreeMap, BTreeSet},
    path::Path,
};

use anyhow::{Context, Result, bail, ensure};
use onboard_sim_mujoco::{
    ColorSpace, GeomType, JointType, LightType, MJ_NTEXROLE, MjModel, ObjType, TextureRole,
    TextureType,
};
use serde_json::{Map, Value, json};

use crate::contracts::{
    MAX_TOTAL_BODIES, MAX_WORLD_NMOCAP, WORLD_ASSEMBLY_VERSION, WORLD_SCHEMA_VERSION,
    canonical_json_sha256, normalize_f64, sha256_hex, write_atomic,
};

pub fn compute_camera_mount_sha256(camera_mount: Option<&Value>) -> Result<String> {
    let val = camera_mount.cloned().unwrap_or(Value::Null);
    canonical_json_sha256(b"camera-mount:v1\0", &val)
}

pub fn compute_mjb_sha256(mjb_bytes: &[u8]) -> String {
    sha256_hex(mjb_bytes)
}

pub fn compute_layout_sha256(model: &MjModel) -> Result<String> {
    let bodies: Vec<Value> = (0..model.nbody())
        .map(|b| {
            json!({
                "id": b,
                "name": model.id2name(ObjType::Body, b).unwrap_or(""),
                "parent_id": model.body_parentid()[b],
                "mocap_id": model.body_mocapid()[b],
            })
        })
        .collect();
    let joints: Vec<Value> = (0..model.njnt())
        .map(|j| {
            json!({
                "id": j,
                "name": model.id2name(ObjType::Joint, j).unwrap_or(""),
                "type": model.jnt_type()[j],
                "qposadr": model.jnt_qposadr()[j],
                "dofadr": model.jnt_dofadr()[j],
            })
        })
        .collect();
    let layout = json!({
        "nq": model.nq(),
        "nv": model.nv(),
        "njnt": model.njnt(),
        "nbody": model.nbody(),
        "ngeom": model.ngeom(),
        "nmocap": model.nmocap(),
        "ncam": model.ncam(),
        "bodies": bodies,
        "joints": joints,
    });
    canonical_json_sha256(b"mjmodel-layout:v1\0", &layout)
}

pub fn compute_effective_world_sha256(
    world_mode: &str,
    scene_sha256: &str,
    world_bundle_sha256: &str,
    camera_mount_sha256: &str,
    layout_sha256: &str,
    mjb_sha256: &str,
) -> Result<String> {
    canonical_json_sha256(
        b"effective-world:v1\0",
        &json!({
            "assembly_version": WORLD_ASSEMBLY_VERSION,
            "world_mode": world_mode,
            "scene_sha256": scene_sha256,
            "world_bundle_sha256": world_bundle_sha256,
            "camera_mount_sha256": camera_mount_sha256,
            "layout_sha256": layout_sha256,
            "mjb_sha256": mjb_sha256,
        }),
    )
}

/// Marks each mocap body `true` only when it carries zero collision geoms.
pub fn compute_active_safe_mocap(model: &MjModel) -> Vec<bool> {
    let nmocap = model.nmocap();
    if nmocap == 0 {
        return Vec::new();
    }
    let mut safe = vec![true; nmocap];
    let body_mocapid = model.body_mocapid();
    let geom_bodyid = model.geom_bodyid();
    let geom_contype = model.geom_contype();
    let geom_conaffinity = model.geom_conaffinity();
    for g in 0..model.ngeom() {
        let b = geom_bodyid[g] as usize;
        let mid = body_mocapid[b];
        if mid >= 0 && (geom_contype[g] != 0 || geom_conaffinity[g] != 0) {
            safe[mid as usize] = false;
        }
    }
    safe
}

/// Embeds assets, writes hermetic `model.mjb`, and reload-verifies its `layout_sha256`,
/// returning both the raw MJB bytes and the already-verified reloaded [`MjModel`].
pub fn save_and_verify_hermetic_mjb(
    model: &MjModel,
    mjb_path: &Path,
    expected_layout_sha256: &str,
) -> Result<(Vec<u8>, MjModel)> {
    let mjb_bytes = model.serialize_hermetic_mjb()?;
    write_atomic(mjb_path, &mjb_bytes)
        .with_context(|| format!("write hermetic MJB {}", mjb_path.display()))?;
    let reloaded = MjModel::from_mjb_bytes(model.runtime(), &mjb_bytes)?;
    ensure!(
        compute_layout_sha256(&reloaded)? == expected_layout_sha256,
        "Reloaded model.mjb layout digest mismatch"
    );
    Ok((mjb_bytes, reloaded))
}

fn write_asset(
    out_dir: &Path,
    data: &[u8],
    files_manifest: &mut BTreeMap<String, String>,
) -> Result<String> {
    let digest = sha256_hex(data);
    let rel = format!("assets/{digest}.bin");
    let asset_path = out_dir.join(&rel);
    if !asset_path.exists() {
        write_atomic(&asset_path, data)?;
    }
    files_manifest.insert(rel.clone(), digest);
    Ok(rel)
}

fn compute_body_bound_radii(model: &MjModel) -> Result<Vec<f64>> {
    let mut radii = vec![0.0f64; model.nbody()];
    let geom_bodyid = model.geom_bodyid();
    let geom_pos = model.geom_pos();
    let geom_rbound = model.geom_rbound();
    for g in 0..model.ngeom() {
        let b = geom_bodyid[g] as usize;
        let px = geom_pos[g * 3];
        let py = geom_pos[g * 3 + 1];
        let pz = geom_pos[g * 3 + 2];
        let extent = (px * px + py * py + pz * pz).sqrt() + geom_rbound[g].max(0.0);
        if extent > radii[b] {
            radii[b] = extent;
        }
    }
    radii.into_iter().map(normalize_f64).collect()
}

fn expand_mesh_vertices(model: &MjModel, mesh_id: usize) -> (Vec<u8>, usize) {
    let face_adr = model.mesh_faceadr()[mesh_id] as usize;
    let face_num = model.mesh_facenum()[mesh_id] as usize;
    let vert_adr = model.mesh_vertadr()[mesh_id] as usize;
    let norm_adr = model.mesh_normaladr()[mesh_id] as usize;
    let tex_adr = model.mesh_texcoordadr()[mesh_id];
    let has_tex = tex_adr >= 0 && model.mesh_texcoordnum()[mesh_id] > 0;
    let tex_adr_u = tex_adr.max(0) as usize;

    let faces = model.mesh_face();
    let fnorms = model.mesh_facenormal();
    let ftex = model.mesh_facetexcoord();
    let verts = model.mesh_vert();
    let norms = model.mesh_normal();
    let texcoords = model.mesh_texcoord();

    let vcount = face_num * 3;
    let mut out = Vec::with_capacity(vcount * 8 * 4);
    for f_i in 0..face_num {
        let base = (face_adr + f_i) * 3;
        for c in 0..3 {
            let v_i = vert_adr + faces[base + c] as usize;
            let v = [verts[v_i * 3], verts[v_i * 3 + 1], verts[v_i * 3 + 2]];
            let n_rel = fnorms[base + c];
            let n = if n_rel >= 0 {
                let ni = norm_adr + n_rel as usize;
                [norms[ni * 3], norms[ni * 3 + 1], norms[ni * 3 + 2]]
            } else {
                [0.0f32, 0.0, 1.0]
            };
            let uv = if has_tex && ftex[base + c] >= 0 {
                let ti = tex_adr_u + ftex[base + c] as usize;
                [texcoords[ti * 2], texcoords[ti * 2 + 1]]
            } else {
                [0.0f32, 0.0]
            };
            for val in [v[0], v[1], v[2], n[0], n[1], n[2], uv[0], uv[1]] {
                out.extend_from_slice(&val.to_le_bytes());
            }
        }
    }
    (out, vcount)
}

fn norm_f64_slice(slice: &[f64]) -> Result<Vec<f64>> {
    slice.iter().copied().map(normalize_f64).collect()
}

fn norm_f32_slice(slice: &[f32]) -> Result<Vec<f64>> {
    slice.iter().map(|&v| normalize_f64(f64::from(v))).collect()
}

fn extract_bodies(
    model: &MjModel,
    robot_body_ids: &BTreeSet<usize>,
    world_body_ids: &BTreeSet<usize>,
    radii: &[f64],
    interactive_mode: bool,
) -> Vec<Value> {
    let parent = model.body_parentid();
    let root = model.body_rootid();
    let weld = model.body_weldid();
    let mocap = model.body_mocapid();
    let dofnum = model.body_dofnum();
    (0..model.nbody())
        .map(|b| {
            let is_dynamic = dofnum[b] > 0;
            let mocap_id = mocap[b];
            json!({
                "id": b,
                "name": model.id2name(ObjType::Body, b).unwrap_or(""),
                "parent_id": parent[b],
                "root_id": root[b],
                "weld_id": weld[b],
                "mocap_id": mocap_id,
                "is_robot": robot_body_ids.contains(&b),
                "is_dynamic": is_dynamic,
                "is_interactable": interactive_mode && world_body_ids.contains(&b) && (is_dynamic || mocap_id >= 0),
                "bound_radius_m": radii[b],
            })
        })
        .collect()
}

fn extract_textures(
    model: &MjModel,
    out_dir: &Path,
    files_manifest: &mut BTreeMap<String, String>,
) -> Result<Vec<Value>> {
    let mut out = Vec::with_capacity(model.ntex());
    for t in 0..model.ntex() {
        let adr = model.tex_adr()[t] as usize;
        let w = model.tex_width()[t] as usize;
        let h = model.tex_height()[t] as usize;
        let nc = model.tex_nchannel()[t] as usize;
        let tex_type = TextureType::from_raw(model.tex_type()[t])
            .with_context(|| format!("Unsupported MuJoCo texture type id for texture {t}"))?
            .scene_name();
        let colorspace = ColorSpace::from_raw(model.tex_colorspace()[t])
            .with_context(|| format!("Unsupported MuJoCo texture colorspace id for texture {t}"))?
            .scene_name();
        let len = w * h * nc;
        let raw = &model.tex_data()[adr..adr + len];
        let rel = write_asset(out_dir, raw, files_manifest)?;
        out.push(json!({
            "id": t,
            "name": model.id2name(ObjType::Texture, t).unwrap_or(""),
            "type": tex_type,
            "width": w,
            "height": h,
            "nchannel": nc,
            "colorspace": colorspace,
            "asset": rel,
        }));
    }
    Ok(out)
}

fn extract_materials(model: &MjModel) -> Result<Vec<Value>> {
    let mut out = Vec::with_capacity(model.nmat());
    let rgb_role = TextureRole::Rgb as usize;
    for m in 0..model.nmat() {
        let texid = model.mat_texid()[m * MJ_NTEXROLE + rgb_role];
        out.push(json!({
            "id": m,
            "name": model.id2name(ObjType::Material, m).unwrap_or(""),
            "rgba": norm_f32_slice(&model.mat_rgba()[m * 4..m * 4 + 4])?,
            "texid": texid,
            "texrepeat": norm_f32_slice(&model.mat_texrepeat()[m * 2..m * 2 + 2])?,
            "texuniform": model.mat_texuniform()[m] != 0,
            "specular": normalize_f64(f64::from(model.mat_specular()[m]))?,
            "shininess": normalize_f64(f64::from(model.mat_shininess()[m]))?,
            "reflectance": normalize_f64(f64::from(model.mat_reflectance()[m]))?,
            "emission": normalize_f64(f64::from(model.mat_emission()[m]))?,
        }));
    }
    Ok(out)
}

fn extract_meshes(
    model: &MjModel,
    out_dir: &Path,
    files_manifest: &mut BTreeMap<String, String>,
) -> Result<Vec<Value>> {
    let mut out = Vec::with_capacity(model.nmesh());
    for m in 0..model.nmesh() {
        let (raw, vcount) = expand_mesh_vertices(model, m);
        let rel = write_asset(out_dir, &raw, files_manifest)?;
        out.push(json!({
            "id": m,
            "name": model.id2name(ObjType::Mesh, m).unwrap_or(""),
            "vertex_count": vcount,
            "layout": "pos3_norm3_uv2_f32",
            "asset": rel,
        }));
    }
    Ok(out)
}

fn extract_hfields(
    model: &MjModel,
    out_dir: &Path,
    files_manifest: &mut BTreeMap<String, String>,
) -> Result<Vec<Value>> {
    let mut out = Vec::with_capacity(model.nhfield());
    for hf in 0..model.nhfield() {
        let nrow = model.hfield_nrow()[hf] as usize;
        let ncol = model.hfield_ncol()[hf] as usize;
        let adr = model.hfield_adr()[hf] as usize;
        let data = &model.hfield_data()[adr..adr + nrow * ncol];
        let mut raw = Vec::with_capacity(data.len() * 4);
        for &v in data {
            raw.extend_from_slice(&v.to_le_bytes());
        }
        let rel = write_asset(out_dir, &raw, files_manifest)?;
        out.push(json!({
            "id": hf,
            "name": model.id2name(ObjType::HField, hf).unwrap_or(""),
            "nrow": nrow,
            "ncol": ncol,
            "size": norm_f64_slice(&model.hfield_size()[hf * 4..hf * 4 + 4])?,
            "asset": rel,
        }));
    }
    Ok(out)
}

fn extract_geoms(model: &MjModel) -> Result<Vec<Value>> {
    let mut out = Vec::with_capacity(model.ngeom());
    for g in 0..model.ngeom() {
        let Some(gtype) = GeomType::from_raw(model.geom_type()[g]).and_then(GeomType::scene_name)
        else {
            continue;
        };
        out.push(json!({
            "id": g,
            "name": model.id2name(ObjType::Geom, g).unwrap_or(""),
            "body_id": model.geom_bodyid()[g],
            "type": gtype,
            "group": model.geom_group()[g],
            "pos": norm_f64_slice(&model.geom_pos()[g * 3..g * 3 + 3])?,
            "quat": norm_f64_slice(&model.geom_quat()[g * 4..g * 4 + 4])?,
            "size": norm_f64_slice(&model.geom_size()[g * 3..g * 3 + 3])?,
            "rgba": norm_f32_slice(&model.geom_rgba()[g * 4..g * 4 + 4])?,
            "mat_id": model.geom_matid()[g],
            "data_id": model.geom_dataid()[g],
            "contype": model.geom_contype()[g],
            "conaffinity": model.geom_conaffinity()[g],
        }));
    }
    Ok(out)
}

fn extract_lights(model: &MjModel) -> Result<Vec<Value>> {
    let mut out = Vec::with_capacity(model.nlight());
    for li in 0..model.nlight() {
        let Some(ltype) =
            LightType::from_raw(model.light_type()[li]).and_then(LightType::scene_name)
        else {
            bail!(
                "Unsupported MuJoCo light type id {} for light {li}",
                model.light_type()[li]
            );
        };
        out.push(json!({
            "id": li,
            "name": model.id2name(ObjType::Light, li).unwrap_or(""),
            "body_id": model.light_bodyid()[li],
            "type": ltype,
            "pos": norm_f64_slice(&model.light_pos()[li * 3..li * 3 + 3])?,
            "dir": norm_f64_slice(&model.light_dir()[li * 3..li * 3 + 3])?,
            "ambient": norm_f32_slice(&model.light_ambient()[li * 3..li * 3 + 3])?,
            "diffuse": norm_f32_slice(&model.light_diffuse()[li * 3..li * 3 + 3])?,
            "specular": norm_f32_slice(&model.light_specular()[li * 3..li * 3 + 3])?,
            "castshadow": model.light_castshadow()[li] != 0,
        }));
    }
    Ok(out)
}

fn extract_cameras(model: &MjModel) -> Result<Vec<Value>> {
    let mut out = Vec::with_capacity(model.ncam());
    for ci in 0..model.ncam() {
        let fovy = normalize_f64(model.cam_fovy()[ci])?;
        if fovy <= 1.0 || fovy >= 179.0 {
            continue;
        }
        out.push(json!({
            "id": ci,
            "name": model.id2name(ObjType::Camera, ci).unwrap_or(""),
            "body_id": model.cam_bodyid()[ci],
            "pos": norm_f64_slice(&model.cam_pos()[ci * 3..ci * 3 + 3])?,
            "quat": norm_f64_slice(&model.cam_quat()[ci * 4..ci * 4 + 4])?,
            "fovy": fovy,
        }));
    }
    Ok(out)
}

fn extract_visual_params(model: &MjModel) -> Result<Value> {
    let vs = model.vis_stat();
    Ok(json!({
        "stat": {
            "meansize": normalize_f64(vs.stat_meansize)?,
            "extent": normalize_f64(vs.stat_extent)?,
        },
        "scale": {
            "contactwidth": normalize_f64(f64::from(vs.vis_scale_contactwidth))?,
            "contactheight": normalize_f64(f64::from(vs.vis_scale_contactheight))?,
            "forcewidth": normalize_f64(f64::from(vs.vis_scale_forcewidth))?,
        },
        "map": {
            "force": normalize_f64(f64::from(vs.vis_map_force))?,
        },
        "rgba": {
            "contactpoint": norm_f32_slice(&vs.vis_rgba_contactpoint)?,
            "contactforce": norm_f32_slice(&vs.vis_rgba_contactforce)?,
        },
        "headlight": {
            "ambient": norm_f32_slice(&vs.vis_headlight_ambient)?,
            "diffuse": norm_f32_slice(&vs.vis_headlight_diffuse)?,
            "specular": norm_f32_slice(&vs.vis_headlight_specular)?,
            "active": vs.vis_headlight_active != 0,
        },
        "fog": {
            "rgba": norm_f32_slice(&vs.vis_rgba_fog)?,
            "start": normalize_f64(f64::from(vs.vis_map_fogstart))?,
            "end": normalize_f64(f64::from(vs.vis_map_fogend))?,
        },
    }))
}

fn resolve_robot_root_body_id(
    model: &MjModel,
    robot_body_ids: &BTreeSet<usize>,
    explicit_root_body_id: Option<usize>,
) -> Result<Option<usize>> {
    let nbody = model.nbody();
    if let Some(rid) = explicit_root_body_id {
        ensure!(
            rid > 0 && rid < nbody,
            "Invalid robot_root_body_id {rid} for model nbody={nbody}"
        );
        return Ok(Some(rid));
    }
    let free_type = JointType::Free as i32;
    for j in 0..model.njnt() {
        if model.jnt_type()[j] == free_type {
            let bid = model.jnt_bodyid()[j] as usize;
            if robot_body_ids.is_empty() || robot_body_ids.contains(&bid) {
                return Ok(Some(bid));
            }
        }
    }
    if let Some(&min_id) = robot_body_ids.iter().next() {
        return Ok(Some(min_id));
    }
    Ok((nbody > 1).then_some(1))
}

/// Inputs for [`extract_scene_json`].
pub struct SceneExtractInput<'a> {
    pub model: &'a MjModel,
    pub robot_body_ids: &'a BTreeSet<usize>,
    pub world_body_ids: &'a BTreeSet<usize>,
    pub active_safe_mocap: &'a [bool],
    pub layout_sha256: &'a str,
    pub camera_mount_sha256: &'a str,
    pub world_bundle_sha256: &'a str,
    pub world_mode: &'a str,
    pub scene_sha256: &'a str,
    pub mjb_sha256: &'a str,
    pub effective_world_sha256: &'a str,
    pub canonical_policy_binding_sha256: &'a str,
    pub out_dir: &'a Path,
    pub config_sha256: Option<&'a str>,
    pub robot_root_body_id: Option<usize>,
}

/// Extracts a compiled `MjModel` into `world-scene.json` + content-addressed `assets/<sha256>.bin`.
pub fn extract_scene_json(
    input: SceneExtractInput<'_>,
) -> Result<(Value, BTreeMap<String, String>)> {
    let model = input.model;
    ensure!(
        model.nbody() <= MAX_TOTAL_BODIES,
        "Compiled model nbody ({}) exceeds MAX_TOTAL_BODIES ({MAX_TOTAL_BODIES})",
        model.nbody()
    );
    ensure!(
        model.nmocap() <= MAX_WORLD_NMOCAP,
        "Compiled model nmocap ({}) exceeds MAX_WORLD_NMOCAP ({MAX_WORLD_NMOCAP})",
        model.nmocap()
    );

    let mut files_manifest = BTreeMap::new();
    files_manifest.insert("model.mjb".to_owned(), input.mjb_sha256.to_owned());

    let radii = compute_body_bound_radii(model)?;
    let interactive_mode = input.world_mode == "interactive_sandbox";

    let bodies = extract_bodies(
        model,
        input.robot_body_ids,
        input.world_body_ids,
        &radii,
        interactive_mode,
    );
    let textures = extract_textures(model, input.out_dir, &mut files_manifest)?;
    let materials = extract_materials(model)?;
    let meshes = extract_meshes(model, input.out_dir, &mut files_manifest)?;
    let hfields = extract_hfields(model, input.out_dir, &mut files_manifest)?;
    let geoms = extract_geoms(model)?;
    let lights = extract_lights(model)?;
    let cameras = extract_cameras(model)?;

    let mut digests = Map::new();
    digests.insert("scene_sha256".into(), json!(input.scene_sha256));
    digests.insert(
        "world_bundle_sha256".into(),
        json!(input.world_bundle_sha256),
    );
    digests.insert(
        "camera_mount_sha256".into(),
        json!(input.camera_mount_sha256),
    );
    digests.insert("layout_sha256".into(), json!(input.layout_sha256));
    digests.insert("mjb_sha256".into(), json!(input.mjb_sha256));
    digests.insert(
        "effective_world_sha256".into(),
        json!(input.effective_world_sha256),
    );
    digests.insert(
        "canonical_policy_binding_sha256".into(),
        json!(input.canonical_policy_binding_sha256),
    );
    if let Some(cfg_sha) = input.config_sha256 {
        digests.insert("config_sha256".into(), json!(cfg_sha));
    }

    let resolved_root =
        resolve_robot_root_body_id(model, input.robot_body_ids, input.robot_root_body_id)?;
    let mut doc = Map::new();
    doc.insert("schema_version".into(), json!(WORLD_SCHEMA_VERSION));
    doc.insert("assembly_version".into(), json!(WORLD_ASSEMBLY_VERSION));
    doc.insert("world_mode".into(), json!(input.world_mode));
    doc.insert("digests".into(), Value::Object(digests));
    doc.insert(
        "model_dims".into(),
        json!({
            "nq": model.nq(),
            "nv": model.nv(),
            "njnt": model.njnt(),
            "nbody": model.nbody(),
            "ngeom": model.ngeom(),
            "nmocap": model.nmocap(),
            "ncam": model.ncam(),
        }),
    );
    doc.insert("visual".into(), extract_visual_params(model)?);
    doc.insert("active_safe_mocap".into(), json!(input.active_safe_mocap));
    doc.insert("bodies".into(), Value::Array(bodies));
    doc.insert("textures".into(), Value::Array(textures));
    doc.insert("materials".into(), Value::Array(materials));
    doc.insert("meshes".into(), Value::Array(meshes));
    doc.insert("hfields".into(), Value::Array(hfields));
    doc.insert("geoms".into(), Value::Array(geoms));
    doc.insert("lights".into(), Value::Array(lights));
    doc.insert("cameras".into(), Value::Array(cameras));
    doc.insert("sites".into(), json!([]));
    doc.insert("files".into(), json!(files_manifest));
    if let Some(rid) = resolved_root {
        doc.insert("robot_root_body_id".into(), json!(rid));
    }

    Ok((Value::Object(doc), files_manifest))
}
