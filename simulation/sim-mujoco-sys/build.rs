// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Compiles the three focused C11 shims against vendored MuJoCo 4.0.1 headers.
//! Zero link-time dependency on `libmujoco` or `libEGL` (both are loaded via `dlopen`).

fn main() {
    println!("cargo:rerun-if-changed=c_shim/mj_shim_internal.h");
    println!("cargo:rerun-if-changed=c_shim/mj_core_shim.c");
    println!("cargo:rerun-if-changed=c_shim/mj_spec_shim.c");
    println!("cargo:rerun-if-changed=c_shim/egl_render_shim.c");
    println!("cargo:rerun-if-changed=vendor/mujoco-4.0.1/include/mujoco/mujoco.h");

    cc::Build::new()
        .file("c_shim/mj_core_shim.c")
        .file("c_shim/mj_spec_shim.c")
        .file("c_shim/egl_render_shim.c")
        .include("vendor/mujoco-4.0.1/include")
        .include("c_shim")
        .define("_POSIX_C_SOURCE", "200809L")
        .flag_if_supported("-std=c11")
        .flag_if_supported("-Wall")
        .flag_if_supported("-Wextra")
        .compile("onboard_mujoco_shims");

    println!("cargo:rustc-link-lib=dl");
}
