// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

// Surfaceless Mesa EGL offscreen renderer for MuJoCo 4.0.1 (runtime dlopen libEGL.so.1).

#include "mj_shim_internal.h"

#include <dlfcn.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef void* EglDisplay;
typedef void* EglConfig;
typedef void* EglSurface;
typedef void* EglContext;
typedef unsigned int EglBoolean;
typedef unsigned int EglEnum;
typedef int EglInt;
typedef void (*EglProc)(void);

#define ONBOARD_EGL_NONE 0x3038
#define ONBOARD_EGL_SURFACE_TYPE 0x3033
#define ONBOARD_EGL_PBUFFER_BIT 0x0001
#define ONBOARD_EGL_RENDERABLE_TYPE 0x3040
#define ONBOARD_EGL_OPENGL_BIT 0x0008
#define ONBOARD_EGL_WIDTH 0x3057
#define ONBOARD_EGL_HEIGHT 0x3056
#define ONBOARD_EGL_OPENGL_API 0x30A2
#define ONBOARD_EGL_PLATFORM_SURFACELESS_MESA 0x31DD
#define MIN_MJ_SCENE_MAXGEOM 1000
#define MJ_SCENE_GEOM_HEADROOM 512

typedef struct EglFns_ {
  EglInt (*eglGetError)(void);
  EglProc (*eglGetProcAddress)(const char*);
  EglDisplay (*eglGetPlatformDisplay)(EglEnum, void*, const intptr_t*);
  EglBoolean (*eglInitialize)(EglDisplay, EglInt*, EglInt*);
  EglBoolean (*eglTerminate)(EglDisplay);
  EglBoolean (*eglBindAPI)(EglEnum);
  EglBoolean (*eglChooseConfig)(EglDisplay, const EglInt*, EglConfig*, EglInt, EglInt*);
  EglSurface (*eglCreatePbufferSurface)(EglDisplay, EglConfig, const EglInt*);
  EglBoolean (*eglDestroySurface)(EglDisplay, EglSurface);
  EglContext (*eglCreateContext)(EglDisplay, EglConfig, EglContext, const EglInt*);
  EglBoolean (*eglDestroyContext)(EglDisplay, EglContext);
  EglBoolean (*eglMakeCurrent)(EglDisplay, EglSurface, EglSurface, EglContext);
} EglFns;

typedef struct MjEglRenderer_ {
  EglFns egl;
  EglDisplay display;
  EglSurface surface;
  EglContext context;
  int width;
  int height;
  int cam_id;
  mjrContext con;
  mjvScene scn;
  mjvOption opt;
  mjvCamera cam;
  unsigned char* scratch_rgb;
  int has_mjr_context;
  int has_mjv_scene;
} MjEglRenderer;

static pthread_mutex_t g_egl_mutex = PTHREAD_MUTEX_INITIALIZER;
static void* g_egl_lib = NULL;
static EglFns g_egl_fns;
static EglDisplay g_egl_display = NULL;
static int g_egl_active_count = 0;

static void format_egl_err(char* err, int err_sz, const char* op, EglInt code) {
  if (err && err_sz > 0) {
    snprintf(err, (size_t)err_sz, "%s failed (0x%04x)", op, (unsigned int)code);
  }
}

static int load_egl_sym(void* lib, const char* name, void* out_fn, char* err, int err_sz) {
  void* sym = dlsym(lib, name);
  if (!sym) {
    if (err && err_sz > 0) {
      snprintf(err, (size_t)err_sz, "Missing required libEGL symbol: %s", name);
    }
    return -1;
  }
  memcpy(out_fn, &sym, sizeof(sym));
  return 0;
}

static int ensure_egl_display_locked(char* err, int err_sz) {
  if (g_egl_display != NULL) return 0;

  // Note: LP_NUM_THREADS=1 must be set by the launcher/process environment before
  // spawning worker threads; calling setenv() here would be multi-threaded UB.

  if (!g_egl_lib) {
    g_egl_lib = dlopen("libEGL.so.1", RTLD_NOW | RTLD_LOCAL);
    if (!g_egl_lib) {
      const char* dl_err = dlerror();
      mj_shim_copy_err(err, err_sz, dl_err ? dl_err : "dlopen(libEGL.so.1) failed");
      return -1;
    }
    memset(&g_egl_fns, 0, sizeof(g_egl_fns));
    if (load_egl_sym(g_egl_lib, "eglGetError", &g_egl_fns.eglGetError, err, err_sz) != 0 ||
        load_egl_sym(g_egl_lib, "eglGetProcAddress", &g_egl_fns.eglGetProcAddress, err, err_sz) != 0 ||
        load_egl_sym(g_egl_lib, "eglInitialize", &g_egl_fns.eglInitialize, err, err_sz) != 0 ||
        load_egl_sym(g_egl_lib, "eglTerminate", &g_egl_fns.eglTerminate, err, err_sz) != 0 ||
        load_egl_sym(g_egl_lib, "eglBindAPI", &g_egl_fns.eglBindAPI, err, err_sz) != 0 ||
        load_egl_sym(g_egl_lib, "eglChooseConfig", &g_egl_fns.eglChooseConfig, err, err_sz) != 0 ||
        load_egl_sym(g_egl_lib, "eglCreatePbufferSurface", &g_egl_fns.eglCreatePbufferSurface, err, err_sz) != 0 ||
        load_egl_sym(g_egl_lib, "eglDestroySurface", &g_egl_fns.eglDestroySurface, err, err_sz) != 0 ||
        load_egl_sym(g_egl_lib, "eglCreateContext", &g_egl_fns.eglCreateContext, err, err_sz) != 0 ||
        load_egl_sym(g_egl_lib, "eglDestroyContext", &g_egl_fns.eglDestroyContext, err, err_sz) != 0 ||
        load_egl_sym(g_egl_lib, "eglMakeCurrent", &g_egl_fns.eglMakeCurrent, err, err_sz) != 0) {
      dlclose(g_egl_lib);
      g_egl_lib = NULL;
      return -1;
    }
    void* gpd = dlsym(g_egl_lib, "eglGetPlatformDisplay");
    if (!gpd && g_egl_fns.eglGetProcAddress) {
      EglProc ext = g_egl_fns.eglGetProcAddress("eglGetPlatformDisplayEXT");
      memcpy(&gpd, &ext, sizeof(gpd));
    }
    if (!gpd) {
      mj_shim_copy_err(err, err_sz, "libEGL.so.1 missing eglGetPlatformDisplay");
      dlclose(g_egl_lib);
      g_egl_lib = NULL;
      return -1;
    }
    memcpy(&g_egl_fns.eglGetPlatformDisplay, &gpd, sizeof(gpd));
  }

  EglDisplay dpy = g_egl_fns.eglGetPlatformDisplay(ONBOARD_EGL_PLATFORM_SURFACELESS_MESA, NULL, NULL);
  if (!dpy) {
    mj_shim_copy_err(err, err_sz, "EGL driver did not provide a surfaceless Mesa display");
    return -1;
  }
  EglInt major = 0, minor = 0;
  if (!g_egl_fns.eglInitialize(dpy, &major, &minor)) {
    format_egl_err(err, err_sz, "eglInitialize", g_egl_fns.eglGetError());
    return -1;
  }
  g_egl_display = dpy;
  return 0;
}

void mj_shim_egl_destroy(MjEglRenderer* r) {
  if (!r) return;
  const MjApiTable* api = mj_shim_get_api();
  if (r->display && r->surface && r->context) {
    r->egl.eglMakeCurrent(r->display, r->surface, r->surface, r->context);
  }
  if (api && r->has_mjv_scene) api->mjv_freeScene(&r->scn);
  if (api && r->has_mjr_context) api->mjr_freeContext(&r->con);
  if (r->display) {
    r->egl.eglMakeCurrent(r->display, NULL, NULL, NULL);
    if (r->context) r->egl.eglDestroyContext(r->display, r->context);
    if (r->surface) r->egl.eglDestroySurface(r->display, r->surface);
  }
  free(r->scratch_rgb);
  free(r);

  pthread_mutex_lock(&g_egl_mutex);
  if (g_egl_active_count > 0) g_egl_active_count--;
  if (g_egl_active_count == 0 && g_egl_display != NULL) {
    g_egl_fns.eglTerminate(g_egl_display);
    g_egl_display = NULL;
  }
  pthread_mutex_unlock(&g_egl_mutex);
}

MjEglRenderer* mj_shim_egl_create(const mjModel* m, int width, int height,
                                  const char* camera_name, char* err, int err_sz) {
  const MjApiTable* api = mj_shim_get_api();
  if (!api || !m) {
    mj_shim_copy_err(err, err_sz, "MuJoCo runtime not loaded or null model");
    return NULL;
  }
  if (width < 16 || height < 16 || width > 4096 || height > 4096) {
    mj_shim_copy_err(err, err_sz, "Camera dimensions out of bounds [16, 4096]");
    return NULL;
  }
  if (!camera_name || !camera_name[0]) {
    mj_shim_copy_err(err, err_sz, "Camera name must be non-empty");
    return NULL;
  }
  int cam_id = api->mj_name2id(m, mjOBJ_CAMERA, camera_name);
  if (cam_id < 0) {
    if (err && err_sz > 0) {
      snprintf(err, (size_t)err_sz, "MuJoCo camera '%s' not found in model", camera_name);
    }
    return NULL;
  }

  pthread_mutex_lock(&g_egl_mutex);
  if (ensure_egl_display_locked(err, err_sz) != 0) {
    pthread_mutex_unlock(&g_egl_mutex);
    return NULL;
  }
  EglFns fns = g_egl_fns;
  EglDisplay dpy = g_egl_display;
  g_egl_active_count++;
  pthread_mutex_unlock(&g_egl_mutex);

  MjEglRenderer* r = (MjEglRenderer*)calloc(1, sizeof(MjEglRenderer));
  if (!r) {
    mj_shim_copy_err(err, err_sz, "Out of memory allocating MjEglRenderer");
    pthread_mutex_lock(&g_egl_mutex);
    if (--g_egl_active_count == 0 && g_egl_display) {
      g_egl_fns.eglTerminate(g_egl_display);
      g_egl_display = NULL;
    }
    pthread_mutex_unlock(&g_egl_mutex);
    return NULL;
  }
  r->egl = fns;
  r->display = dpy;
  r->width = width;
  r->height = height;
  r->cam_id = cam_id;

  if (!r->egl.eglBindAPI(ONBOARD_EGL_OPENGL_API)) {
    format_egl_err(err, err_sz, "eglBindAPI", r->egl.eglGetError());
    mj_shim_egl_destroy(r);
    return NULL;
  }
  const EglInt cfg_attrs[] = {
      ONBOARD_EGL_SURFACE_TYPE, ONBOARD_EGL_PBUFFER_BIT,
      ONBOARD_EGL_RENDERABLE_TYPE, ONBOARD_EGL_OPENGL_BIT,
      ONBOARD_EGL_NONE,
  };
  EglConfig cfg = NULL;
  EglInt cfg_count = 0;
  if (!r->egl.eglChooseConfig(dpy, cfg_attrs, &cfg, 1, &cfg_count) || cfg_count != 1) {
    mj_shim_copy_err(err, err_sz, "EGL driver has no offscreen OpenGL pbuffer configuration");
    mj_shim_egl_destroy(r);
    return NULL;
  }
  const EglInt pbuf_attrs[] = {
      ONBOARD_EGL_WIDTH, width,
      ONBOARD_EGL_HEIGHT, height,
      ONBOARD_EGL_NONE,
  };
  r->surface = r->egl.eglCreatePbufferSurface(dpy, cfg, pbuf_attrs);
  if (!r->surface) {
    format_egl_err(err, err_sz, "eglCreatePbufferSurface", r->egl.eglGetError());
    mj_shim_egl_destroy(r);
    return NULL;
  }
  const EglInt ctx_attrs[] = {ONBOARD_EGL_NONE};
  r->context = r->egl.eglCreateContext(dpy, cfg, NULL, ctx_attrs);
  if (!r->context) {
    format_egl_err(err, err_sz, "eglCreateContext", r->egl.eglGetError());
    mj_shim_egl_destroy(r);
    return NULL;
  }
  if (!r->egl.eglMakeCurrent(dpy, r->surface, r->surface, r->context)) {
    format_egl_err(err, err_sz, "eglMakeCurrent", r->egl.eglGetError());
    mj_shim_egl_destroy(r);
    return NULL;
  }

  r->scratch_rgb = (unsigned char*)malloc((size_t)width * (size_t)height * 3u);
  if (!r->scratch_rgb) {
    mj_shim_copy_err(err, err_sz, "Out of memory allocating RGB readback buffer");
    mj_shim_egl_destroy(r);
    return NULL;
  }

  api->mjr_defaultContext(&r->con);
  api->mjr_makeContext(m, &r->con, mjFONTSCALE_100);
  r->has_mjr_context = 1;
  if (width > r->con.offWidth || height > r->con.offHeight) {
    api->mjr_resizeOffscreen(width, height, &r->con);
  }
  api->mjr_setBuffer(mjFB_OFFSCREEN, &r->con);

  int maxgeom = (int)m->ngeom * 2 + MJ_SCENE_GEOM_HEADROOM;
  if (maxgeom < MIN_MJ_SCENE_MAXGEOM) maxgeom = MIN_MJ_SCENE_MAXGEOM;
  api->mjv_defaultScene(&r->scn);
  api->mjv_makeScene(m, &r->scn, maxgeom);
  r->has_mjv_scene = 1;
  api->mjv_defaultOption(&r->opt);
  api->mjv_defaultCamera(&r->cam);
  r->cam.type = mjCAMERA_FIXED;
  r->cam.fixedcamid = cam_id;
  return r;
}

int mj_shim_egl_render_rgb24(MjEglRenderer* r, const mjModel* m, mjData* d,
                             unsigned char* out_rgb24, size_t out_len, char* err, int err_sz) {
  const MjApiTable* api = mj_shim_get_api();
  if (!api || !r || !m || !d || !out_rgb24) {
    mj_shim_copy_err(err, err_sz, "Invalid argument to mj_shim_egl_render_rgb24");
    return -1;
  }
  size_t row_bytes = (size_t)r->width * 3u;
  size_t expected = row_bytes * (size_t)r->height;
  if (out_len < expected) {
    mj_shim_copy_err(err, err_sz, "Output RGB24 buffer too small");
    return -1;
  }
  if (!r->egl.eglMakeCurrent(r->display, r->surface, r->surface, r->context)) {
    format_egl_err(err, err_sz, "eglMakeCurrent before render", r->egl.eglGetError());
    return -1;
  }
  mjrRect rect = {0, 0, r->width, r->height};
  api->mjv_updateScene(m, d, &r->opt, NULL, &r->cam, mjCAT_ALL, &r->scn);
  api->mjr_render(rect, &r->scn, &r->con);
  api->mjr_readPixels(r->scratch_rgb, NULL, rect, &r->con);

  // Flip vertically from OpenGL bottom-left origin to top-down RGB24 scanline order.
  for (int y = 0; y < r->height; ++y) {
    const unsigned char* src_row = r->scratch_rgb + (size_t)(r->height - 1 - y) * row_bytes;
    unsigned char* dst_row = out_rgb24 + (size_t)y * row_bytes;
    memcpy(dst_row, src_row, row_bytes);
  }
  return 0;
}
