// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

// Core MuJoCo 4.0.1 runtime dlopen loader, ABI guard, model/data lifecycle, and typed accessors.

#include "mj_shim_internal.h"

#include <dlfcn.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static pthread_mutex_t g_load_mutex = PTHREAD_MUTEX_INITIALIZER;
static MjApiTable g_api;
static void* g_handle = NULL;
static _Atomic int g_loaded = 0;
static char g_loaded_path[4096];

void mj_shim_copy_err(char* dst, int dst_sz, const char* msg) {
  if (!dst || dst_sz <= 0) return;
  snprintf(dst, (size_t)dst_sz, "%s", msg ? msg : "");
}

const MjApiTable* mj_shim_get_api(void) {
  return atomic_load_explicit(&g_loaded, memory_order_acquire) ? &g_api : NULL;
}

void mj_shim_option_to_pod(const mjOption* src, MjOptionPod* dst) {
  dst->timestep = src->timestep; memcpy(dst->gravity, src->gravity, sizeof(dst->gravity));
  dst->integrator = src->integrator; dst->iterations = src->iterations;
  dst->ls_iterations = src->ls_iterations; dst->ccd_iterations = src->ccd_iterations;
  dst->disableflags = src->disableflags; dst->enableflags = src->enableflags;
}

void mj_shim_pod_to_option(const MjOptionPod* src, mjOption* dst) {
  dst->timestep = src->timestep; memcpy(dst->gravity, src->gravity, sizeof(dst->gravity));
  dst->integrator = src->integrator; dst->iterations = src->iterations;
  dst->ls_iterations = src->ls_iterations; dst->ccd_iterations = src->ccd_iterations;
  dst->disableflags = src->disableflags; dst->enableflags = src->enableflags;
}

static int resolve_sym(void* handle, const char* name, void* out_fn, char* err, int err_sz) {
  void* sym = dlsym(handle, name);
  if (!sym) {
    if (err && err_sz > 0) snprintf(err, (size_t)err_sz, "Missing MuJoCo 4.0.1 symbol: %s", name);
    return -1;
  }
  memcpy(out_fn, &sym, sizeof(sym));
  return 0;
}

#define L(f) if (resolve_sym(handle, #f, &tmp.f, err, err_sz) != 0) goto fail_close

int mj_shim_load(const char* lib_path, char* err, int err_sz) {
  if (!lib_path || !lib_path[0]) {
    mj_shim_copy_err(err, err_sz, "MuJoCo library path must be non-empty");
    return -1;
  }
  pthread_mutex_lock(&g_load_mutex);
  if (atomic_load_explicit(&g_loaded, memory_order_relaxed) && strcmp(g_loaded_path, lib_path) == 0) {
    pthread_mutex_unlock(&g_load_mutex);
    return 0;
  }
  void* handle = dlopen(lib_path, RTLD_NOW | RTLD_LOCAL);
  if (!handle) {
    const char* dl_err = dlerror();
    mj_shim_copy_err(err, err_sz, dl_err ? dl_err : "dlopen failed for MuJoCo library");
    pthread_mutex_unlock(&g_load_mutex);
    return -1;
  }
  MjApiTable tmp;
  memset(&tmp, 0, sizeof(tmp));
  if (resolve_sym(handle, "mj_versionString", &tmp.mj_versionString, err, err_sz) != 0) {
    goto fail_close;
  }
  const char* ver = tmp.mj_versionString();
  if (!ver || strcmp(ver, "4.0.1") != 0) {
    if (err && err_sz > 0) {
      snprintf(err, (size_t)err_sz,
               "MuJoCo ABI version guard failed: required exactly \"4.0.1\", got \"%s\"",
               ver ? ver : "<null>");
    }
    dlclose(handle);
    pthread_mutex_unlock(&g_load_mutex);
    return -2;
  }

  L(mj_defaultVFS); L(mj_addBufferVFS); L(mj_deleteVFS);
  L(mj_loadXML); L(mj_loadModel); L(mj_loadModelBuffer);
  L(mj_copyModel); L(mj_deleteModel); L(mj_embedAssets);
  L(mj_sizeModel); L(mj_saveModel); L(mj_makeData);
  L(mj_resetData); L(mj_deleteData); L(mj_step); L(mj_step1); L(mj_step2); L(mj_forward);
  L(mj_name2id); L(mj_id2name); L(mj_contactForce); L(mj_applyFT); L(mju_quat2Mat);
  L(mj_makeSpec); L(mj_copySpec); L(mj_deleteSpec);
  L(mj_parseXML); L(mj_parseXMLString); L(mj_compile); L(mjs_getError);
  L(mjs_attach); L(mjs_delete); L(mjs_findBody); L(mjs_findElement);
  L(mjs_firstElement); L(mjs_nextElement); L(mjs_firstChild); L(mjs_nextChild);
  L(mjs_getParent); L(mjs_getId); L(mjs_getName); L(mjs_setName);
  L(mjs_setString); L(mjs_getString); L(mjs_addFrame); L(mjs_addBody);
  L(mjs_addGeom); L(mjs_addJoint); L(mjs_addCamera); L(mjs_addActuator);
  L(mjs_setToMotor); L(mjs_addEquality); L(mjs_addExclude);
  L(mjs_asBody); L(mjs_asGeom); L(mjs_asJoint); L(mjs_asCamera);
  L(mjs_asActuator); L(mjs_asEquality); L(mjs_asFrame); L(mjs_asExclude); L(mjs_asSite);
  L(mjv_defaultScene); L(mjv_makeScene); L(mjv_freeScene);
  L(mjv_defaultOption); L(mjv_defaultCamera); L(mjv_updateScene);
  L(mjr_defaultContext); L(mjr_makeContext); L(mjr_resizeOffscreen);
  L(mjr_freeContext); L(mjr_setBuffer); L(mjr_render); L(mjr_readPixels);

  if (!atomic_load_explicit(&g_loaded, memory_order_relaxed)) {
    g_api = tmp;
    g_handle = handle;
    snprintf(g_loaded_path, sizeof(g_loaded_path), "%s", lib_path);
    atomic_store_explicit(&g_loaded, 1, memory_order_release);
  } else if (g_handle != NULL) {
    dlclose(handle);
  }
  pthread_mutex_unlock(&g_load_mutex);
  return 0;

fail_close:
  dlclose(handle);
  pthread_mutex_unlock(&g_load_mutex);
  return -3;
}
#undef L

const char* mj_shim_version_string(void) {
  const MjApiTable* api = mj_shim_get_api();
  return api ? api->mj_versionString() : NULL;
}

mjVFS* mj_shim_vfs_new(void) {
  const MjApiTable* api = mj_shim_get_api();
  if (!api) return NULL;
  mjVFS* vfs = (mjVFS*)calloc(1, sizeof(mjVFS));
  if (vfs) api->mj_defaultVFS(vfs);
  return vfs;
}

int mj_shim_vfs_add_buffer(mjVFS* vfs, const char* name, const void* data, int len) {
  const MjApiTable* api = mj_shim_get_api();
  return (api && vfs && name) ? api->mj_addBufferVFS(vfs, name, data, len) : -1;
}

void mj_shim_vfs_free(mjVFS* vfs) {
  const MjApiTable* api = mj_shim_get_api();
  if (!vfs) return;
  if (api) api->mj_deleteVFS(vfs);
  free(vfs);
}

mjModel* mj_shim_load_xml(const char* filename, const mjVFS* vfs, char* err, int err_sz) {
  const MjApiTable* api = mj_shim_get_api();
  if (!api) {
    mj_shim_copy_err(err, err_sz, "MuJoCo runtime not loaded");
    return NULL;
  }
  return api->mj_loadXML(filename, vfs, err, err_sz);
}

mjModel* mj_shim_load_model_file(const char* filename, const mjVFS* vfs) {
  const MjApiTable* api = mj_shim_get_api();
  return api ? api->mj_loadModel(filename, vfs) : NULL;
}

mjModel* mj_shim_load_model_buffer(const void* buf, int64_t sz) {
  const MjApiTable* api = mj_shim_get_api();
  return api ? api->mj_loadModelBuffer(buf, (mjtSize)sz) : NULL;
}

mjModel* mj_shim_copy_model(const mjModel* src) {
  const MjApiTable* api = mj_shim_get_api();
  return (api && src) ? api->mj_copyModel(NULL, src) : NULL;
}

void mj_shim_delete_model(mjModel* m) {
  const MjApiTable* api = mj_shim_get_api();
  if (api && m) api->mj_deleteModel(m);
}

mjModel* mj_shim_embed_assets(const mjModel* m, char* err, int err_sz) {
  const MjApiTable* api = mj_shim_get_api();
  if (!api || !m) {
    mj_shim_copy_err(err, err_sz, "MuJoCo runtime not loaded or null model");
    return NULL;
  }
  return api->mj_embedAssets(m, err, err_sz);
}

int64_t mj_shim_size_model(const mjModel* m) {
  const MjApiTable* api = mj_shim_get_api();
  return (api && m) ? (int64_t)api->mj_sizeModel(m) : -1;
}

int mj_shim_save_model_buffer(const mjModel* m, void* buf, int64_t sz) {
  const MjApiTable* api = mj_shim_get_api();
  if (!api || !m || !buf || sz <= 0) return -1;
  api->mj_saveModel(m, NULL, buf, (mjtSize)sz);
  return 0;
}

mjData* mj_shim_make_data(const mjModel* m) {
  const MjApiTable* api = mj_shim_get_api();
  return (api && m) ? api->mj_makeData(m) : NULL;
}

void mj_shim_reset_data(const mjModel* m, mjData* d) {
  const MjApiTable* api = mj_shim_get_api();
  if (api && m && d) api->mj_resetData(m, d);
}

void mj_shim_delete_data(mjData* d) {
  const MjApiTable* api = mj_shim_get_api();
  if (api && d) api->mj_deleteData(d);
}

void mj_shim_step(const mjModel* m, mjData* d) { mj_shim_get_api()->mj_step(m, d); }
void mj_shim_step1(const mjModel* m, mjData* d) { mj_shim_get_api()->mj_step1(m, d); }
void mj_shim_step2(const mjModel* m, mjData* d) { mj_shim_get_api()->mj_step2(m, d); }
void mj_shim_forward(const mjModel* m, mjData* d) { mj_shim_get_api()->mj_forward(m, d); }

int mj_shim_name2id(const mjModel* m, int objtype, const char* name) {
  const MjApiTable* api = mj_shim_get_api();
  return (api && m && name) ? api->mj_name2id(m, objtype, name) : -1;
}

const char* mj_shim_id2name(const mjModel* m, int objtype, int id) {
  const MjApiTable* api = mj_shim_get_api();
  return (api && m) ? api->mj_id2name(m, objtype, id) : NULL;
}

void mj_shim_contact_force(const mjModel* m, const mjData* d, int id, double out[6]) {
  mj_shim_get_api()->mj_contactForce(m, d, id, out);
}

void mj_shim_apply_ft(const mjModel* m, mjData* d, const double force[3], const double torque[3],
                      const double point[3], int body, double* qfrc_target) {
  mj_shim_get_api()->mj_applyFT(m, d, force, torque, point, body, qfrc_target);
}

void mj_shim_quat2mat(double out[9], const double quat[4]) {
  mj_shim_get_api()->mju_quat2Mat(out, quat);
}

typedef struct MjModelDims_ {
  int64_t nq, nv, nu, nactuator, nout, na;
  int64_t nbody, njnt, ngeom, nsite, ncam, nlight, nflex;
  int64_t nmesh, nmeshvert, nmeshnormal, nmeshtexcoord, nmeshface;
  int64_t nskin, nhfield, nhfielddata, ntex, ntexdata, nmat, neq, ntendon, nmocap, nkey;
} MjModelDims;

#define C(f) o->f = m->f

void mj_shim_model_dims(const mjModel* m, MjModelDims* o) {
  C(nq); C(nv); C(nu); C(nactuator); C(nout); C(na); C(nbody); C(njnt); C(ngeom); C(nsite);
  C(ncam); C(nlight); C(nflex); C(nmesh); C(nmeshvert); C(nmeshnormal); C(nmeshtexcoord);
  C(nmeshface); C(nskin); C(nhfield); C(nhfielddata); C(ntex); C(ntexdata); C(nmat);
  C(neq); C(ntendon); C(nmocap); C(nkey);
}

typedef struct MjModelPtrs_ {
  double* qpos0;
  int *body_parentid, *body_rootid, *body_weldid, *body_mocapid;
  int *body_jntnum, *body_jntadr, *body_dofnum, *body_dofadr, *body_geomnum, *body_geomadr;
  double *body_pos, *body_quat, *body_mass;
  int *jnt_type, *jnt_qposadr, *jnt_dofadr, *jnt_bodyid;
  uint8_t* jnt_limited; double* jnt_range;
  double *dof_frictionloss, *dof_damping, *dof_armature, *dof_solref, *dof_solimp;
  int *actuator_trntype, *actuator_trnid;
  uint8_t *actuator_forcelimited, *actuator_ctrllimited;
  double *actuator_forcerange, *actuator_ctrlrange, *actuator_gear;
  int *eq_type, *eq_obj1id, *eq_obj2id, *eq_objtype;
  uint8_t* eq_active0; double* eq_data;
  int *geom_type, *geom_contype, *geom_conaffinity, *geom_condim;
  int *geom_bodyid, *geom_dataid, *geom_matid, *geom_group, *geom_priority;
  double *geom_size, *geom_rbound, *geom_pos, *geom_quat, *geom_friction; float* geom_rgba;
  int *mesh_vertadr, *mesh_vertnum, *mesh_faceadr, *mesh_facenum;
  int *mesh_normaladr, *mesh_normalnum, *mesh_texcoordadr, *mesh_texcoordnum;
  int *mesh_face, *mesh_facenormal, *mesh_facetexcoord;
  float *mesh_vert, *mesh_normal, *mesh_texcoord;
  int *hfield_nrow, *hfield_ncol, *hfield_adr; double* hfield_size; float* hfield_data;
  int *tex_type, *tex_colorspace, *tex_height, *tex_width, *tex_nchannel;
  int64_t* tex_adr; uint8_t* tex_data;
  int* mat_texid; uint8_t* mat_texuniform;
  float *mat_texrepeat, *mat_emission, *mat_specular, *mat_shininess, *mat_reflectance, *mat_rgba;
  int *light_type, *light_bodyid; uint8_t* light_castshadow;
  double *light_pos, *light_dir; float *light_ambient, *light_diffuse, *light_specular;
  int *cam_mode, *cam_bodyid, *cam_targetbodyid, *cam_projection, *cam_resolution;
  double *cam_pos, *cam_quat, *cam_fovy;
} MjModelPtrs;

void mj_shim_model_ptrs(const mjModel* m, MjModelPtrs* o) {
  C(qpos0); C(body_parentid); C(body_rootid); C(body_weldid); C(body_mocapid);
  C(body_jntnum); C(body_jntadr); C(body_dofnum); C(body_dofadr); C(body_geomnum); C(body_geomadr);
  C(body_pos); C(body_quat); C(body_mass);
  C(jnt_type); C(jnt_qposadr); C(jnt_dofadr); C(jnt_bodyid);
  o->jnt_limited = (uint8_t*)m->jnt_limited; C(jnt_range);
  C(dof_frictionloss); C(dof_damping); C(dof_armature); C(dof_solref); C(dof_solimp);
  C(actuator_trntype); C(actuator_trnid);
  o->actuator_forcelimited = (uint8_t*)m->actuator_forcelimited;
  o->actuator_ctrllimited = (uint8_t*)m->actuator_ctrllimited;
  C(actuator_forcerange); C(actuator_ctrlrange); C(actuator_gear);
  C(eq_type); C(eq_obj1id); C(eq_obj2id); C(eq_objtype);
  o->eq_active0 = (uint8_t*)m->eq_active0; C(eq_data);
  C(geom_type); C(geom_contype); C(geom_conaffinity); C(geom_condim); C(geom_bodyid);
  C(geom_dataid); C(geom_matid); C(geom_group); C(geom_priority);
  C(geom_size); C(geom_rbound); C(geom_pos); C(geom_quat); C(geom_friction); C(geom_rgba);
  C(mesh_vertadr); C(mesh_vertnum); C(mesh_faceadr); C(mesh_facenum);
  C(mesh_normaladr); C(mesh_normalnum); C(mesh_texcoordadr); C(mesh_texcoordnum);
  C(mesh_face); C(mesh_facenormal); C(mesh_facetexcoord);
  C(mesh_vert); C(mesh_normal); C(mesh_texcoord);
  C(hfield_nrow); C(hfield_ncol); C(hfield_adr); C(hfield_size); C(hfield_data);
  C(tex_type); C(tex_colorspace); C(tex_height); C(tex_width); C(tex_nchannel);
  o->tex_adr = (int64_t*)m->tex_adr; o->tex_data = (uint8_t*)m->tex_data;
  C(mat_texid); o->mat_texuniform = (uint8_t*)m->mat_texuniform;
  C(mat_texrepeat); C(mat_emission); C(mat_specular); C(mat_shininess);
  C(mat_reflectance); C(mat_rgba);
  C(light_type); C(light_bodyid); o->light_castshadow = (uint8_t*)m->light_castshadow;
  C(light_pos); C(light_dir); C(light_ambient); C(light_diffuse); C(light_specular);
  C(cam_mode); C(cam_bodyid); C(cam_targetbodyid); C(cam_projection); C(cam_resolution);
  C(cam_pos); C(cam_quat); C(cam_fovy);
}
#undef C

void mj_shim_model_get_opt(const mjModel* m, MjOptionPod* out) {
  mj_shim_option_to_pod(&m->opt, out);
}

void mj_shim_model_set_opt(mjModel* m, const MjOptionPod* opt) {
  mj_shim_pod_to_option(opt, &m->opt);
}

void mj_shim_model_get_vis_stat(const mjModel* m, MjVisStatPod* o) {
  o->stat_meansize = m->stat.meansize; o->stat_extent = m->stat.extent;
  o->vis_scale_contactwidth = m->vis.scale.contactwidth;
  o->vis_scale_contactheight = m->vis.scale.contactheight;
  o->vis_scale_forcewidth = m->vis.scale.forcewidth;
  o->vis_map_force = m->vis.map.force;
  o->vis_map_fogstart = m->vis.map.fogstart; o->vis_map_fogend = m->vis.map.fogend;
  memcpy(o->vis_rgba_contactpoint, m->vis.rgba.contactpoint, sizeof(o->vis_rgba_contactpoint));
  memcpy(o->vis_rgba_contactforce, m->vis.rgba.contactforce, sizeof(o->vis_rgba_contactforce));
  memcpy(o->vis_rgba_fog, m->vis.rgba.fog, sizeof(o->vis_rgba_fog));
  memcpy(o->vis_headlight_ambient, m->vis.headlight.ambient, sizeof(o->vis_headlight_ambient));
  memcpy(o->vis_headlight_diffuse, m->vis.headlight.diffuse, sizeof(o->vis_headlight_diffuse));
  memcpy(o->vis_headlight_specular, m->vis.headlight.specular, sizeof(o->vis_headlight_specular));
  o->vis_headlight_active = m->vis.headlight.active;
  o->vis_global_offwidth = m->vis.global.offwidth;
  o->vis_global_offheight = m->vis.global.offheight;
}

typedef struct MjDataPtrs_ {
  double time;
  int32_t ncon, nefc;
  double *qpos, *qvel, *qacc_warmstart, *ctrl, *qfrc_applied, *xfrc_applied;
  uint8_t* eq_active;
  double *mocap_pos, *mocap_quat, *xpos, *xquat, *xmat, *xipos;
  double *geom_xpos, *geom_xmat, *cam_xpos, *cam_xmat;
  double *qfrc_bias, *qfrc_actuator, *qfrc_constraint;
  int *efc_type, *efc_id;
  double* efc_force;
} MjDataPtrs;

void mj_shim_data_ptrs(mjData* d, MjDataPtrs* o) {
  o->time = d->time; o->ncon = d->ncon; o->nefc = d->nefc;
  o->qpos = d->qpos; o->qvel = d->qvel; o->qacc_warmstart = d->qacc_warmstart;
  o->ctrl = d->ctrl; o->qfrc_applied = d->qfrc_applied; o->xfrc_applied = d->xfrc_applied;
  o->eq_active = (uint8_t*)d->eq_active;
  o->mocap_pos = d->mocap_pos; o->mocap_quat = d->mocap_quat;
  o->xpos = d->xpos; o->xquat = d->xquat; o->xmat = d->xmat; o->xipos = d->xipos;
  o->geom_xpos = d->geom_xpos; o->geom_xmat = d->geom_xmat;
  o->cam_xpos = d->cam_xpos; o->cam_xmat = d->cam_xmat;
  o->qfrc_bias = d->qfrc_bias; o->qfrc_actuator = d->qfrc_actuator;
  o->qfrc_constraint = d->qfrc_constraint;
  o->efc_type = d->efc_type; o->efc_id = d->efc_id; o->efc_force = d->efc_force;
}

typedef struct MjContactPod_ {
  double dist, pos[3], frame[9];
  int32_t dim, geom1, geom2, exclude, efc_address;
} MjContactPod;

int mj_shim_data_contact(const mjData* d, int idx, MjContactPod* o) {
  if (!d || !o || idx < 0 || idx >= d->ncon) return -1;
  const mjContact* c = &d->contact[idx];
  o->dist = c->dist;
  memcpy(o->pos, c->pos, sizeof(o->pos));
  memcpy(o->frame, c->frame, sizeof(o->frame));
  o->dim = c->dim; o->geom1 = c->geom1; o->geom2 = c->geom2;
  o->exclude = c->exclude; o->efc_address = c->efc_address;
  return 0;
}

int mj_shim_data_warning_number(const mjData* d, int warn_id) {
  return (d && warn_id >= 0 && warn_id < mjNWARNING) ? d->warning[warn_id].number : 0;
}
