// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

// Complete MuJoCo 4.0.1 mjSpec programmatic compiler C shim.

#include "mj_shim_internal.h"

#include <string.h>

#define CPY(dst, src) memcpy((dst), (src), sizeof(dst))

mjSpec* mj_shim_spec_make(void) {
  const MjApiTable* api = mj_shim_get_api();
  return api ? api->mj_makeSpec() : NULL;
}

mjSpec* mj_shim_spec_copy(const mjSpec* s) {
  const MjApiTable* api = mj_shim_get_api();
  return (api && s) ? api->mj_copySpec(s) : NULL;
}

void mj_shim_spec_delete(mjSpec* s) {
  const MjApiTable* api = mj_shim_get_api();
  if (api && s) api->mj_deleteSpec(s);
}

mjSpec* mj_shim_spec_parse_xml(const char* filename, const mjVFS* vfs, char* err, int err_sz) {
  const MjApiTable* api = mj_shim_get_api();
  if (!api) {
    mj_shim_copy_err(err, err_sz, "MuJoCo runtime not loaded");
    return NULL;
  }
  return api->mj_parseXML(filename, vfs, err, err_sz);
}

mjSpec* mj_shim_spec_parse_xml_string(const char* xml, const mjVFS* vfs, char* err, int err_sz) {
  const MjApiTable* api = mj_shim_get_api();
  if (!api) {
    mj_shim_copy_err(err, err_sz, "MuJoCo runtime not loaded");
    return NULL;
  }
  return api->mj_parseXMLString(xml, vfs, err, err_sz);
}

mjModel* mj_shim_spec_compile(mjSpec* s, const mjVFS* vfs, char* err, int err_sz) {
  const MjApiTable* api = mj_shim_get_api();
  if (!api || !s) {
    mj_shim_copy_err(err, err_sz, "MuJoCo runtime not loaded or null spec");
    return NULL;
  }
  mjModel* m = api->mj_compile(s, vfs);
  if (!m) {
    const char* se = api->mjs_getError(s);
    mj_shim_copy_err(err, err_sz, (se && se[0]) ? se : "mj_compile failed");
  }
  return m;
}

void mj_shim_spec_get_opt(const mjSpec* s, MjOptionPod* o) { mj_shim_option_to_pod(&s->option, o); }
void mj_shim_spec_set_opt(mjSpec* s, const MjOptionPod* o) { mj_shim_pod_to_option(o, &s->option); }

typedef struct MjCompilerPod_ {
  uint8_t autolimits, degree, balanceinertia, fusestatic, usethread, strippath;
  int32_t inertiafromgeom, alignfree, conflict;
  double boundmass, boundinertia;
} MjCompilerPod;

void mj_shim_spec_get_compiler(const mjSpec* s, MjCompilerPod* o) {
  o->autolimits = s->compiler.autolimits ? 1u : 0u;
  o->degree = s->compiler.degree ? 1u : 0u;
  o->balanceinertia = s->compiler.balanceinertia ? 1u : 0u;
  o->fusestatic = s->compiler.fusestatic ? 1u : 0u;
  o->usethread = s->compiler.usethread ? 1u : 0u;
  o->strippath = s->strippath ? 1u : 0u;
  o->inertiafromgeom = (int32_t)s->compiler.inertiafromgeom;
  o->alignfree = s->compiler.alignfree ? 1 : 0;
  o->conflict = (int32_t)s->compiler.conflict;
  o->boundmass = s->compiler.boundmass;
  o->boundinertia = s->compiler.boundinertia;
}

void mj_shim_spec_set_compiler(mjSpec* s, const MjCompilerPod* c) {
  s->compiler.autolimits = c->autolimits != 0;
  s->compiler.degree = c->degree != 0;
  s->compiler.balanceinertia = c->balanceinertia != 0;
  s->compiler.fusestatic = c->fusestatic != 0;
  s->compiler.usethread = c->usethread != 0;
  s->strippath = c->strippath != 0;
  s->compiler.inertiafromgeom = (mjtInertiaFromGeom)c->inertiafromgeom;
  s->compiler.alignfree = c->alignfree != 0;
  s->compiler.conflict = (mjtConflict)c->conflict;
  s->compiler.boundmass = c->boundmass;
  s->compiler.boundinertia = c->boundinertia;
}

const char* mj_shim_spec_get_meshdir(const mjSpec* s) {
  const MjApiTable* api = mj_shim_get_api();
  return (api && s && s->compiler.meshdir) ? api->mjs_getString(s->compiler.meshdir) : NULL;
}
void mj_shim_spec_set_meshdir(mjSpec* s, const char* dir) {
  if (s && s->compiler.meshdir && dir) mj_shim_get_api()->mjs_setString(s->compiler.meshdir, dir);
}
void mj_shim_spec_set_texturedir(mjSpec* s, const char* dir) {
  if (s && s->compiler.texturedir && dir) mj_shim_get_api()->mjs_setString(s->compiler.texturedir, dir);
}

mjsBody* mj_shim_spec_find_body(const mjSpec* s, const char* name) {
  return mj_shim_get_api()->mjs_findBody(s, name);
}
mjsElement* mj_shim_spec_find_element(const mjSpec* s, int objtype, const char* name) {
  return mj_shim_get_api()->mjs_findElement(s, (mjtObj)objtype, name);
}
mjsElement* mj_shim_spec_first_element(const mjSpec* s, int objtype) {
  return mj_shim_get_api()->mjs_firstElement(s, (mjtObj)objtype);
}
mjsElement* mj_shim_spec_next_element(const mjSpec* s, const mjsElement* elem) {
  return mj_shim_get_api()->mjs_nextElement(s, elem);
}
mjsElement* mj_shim_body_first_child(const mjsBody* body, int objtype, int recurse) {
  return mj_shim_get_api()->mjs_firstChild(body, (mjtObj)objtype, recurse);
}
mjsElement* mj_shim_body_next_child(const mjsBody* body, const mjsElement* child, int recurse) {
  return mj_shim_get_api()->mjs_nextChild(body, child, recurse);
}
mjsBody* mj_shim_elem_parent(const mjsElement* e) { return mj_shim_get_api()->mjs_getParent(e); }
int mj_shim_elem_id(const mjsElement* e) { return mj_shim_get_api()->mjs_getId(e); }

const char* mj_shim_elem_name(mjsElement* elem) {
  const MjApiTable* api = mj_shim_get_api();
  if (!api || !elem) return NULL;
  mjString* s = api->mjs_getName(elem);
  return s ? api->mjs_getString(s) : NULL;
}
int mj_shim_elem_set_name(mjsElement* e, const char* n) { return mj_shim_get_api()->mjs_setName(e, n); }
int mj_shim_spec_delete_elem(mjSpec* s, mjsElement* e) { return mj_shim_get_api()->mjs_delete(s, e); }

mjsElement* mj_shim_spec_attach_to_frame(mjsFrame* frame, const mjSpec* child,
                                         const char* prefix, const char* suffix) {
  const MjApiTable* api = mj_shim_get_api();
  if (!api || !frame || !child) return NULL;
  return api->mjs_attach(frame->element, child->element, prefix ? prefix : "", suffix ? suffix : "");
}

mjsFrame* mj_shim_body_add_frame(mjsBody* b, mjsFrame* pf) { return mj_shim_get_api()->mjs_addFrame(b, pf); }
mjsBody* mj_shim_body_add_body(mjsBody* b) { return mj_shim_get_api()->mjs_addBody(b, NULL); }
mjsGeom* mj_shim_body_add_geom(mjsBody* b) { return mj_shim_get_api()->mjs_addGeom(b, NULL); }
mjsJoint* mj_shim_body_add_joint(mjsBody* b) { return mj_shim_get_api()->mjs_addJoint(b, NULL); }
mjsCamera* mj_shim_body_add_camera(mjsBody* b) { return mj_shim_get_api()->mjs_addCamera(b, NULL); }
mjsActuator* mj_shim_spec_add_actuator(mjSpec* s) { return mj_shim_get_api()->mjs_addActuator(s, NULL); }
const char* mj_shim_actuator_set_to_motor(mjsActuator* a) { return mj_shim_get_api()->mjs_setToMotor(a); }
mjsEquality* mj_shim_spec_add_equality(mjSpec* s) { return mj_shim_get_api()->mjs_addEquality(s, NULL); }
mjsExclude* mj_shim_spec_add_exclude(mjSpec* s) { return mj_shim_get_api()->mjs_addExclude(s); }

mjsBody* mj_shim_as_body(mjsElement* e) { return mj_shim_get_api()->mjs_asBody(e); }
mjsGeom* mj_shim_as_geom(mjsElement* e) { return mj_shim_get_api()->mjs_asGeom(e); }
mjsJoint* mj_shim_as_joint(mjsElement* e) { return mj_shim_get_api()->mjs_asJoint(e); }
mjsCamera* mj_shim_as_camera(mjsElement* e) { return mj_shim_get_api()->mjs_asCamera(e); }
mjsActuator* mj_shim_as_actuator(mjsElement* e) { return mj_shim_get_api()->mjs_asActuator(e); }
mjsEquality* mj_shim_as_equality(mjsElement* e) { return mj_shim_get_api()->mjs_asEquality(e); }
mjsFrame* mj_shim_as_frame(mjsElement* e) { return mj_shim_get_api()->mjs_asFrame(e); }
mjsExclude* mj_shim_as_exclude(mjsElement* e) { return mj_shim_get_api()->mjs_asExclude(e); }

mjsElement* mj_shim_body_element(mjsBody* x) { return x ? x->element : NULL; }
mjsElement* mj_shim_geom_element(mjsGeom* x) { return x ? x->element : NULL; }
mjsElement* mj_shim_joint_element(mjsJoint* x) { return x ? x->element : NULL; }
mjsElement* mj_shim_camera_element(mjsCamera* x) { return x ? x->element : NULL; }
mjsElement* mj_shim_actuator_element(mjsActuator* x) { return x ? x->element : NULL; }
mjsElement* mj_shim_equality_element(mjsEquality* x) { return x ? x->element : NULL; }
mjsElement* mj_shim_frame_element(mjsFrame* x) { return x ? x->element : NULL; }
mjsElement* mj_shim_exclude_element(mjsExclude* x) { return x ? x->element : NULL; }

typedef struct MjSpecBodyAttrs_ {
  double pos[3], quat[4], mass, ipos[3], iquat[4], inertia[3], gravcomp;
  uint8_t mocap;
} MjSpecBodyAttrs;

void mj_shim_body_get_attrs(const mjsBody* b, MjSpecBodyAttrs* o) {
  CPY(o->pos, b->pos); CPY(o->quat, b->quat); o->mass = b->mass; CPY(o->ipos, b->ipos);
  CPY(o->iquat, b->iquat); CPY(o->inertia, b->inertia); o->gravcomp = b->gravcomp;
  o->mocap = b->mocap ? 1u : 0u;
}
void mj_shim_body_set_attrs(mjsBody* b, const MjSpecBodyAttrs* a) {
  CPY(b->pos, a->pos); CPY(b->quat, a->quat); b->mass = a->mass; CPY(b->ipos, a->ipos);
  CPY(b->iquat, a->iquat); CPY(b->inertia, a->inertia); b->gravcomp = a->gravcomp;
  b->mocap = a->mocap != 0;
}

typedef struct MjSpecFrameAttrs_ {
  double pos[3], quat[4], scale[3];
} MjSpecFrameAttrs;

void mj_shim_frame_get_attrs(const mjsFrame* f, MjSpecFrameAttrs* o) {
  CPY(o->pos, f->pos); CPY(o->quat, f->quat); CPY(o->scale, f->scale);
}
void mj_shim_frame_set_attrs(mjsFrame* f, const MjSpecFrameAttrs* a) {
  CPY(f->pos, a->pos); CPY(f->quat, a->quat); CPY(f->scale, a->scale);
}

typedef struct MjSpecGeomAttrs_ {
  int32_t geom_type, contype, conaffinity, condim, priority, group;
  double pos[3], quat[4], size[3], friction[3], margin, gap, mass, density;
  float rgba[4];
} MjSpecGeomAttrs;

void mj_shim_geom_get_attrs(const mjsGeom* g, MjSpecGeomAttrs* o) {
  o->geom_type = (int32_t)g->type; o->contype = g->contype; o->conaffinity = g->conaffinity;
  o->condim = g->condim; o->priority = g->priority; o->group = g->group;
  CPY(o->pos, g->pos); CPY(o->quat, g->quat); CPY(o->size, g->size); CPY(o->friction, g->friction);
  o->margin = g->margin; o->gap = g->gap; o->mass = g->mass; o->density = g->density;
  CPY(o->rgba, g->rgba);
}
void mj_shim_geom_set_attrs(mjsGeom* g, const MjSpecGeomAttrs* a) {
  g->type = (mjtGeom)a->geom_type; g->contype = a->contype; g->conaffinity = a->conaffinity;
  g->condim = a->condim; g->priority = a->priority; g->group = a->group;
  CPY(g->pos, a->pos); CPY(g->quat, a->quat); CPY(g->size, a->size); CPY(g->friction, a->friction);
  g->margin = a->margin; g->gap = a->gap; g->mass = a->mass; g->density = a->density;
  CPY(g->rgba, a->rgba);
}
const char* mj_shim_geom_get_material(const mjsGeom* g) {
  return (g && g->material) ? mj_shim_get_api()->mjs_getString(g->material) : NULL;
}
void mj_shim_geom_set_material(mjsGeom* g, const char* mat) {
  if (g && g->material && mat) mj_shim_get_api()->mjs_setString(g->material, mat);
}
void mj_shim_geom_set_meshname(mjsGeom* g, const char* mesh) {
  if (g && g->meshname && mesh) mj_shim_get_api()->mjs_setString(g->meshname, mesh);
}

typedef struct MjSpecJointAttrs_ {
  int32_t jnt_type, limited, group;
  double pos[3], axis[3], ref_val, stiffness[3], springref, range[2], margin;
  double solref_limit[2], solimp_limit[5], armature, damping[3], frictionloss;
} MjSpecJointAttrs;

void mj_shim_joint_get_attrs(const mjsJoint* j, MjSpecJointAttrs* o) {
  o->jnt_type = (int32_t)j->type; o->limited = (int32_t)j->limited; o->group = j->group;
  CPY(o->pos, j->pos); CPY(o->axis, j->axis); o->ref_val = j->ref;
  CPY(o->stiffness, j->stiffness); o->springref = j->springref; CPY(o->range, j->range);
  o->margin = j->margin; CPY(o->solref_limit, j->solref_limit);
  CPY(o->solimp_limit, j->solimp_limit); o->armature = j->armature;
  CPY(o->damping, j->damping); o->frictionloss = j->frictionloss;
}
void mj_shim_joint_set_attrs(mjsJoint* j, const MjSpecJointAttrs* a) {
  j->type = (mjtJoint)a->jnt_type; j->limited = (mjtLimited)a->limited; j->group = a->group;
  CPY(j->pos, a->pos); CPY(j->axis, a->axis); j->ref = a->ref_val;
  CPY(j->stiffness, a->stiffness); j->springref = a->springref; CPY(j->range, a->range);
  j->margin = a->margin; CPY(j->solref_limit, a->solref_limit);
  CPY(j->solimp_limit, a->solimp_limit); j->armature = a->armature;
  CPY(j->damping, a->damping); j->frictionloss = a->frictionloss;
}

typedef struct MjSpecCameraAttrs_ {
  double pos[3], quat[4], xyaxes[6], fovy, ipd;
  int32_t alt_type, mode, proj, resolution[2];
} MjSpecCameraAttrs;

void mj_shim_camera_get_attrs(const mjsCamera* c, MjSpecCameraAttrs* o) {
  CPY(o->pos, c->pos); CPY(o->quat, c->quat); CPY(o->xyaxes, c->alt.xyaxes);
  o->fovy = c->fovy; o->ipd = c->ipd; o->alt_type = (int32_t)c->alt.type;
  o->mode = (int32_t)c->mode; o->proj = (int32_t)c->proj; CPY(o->resolution, c->resolution);
}
void mj_shim_camera_set_attrs(mjsCamera* c, const MjSpecCameraAttrs* a) {
  CPY(c->pos, a->pos); CPY(c->quat, a->quat); CPY(c->alt.xyaxes, a->xyaxes);
  c->fovy = a->fovy; c->ipd = a->ipd; c->alt.type = (mjtOrientation)a->alt_type;
  c->mode = (mjtCamLight)a->mode; c->proj = (mjtProjection)a->proj; CPY(c->resolution, a->resolution);
}
void mj_shim_camera_set_targetbody(mjsCamera* c, const char* body) {
  if (c && c->targetbody && body) mj_shim_get_api()->mjs_setString(c->targetbody, body);
}

typedef struct MjSpecActuatorAttrs_ {
  int32_t trntype, gaintype, biastype, dyntype, ctrllimited, forcelimited, group;
  double gear[6], ctrlrange[2], forcerange[2], gainprm[10], biasprm[10], dynprm[10];
} MjSpecActuatorAttrs;

void mj_shim_actuator_get_attrs(const mjsActuator* a, MjSpecActuatorAttrs* o) {
  o->trntype = (int32_t)a->trntype; o->gaintype = (int32_t)a->gaintype;
  o->biastype = (int32_t)a->biastype; o->dyntype = (int32_t)a->dyntype;
  o->ctrllimited = (int32_t)a->ctrllimited; o->forcelimited = (int32_t)a->forcelimited;
  o->group = a->group; CPY(o->gear, a->gear); CPY(o->ctrlrange, a->ctrlrange);
  CPY(o->forcerange, a->forcerange); CPY(o->gainprm, a->gainprm);
  CPY(o->biasprm, a->biasprm); CPY(o->dynprm, a->dynprm);
}
void mj_shim_actuator_set_attrs(mjsActuator* a, const MjSpecActuatorAttrs* v) {
  a->trntype = (mjtTrn)v->trntype; a->gaintype = (mjtGain)v->gaintype;
  a->biastype = (mjtBias)v->biastype; a->dyntype = (mjtDyn)v->dyntype;
  a->ctrllimited = (mjtLimited)v->ctrllimited; a->forcelimited = (mjtLimited)v->forcelimited;
  a->group = v->group; CPY(a->gear, v->gear); CPY(a->ctrlrange, v->ctrlrange);
  CPY(a->forcerange, v->forcerange); CPY(a->gainprm, v->gainprm);
  CPY(a->biasprm, v->biasprm); CPY(a->dynprm, v->dynprm);
}
const char* mj_shim_actuator_get_target(const mjsActuator* a) {
  return (a && a->target) ? mj_shim_get_api()->mjs_getString(a->target) : NULL;
}
void mj_shim_actuator_set_target(mjsActuator* a, const char* target) {
  if (a && a->target && target) mj_shim_get_api()->mjs_setString(a->target, target);
}

typedef struct MjSpecEqualityAttrs_ {
  int32_t eq_type, objtype;
  uint8_t active;
  double data[12], solref[2], solimp[5];
} MjSpecEqualityAttrs;

void mj_shim_equality_get_attrs(const mjsEquality* e, MjSpecEqualityAttrs* o) {
  o->eq_type = (int32_t)e->type; o->objtype = (int32_t)e->objtype;
  o->active = e->active ? 1u : 0u;
  CPY(o->data, e->data); CPY(o->solref, e->solref); CPY(o->solimp, e->solimp);
}
void mj_shim_equality_set_attrs(mjsEquality* e, const MjSpecEqualityAttrs* a) {
  e->type = (mjtEq)a->eq_type; e->objtype = (mjtObj)a->objtype; e->active = a->active != 0;
  CPY(e->data, a->data); CPY(e->solref, a->solref); CPY(e->solimp, a->solimp);
}
void mj_shim_equality_set_names(mjsEquality* e, const char* name1, const char* name2) {
  const MjApiTable* api = mj_shim_get_api();
  if (!api || !e) return;
  if (name1 && e->name1) api->mjs_setString(e->name1, name1);
  if (name2 && e->name2) api->mjs_setString(e->name2, name2);
}
void mj_shim_exclude_set_bodies(mjsExclude* x, const char* body1, const char* body2) {
  const MjApiTable* api = mj_shim_get_api();
  if (!api || !x) return;
  if (body1 && x->bodyname1) api->mjs_setString(x->bodyname1, body1);
  if (body2 && x->bodyname2) api->mjs_setString(x->bodyname2, body2);
}
#undef CPY
