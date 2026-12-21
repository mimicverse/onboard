// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

// Internal shared declarations for the MuJoCo 4.0.1 runtime-dlopen C shims.

#ifndef ONBOARD_MJ_SHIM_INTERNAL_H_
#define ONBOARD_MJ_SHIM_INTERNAL_H_

#include <stddef.h>
#include <stdint.h>

#include <mujoco/mujoco.h>

_Static_assert(mjVERSION_HEADER == 4000001, "Vendored headers must be MuJoCo 4.0.1");
_Static_assert(sizeof(mjtBool) == 1, "mjtBool must be 1 byte");
_Static_assert(sizeof(mjtNum) == 8, "mjtNum must be double");
_Static_assert(sizeof(mjtSize) == 8, "mjtSize must be int64_t");
_Static_assert(mjNEQDATA == 12, "mjNEQDATA must be 12");
_Static_assert(mjNREF == 2 && mjNIMP == 5 && mjNPOLY == 2, "Unexpected MuJoCo array dims");
_Static_assert(mjNTEXROLE == 10, "mjNTEXROLE must be 10");

typedef struct MjApiTable_ {
  // Core lifecycle & dynamics
  const char* (*mj_versionString)(void);
  void (*mj_defaultVFS)(mjVFS*);
  int (*mj_addBufferVFS)(mjVFS*, const char*, const void*, int);
  void (*mj_deleteVFS)(mjVFS*);
  mjModel* (*mj_loadXML)(const char*, const mjVFS*, char*, int);
  mjModel* (*mj_loadModel)(const char*, const mjVFS*);
  mjModel* (*mj_loadModelBuffer)(const void*, mjtSize);
  mjModel* (*mj_copyModel)(mjModel*, const mjModel*);
  void (*mj_deleteModel)(mjModel*);
  mjModel* (*mj_embedAssets)(const mjModel*, char*, int);
  mjtSize (*mj_sizeModel)(const mjModel*);
  void (*mj_saveModel)(const mjModel*, const char*, void*, mjtSize);
  mjData* (*mj_makeData)(const mjModel*);
  void (*mj_resetData)(const mjModel*, mjData*);
  void (*mj_deleteData)(mjData*);
  void (*mj_step)(const mjModel*, mjData*);
  void (*mj_step1)(const mjModel*, mjData*);
  void (*mj_step2)(const mjModel*, mjData*);
  void (*mj_forward)(const mjModel*, mjData*);
  int (*mj_name2id)(const mjModel*, int, const char*);
  const char* (*mj_id2name)(const mjModel*, int, int);
  void (*mj_contactForce)(const mjModel*, const mjData*, int, mjtNum[6]);
  void (*mj_applyFT)(const mjModel*, mjData*, const mjtNum[3], const mjtNum[3],
                     const mjtNum[3], int, mjtNum*);
  void (*mju_quat2Mat)(mjtNum[9], const mjtNum[4]);

  // mjSpec programmatic compiler
  mjSpec* (*mj_makeSpec)(void);
  mjSpec* (*mj_copySpec)(const mjSpec*);
  void (*mj_deleteSpec)(mjSpec*);
  mjSpec* (*mj_parseXML)(const char*, const mjVFS*, char*, int);
  mjSpec* (*mj_parseXMLString)(const char*, const mjVFS*, char*, int);
  mjModel* (*mj_compile)(mjSpec*, const mjVFS*);
  const char* (*mjs_getError)(mjSpec*);
  mjsElement* (*mjs_attach)(mjsElement*, const mjsElement*, const char*, const char*);
  int (*mjs_delete)(mjSpec*, mjsElement*);
  mjsBody* (*mjs_findBody)(const mjSpec*, const char*);
  mjsElement* (*mjs_findElement)(const mjSpec*, mjtObj, const char*);
  mjsElement* (*mjs_firstElement)(const mjSpec*, mjtObj);
  mjsElement* (*mjs_nextElement)(const mjSpec*, const mjsElement*);
  mjsElement* (*mjs_firstChild)(const mjsBody*, mjtObj, int);
  mjsElement* (*mjs_nextChild)(const mjsBody*, const mjsElement*, int);
  mjsBody* (*mjs_getParent)(const mjsElement*);
  int (*mjs_getId)(const mjsElement*);
  mjString* (*mjs_getName)(mjsElement*);
  int (*mjs_setName)(mjsElement*, const char*);
  void (*mjs_setString)(mjString*, const char*);
  const char* (*mjs_getString)(const mjString*);
  mjsFrame* (*mjs_addFrame)(mjsBody*, mjsFrame*);
  mjsBody* (*mjs_addBody)(mjsBody*, const mjsDefault*);
  mjsGeom* (*mjs_addGeom)(mjsBody*, const mjsDefault*);
  mjsJoint* (*mjs_addJoint)(mjsBody*, const mjsDefault*);
  mjsCamera* (*mjs_addCamera)(mjsBody*, const mjsDefault*);
  mjsActuator* (*mjs_addActuator)(mjSpec*, const mjsDefault*);
  const char* (*mjs_setToMotor)(mjsActuator*);
  mjsEquality* (*mjs_addEquality)(mjSpec*, const mjsDefault*);
  mjsExclude* (*mjs_addExclude)(mjSpec*);
  mjsBody* (*mjs_asBody)(mjsElement*);
  mjsGeom* (*mjs_asGeom)(mjsElement*);
  mjsJoint* (*mjs_asJoint)(mjsElement*);
  mjsCamera* (*mjs_asCamera)(mjsElement*);
  mjsActuator* (*mjs_asActuator)(mjsElement*);
  mjsEquality* (*mjs_asEquality)(mjsElement*);
  mjsFrame* (*mjs_asFrame)(mjsElement*);
  mjsExclude* (*mjs_asExclude)(mjsElement*);
  mjsSite* (*mjs_asSite)(mjsElement*);

  // Visualization & OpenGL offscreen rendering
  void (*mjv_defaultScene)(mjvScene*);
  void (*mjv_makeScene)(const mjModel*, mjvScene*, int);
  void (*mjv_freeScene)(mjvScene*);
  void (*mjv_defaultOption)(mjvOption*);
  void (*mjv_defaultCamera)(mjvCamera*);
  void (*mjv_updateScene)(const mjModel*, mjData*, const mjvOption*, const mjvPerturb*,
                          mjvCamera*, int, mjvScene*);
  void (*mjr_defaultContext)(mjrContext*);
  void (*mjr_makeContext)(const mjModel*, mjrContext*, int);
  void (*mjr_resizeOffscreen)(int, int, mjrContext*);
  void (*mjr_freeContext)(mjrContext*);
  void (*mjr_setBuffer)(int, mjrContext*);
  void (*mjr_render)(mjrRect, mjvScene*, const mjrContext*);
  void (*mjr_readPixels)(unsigned char*, float*, mjrRect, const mjrContext*);
} MjApiTable;

typedef struct MjOptionPod_ {
  double timestep;
  double gravity[3];
  int32_t integrator;
  int32_t iterations;
  int32_t ls_iterations;
  int32_t ccd_iterations;
  int32_t disableflags;
  int32_t enableflags;
} MjOptionPod;

typedef struct MjVisStatPod_ {
  double stat_meansize;
  double stat_extent;
  float vis_scale_contactwidth;
  float vis_scale_contactheight;
  float vis_scale_forcewidth;
  float vis_map_force;
  float vis_map_fogstart;
  float vis_map_fogend;
  float vis_rgba_contactpoint[4];
  float vis_rgba_contactforce[4];
  float vis_rgba_fog[4];
  float vis_headlight_ambient[3];
  float vis_headlight_diffuse[3];
  float vis_headlight_specular[3];
  int32_t vis_headlight_active;
  int32_t vis_global_offwidth;
  int32_t vis_global_offheight;
} MjVisStatPod;

const MjApiTable* mj_shim_get_api(void);
void mj_shim_copy_err(char* dst, int dst_sz, const char* msg);
void mj_shim_option_to_pod(const mjOption* src, MjOptionPod* dst);
void mj_shim_pod_to_option(const MjOptionPod* src, mjOption* dst);

#endif  // ONBOARD_MJ_SHIM_INTERNAL_H_
